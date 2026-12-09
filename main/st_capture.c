/*
 * SPDX-FileCopyrightText: 2026 Marcel Verpaalen
 * SPDX-License-Identifier: Apache-2.0
 *
 * Bus capture (#56). See st_capture.h.
 *
 * Memory: the buffer is allocated on the first Start, reused by the next
 * ones, and freed on Clear; a stopped recording keeps it (and the settings
 * snapshot) until then, for the download. PSRAM when the board has it (256 KB, some 20 000
 * datagrams); otherwise up to 24 KB of internal RAM, and only as much as
 * leaves espOS's low-memory warning levels untouched.
 *
 * Threads: the RX listener and the TX tap run on st_task, the endpoints on
 * the HTTP server task; s_mx guards the state and the buffer. A download
 * reads the buffer without the lock: it is only allowed while not recording,
 * and Start and Clear are refused while it runs.
 */
#include "st_capture.h"

#include <inttypes.h>
#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/time.h>
#include <time.h>

#include "cJSON.h"
#include "esp_app_desc.h"
#include "esp_heap_caps.h"
#include "esp_log.h"
#include "esp_random.h"
#include "esp_timer.h"
#include "espos.h"
#include "espos_config.h"
#include "espos_httpd.h"
#include "espos_net.h"
#include "espos_time.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "sdkconfig.h"
#include "st_cap.h"
#include "st_core.h"

static const char *TAG = "st_capture";

#define CAP_PSRAM_BYTES (256u * 1024u)
#define CAP_INTERNAL_BYTES (24u * 1024u)
#define CAP_INTERNAL_MIN (4u * 1024u)
#define CAP_MAX_LENGTH_S 86400u
/* "Until stopped" still ends before the 32-bit ms timestamps wrap (49.7 days). */
#define CAP_UNTIL_STOPPED_S 4000000u

/* Internal RAM to leave free after the buffer: espOS's warning levels (the
 * whole heap and internal RAM; on a board without PSRAM both are internal
 * RAM) plus a margin, so recording never raises lowMemory. */
#ifdef CONFIG_ESPOS_HEALTH_HEAP_WARN_KB
#define CAP_HEAP_WARN_KB CONFIG_ESPOS_HEALTH_HEAP_WARN_KB
#else
#define CAP_HEAP_WARN_KB 40
#endif
#ifdef CONFIG_ESPOS_HEALTH_INTERNAL_WARN_KB
#define CAP_INTERNAL_WARN_KB CONFIG_ESPOS_HEALTH_INTERNAL_WARN_KB
#else
#define CAP_INTERNAL_WARN_KB 20
#endif
#define CAP_KEEP_FREE ((uint32_t)((CAP_HEAP_WARN_KB > CAP_INTERNAL_WARN_KB ? CAP_HEAP_WARN_KB : CAP_INTERNAL_WARN_KB) + 8) * 1024u)

/* espOS's lowMemory also watches the largest free internal block. */
#ifdef CONFIG_ESPOS_HEALTH_LARGEST_BLOCK_ALARM_KB
#define CAP_KEEP_LARGEST ((uint32_t)(CONFIG_ESPOS_HEALTH_LARGEST_BLOCK_ALARM_KB + 8) * 1024u)
#else
#define CAP_KEEP_LARGEST (16u * 1024u)
#endif

typedef enum { CAP_IDLE, CAP_RECORDING, CAP_STOPPED } cap_state_t;

static SemaphoreHandle_t s_mx;
static bool s_bus_running;

/* guarded by s_mx */
static cap_state_t s_state;
static volatile bool s_rec; /* s_state == CAP_RECORDING, read without the lock first by the bus task */
static st_cap_t s_cap;
static uint8_t *s_mem;
static uint32_t s_mem_size;
static uint32_t s_id; /* bumped by every Start: which recording the page saw */
static bool s_psram;
static bool s_reading; /* a download is streaming the buffer */
static bool s_downloaded; /* the current recording was streamed out completely */
static int64_t s_start_us, s_stop_us;
static int64_t s_stop_sample_us;  /* when the stop counters were read */
static int64_t s_start_sample_us; /* when the start counters were read */
static uint32_t s_length_s; /* 0 = until stopped */
static bool s_ring, s_with_tx, s_no_position;
static uint32_t s_left_out; /* position datagrams not recorded */
static const char *s_stop_reason;
static int64_t s_start_unix_ms; /* 0 = clock not set */
static const char *s_clock;
static st_core_stats_t s_cs_start, s_cs_stop;
static char *s_cfg_seatalk, *s_cfg_hw; /* the settings at the start (JSON), or NULL */

#define LOCK() xSemaphoreTake(s_mx, portMAX_DELAY)
#define UNLOCK() xSemaphoreGive(s_mx)

/* ------------------------------------------------------------ recording */

static void stop_locked(const char *reason, int64_t at_us)
{
    s_rec = false;
    s_state = CAP_STOPPED;
    s_stop_us = at_us;
    s_stop_reason = reason;
    s_stop_sample_us = esp_timer_get_time();
    st_core_get_stats(&s_cs_stop); /* st_core's own lock: never taken the other way round */
}

/* The length is over: stop at its end. Under the lock. */
static bool length_over_locked(int64_t now_us)
{
    if (s_state != CAP_RECORDING) {
        return false;
    }
    const int64_t end = s_start_us + (int64_t)(s_length_s ? s_length_s : CAP_UNTIL_STOPPED_S) * 1000000;
    if (now_us < end) {
        return false;
    }
    stop_locked("length reached", end);
    return true;
}

/* Add a record while recording; false when it was not stored. Every
 * decision is taken under the lock, against the recording running now: a
 * bus event that passed the quick s_rec check during one recording never
 * lands in the next one. Not stored: not recording, a TX record while sent
 * datagrams are left out, an event from before the start, a position
 * datagram while position is left out (counted), or the buffer is full. */
static bool add_locked(st_cap_kind_t kind, int64_t t_us, const uint8_t *b, uint8_t len)
{
    const bool tx = kind == ST_CAP_TX || kind == ST_CAP_COL || kind == ST_CAP_NOECHO;
    bool stored = false;
    if (s_state == CAP_RECORDING && !length_over_locked(esp_timer_get_time()) && !(tx && !s_with_tx) &&
        t_us >= s_start_us) {
        if (kind != ST_CAP_MARK && s_no_position && len && st_cap_is_position(b[0])) {
            s_left_out++;
        } else {
            stored = st_cap_add(&s_cap, kind, (uint32_t)((t_us - s_start_us) / 1000), b, len);
            if (!stored && !s_ring) {
                stop_locked("buffer full", esp_timer_get_time());
            }
        }
    }
    return stored;
}

static bool add(st_cap_kind_t kind, int64_t t_us, const uint8_t *b, uint8_t len)
{
    LOCK();
    const bool stored = add_locked(kind, t_us, b, len);
    UNLOCK();
    return stored;
}

static void on_rx(st_link_event_t ev, const st_datagram_t *dg, st_dec_status_t ds, const st_decoded_t *dec,
                  bool forward, void *arg)
{
    (void)ds;
    (void)dec;
    (void)forward;
    (void)arg;
    if (!s_rec) {
        return;
    }
    st_cap_kind_t kind;
    switch (ev) {
    case ST_LINK_DATAGRAM: kind = ST_CAP_RX; break;
    case ST_LINK_FLAGGED: kind = ST_CAP_FLAG; break;
    case ST_LINK_INCOMPLETE: kind = ST_CAP_INC; break;
    default: return;
    }
    /* The receive time of the first byte: dg->t_us holds the low 32 bits of
     * esp_timer time, and RX is drained well within the 71 minutes they span. */
    const int64_t now = esp_timer_get_time();
    const int64_t t_us = now - (int64_t)(uint32_t)((uint32_t)now - dg->t_us);
    add(kind, t_us, dg->b, dg->len);
}

static void on_tx(const uint8_t *b, uint8_t len, st_tx_result_t r, int64_t t_us, void *arg)
{
    (void)arg;
    if (!s_rec) {
        return;
    }
    add(r == ST_TX_OK ? ST_CAP_TX : r == ST_TX_COLLISION ? ST_CAP_COL : ST_CAP_NOECHO, t_us, b, len);
}

/* ------------------------------------------------------------ control */

static const char *state_name(cap_state_t s)
{
    switch (s) {
    case CAP_RECORDING: return "recording";
    case CAP_STOPPED: return "stopped";
    default: return "idle";
    }
}

/* Allocate the buffer (s_mem, s_mem_size, s_psram): PSRAM, or what internal
 * RAM can spare. */
static bool alloc_buffer(void)
{
    s_mem = heap_caps_malloc(CAP_PSRAM_BYTES, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    if (s_mem) {
        s_psram = true;
        s_mem_size = CAP_PSRAM_BYTES;
        return true;
    }
    s_psram = false;
    const uint32_t free_int = (uint32_t)heap_caps_get_free_size(MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
    const uint32_t largest = (uint32_t)heap_caps_get_largest_free_block(MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
    uint32_t size = free_int > CAP_KEEP_FREE ? free_int - CAP_KEEP_FREE : 0;
    if (size > CAP_INTERNAL_BYTES) {
        size = CAP_INTERNAL_BYTES;
    }
    /* Never from the only big block: espOS watches the largest free block
     * too, so leave CAP_KEEP_LARGEST of it (taking a smaller one is fine). */
    if (largest < size + CAP_KEEP_LARGEST) {
        size = largest > CAP_KEEP_LARGEST ? largest - CAP_KEEP_LARGEST : 0;
    }
    size &= ~1023u;
    if (size < CAP_INTERNAL_MIN) {
        ESP_LOGW(TAG, "not enough free RAM to record (%" PRIu32 " bytes free)", free_int);
        return false;
    }
    s_mem = heap_caps_malloc(size, MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
    if (!s_mem) {
        return false;
    }
    s_mem_size = size;
    return true;
}

static void free_buffer_locked(void)
{
    heap_caps_free(s_mem);
    s_mem = NULL;
    s_mem_size = 0;
    free(s_cfg_seatalk);
    free(s_cfg_hw);
    s_cfg_seatalk = s_cfg_hw = NULL;
    s_downloaded = false;
    s_left_out = 0;
    s_psram = false;
    st_cap_init(&s_cap, NULL, 0, false);
    s_state = CAP_IDLE;
    s_rec = false;
}

/* The status document, into buf. Under the lock. */
static int status_json_locked(char *buf, size_t n)
{
    length_over_locked(esp_timer_get_time());
    const int64_t end = s_state == CAP_RECORDING ? esp_timer_get_time() : s_stop_us;
    const uint32_t elapsed_s = s_state == CAP_IDLE ? 0 : (uint32_t)((end - s_start_us) / 1000000);
    return snprintf(buf, n,
                    "{\"state\":\"%s\",\"bus_running\":%s,\"records\":%" PRIu32 ",\"bytes\":%" PRIu32
                    ",\"capacity\":%" PRIu32 ",\"dropped\":%" PRIu32 ",\"left_out\":%" PRIu32
                    ",\"elapsed_s\":%" PRIu32 ",\"length_s\":%" PRIu32 ",\"keep\":\"%s\",\"tx\":%s"
                    ",\"no_position\":%s,\"psram\":%s,\"stop_reason\":%s%s%s,\"downloading\":%s"
                    ",\"downloaded\":%s,\"id\":%" PRIu32 "}",
                    state_name(s_state), s_bus_running ? "true" : "false", s_cap.records, s_cap.used, s_cap.size,
                    s_cap.dropped, s_left_out, elapsed_s, s_length_s, s_ring ? "latest" : "first",
                    s_with_tx ? "true" : "false", s_no_position ? "true" : "false", s_psram ? "true" : "false",
                    s_stop_reason ? "\"" : "", s_stop_reason ? s_stop_reason : "null", s_stop_reason ? "\"" : "",
                    s_reading ? "true" : "false", s_downloaded ? "true" : "false", s_id);
}

static esp_err_t send_status(httpd_req_t *req)
{
    char buf[512];
    LOCK();
    const int n = status_json_locked(buf, sizeof buf);
    UNLOCK();
    if (n < 0 || (size_t)n >= sizeof buf) {
        return espos_httpd_send_error(req, "500 Internal Server Error", "format_error", "status JSON truncated");
    }
    return espos_httpd_send_json(req, NULL, buf);
}

static esp_err_t handle_status(httpd_req_t *req)
{
    return send_status(req);
}

/* The page names the recording it saw ("id" from the status) with every
 * action on it (start, stop, mark, clear, download): refused when another
 * page started a new one since, so nothing applies to a recording it did
 * not show. Under the lock; true when there is no "id" or it matches. */
static bool same_recording_locked(const cJSON *j)
{
    const cJSON *id = cJSON_GetObjectItem(j, "id");
    return !id || (cJSON_IsNumber(id) && id->valuedouble == (double)s_id);
}

static esp_err_t send_changed(httpd_req_t *req)
{
    return espos_httpd_send_error(req, "409 Conflict", "changed",
                                  "the recording changed since this page read it: look again");
}

/* Start a recording: replaces the previous one. */
static esp_err_t do_start(httpd_req_t *req, const cJSON *j)
{
    const cJSON *len = cJSON_GetObjectItem(j, "length_s");
    const cJSON *keep = cJSON_GetObjectItem(j, "keep");
    const cJSON *tx = cJSON_GetObjectItem(j, "tx");
    const cJSON *nopos = cJSON_GetObjectItem(j, "no_position");
    double length = 300;
    if (len) {
        if (!cJSON_IsNumber(len) || len->valuedouble < 0 || len->valuedouble > CAP_MAX_LENGTH_S ||
            len->valuedouble != (double)(uint32_t)len->valuedouble) {
            return espos_httpd_send_error(req, "400 Bad Request", "bad_request", "length_s: whole seconds, 0 (until stopped) to 86400");
        }
        length = len->valuedouble;
    }
    bool ring = false;
    if (keep) {
        if (!cJSON_IsString(keep) || (strcmp(keep->valuestring, "first") != 0 && strcmp(keep->valuestring, "latest") != 0)) {
            return espos_httpd_send_error(req, "400 Bad Request", "bad_request", "keep: \"first\" or \"latest\"");
        }
        ring = strcmp(keep->valuestring, "latest") == 0;
    }
    if ((tx && !cJSON_IsBool(tx)) || (nopos && !cJSON_IsBool(nopos))) {
        return espos_httpd_send_error(req, "400 Bad Request", "bad_request", "tx and no_position are true or false");
    }
    if (!s_bus_running) {
        return espos_httpd_send_error(req, "409 Conflict", "bus_stopped", "the SeaTalk bus is not running");
    }

    /* The settings as they are when recording starts, for the header. */
    char *cfg_st = NULL, *cfg_hw = NULL;
    if (espos_config_export_json("seatalk", false, &cfg_st) != ESP_OK) {
        cfg_st = NULL;
    }
    if (espos_config_export_json("seatalk_hw", false, &cfg_hw) != ESP_OK) {
        cfg_hw = NULL;
    }

    LOCK();
    const bool busy = s_reading, changed = !same_recording_locked(j);
    /* The previous recording's buffer is reused; a first one is allocated
     * before anything is thrown away, so a refusal leaves the old one. */
    const bool no_mem = !busy && !changed && !s_mem && !alloc_buffer();
    if (busy || changed || no_mem) {
        UNLOCK();
        free(cfg_st);
        free(cfg_hw);
        return busy      ? espos_httpd_send_error(req, "409 Conflict", "busy", "a download is running")
               : changed ? send_changed(req)
                         : espos_httpd_send_error(req, "507 Insufficient Storage", "no_mem",
                                                  "not enough free memory to record");
    }
    free(s_cfg_seatalk);
    free(s_cfg_hw);
    s_cfg_seatalk = cfg_st;
    s_cfg_hw = cfg_hw;
    s_ring = ring;
    s_with_tx = tx ? cJSON_IsTrue(tx) : true;
    s_no_position = nopos ? cJSON_IsTrue(nopos) : false;
    s_length_s = (uint32_t)length;
    s_left_out = 0;
    s_stop_reason = NULL;
    s_downloaded = false;
    s_id++;
    st_cap_init(&s_cap, s_mem, s_mem_size, s_ring);
    memset(&s_cs_stop, 0, sizeof s_cs_stop);
    s_start_unix_ms = espos_time_now_ms();
    s_clock = s_start_unix_ms ? espos_time_src_str(espos_time_source()) : "not set";
    s_start_us = s_stop_us = esp_timer_get_time();
    st_core_get_stats(&s_cs_start);
    s_start_sample_us = esp_timer_get_time();
    s_state = CAP_RECORDING;
    s_rec = true;
    UNLOCK();
    ESP_LOGI(TAG, "recording: %" PRIu32 " bytes of %s, %" PRIu32 " s, keep %s", s_cap.size,
             s_psram ? "PSRAM" : "internal RAM", s_length_s, ring ? "latest" : "first");
    return send_status(req);
}

static esp_err_t do_mark(httpd_req_t *req, const cJSON *j)
{
    const cJSON *note = cJSON_GetObjectItem(j, "note");
    if (note && !cJSON_IsString(note)) {
        return espos_httpd_send_error(req, "400 Bad Request", "bad_request", "note is a string");
    }
    /* One line of printable ASCII: the file stays plain text. */
    uint8_t text[ST_CAP_NOTE_MAX];
    uint8_t n = 0;
    for (const char *p = note ? note->valuestring : ""; *p && n < sizeof text; p++) {
        const unsigned char ch = (unsigned char)*p;
        text[n++] = ch >= 0x20 && ch < 0x7F ? ch : '?';
    }
    /* Checked and stored under one lock: success only when it is in the buffer. */
    LOCK();
    const bool changed = !same_recording_locked(j);
    const bool stored = !changed && add_locked(ST_CAP_MARK, esp_timer_get_time(), text, n);
    UNLOCK();
    if (changed) {
        return send_changed(req);
    }
    if (!stored) {
        return espos_httpd_send_error(req, "409 Conflict", "not_recording",
                                      "not recording (or the buffer is full): the marker was not added");
    }
    return send_status(req);
}

static esp_err_t handle_post(httpd_req_t *req)
{
    if (!espos_httpd_require_json(req)) {
        return ESP_OK;
    }
    char *body = NULL;
    size_t body_len = 0;
    const esp_err_t rerr = espos_httpd_read_body(req, &body, &body_len);
    if (rerr != ESP_OK) {
        return ESP_FAIL;
    }
    (void)body_len;
    /* One JSON value and nothing after it (the body is NUL terminated). */
    const char *end = NULL;
    cJSON *j = cJSON_ParseWithOpts(body, &end, true);
    free(body);
    const cJSON *action = j ? cJSON_GetObjectItem(j, "action") : NULL;
    esp_err_t err;
    if (!cJSON_IsString(action)) {
        err = espos_httpd_send_error(req, "400 Bad Request", "bad_request",
                                     "{\"action\":\"start\"|\"stop\"|\"clear\"|\"mark\"}");
    } else if (strcmp(action->valuestring, "start") == 0) {
        err = do_start(req, j);
    } else if (strcmp(action->valuestring, "mark") == 0) {
        err = do_mark(req, j);
    } else if (strcmp(action->valuestring, "stop") == 0) {
        LOCK();
        const bool changed = !same_recording_locked(j);
        if (!changed && s_state == CAP_RECORDING && !length_over_locked(esp_timer_get_time())) {
            stop_locked("stopped", esp_timer_get_time());
        }
        UNLOCK();
        err = changed ? send_changed(req) : send_status(req);
    } else if (strcmp(action->valuestring, "clear") == 0) {
        LOCK();
        const bool busy = s_reading, changed = !same_recording_locked(j);
        if (!busy && !changed) {
            free_buffer_locked();
            s_stop_reason = NULL;
        }
        UNLOCK();
        err = busy      ? espos_httpd_send_error(req, "409 Conflict", "busy", "a download is running")
              : changed ? send_changed(req)
                        : send_status(req);
    } else {
        err = espos_httpd_send_error(req, "400 Bad Request", "bad_request", "unknown action");
    }
    cJSON_Delete(j);
    return err;
}

/* ------------------------------------------------------------ download */

/* The output is gathered into chunks of about this size. */
static char s_chunk[2048];
static size_t s_chunk_len;

static esp_err_t out(httpd_req_t *req, const char *s, size_t n)
{
    if (s_chunk_len + n > sizeof s_chunk) {
        const esp_err_t err = httpd_resp_send_chunk(req, s_chunk, (ssize_t)s_chunk_len);
        s_chunk_len = 0;
        if (err != ESP_OK) {
            return err;
        }
        if (n > sizeof s_chunk) {
            return httpd_resp_send_chunk(req, s, (ssize_t)n);
        }
    }
    memcpy(s_chunk + s_chunk_len, s, n);
    s_chunk_len += n;
    return ESP_OK;
}

static esp_err_t outf(httpd_req_t *req, const char *fmt, ...) __attribute__((format(printf, 2, 3)));
static esp_err_t outf(httpd_req_t *req, const char *fmt, ...)
{
    char line[400];
    va_list ap;
    va_start(ap, fmt);
    int n = vsnprintf(line, sizeof line, fmt, ap);
    va_end(ap);
    if (n < 0) {
        return ESP_OK;
    }
    if ((size_t)n >= sizeof line) { /* cut, but keep the line a line */
        n = sizeof line - 1;
        line[n - 1] = '\n';
    }
    return out(req, line, (size_t)n);
}

static esp_err_t out_counters(httpd_req_t *req, const char *when, const st_core_stats_t *c)
{
    const uint32_t rx_errors =
        c->phy.frame_err + c->phy.hw_overflow + c->phy.ring_overflow + c->link.incomplete + c->link.flagged;
    return outf(req,
                "# %s tx_state=%s rx_only=%d deaf=%d rx_datagrams=%" PRIu32 " rx_errors=%" PRIu32
                " incomplete=%" PRIu32 " flagged=%" PRIu32 " tx_ok=%" PRIu32 " tx_collisions=%" PRIu32
                " tx_no_echo=%" PRIu32 " tx_bus_busy=%" PRIu32 " tx_dropped=%" PRIu32 " own_bytes=%" PRIu32
                " foreign_bytes=%" PRIu32 "\n",
                when, st_tx_state_name(c->tx_state), c->rx_only, c->deaf, c->link.datagrams, rx_errors,
                c->link.incomplete, c->link.flagged, c->tx_ok, c->tx_collisions, c->tx_no_echo, c->tx_bus_busy,
                c->tx_dropped, c->own_bytes, c->foreign_bytes);
}

/* One namespace of the settings, as exported (without secrets) when the
 * recording started, as a comment line. */
static esp_err_t out_config(httpd_req_t *req, const char *ns, char *json)
{
    if (!json) {
        return outf(req, "# config %s at start: (not available)\n", ns);
    }
    for (char *p = json; *p; p++) {
        if (*p == '\n' || *p == '\r') {
            *p = ' ';
        }
    }
    esp_err_t err = outf(req, "# config %s at start: ", ns);
    if (err == ESP_OK) {
        err = out(req, json, strlen(json));
    }
    if (err == ESP_OK) {
        err = out(req, "\n", 1);
    }
    return err;
}

static void hostname(char *buf, size_t n)
{
    espos_net_status_t st;
    if (espos_net_get_status(&st) == ESP_OK && st.hostname[0]) {
        snprintf(buf, n, "%s", st.hostname);
    } else {
        snprintf(buf, n, "espos-%s", espos_net_short_id());
    }
    /* It goes into the attachment's file name: letters, digits and '-' only. */
    for (char *p = buf; *p; p++) {
        const char c = *p;
        if (!((c >= 'a' && c <= 'z') || (c >= 'A' && c <= 'Z') || (c >= '0' && c <= '9') || c == '-')) {
            *p = '-';
        }
    }
}

static esp_err_t out_header(httpd_req_t *req, const char *host)
{
    const esp_app_desc_t *app = esp_app_get_description();
    char started[40] = "";
    espos_time_iso8601_of(s_start_unix_ms, started, sizeof started);
    const uint32_t secs = (uint32_t)((s_stop_us - s_start_us) / 1000000);
    char length[32];
    if (s_length_s) {
        snprintf(length, sizeof length, "%" PRIu32 " s", s_length_s);
    } else {
        snprintf(length, sizeof length, "until stopped");
    }
    esp_err_t err = outf(req, "# espos-seatalk-bridge %s on %s, espOS %s, ESP-IDF %s\n", app->version,
                         CONFIG_IDF_TARGET, espos_version(), app->idf_ver);
    if (err == ESP_OK) {
        err = outf(req, "# device %s, recorded %s (clock: %s), %" PRIu32 " s of %s, stopped: %s\n", host,
                   started[0] ? started : "at an unknown time", s_clock ? s_clock : "not set", secs, length,
                   s_stop_reason ? s_stop_reason : "?");
    }
    if (err == ESP_OK) {
        err = outf(req,
                   "# keep %s, sent datagrams %s, position %s, buffer %" PRIu32 " bytes of %s\n"
                   "# lines=%" PRIu32 " dropped=%" PRIu32 " position_left_out=%" PRIu32 "  (dropped: %s)\n",
                   s_ring ? "latest" : "first", s_with_tx ? "included" : "left out",
                   s_no_position ? "left out" : "kept", s_cap.size, s_psram ? "PSRAM" : "internal RAM",
                   s_cap.records, s_cap.dropped, s_left_out,
                   s_ring ? "the oldest lines, to make room" : "not recorded, the buffer was full");
    }
    if (err == ESP_OK) {
        err = out_config(req, "seatalk", s_cfg_seatalk);
    }
    if (err == ESP_OK) {
        err = out_config(req, "seatalk_hw", s_cfg_hw);
    }
    if (err == ESP_OK) {
        char when[48];
        snprintf(when, sizeof when, "start (at %" PRId64 " ms):", (s_start_sample_us - s_start_us) / 1000);
        err = out_counters(req, when, &s_cs_start);
    }
    if (err == ESP_OK) {
        /* Read when the recording stopped; that can be a little after the end
         * of its length, when nothing arrived to stop it on time. */
        char when[48];
        snprintf(when, sizeof when, "stop (at %" PRId64 " ms):", (s_stop_sample_us - s_start_us) / 1000);
        err = out_counters(req, when, &s_cs_stop);
    }
    if (err == ESP_OK) {
        const char *cols = st_cap_columns();
        err = out(req, cols, strlen(cols));
    }
    return err;
}

/* ?id=<n> on the download: the recording the page showed (optional). */
static bool query_id(httpd_req_t *req, bool *have, uint32_t *id)
{
    char q[64], v[16];
    *have = false;
    esp_err_t err = httpd_req_get_url_query_str(req, q, sizeof q);
    if (err == ESP_ERR_NOT_FOUND) {
        return true; /* no query */
    }
    if (err != ESP_OK) {
        return false; /* too long: never drop an id it may hold */
    }
    err = httpd_query_key_value(q, "id", v, sizeof v);
    if (err == ESP_ERR_NOT_FOUND) {
        return true;
    }
    if (err != ESP_OK) {
        return false;
    }
    /* Decimal digits only (strtoul would take "-1"), within uint32_t. */
    uint64_t n = 0;
    size_t i = 0;
    for (; v[i] >= '0' && v[i] <= '9' && n <= UINT32_MAX; i++) {
        n = n * 10 + (uint64_t)(v[i] - '0');
    }
    *have = true;
    *id = (uint32_t)n;
    return i > 0 && v[i] == '\0' && n <= UINT32_MAX;
}

static esp_err_t handle_download(httpd_req_t *req)
{
    bool have_id;
    uint32_t want_id = 0;
    if (!query_id(req, &have_id, &want_id)) {
        return espos_httpd_send_error(req, "400 Bad Request", "bad_request", "id: a number");
    }
    LOCK();
    if (have_id && want_id != s_id) {
        UNLOCK();
        return send_changed(req);
    }
    length_over_locked(esp_timer_get_time());
    const char *refuse = s_state == CAP_RECORDING ? "stop the recording first"
                         : s_state == CAP_IDLE   ? "nothing recorded"
                         : s_reading             ? "a download is running"
                                                 : NULL;
    const bool idle = s_state == CAP_IDLE;
    if (!refuse) {
        s_reading = true;
    }
    UNLOCK();
    if (refuse) {
        return espos_httpd_send_error(req, idle ? "404 Not Found" : "409 Conflict", "not_ready", refuse);
    }

    /* From here the buffer and the recording's settings do not change:
     * nothing records, and Start and Clear wait for s_reading. */
    char host[40];
    hostname(host, sizeof host);
    char name[192];
    if (s_start_unix_ms) {
        const time_t t = (time_t)(s_start_unix_ms / 1000);
        struct tm tm;
        gmtime_r(&t, &tm);
        snprintf(name, sizeof name, "attachment; filename=\"seatalk-%s-%04d%02d%02d-%02d%02d%02d.txt\"", host,
                 tm.tm_year + 1900, tm.tm_mon + 1, tm.tm_mday, tm.tm_hour, tm.tm_min, tm.tm_sec);
    } else {
        snprintf(name, sizeof name, "attachment; filename=\"seatalk-%s-uptime%" PRId64 ".txt\"", host,
                 s_start_us / 1000000);
    }
    httpd_resp_set_type(req, "text/plain; charset=utf-8");
    httpd_resp_set_hdr(req, "Content-Disposition", name);
    httpd_resp_set_hdr(req, "Cache-Control", "no-store");

    s_chunk_len = 0;
    esp_err_t err = out_header(req, host);
    st_cap_iter_t it;
    st_cap_iter_begin(&s_cap, &it);
    static st_cap_rec_t rec;
    static char line[ST_CAP_LINE_MAX];
    while (err == ESP_OK && st_cap_iter_next(&s_cap, &it, &rec)) {
        const size_t n = st_cap_format(&rec, line, sizeof line);
        if (n) {
            err = out(req, line, n);
        }
    }
    if (err == ESP_OK && s_chunk_len) {
        err = httpd_resp_send_chunk(req, s_chunk, (ssize_t)s_chunk_len);
    }
    if (err == ESP_OK) {
        err = httpd_resp_send_chunk(req, NULL, 0);
    }
    LOCK();
    s_reading = false;
    if (err == ESP_OK) {
        s_downloaded = true; /* every byte went out: the page need not warn before Clear */
    }
    UNLOCK();
    return err;
}

/* ------------------------------------------------------------ setup */

esp_err_t st_capture_register(bool bus_running)
{
    s_mx = xSemaphoreCreateMutex();
    if (!s_mx) {
        return ESP_ERR_NO_MEM;
    }
    st_cap_init(&s_cap, NULL, 0, false);
    /* A random first id: a page still open from before a restart can't
       clear or download a new recording that happens to get the same number. */
    s_id = esp_random() >> 8;
    if (bus_running) {
        esp_err_t err = st_core_add_rx(on_rx, NULL);
        if (err == ESP_OK) {
            err = st_core_set_tx_tap(on_tx, NULL);
        }
        if (err != ESP_OK) {
            ESP_LOGE(TAG, "bus hooks: %s; recording is not available", esp_err_to_name(err));
        } else {
            s_bus_running = true;
        }
    }
    const httpd_uri_t uris[] = {
        {.uri = "/api/v1/seatalk/capture", .method = HTTP_GET, .handler = handle_download},
        {.uri = "/api/v1/seatalk/capture", .method = HTTP_POST, .handler = handle_post},
        {.uri = "/api/v1/seatalk/capture/status", .method = HTTP_GET, .handler = handle_status},
    };
    for (size_t i = 0; i < sizeof uris / sizeof uris[0]; i++) {
        const esp_err_t err = espos_httpd_register(&uris[i]);
        if (err != ESP_OK) {
            return err;
        }
    }
    return ESP_OK;
}
