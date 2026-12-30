/*
 * SPDX-FileCopyrightText: 2026 Marcel Verpaalen
 * SPDX-License-Identifier: Apache-2.0
 *
 * GET /api/v1/seatalk — lightweight JSON bus health & counter endpoint.
 * GET /api/v1/seatalk/datagrams — per datagram type: what the codec can do,
 *   the mode and period in effect, and the slot's live state and counters
 *   (the web UI's SeaTalk page).
 * GET /api/v1/seatalk/sk — per Signal K path: updates received, used and
 *   ignored (own source, source filter, stale, bad value), and values
 *   published (the SeaTalk page's Signal K section).
 * /api/v1/seatalk/capture: the bus capture, see st_capture.h.
 * All run on the esp_http_server task; they read only non-blocking
 * snapshots from st_core and st_sk.
 */
#include "st_api.h"

#include <inttypes.h>
#include <stdio.h>
#include <string.h>

#include "esp_log.h"
#include "esp_timer.h"
#include "espos_httpd.h"
#include "espos_seatalk.h"
#include "st_capture.h"
#include "st_core.h"
#include "st_sk.h"

typedef struct {
    bool running;
    int tx_pin;
    int rx_pin;
    bool invert;
} st_api_ctx_t;

static st_api_ctx_t s_ctx;

static esp_err_t handle_get_seatalk(httpd_req_t *req)
{
    const st_api_ctx_t *ctx = (const st_api_ctx_t *)req->user_ctx;
    st_core_stats_t cs;
    st_sk_stats_t ss;
    st_sk_ap_stats_t ap;
    memset(&cs, 0, sizeof cs);
    memset(&ss, 0, sizeof ss);
    st_sk_get_ap_stats(&ap); /* zero, keys -1, while the adapter is not running */

    const bool sk_running = ctx->running && espos_seatalk_sk_running();
    if (ctx->running) {
        st_core_get_stats(&cs);
    }
    if (sk_running) {
        st_sk_get_stats(&ss);
    }

    const uint32_t rx_errors = cs.phy.frame_err + cs.phy.hw_overflow + cs.phy.ring_overflow +
                               cs.link.incomplete + cs.link.flagged;

    char buf[1280];
    const int n = snprintf(
        buf, sizeof buf,
        "{\"running\":%s,\"sk_running\":%s,\"tx_pin\":%d,\"rx_pin\":%d,\"invert\":%s,"
        "\"bus_held_low\":%s,\"no_echo_pause\":%s,\"paused\":%s,"
        "\"tx_state\":\"%s\",\"rx_only\":%s,\"deaf\":%s,\"tx_no_echo\":%" PRIu32 ",\"no_echo_streak\":%" PRIu32
        ",\"no_echo_pause_s\":%" PRIu32 ",\"rx_idle_s\":%" PRId32 ",\"deaf_count\":%" PRIu32 ","
        "\"rx_datagrams\":%" PRIu32 ",\"rx_bytes\":%" PRIu32 ",\"rx_errors\":%" PRIu32 ","
        "\"tx_ok\":%" PRIu32 ",\"tx_collisions\":%" PRIu32 ",\"tx_dropped\":%" PRIu32 ","
        "\"once_sent\":%" PRIu32 ",\"once_dropped\":%" PRIu32 ",\"once_expired\":%" PRIu32 ","
        "\"sk_published\":%" PRIu32 ",\"sk_received\":%" PRIu32 ","
        "\"sk_own_ignored\":%" PRIu32 ",\"sk_filtered\":%" PRIu32 ",\"sk_stale\":%" PRIu32 ","
        "\"ap\":{\"puts\":%" PRIu32 ",\"refused\":%" PRIu32 ",\"sent\":%" PRIu32 ",\"dropped\":%" PRIu32
        ",\"expired\":%" PRIu32 ",\"confirmed\":%" PRIu32 ",\"not_taken\":%" PRIu32 ",\"no_status\":%" PRIu32
        ",\"unchecked\":%" PRIu32 ",\"superseded\":%" PRIu32 ",\"rx_keys\":%" PRIu32 ",\"rx_bad\":%" PRIu32
        ",\"last_key\":%d,\"last_rx_key\":%d,\"last_result\":\"%s\"}}",
        ctx->running ? "true" : "false", sk_running ? "true" : "false", ctx->tx_pin, ctx->rx_pin, ctx->invert ? "true" : "false",
        cs.bus_held_low ? "true" : "false", cs.no_echo_pause ? "true" : "false",
        cs.paused ? "true" : "false", ctx->running ? st_tx_state_name(cs.tx_state) : "stopped",
        cs.rx_only ? "true" : "false", cs.deaf ? "true" : "false", cs.tx_no_echo, cs.no_echo_streak,
        cs.no_echo_pause_ms / 1000, ctx->running ? cs.rx_idle_s : -1, cs.deaf_count, cs.link.datagrams, cs.phy.rx_bytes, rx_errors, cs.tx_ok,
        cs.tx_collisions, cs.tx_dropped, cs.once_sent, cs.once_dropped, cs.once_expired, ss.published, ss.received, ss.own_ignored, ss.filtered, ss.stale,
        ap.puts, ap.refused, ap.sent, ap.dropped, ap.expired, ap.confirmed, ap.not_taken, ap.no_status, ap.unchecked, ap.superseded,
        ap.rx_keys, ap.rx_bad, (int)ap.last_key, (int)ap.last_rx_key, ap.last_result ? ap.last_result : "");

    if (n < 0 || (size_t)n >= sizeof buf) {
        return espos_httpd_send_error(req, "500 Internal Server Error", "format_error",
                                      "status JSON truncated");
    }
    return espos_httpd_send_json(req, NULL, buf);
}

static const char *prio_name(st_prio_t p)
{
    switch (p) {
    case ST_PRIO_LOW: return "low";
    case ST_PRIO_HIGH: return "high";
    default: return "normal";
    }
}

/* Comma-separated JSON strings of the source filters (src_<name>) of the
 * quantities a type carries, each once, into buf. */
static void src_list(const st_dgram_info_t *info, char *buf, size_t n)
{
    size_t o = 0;
    buf[0] = '\0';
    for (int i = 0; i < ST_DGRAM_MAX_Q && info->q[i] != ST_Q_NONE; i++) {
        const char *name = st_sk_src_name(info->q[i]);
        if (!name) {
            continue;
        }
        bool dup = false;
        for (int j = 0; j < i; j++) {
            const char *prev = st_sk_src_name(info->q[j]);
            if (prev && strcmp(prev, name) == 0) {
                dup = true;
                break;
            }
        }
        if (dup) {
            continue;
        }
        const int w = snprintf(buf + o, n - o, "%s\"%s\"", o ? "," : "", name);
        if (w < 0 || (size_t)w >= n - o) {
            buf[o] = '\0'; /* drop a name that does not fit rather than send half of it */
            return;
        }
        o += (size_t)w;
    }
}

/* One element of "types". Without a running bus there is no scheduler to
 * ask: the codec's static table only, with "live":false. */
static int dgram_json(char *buf, size_t n, const st_dgram_info_t *info, bool running, int64_t now_ms, bool first)
{
    char src[96];
    src_list(info, src, sizeof src);

    st_slot_t sl;
    if (!running || st_core_get_slot(info->cmd, &sl) != ESP_OK) {
        return snprintf(buf, n,
                        "%s{\"cmd\":\"%02X\",\"name\":\"%s\",\"can_decode\":%s,\"can_encode\":%s,"
                        "\"default_period_ms\":%" PRIu32 ",\"src\":[%s],\"live\":false}",
                        first ? "" : ",", info->cmd, info->name, info->can_decode ? "true" : "false",
                        info->can_encode ? "true" : "false", info->default_period_ms, src);
    }

    /* "native": another device sent this type within ST_SCHED_NATIVE_HOLD_MS.
     * The same rules as st_sched: AUTO holds back while st_core_held_by() says
     * so (that type, or the same quantity in another); only these modes send;
     * and a due slot whose values are missing or stale stays silent (stale_skips).
     * "sending" is all of these right now: the scheduler sends it when due. */
    const bool seen = sl.native_seen_ms != INT64_MIN;
    const int64_t age = seen ? now_ms - sl.native_seen_ms : -1;
    const bool native = seen && (age < 0 || age < (int64_t)ST_SCHED_NATIVE_HOLD_MS);
    const st_mode_t m = sl.cfg.mode;
    const bool to_sk = m == ST_MODE_TO_SK || m == ST_MODE_BOTH || m == ST_MODE_AUTO;
    uint8_t by = 0;
    const bool held = st_core_held_by(info->cmd, &by);
    char held_txt[8] = "null";
    if (held) {
        snprintf(held_txt, sizeof held_txt, "\"%02X\"", by);
    }
    const bool may_send = info->can_encode && sl.cfg.period_ms > 0 &&
                          (m == ST_MODE_TO_BUS || m == ST_MODE_BOTH || (m == ST_MODE_AUTO && !held));
    const bool ready = info->can_encode && st_core_slot_ready(info->cmd);
    char age_txt[24];
    if (seen) {
        snprintf(age_txt, sizeof age_txt, "%" PRId64, age < 0 ? (int64_t)0 : age);
    } else {
        strcpy(age_txt, "null");
    }
    return snprintf(buf, n,
                    "%s{\"cmd\":\"%02X\",\"name\":\"%s\",\"can_decode\":%s,\"can_encode\":%s,"
                    "\"default_period_ms\":%" PRIu32 ",\"src\":[%s],\"live\":true,"
                    "\"mode\":\"%s\",\"period_ms\":%" PRIu32 ",\"stale_ms\":%" PRIu32 ",\"prio\":\"%s\","
                    "\"to_sk\":%s,\"ready\":%s,\"sending\":%s,\"native\":%s,\"held_by\":%s,\"rx_age_ms\":%s,"
                    "\"rx\":%" PRIu32 ",\"tx\":%" PRIu32 ",\"retried_ok\":%" PRIu32 ",\"collisions\":%" PRIu32 ","
                    "\"dropped\":%" PRIu32 ",\"stale_skips\":%" PRIu32 ",\"native_pauses\":%" PRIu32 "}",
                    first ? "" : ",", info->cmd, info->name, info->can_decode ? "true" : "false",
                    info->can_encode ? "true" : "false", info->default_period_ms, src, st_mode_name(m),
                    sl.cfg.period_ms, sl.cfg.stale_ms, prio_name(sl.prio), to_sk ? "true" : "false",
                    ready ? "true" : "false", may_send && ready ? "true" : "false", native ? "true" : "false",
                    held_txt, age_txt, sl.st.rx_foreign, sl.st.sent,
                    sl.st.retried_ok, sl.st.collisions, sl.st.dropped, sl.st.stale_skips, sl.st.native_pauses);
}

/* Some 30 types at ~400 bytes each: too much for one buffer on the server
 * task's stack, so the answer goes out in chunks, one type per chunk. One type
 * is at most 562 bytes (10-digit counters, longest name, full src list,
 * 20-digit age). */
static esp_err_t handle_get_datagrams(httpd_req_t *req)
{
    const st_api_ctx_t *ctx = (const st_api_ctx_t *)req->user_ctx;
    uint8_t count = 0;
    const st_dgram_info_t *tab = st_codec_table(&count);
    const int64_t now_ms = esp_timer_get_time() / 1000;

    httpd_resp_set_type(req, "application/json");
    httpd_resp_set_hdr(req, "Cache-Control", "no-store");

    char buf[768];
    int n = snprintf(buf, sizeof buf, "{\"running\":%s,\"native_hold_ms\":%d,\"types\":[",
                     ctx->running ? "true" : "false", ST_SCHED_NATIVE_HOLD_MS);
    esp_err_t err = httpd_resp_send_chunk(req, buf, n);
    bool first = true;
    for (uint8_t i = 0; err == ESP_OK && i < count; i++) {
        n = dgram_json(buf, sizeof buf, &tab[i], ctx->running, now_ms, first);
        if (n < 0 || (size_t)n >= sizeof buf) {
            /* Headers are gone: keep the document valid, the type is left out. */
            continue;
        }
        err = httpd_resp_send_chunk(req, buf, n);
        first = false;
    }
    if (err == ESP_OK) {
        err = httpd_resp_send_chunk(req, "]}", 2);
    }
    if (err == ESP_OK) {
        err = httpd_resp_send_chunk(req, NULL, 0);
    }
    return err;
}

/* ~70 rows of up to ~200 bytes: chunked like the datagram list, one row per
 * chunk. The row arrays (~1.2 KB) fit the server task's stack. */
static esp_err_t handle_get_sk(httpd_req_t *req)
{
    const st_api_ctx_t *ctx = (const st_api_ctx_t *)req->user_ctx;
    st_sk_in_stats_t in[ST_SK_MAX_IN_PATHS];
    st_sk_out_stats_t out[ST_SK_MAX_OUT_PATHS];
    const bool sk_running = ctx->running && espos_seatalk_sk_running();
    const size_t n_in = sk_running ? st_sk_get_in_stats(in, ST_SK_MAX_IN_PATHS) : 0;
    const size_t n_out = sk_running ? st_sk_get_out_stats(out, ST_SK_MAX_OUT_PATHS) : 0;

    httpd_resp_set_type(req, "application/json");
    httpd_resp_set_hdr(req, "Cache-Control", "no-store");

    char buf[256];
    int n = snprintf(buf, sizeof buf, "{\"sk_running\":%s,\"in\":[", sk_running ? "true" : "false");
    esp_err_t err = httpd_resp_send_chunk(req, buf, n);
    bool first = true;
    for (size_t i = 0; err == ESP_OK && i < n_in; i++) {
        const st_sk_in_stats_t *r = &in[i];
        n = snprintf(buf, sizeof buf,
                     "%s{\"path\":\"%s\",\"received\":%" PRIu32 ",\"used\":%" PRIu32 ",\"own\":%" PRIu32
                     ",\"filtered\":%" PRIu32 ",\"stale\":%" PRIu32 ",\"bad\":%" PRIu32 "}",
                     first ? "" : ",", r->path ? r->path : "", r->received, r->used, r->own, r->filtered,
                     r->stale, r->bad);
        if (n < 0 || (size_t)n >= sizeof buf) {
            continue; /* headers are gone: keep the document valid, the row is left out */
        }
        err = httpd_resp_send_chunk(req, buf, n);
        first = false;
    }
    if (err == ESP_OK) {
        err = httpd_resp_send_chunk(req, "],\"out\":[", 9);
    }
    first = true;
    for (size_t i = 0; err == ESP_OK && i < n_out; i++) {
        n = snprintf(buf, sizeof buf, "%s{\"path\":\"%s\",\"published\":%" PRIu32 "}", first ? "" : ",",
                     out[i].path ? out[i].path : "", out[i].published);
        if (n < 0 || (size_t)n >= sizeof buf) {
            continue;
        }
        err = httpd_resp_send_chunk(req, buf, n);
        first = false;
    }
    if (err == ESP_OK) {
        err = httpd_resp_send_chunk(req, "]}", 2);
    }
    if (err == ESP_OK) {
        err = httpd_resp_send_chunk(req, NULL, 0);
    }
    return err;
}

esp_err_t st_api_register(bool running, int tx_pin, int rx_pin, bool invert)
{
    s_ctx.running = running;
    s_ctx.tx_pin = tx_pin;
    s_ctx.rx_pin = rx_pin;
    s_ctx.invert = invert;

    const httpd_uri_t uri = {
        .uri = "/api/v1/seatalk",
        .method = HTTP_GET,
        .handler = handle_get_seatalk,
        .user_ctx = &s_ctx,
    };
    esp_err_t err = espos_httpd_register(&uri);
    if (err != ESP_OK) {
        return err;
    }
    const httpd_uri_t dgrams = {
        .uri = "/api/v1/seatalk/datagrams",
        .method = HTTP_GET,
        .handler = handle_get_datagrams,
        .user_ctx = &s_ctx,
    };
    err = espos_httpd_register(&dgrams);
    if (err != ESP_OK) {
        return err;
    }
    const httpd_uri_t sk = {
        .uri = "/api/v1/seatalk/sk",
        .method = HTTP_GET,
        .handler = handle_get_sk,
        .user_ctx = &s_ctx,
    };
    err = espos_httpd_register(&sk);
    if (err != ESP_OK) {
        return err;
    }
    /* /api/v1/seatalk/capture: its own failure, logged by name; the routes above stand. */
    const esp_err_t cap_err = st_capture_register(running);
    if (cap_err != ESP_OK) {
        ESP_LOGW("st_api", "/api/v1/seatalk/capture not registered: %s", esp_err_to_name(cap_err));
    }
    return ESP_OK;
}
