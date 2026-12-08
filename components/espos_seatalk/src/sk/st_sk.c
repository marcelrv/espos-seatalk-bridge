/*
 * SPDX-FileCopyrightText: 2026 Marcel Verpaalen
 * SPDX-License-Identifier: Apache-2.0
 *
 * Signal K adapter (spec section 7), the espOS side. The pure parts (path
 * table, own-source rule, magnetic fallback, value parsing) are in
 * st_sk_map.c and unit-tested on a PC.
 *
 * Threading:
 *  - on_rx() runs on st_task (the bus task): it only calls the non-blocking
 *    espos_sk_publish_*(), and hands a variation from the bus (99) to the
 *    stream task under the s_mux spinlock (s_bus_var*). The position and
 *    date/time state (s_pair, s_dt) is touched only there, so it needs no
 *    lock. The destination name, arrival and alarm state (s_name, s_arrival,
 *    s_alarms) is also touched by the "st_sk" task's housekeeping, so both
 *    hold the s_note_mtx mutex while they change it and publish (only non-blocking
 *    espos_sk_publish_*() calls, so it is held briefly; one mutex for both
 *    keeps a raise and a clear of one path in order). s_a2_on and s_alg_on
 *    are written by the "st_sk" task under s_note_mtx too, when it applies the
 *    config.
 *  - on_sk() runs on espOS's Signal K stream task: it copies nothing it does
 *    not need, takes only st_core_set_value()'s short mutex and a short
 *    spinlock for the source filter (and, for an update of notifications.mob,
 *    s_note_mtx, held briefly by the others), and never calls an espos_sk_*
 *    that waits. The fallback state (s_mag, s_var*) and s_age are touched only
 *    there, so they need no lock; the exception is the bus variation
 *    (s_bus_var*), written by on_rx() and copied by on_sk(), both under s_mux.
 *    A changed src_variation / src_course resets that state through
 *    s_drop_pending (s_mux): set by the config task, taken by on_sk().
 *  - the small "st_sk" task applies the config (the espos_config change
 *    callback only wakes it, debounced, because an import fires one callback
 *    per key) and publishes the diagnostics every 10 s while the Signal K
 *    stream is connected (never into the offline buffer). It is the only task
 *    that reads the config store. Every second it also runs the notification
 *    housekeeping (timeouts, restate after a reconnect) under s_note_mtx, so
 *    a raised notification is cleared even when the bus goes silent.
 *  - the per-path counters (s_in, s_out) and the published total are read by
 *    the HTTP server task through st_sk_get_stats() / st_sk_get_in_stats() /
 *    st_sk_get_out_stats() without a lock. s_in is written by the stream task
 *    only. s_out and s_st.published are written by st_task, by the "st_sk"
 *    task (the arrival and alarm notifications) and, for the lamp level, by
 *    the stream task too (see below), so count_published() increments them
 *    atomically. Aligned 32-bit loads and stores are atomic on Xtensa and
 *    RISC-V, so a reader sees an old or a new count, never a torn one. Like
 *    s_st, no lock on the hot paths.
 *  - the lamp level (30, ST_SK_PATH_LAMP_LEVEL) is published from three
 *    tasks: st_task (a level from the bus), the stream task (on_lamp_put(),
 *    the PUT handler) and the housekeeping (lamp_announce(), on st_task or
 *    the st_sk task). All hold s_note_mtx while they write or read
 *    s_lamp_level and s_lamp_due and publish the level, so it is published
 *    in the order it changed (an announcement never publishes an older level
 *    after a newer one). on_lamp_put() queues its 30 in the same section, so
 *    a level received after it went out is published after the PUT's (lock
 *    order: s_note_mtx, then st_core's lock, never the reverse: st_core
 *    calls on_rx() outside its lock). s_lamp_put is a single aligned value
 *    (last writer wins); the handler registration (s_lamp_registered) is
 *    changed only by apply_config(), which runs on one task at a time.
 */
#include "st_sk.h"

#ifdef ESPOS_SEATALK_HAVE_SK

#include <math.h>
#include <stdio.h>
#include <stdint.h>
#include <string.h>

#include "esp_log.h"
#include "esp_timer.h"
#include "espos_config.h"
#ifdef ESPOS_SEATALK_HAVE_HEALTH
#include "espos_health.h"
#endif
#include "espos_net.h"
#include "espos_sk.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/task.h"
#include "st_core.h"
#include "st_sk_map.h"

static const char *TAG = "st_sk";

#define CFG_NS "seatalk"
#define DIAG_PERIOD_MS 10000
#define ST_SK_HEALTH_DEAF "seatalkDeaf"
#define HOUSEKEEP_MS 1000 /* notification timeouts, also while the bus is silent */
#define HWM_LOG_MS 30000
#define CFG_DEBOUNCE_MS 150
#define TASK_STACK 4096
#define TASK_PRIO 3
#define FILTER_MAX 64
#define PATH_MAX_LEN 96 /* ESPOS_SK_PATH_MAX */

static char s_host[ESPOS_NET_HOSTNAME_MAX];
static bool s_started;
static TaskHandle_t s_task;
static SemaphoreHandle_t s_note_mtx; /* notification state, see Threading */

/* published: st_task and the st_sk task, atomic increments (count_published());
 * the rest: the stream task only. Read racily by st_sk_get_stats(), which is
 * fine for 32-bit counters. */
static volatile st_sk_stats_t s_st;

/* Per subscription (index as s_age) and per published path (st_sk_out_index());
 * see the threading note at the top. */
typedef struct {
    uint32_t received, used, own, filtered, stale, bad;
} in_count_t;
static volatile in_count_t s_in[ST_SK_N_SUBS];
static volatile uint32_t s_out[ST_SK_N_OUT];

/* Config the stream task reads. */
static portMUX_TYPE s_mux = portMUX_INITIALIZER_UNLOCKED;
static char s_filter[ST_SK_N_SRC][FILTER_MAX + 1]; /* by st_sk_sub_src_index(); guarded by s_mux */
/* st_sk_src_drop_t bits of filters that changed, set by apply_config() and
 * taken by the stream task (take_drops()) to reset the state only it may
 * touch. Guarded by s_mux. */
static volatile unsigned s_drop_pending;
/* Variation from the bus (99), written by st_task in on_rx() (forwarded
 * datagrams of other devices only: st_link drops our own echo, so a 99 we
 * send never lands here, see docs/architecture.md §6-7), read by the stream task. Guarded by s_mux. Time is
 * esp_timer ms, like s_var_ms. */
static double s_bus_var;
static int64_t s_bus_var_ms = ST_SK_NEVER;
static volatile bool s_mag_fallback = true;
static volatile uint32_t s_stale_ms = 5000;

/* Magnetic fallback state: index 0 = heading, 1 = course over ground.
 * Stream task only. */
typedef struct {
    double true_v;
    int64_t true_ms; /* ST_SK_NEVER = none */
    int64_t mag_ms;  /* last direct magnetic number */
} mag_state_t;
static mag_state_t s_mag[2] = {{0, ST_SK_NEVER, ST_SK_NEVER}, {0, ST_SK_NEVER, ST_SK_NEVER}};
/* Age of what arrives, per subscription. Stream task only. */
static st_sk_age_t s_age[ST_SK_N_AGE];
static int64_t s_newest_off = ST_SK_NEVER;

static double s_var;
static int64_t s_var_ms = ST_SK_NEVER;

/* Substitution (SOG as speed, COG as heading). Modes written by the config
 * task, read by the stream task; the times are stream task only. */
static volatile st_sk_subst_t s_stw_subst = ST_SK_SUBST_OFF;
static volatile st_sk_subst_t s_hdg_subst = ST_SK_SUBST_OFF;
static int64_t s_stw_native_ms = ST_SK_NEVER; /* STW last set from its own path */
static int64_t s_hdg_native_ms = ST_SK_NEVER; /* heading last set (direct or derived) */

/* Position and date/time pairing: st_task only (on_rx), so no lock. Destination
 * name, arrival and alarms: also the st_sk task, under s_note_mtx (see
 * Threading). */
static st_sk_pair_t s_pair;
static st_sk_dt_t s_dt;
static st_sk_name_t s_name;
static st_sk_arrival_t s_arrival;
static st_sk_alarms_t s_alarms;
/* A2 is not off (m_a2). Guarded by s_note_mtx. While false, no A2 updates the
 * arrival state and nothing is restated. Off until the config says otherwise,
 * like m_a2's default. */
static bool s_a2_on;
/* The datagram that raises an alarm group is not off (m_00, m_66, m_83, m_84, m_6e;
 * st_sk_alarm_group_of()). Guarded by s_note_mtx. While false, no datagram
 * updates the group and nothing of it is restated. Off until the config is
 * applied (their default is auto). */
static bool s_alg_on[ST_SK_ALG_N];
/* Config "track_confirm" (off by default): with it, 83's turn confirmations
 * are raised too (s_alg_on[ST_SK_ALG_TRACK] = m_83 forwards && this). Config
 * task only. */
static bool s_track_cfg;

/* Lamp level (30). s_lamp_put mirrors config "lamp_put" (off by default);
 * s_lamp_level is the last level seen on the bus or sent from a PUT, -1 while
 * unknown, guarded by s_note_mtx. See the threading note at the top. */
static volatile bool s_lamp_put;
static int8_t s_lamp_level = -1;
static bool s_lamp_registered;
/* The level is still to be announced on this connection (lamp_announce()),
 * and when it was last tried. Guarded by s_note_mtx. */
static bool s_lamp_due = true;
static int64_t s_lamp_try_ms = ST_SK_NEVER;

/* Which course family feeds 85 and 82, and the waypoint identity and last
 * name of every family (also those not in use). Stream task only. */
static st_sk_course_sel_t s_course;
static st_sk_wp_t s_wp;
_Static_assert(ST_SK_WP_NAME_MAX == ST_SCHED_TEXT_MAX, "a parsed name must fit the text store");

/* ------------------------------------------------------------ bus -> SK */

static esp_err_t publish_value(const char *path, const st_value_t *v)
{
    switch (v->kind) {
    case ST_V_NUMBER:
        return isfinite(v->value) ? espos_sk_publish_number(path, v->value) : ESP_ERR_INVALID_ARG;
    case ST_V_CODE:
    case ST_V_TEXT: {
        char json[64];
        return st_sk_format_json(v, json, sizeof json) ? espos_sk_publish_json(path, json) : ESP_ERR_INVALID_ARG;
    }
    case ST_V_DATE: /* parts: not a Signal K value until they are paired */
    case ST_V_TIME:
        break;
    }
    return ESP_ERR_NOT_SUPPORTED;
}

/* One value published on path: the total and the path's own count. Called by
 * st_task and by the st_sk task (the arrival and alarm notifications), so
 * atomic: a plain ++ of one task could lose the other's increment. */
static void count_published(const char *path)
{
    (void)__atomic_fetch_add(&s_st.published, 1, __ATOMIC_RELAXED);
    const int i = st_sk_out_index(path);
    if (i >= 0) {
        (void)__atomic_fetch_add(&s_out[i], 1, __ATOMIC_RELAXED);
    }
}

static bool publish_json_counted(const char *path, const char *json)
{
    if (espos_sk_publish_json(path, json) == ESP_OK) {
        count_published(path);
        return true;
    }
    return false;
}

/* Publish the lamp level (level < 0: null, unknown) and count it. live: only
 * while the stream is up (the announcement after a connect), never replayed
 * from the offline buffer. Call with s_note_mtx held: see the threading note. */
static bool lamp_publish(int level, bool live)
{
    static const espos_sk_pub_opts_t live_opts = {.flags = ESPOS_SK_PUB_LIVE};
    char json[12];
    if (level >= 0) {
        snprintf(json, sizeof json, "%d", level);
    } else {
        snprintf(json, sizeof json, "null");
    }
    const esp_err_t err = live ? espos_sk_publish_json_opts(NULL, ST_SK_PATH_LAMP_LEVEL, json, &live_opts)
                               : espos_sk_publish_json(ST_SK_PATH_LAMP_LEVEL, json);
    if (err == ESP_OK) {
        count_published(ST_SK_PATH_LAMP_LEVEL);
    }
    return err == ESP_OK;
}

/* Remember a new lamp level and publish it. Call with s_note_mtx held, so
 * the publications follow the order of the changes. */
static void lamp_set_locked(int level)
{
    s_lamp_level = (int8_t)level;
    (void)lamp_publish(level, false);
}

static void lamp_set(int level)
{
    xSemaphoreTake(s_note_mtx, portMAX_DELAY);
    lamp_set_locked(level);
    xSemaphoreGive(s_note_mtx);
}

/* Latitude/longitude (50, 51), raw position (58), time (54) and date (56):
 * they only make a Signal K value when paired, see st_sk_map.h. The waypoint
 * position of a 9E has both halves in one datagram. */
static void on_gnss(const st_decoded_t *dec)
{
    const int64_t now_ms = esp_timer_get_time() / 1000;
    const st_value_t *raw_lat = NULL, *raw_lon = NULL, *wp_lat = NULL, *wp_lon = NULL;
    char json[ST_SK_JSON_POSITION_MAX];
    for (uint8_t i = 0; i < dec->n && i < ST_DEC_MAX_VALUES; i++) {
        const st_value_t *v = &dec->v[i];
        double lat, lon;
        if ((v->q == ST_Q_LATITUDE || v->q == ST_Q_LONGITUDE) && v->kind == ST_V_NUMBER) {
            if (st_sk_pair_filtered(&s_pair, v->q == ST_Q_LONGITUDE, v->value, now_ms, &lat, &lon) &&
                st_sk_format_position(lat, lon, json, sizeof json)) {
                if (publish_json_counted(ST_SK_PATH_POSITION, json)) {
                    st_sk_pair_published(&s_pair, now_ms); /* starts the raw hold */
                }
            }
        } else if (v->q == ST_Q_LATITUDE_RAW && v->kind == ST_V_NUMBER) {
            raw_lat = v;
        } else if (v->q == ST_Q_LONGITUDE_RAW && v->kind == ST_V_NUMBER) {
            raw_lon = v;
        } else if (v->q == ST_Q_WAYPOINT_DEF_LATITUDE && v->kind == ST_V_NUMBER) {
            wp_lat = v;
        } else if (v->q == ST_Q_WAYPOINT_DEF_LONGITUDE && v->kind == ST_V_NUMBER) {
            wp_lon = v;
        } else if (v->q == ST_Q_DATE && v->kind == ST_V_DATE) {
            st_sk_datetime_date(&s_dt, v->date.year, v->date.month, v->date.day, now_ms);
        } else if (v->q == ST_Q_TIME && v->kind == ST_V_TIME) {
            char dt[ST_SK_JSON_DATETIME_MAX];
            if (st_sk_datetime_time(&s_dt, v->time.hour, v->time.min, v->time.sec, now_ms, dt, sizeof dt) > 0) {
                publish_json_counted(ST_SK_PATH_DATETIME, dt);
            }
        }
    }
    if (wp_lat && wp_lon && st_sk_format_position(wp_lat->value, wp_lon->value, json, sizeof json)) {
        publish_json_counted(ST_SK_PATH_WP_POSITION, json); /* 9E: both halves in one datagram */
    }
    if (raw_lat && raw_lon && st_sk_pair_raw_due(&s_pair, now_ms) &&
        st_sk_format_position(raw_lat->value, raw_lon->value, json, sizeof json)) {
        publish_json_counted(ST_SK_PATH_POSITION, json);
    }
}

/* Arrival notifications. A raise is live data: published only while the
 * stream is up, never replayed from the offline buffer, so an arrival that has
 * ended cannot look current after a reconnect (a raise that still holds is
 * restated then). A clear goes through the buffer, so it is never lost. */
static void publish_arrival(const st_sk_note_t note[ST_SK_ARR_N])
{
    static const espos_sk_pub_opts_t live = {.flags = ESPOS_SK_PUB_LIVE};
    for (int i = 0; i < ST_SK_ARR_N; i++) {
        char json[ST_SK_JSON_ARRIVAL_MAX];
        const char *path = st_sk_arrival_path((st_sk_arr_t)i);
        if (!path || !st_sk_format_arrival((st_sk_arr_t)i, note[i], s_arrival.id, json, sizeof json)) {
            continue;
        }
        const esp_err_t err = note[i] == ST_SK_NOTE_RAISE ? espos_sk_publish_json_opts(NULL, path, json, &live)
                                                          : espos_sk_publish_json(path, json);
        if (err == ESP_OK) {
            count_published(path);
        }
    }
}

/* Destination name (A1, records joined) and arrival (A2). */
static void on_waypoint(const st_decoded_t *dec, int64_t now_ms)
{
    const st_value_t *part = NULL, *record = NULL, *key = NULL, *arrival = NULL;
    for (uint8_t i = 0; i < dec->n && i < ST_DEC_MAX_VALUES; i++) {
        const st_value_t *v = &dec->v[i];
        if (v->q == ST_Q_DEST_NAME_PART && v->kind == ST_V_TEXT) {
            part = v;
        } else if (v->q == ST_Q_DEST_NAME_RECORD && v->kind == ST_V_CODE) {
            record = v;
        } else if (v->q == ST_Q_DEST_NAME_KEY && v->kind == ST_V_TEXT) {
            key = v;
        } else if (v->q == ST_Q_ARRIVAL_WAYPOINT && v->kind == ST_V_TEXT) {
            arrival = v;
        }
    }
    if (part && record && key) {
        char json[ST_SK_JSON_NAME_MAX];
        if (st_sk_name_record(&s_name, record->code, part->text, key->text, now_ms, json, sizeof json) > 0) {
            publish_json_counted(ST_SK_PATH_DEST_NAME, json);
        }
    }
    if (arrival && s_a2_on) { /* one in flight while A2 was turned off: dropped */
        st_sk_note_t note[ST_SK_ARR_N];
        st_sk_arrival_update(&s_arrival, (dec->flags & ST_DF_ARRIVAL_CIRCLE) != 0,
                             (dec->flags & ST_DF_PERPENDICULAR_PASSED) != 0, arrival->text, now_ms, note);
        publish_arrival(note);
    }
}

/* Whether the stream is up, and which connection it is: espOS counts every
 * successful connection (reconnects, incremented before anything of the
 * connection is delivered), so a value seen on the stream belongs to the
 * count read in its callback. Polled, so it works in every build, with or
 * without espos_event. espos_sk_ws_get_status() takes espos_sk's short
 * status lock, which the stream task does not hold while it delivers. */
static bool stream_conn(uint32_t *gen)
{
    espos_sk_ws_status_t ws;
    if (espos_sk_ws_get_status(&ws) != ESP_OK) {
        *gen = 0;
        return false;
    }
    *gen = ws.reconnects;
    return ws.connected;
}

/* Alarm and man overboard notifications: raised live and cleared through the
 * buffer, as the arrival ones (publish_arrival()). A raise is not tried while
 * the stream is down (espos_sk would drop it and still return ESP_OK): it
 * counts as rejected, so it is not posted (its clear is not published, see
 * st_sk_alarms_update()) and is retried. A publish espos_sk rejects is
 * retried by the housekeeping (st_sk_alarms_sent(), st_sk_alarms_retry()).
 * The man overboard clear never comes here: it is held and sent live by
 * publish_mob_clear(). Call with s_note_mtx held. */
static void publish_alarms(const st_sk_note_t note[ST_SK_AL_N])
{
    static const espos_sk_pub_opts_t live = {.flags = ESPOS_SK_PUB_LIVE};
    int online = -1; /* polled at the first raise */
    for (int i = 0; i < ST_SK_AL_N; i++) {
        char json[ST_SK_JSON_ALARM_MAX];
        const char *path = st_sk_alarm_path((st_sk_alarm_t)i);
        if (!path || !st_sk_format_alarm((st_sk_alarm_t)i, note[i], s_alarms.silenced[i], json, sizeof json)) {
            continue;
        }
        if (note[i] == ST_SK_NOTE_RAISE && online < 0) {
            uint32_t gen;
            online = stream_conn(&gen) ? 1 : 0;
        }
        esp_err_t err = ESP_ERR_INVALID_STATE; /* a raise while the stream is down */
        if (note[i] != ST_SK_NOTE_RAISE) {
            err = espos_sk_publish_json(path, json);
        } else if (online > 0) {
            err = espos_sk_publish_json_opts(NULL, path, json, &live);
        }
        if (err == ESP_OK) {
            count_published(path);
        }
        st_sk_alarms_sent(&s_alarms, (st_sk_alarm_t)i, note[i], err == ESP_OK);
    }
}

/* The man overboard clear, when st_sk_alarms_mob_step() says so: live, never
 * through the offline buffer (what other sources write while the stream is
 * down is not seen; a replayed clear could end their man overboard). The
 * connection is polled right before the decision, so a reconnect noticed
 * until then makes it wait for the new connection's owner; one between the
 * decision and the send cannot be excluded (espos_sk cannot bind a publish to
 * a connection), a window of a few instructions. Call with s_note_mtx held. */
static void publish_mob_clear(int64_t now_ms)
{
    static const espos_sk_pub_opts_t live = {.flags = ESPOS_SK_PUB_LIVE};
    if (s_alarms.mob_clear == ST_SK_MOBC_NONE) {
        return;
    }
    uint32_t gen;
    const bool online = stream_conn(&gen);
    if (online) {
        st_sk_alarms_mob_connection(&s_alarms, gen, now_ms);
    }
    if (!st_sk_alarms_mob_step(&s_alarms, now_ms, online)) {
        return;
    }
    char json[ST_SK_JSON_ALARM_MAX];
    const char *path = st_sk_alarm_path(ST_SK_AL_MOB);
    const bool ok = st_sk_format_alarm(ST_SK_AL_MOB, ST_SK_NOTE_CLEAR, false, json, sizeof json) &&
                    espos_sk_publish_json_opts(NULL, path, json, &live) == ESP_OK;
    if (ok) {
        count_published(path);
    }
    st_sk_alarms_mob_sent(&s_alarms, ok);
}

/* Depth (00), wind (66), course computer (83) and autopilot (84) alarms, their
 * acknowledgement (68) and man overboard (6E, 36). */
static void on_alarms(uint8_t cmd, const st_decoded_t *dec, int64_t now_ms)
{
    st_sk_note_t note[ST_SK_AL_N];
    const st_value_t *code = NULL;
    for (uint8_t i = 0; i < dec->n && i < ST_DEC_MAX_VALUES; i++) {
        if ((dec->v[i].q == ST_Q_WIND_ALARM || dec->v[i].q == ST_Q_ALARM_ACK || dec->v[i].q == ST_Q_PILOT_FAILURE) &&
            dec->v[i].kind == ST_V_CODE) {
            code = &dec->v[i];
        }
    }
    const int group = st_sk_alarm_group_of(cmd);
    if (group >= 0 && !s_alg_on[group]) {
        return; /* one in flight while its datagram was turned off: dropped */
    }
    switch (cmd) {
    case 0x00:
        st_sk_alarms_update(&s_alarms, ST_SK_ALG_DEPTH, st_sk_depth_alarm_bits(dec->flags), now_ms, note);
        break;
    case 0x84:
        st_sk_alarms_update(&s_alarms, ST_SK_ALG_PILOT, st_sk_pilot_alarm_bits(dec->flags), now_ms, note);
        break;
    case 0x66:
        if (!code || code->q != ST_Q_WIND_ALARM) {
            return;
        }
        st_sk_alarms_update(&s_alarms, ST_SK_ALG_WIND, st_sk_wind_alarm_bits(code->code), now_ms, note);
        break;
    case 0x83:
        if (!code || code->q != ST_Q_PILOT_FAILURE) {
            return;
        }
        st_sk_alarms_update(&s_alarms, ST_SK_ALG_COURSE, st_sk_course_alarm_bits(code->code), now_ms, note);
        if (s_alg_on[ST_SK_ALG_TRACK]) {
            publish_alarms(note);
            st_sk_alarms_update(&s_alarms, ST_SK_ALG_TRACK, st_sk_track_alarm_bits(code->code), now_ms, note);
        }
        break;
    case 0x68:
        if (!code || code->q != ST_Q_ALARM_ACK || !st_sk_alarms_ack(&s_alarms, code->code, note)) {
            return;
        }
        break;
    case 0x6E:
    case 0x36:
        if (!(dec->flags & (ST_DF_MOB | ST_DF_MOB_CANCEL))) {
            return;
        }
        st_sk_alarms_update(&s_alarms, ST_SK_ALG_MOB,
                            (dec->flags & ST_DF_MOB) ? ST_SK_ALARM_BIT(ST_SK_AL_MOB) : 0u, now_ms, note);
        break;
    default:
        return;
    }
    publish_alarms(note);
}

/* signalk-server routes a PUT only to a device it has seen publish that path
 * on the current connection, so while lamp_put is on, the level (null while
 * unknown) is announced once per connection: after each (re)connect (fresh,
 * the housekeeping's connection generation) and when the setting is turned
 * on. Live, never from the offline buffer; a rejected one is retried at most
 * every HOUSEKEEP_MS. Call with s_note_mtx held (the housekeeping). */
static void lamp_announce(int64_t now_ms, bool online, bool fresh)
{
    if (!s_lamp_put || fresh) {
        s_lamp_due = true; /* off: announce again when it is turned back on */
    }
    if (!s_lamp_put || !s_lamp_due || !online) {
        return;
    }
    if (s_lamp_try_ms != ST_SK_NEVER && now_ms - s_lamp_try_ms < HOUSEKEEP_MS && !fresh) {
        return;
    }
    s_lamp_try_ms = now_ms;
    if (lamp_publish(s_lamp_level, true)) {
        s_lamp_due = false;
    }
}

/* ------------------------------------------------- autopilot keys (86)
 * All guarded by s_note_mtx (see the threading note at the top), s_ap_put
 * too (its unlocked reads in the housekeeping announcement only decide
 * whether to announce), except s_ap_registered (apply_config() only) and
 * the counters' racy readers. */
static volatile bool s_ap_put; /* written under s_note_mtx; on_ap_put() reads it under it */
static bool s_ap_registered;
static st_sk_ap_status_t s_ap_status;      /* last 84/95 seen on the bus */
static st_sk_ap_hist_t s_ap_hist;         /* the last few, for the outcome callback */
static int64_t s_ap_fed_ms = ST_SK_NEVER;  /* arrival of the last status judged */
static int64_t s_ap_unsure_ms = ST_SK_NEVER; /* last key that maybe moved the pilot: ours after a
                                               * collision or no echo, or another device's */
static st_sk_ap_check_t s_ap_check;
static uint32_t s_ap_check_id;       /* s_ap_seq of the key s_ap_check is about */
static uint32_t s_ap_seq;            /* id of the last key queued */
static uint32_t s_ap_inflight;       /* id of the key on its way, 0 = none */
static int64_t s_ap_inflight_until_ms; /* safety only: a lost callback must not block keys for good */
#define AP_INFLIGHT_STUCK_MS 10000
#define AP_ALL_PATHS ((1u << (sizeof k_ap_paths / sizeof k_ap_paths[0])) - 1u)
static uint8_t s_ap_due = 0xFF;      /* bit per k_ap_paths entry still to be announced on this connection */
static int64_t s_ap_try_ms = ST_SK_NEVER;
static volatile st_sk_ap_stats_t s_ap = {.last_key = -1, .last_rx_key = -1, .last_result = ""};

static const char *const k_ap_paths[] = {ST_SK_PATH_AP_STATE, ST_SK_PATH_AP_ADJUST, ST_SK_PATH_AP_TACK};
static bool (*const k_ap_parse[])(const char *, int *) = {st_sk_parse_ap_state_key, st_sk_parse_ap_adjust_key,
                                                         st_sk_parse_ap_tack_key};
_Static_assert(sizeof k_ap_parse / sizeof k_ap_parse[0] == sizeof k_ap_paths / sizeof k_ap_paths[0],
               "one parser per path");

/* Raise the time of the last key that may have moved the pilot (never
 * lower it: a later one must not be forgotten). s_note_mtx held. */
static void ap_mark_unsure(int64_t at_ms)
{
    if (s_ap_unsure_ms == ST_SK_NEVER || at_ms > s_ap_unsure_ms) {
        s_ap_unsure_ms = at_ms;
    }
}

static void ap_count_verdict(st_sk_ap_verdict_t v);

/* While a key is queued, statuses are kept (s_ap_hist) and judged only in
 * its outcome callback, once its send time splits them into the previous
 * key's and its own. s_note_mtx held. */
static bool ap_deferring(int64_t now_ms)
{
    return s_ap_inflight != 0 && now_ms < s_ap_inflight_until_ms;
}

/* Judge the kept statuses up to upto_ms against the current check. */
static void ap_replay(int64_t upto_ms)
{
    ap_count_verdict(st_sk_ap_check_replay(&s_ap_check, &s_ap_hist, upto_ms, &s_ap_fed_ms));
}

static void ap_count_verdict(st_sk_ap_verdict_t v)
{
    switch (v) {
    case ST_SK_AP_CONFIRMED: s_ap.confirmed++; break;
    case ST_SK_AP_NOT_TAKEN: s_ap.not_taken++; break;
    case ST_SK_AP_NO_STATUS: s_ap.no_status++; break;
    case ST_SK_AP_UNCHECKED: s_ap.unchecked++; break;
    default: return; /* waiting, idle: nothing final */
    }
    const char *verdict = st_sk_ap_verdict_name(v);
    if (s_ap_check_id == s_ap_seq) {
        s_ap.last_result = verdict; /* only for the key last_key names, never an older one */
    }
    const char *name = st_codec_ap_key_name(s_ap_check.key);
    if (v == ST_SK_AP_CONFIRMED || v == ST_SK_AP_UNCHECKED) {
        ESP_LOGI(TAG, "autopilot key %s: %s", name ? name : "?", verdict);
    } else {
        ESP_LOGW(TAG, "autopilot key %s: %s (no status showed the pilot acted on it)", name ? name : "?", verdict);
    }
}

/* A decoded 84 or 95 (any mode: the check also runs while m_84 does not
 * forward). st_task. Its arrival time is the PHY's timestamp of its first
 * byte (the low 32 bits of esp_timer, so the age is exact for 71 minutes),
 * not now: a status that waited in the receive buffer while a key went out
 * must not count as the reply to it. */
static void ap_on_status(const st_datagram_t *dg, const st_decoded_t *dec, int64_t now_ms)
{
    const int64_t now_us = esp_timer_get_time();
    const uint32_t age_us = (uint32_t)now_us - dg->t_us;
    st_sk_ap_status_t st = {.rx_ms = (now_us - (int64_t)age_us) / 1000};
    for (uint8_t i = 0; i < dec->n && i < ST_DEC_MAX_VALUES; i++) {
        if (dec->v[i].q == ST_Q_AUTOPILOT_STATE && dec->v[i].kind == ST_V_CODE) {
            st.have_state = true;
            st.state = dec->v[i].code;
        } else if (dec->v[i].q == ST_Q_AUTOPILOT_TARGET_HEADING_MAGNETIC && dec->v[i].kind == ST_V_NUMBER) {
            st.have_target = true;
            st.target_rad = dec->v[i].value;
        }
    }
    xSemaphoreTake(s_note_mtx, portMAX_DELAY);
    s_ap_status = st;
    st_sk_ap_hist_push(&s_ap_hist, &st);
    if (!ap_deferring(now_ms)) {
        ap_replay(INT64_MAX);
    }
    xSemaphoreGive(s_note_mtx);
}

/* A received 86 (another device: a remote or a pilot head): logged and
 * counted only, never acted on. st_task. */
static void ap_on_key_rx(const st_datagram_t *dg)
{
    uint8_t src = 0, key = 0;
    if (!st_codec_parse_ap_key(dg->b, dg->len, &src, &key)) {
        xSemaphoreTake(s_note_mtx, portMAX_DELAY);
        s_ap.rx_bad++;
        xSemaphoreGive(s_note_mtx);
        ESP_LOGW(TAG, "86 with a bad length or check byte: dropped");
        return;
    }
    /* Another device's key can move the pilot too: the next ±1/±10 of ours
     * is checked only from a status that came 3 s after it. */
    const int64_t now_us = esp_timer_get_time();
    const int64_t rx_ms = (now_us - (int64_t)((uint32_t)now_us - dg->t_us)) / 1000;
    xSemaphoreTake(s_note_mtx, portMAX_DELAY);
    s_ap.rx_keys++;
    s_ap.last_rx_key = key;
    ap_mark_unsure(rx_ms);
    /* and a status after it can no longer show what our key did (while
     * one of ours is queued, its outcome callback does this) */
    if (!ap_deferring(esp_timer_get_time() / 1000)) {
        ap_count_verdict(st_sk_ap_check_abandon(&s_ap_check, rx_ms));
    }
    xSemaphoreGive(s_note_mtx);
    const char *name = st_codec_ap_key_name(key);
    ESP_LOGI(TAG, "autopilot key from the bus: %02X (%s), source %u", key, name ? name : "other", src);
}

/* Like lamp_announce(): while ap_put is on, the PUT paths are announced once
 * per connection, live (state: the last mode seen, else null; the action
 * paths: null), so signalk-server routes their PUTs here. Also the timeout
 * of a running check. Call with s_note_mtx held (the housekeeping). */
static void ap_housekeeping(int64_t now_ms, bool online, bool fresh)
{
    if (!ap_deferring(now_ms)) {
        ap_count_verdict(st_sk_ap_check_tick(&s_ap_check, now_ms));
    }
    if (!s_ap_put || fresh) {
        s_ap_due = AP_ALL_PATHS;
    }
    if (!s_ap_put || !s_ap_due || !online) {
        return;
    }
    if (s_ap_try_ms != ST_SK_NEVER && now_ms - s_ap_try_ms < HOUSEKEEP_MS && !fresh) {
        return;
    }
    s_ap_try_ms = now_ms;
    static const espos_sk_pub_opts_t live_opts = {.flags = ESPOS_SK_PUB_LIVE};
    const char *state = s_ap_status.have_state ? st_sk_code_name(ST_Q_AUTOPILOT_STATE, s_ap_status.state) : NULL;
    char json[16] = "null";
    if (state) {
        snprintf(json, sizeof json, "\"%s\"", state);
    }
    for (size_t i = 0; i < sizeof k_ap_paths / sizeof k_ap_paths[0]; i++) {
        if (!(s_ap_due & (1u << i))) {
            continue; /* announced already: retried only the ones that failed */
        }
        const char *v = i == 0 ? json : "null";
        if (espos_sk_publish_json_opts(NULL, k_ap_paths[i], v, &live_opts) == ESP_OK) {
            count_published(k_ap_paths[i]);
            s_ap_due &= (uint8_t)~(1u << i);
        }
    }
}

/* On every datagram, forwarded or not, and every HOUSEKEEP_MS from the st_sk
 * task (so a silent bus still clears), in two halves around the datagram's
 * own notification updates (on_rx()):
 *  - housekeeping_begin(): note a new connection, clear the arrival and alarm
 *    notifications whose datagram stopped (man overboard never times out),
 *    before the datagram counts as the next one, and on a new connection
 *    restate the raised arrival notifications (before the datagram, so an
 *    A2 raise in it is not published twice), and announce the lamp level
 *    (lamp_announce()). True: a new connection;
 *  - housekeeping_end(): retry rejected publishes (at most every
 *    ST_SK_ALARM_RETRY_MS), restate the raised alarms on a new connection
 *    (only while their datagram is on: turning it off clears them, see
 *    set_note_on()), and send a due man overboard clear. After the datagram,
 *    so a 36 in it is applied before a stale man overboard is restated, and
 *    a 6E ends a held clear before it can go out.
 * Call both with s_note_mtx held, in one section. */
static bool housekeeping_begin(int64_t now_ms)
{
    st_sk_note_t note[ST_SK_ARR_N];
    st_sk_note_t al[ST_SK_AL_N];
    uint32_t gen;
    const bool online = stream_conn(&gen);
    if (online) {
        /* first, in every build: what was seen on an older connection is void */
        st_sk_alarms_mob_connection(&s_alarms, gen, now_ms);
    }
    if (st_sk_arrival_expire(&s_arrival, now_ms, note)) {
        publish_arrival(note);
    }
    if (st_sk_alarms_expire(&s_alarms, now_ms, al)) {
        publish_alarms(al);
    }
    /* A new connection (polled, so in every build, with or without espos_event):
     * the raises are live, so one made while the stream was down is lost. */
    const bool fresh = st_sk_alarms_reconnected(&s_alarms);
    if (fresh && s_a2_on && st_sk_arrival_restate(&s_arrival, note)) {
        publish_arrival(note);
    }
    lamp_announce(now_ms, online, fresh);
    ap_housekeeping(now_ms, online, fresh);
    return fresh;
}

static void housekeeping_end(int64_t now_ms, bool fresh)
{
    st_sk_note_t al[ST_SK_AL_N];
    if (st_sk_alarms_retry(&s_alarms, now_ms, al)) {
        publish_alarms(al);
    }
    if (fresh) {
        if (st_sk_alarms_restate(&s_alarms, al)) {
            /* Nothing of an off group: set_note_on() emptied it and on_alarms()
             * drops its datagrams, both under s_note_mtx. Nothing this
             * datagram's on_alarms() already published on this connection. */
            publish_alarms(al);
        }
    }
    publish_mob_clear(now_ms);
}

static void notification_housekeeping(int64_t now_ms)
{
    housekeeping_end(now_ms, housekeeping_begin(now_ms));
}

/* Which notification gate the mode of cmd sets: s_a2_on for A2, the alarm
 * group's s_alg_on for 00, 66, 83, 84 and 6E, else NULL. */
static bool *note_gate(uint8_t cmd)
{
    if (cmd == 0xA2) {
        return &s_a2_on;
    }
    const int g = st_sk_alarm_group_of(cmd);
    return g >= 0 ? &s_alg_on[g] : NULL;
}

/* m_a2 or an alarm datagram's mode applied. Turned off: clear its raised
 * notifications now (through the offline buffer, so the clear is not lost)
 * instead of leaving them raised until the hold runs out (man overboard has
 * none) or restating them on a reconnect; a clear does not advance a route.
 * Config task. */
static void set_note_on(uint8_t cmd, bool on)
{
    bool *gate = note_gate(cmd);
    if (!gate) {
        return;
    }
    xSemaphoreTake(s_note_mtx, portMAX_DELAY);
    *gate = on;
    if (!on && cmd == 0xA2) {
        st_sk_note_t note[ST_SK_ARR_N];
        if (st_sk_arrival_stop(&s_arrival, note)) {
            publish_arrival(note);
        }
    } else if (!on) {
        st_sk_note_t al[ST_SK_AL_N];
        if (st_sk_alarms_stop(&s_alarms, (st_sk_alg_t)st_sk_alarm_group_of(cmd), al)) {
            publish_alarms(al);
        }
    }
    if (cmd == 0x83) {
        /* the turn confirmations: m_83 and track_confirm together */
        const bool track = on && s_track_cfg;
        st_sk_note_t al[ST_SK_AL_N];
        if (!track && s_alg_on[ST_SK_ALG_TRACK] && st_sk_alarms_stop(&s_alarms, ST_SK_ALG_TRACK, al)) {
            publish_alarms(al);
        }
        s_alg_on[ST_SK_ALG_TRACK] = track;
    }
    xSemaphoreGive(s_note_mtx);
}

static void on_rx(st_link_event_t ev, const st_datagram_t *dg, st_dec_status_t ds, const st_decoded_t *dec,
                  bool forward, void *arg)
{
    (void)arg;
    if (ev != ST_LINK_DATAGRAM) {
        return;
    }
    const int64_t now_ms = esp_timer_get_time() / 1000;
    if (dg->b[0] == 0x86) {
        ap_on_key_rx(dg);
    } else if ((dg->b[0] == 0x84 || dg->b[0] == 0x95) && ds == ST_DEC_OK && dec) {
        ap_on_status(dg, dec, now_ms);
    }
    if (!forward || ds != ST_DEC_OK || !dec) {
        xSemaphoreTake(s_note_mtx, portMAX_DELAY);
        notification_housekeeping(now_ms);
        xSemaphoreGive(s_note_mtx);
        return;
    }
    for (uint8_t i = 0; i < dec->n && i < ST_DEC_MAX_VALUES; i++) {
        if (dec->v[i].q == ST_Q_MAGNETIC_VARIATION && dec->v[i].kind == ST_V_NUMBER) {
            const double var = dec->v[i].value;
            const int64_t var_ms = esp_timer_get_time() / 1000;
            portENTER_CRITICAL(&s_mux);
            s_bus_var = var;
            s_bus_var_ms = var_ms;
            portEXIT_CRITICAL(&s_mux);
        }
        if (dec->v[i].q == ST_Q_LAMP_LEVEL && dec->v[i].kind == ST_V_NUMBER) {
            /* Another device's 30 (st_link drops our own echo): the level the
             * instruments follow now. */
            lamp_set((int)dec->v[i].value);
            continue;
        }
        const char *path = st_sk_path_of(dec->v[i].q);
        if (path && publish_value(path, &dec->v[i]) == ESP_OK) {
            count_published(path);
        }
    }
    on_gnss(dec);
    /* One section, the datagram's updates between the two halves of the
     * housekeeping: a 36 (or 6E) is applied before a restate or retry can
     * publish a stale man overboard, and before a held clear can go out; the
     * st_sk task cannot run its housekeeping in between. */
    xSemaphoreTake(s_note_mtx, portMAX_DELAY);
    const bool fresh = housekeeping_begin(now_ms);
    on_waypoint(dec, now_ms);
    on_alarms(dg->b[0], dec, now_ms);
    housekeeping_end(now_ms, fresh);
    xSemaphoreGive(s_note_mtx);
    if (dec->flags & ST_DF_SENSOR_DEFECTIVE) {
        const char *path = st_sk_defective_path(dg->b[0]);
        if (path) {
            (void)publish_json_counted(path, "null");
        }
    }
}

/* ------------------------------------------------------------ SK -> bus */

static void apply_drops(unsigned d);

/* Reads the filter and takes s_drop_pending in one critical section:
 * apply_config() publishes a new filter and its drop bits together, so an
 * update that sees the new filter has the old source's state reset here,
 * before it is used, never after (which would erase it). */
static bool filter_allows(const st_sk_sub_t *sub, const char *source)
{
    const int f = st_sk_sub_src_index(sub);
    if (f < 0) {
        return true;
    }
    bool ok = true;
    portENTER_CRITICAL(&s_mux);
    if (s_filter[f][0] != '\0') {
        ok = source && strcmp(source, s_filter[f]) == 0;
    }
    const unsigned d = s_drop_pending;
    s_drop_pending = 0;
    portEXIT_CRITICAL(&s_mux);
    if (d) {
        apply_drops(d);
    }
    return ok;
}

static void set_q(st_quantity_t q, double v)
{
    if (st_core_set_value(q, v) == ESP_OK) {
        s_st.received++;
    }
}

/* A native STW or heading value: dropped in REPLACE mode, else set and
 * remembered so FALLBACK knows the native path is alive. NaN clears. */
static void set_native(st_quantity_t q, double v, int64_t now_ms)
{
    const bool stw = q == ST_Q_SPEED_THROUGH_WATER;
    if ((stw ? s_stw_subst : s_hdg_subst) == ST_SK_SUBST_REPLACE) {
        s_st.native_dropped++;
        return;
    }
    if (isfinite(v)) {
        *(stw ? &s_stw_native_ms : &s_hdg_native_ms) = now_ms;
    }
    set_q(q, v);
}

/* A SOG or COG value (NaN = cleared) also feeds speed / heading when the
 * substitution mode says so. */
static void substitute(st_quantity_t from, double v, int64_t now_ms)
{
    const bool sog = from == ST_Q_SPEED_OVER_GROUND;
    const st_sk_subst_t mode = sog ? s_stw_subst : s_hdg_subst;
    const int64_t native_ms = sog ? s_stw_native_ms : s_hdg_native_ms;
    if (st_sk_use_subst(mode, now_ms, native_ms, s_stale_ms) &&
        st_core_set_value(sog ? ST_Q_SPEED_THROUGH_WATER : ST_Q_HEADING_MAGNETIC, v) == ESP_OK) {
        s_st.substituted++;
    }
}

static bool is_text_role(st_sk_role_t role)
{
    return role == ST_SK_ROLE_WP_NAME || role == ST_SK_ROLE_WP_POINT;
}

/* The value of an update: a number (position: two numbers, date and time:
 * unix seconds; a waypoint name: text, NUMBER means "text in *text") or
 * null. Anything else is bad. */
static st_sk_val_t parse_update(st_sk_role_t role, const char *json, double *v, double *v2, char *text, size_t text_size,
                                uint32_t *id)
{
    if (role != ST_SK_ROLE_POSITION && role != ST_SK_ROLE_DATETIME && !is_text_role(role)) {
        return st_sk_parse_value(json, v);
    }
    double dummy;
    if (st_sk_parse_value(json, &dummy) == ST_SK_VAL_NULL) {
        return ST_SK_VAL_NULL;
    }
    bool ok;
    if (role == ST_SK_ROLE_WP_NAME) {
        ok = st_sk_parse_text_id(json, text, text_size, id);
    } else if (role == ST_SK_ROLE_WP_POINT) {
        ok = st_sk_parse_point_id(json, text, text_size, id);
    } else {
        ok = role == ST_SK_ROLE_POSITION ? st_sk_parse_position(json, v, v2) : st_sk_parse_datetime(json, v);
    }
    return ok ? ST_SK_VAL_NUMBER : ST_SK_VAL_BAD;
}

/* The course numbers of 85, and the update timestamp (Unix ms, ST_SK_NEVER
 * = none readable or not held) of the one held for each. Stream task only. */
static const st_quantity_t k_course_q[] = {ST_Q_CROSS_TRACK_ERROR, ST_Q_WAYPOINT_BEARING_TRUE,
                                           ST_Q_WAYPOINT_BEARING_MAGNETIC, ST_Q_WAYPOINT_DISTANCE};
#define N_COURSE_Q (sizeof k_course_q / sizeof k_course_q[0])
static int64_t s_course_ts[N_COURSE_Q] = {ST_SK_NEVER, ST_SK_NEVER, ST_SK_NEVER, ST_SK_NEVER};

/* A course number set (NaN clears it), remembering its update timestamp. */
static void set_course_q(st_quantity_t q, double v, const char *timestamp)
{
    int64_t ts;
    for (size_t i = 0; i < N_COURSE_Q; i++) {
        if (k_course_q[i] == q) {
            s_course_ts[i] = isfinite(v) && st_sk_parse_time(timestamp, &ts) ? ts : ST_SK_NEVER;
        }
    }
    set_q(q, v);
}

/* A change of leg in one st_core step (the bus task never sees a part of
 * it): the course numbers are cleared, except those that carry keep_ts (the
 * timestamp of the update with the new destination, ST_SK_NEVER = none:
 * those came in the same delta, before the destination, so they are of the
 * new leg), and the waypoint name becomes name (NULL clears it; always a
 * change), received at name_ms. */
static esp_err_t change_leg(int64_t keep_ts, const char *name, int64_t name_ms)
{
    st_quantity_t clear[N_COURSE_Q];
    size_t n = 0;
    for (size_t i = 0; i < N_COURSE_Q; i++) {
        if (keep_ts == ST_SK_NEVER || s_course_ts[i] != keep_ts) {
            clear[n++] = k_course_q[i];
            s_course_ts[i] = ST_SK_NEVER;
        }
    }
    return st_core_change_leg(clear, n, ST_Q_WAYPOINT_NAME, name, name_ms);
}

/* What a changed src_variation / src_course left (apply_config() sets
 * s_drop_pending, see st_sk_src_drop_on_change()): the stream task's own
 * state of the old source, reset here so it never needs a lock. The held
 * values in st_core were already cleared by apply_config() before it
 * published the new filter (so 99 and 82 stop at once, also with no update
 * arriving); clearing them again here drops what an update that passed the
 * old filter, in flight during the change, wrote after that. Runs on the
 * stream task only, and only before a value is used: the drop bits are taken
 * in the same critical section that first shows the stream task the new
 * filter (filter_allows(), or take_drops() at the top of on_sk()), so no
 * value accepted from the new source is ever erased here. */
static void apply_drops(unsigned d)
{
    /* The age states of the paths it feeds: the old filter's sources, now
     * blocked, would hold entries until past the limit (10 min for the
     * variation) and keep the new source out. */
    st_sk_age_drop(s_age, d);
    if (d & ST_SK_SRC_DROP_VARIATION) {
        s_var_ms = ST_SK_NEVER; /* no longer used to derive the magnetic heading / COG */
        (void)st_core_set_value(ST_Q_MAGNETIC_VARIATION, NAN);
    }
    if (d & ST_SK_SRC_DROP_COURSE) {
        /* the family choice, the identities and the held names: as at start */
        memset(&s_course, 0, sizeof s_course);
        memset(&s_wp, 0, sizeof s_wp);
        /* all course numbers and the name, in one st_core step */
        (void)change_leg(ST_SK_NEVER, NULL, 0);
    }
}

static void take_drops(void)
{
    if (!s_drop_pending) { /* aligned 32-bit read: no lock on the hot path */
        return;
    }
    portENTER_CRITICAL(&s_mux);
    const unsigned d = s_drop_pending;
    s_drop_pending = 0;
    portEXIT_CRITICAL(&s_mux);
    apply_drops(d);
}

/* What on_course() did with an update, for the per-path counters. */
typedef enum { COURSE_USED, COURSE_FILTERED, COURSE_STALE } course_use_t;

/* A course value (85) or waypoint name (82): only from the course family in
 * use; when it changes, what the previous one left is cleared first, so 85
 * never mixes families. A lower family held back counts as filtered
 * (COURSE_FILTERED, so on_sk() counts the path as filtered, not used). text "" or
 * NULL clears the name. The identity and name of a family are tracked also
 * while it is not in use, so a family used again starts from what it last
 * said (its name restored while younger than ST_SK_WP_NAME_MAX_AGE_MS). A
 * name path lagging behind a newer change of destination (st_sk_wp_classify
 * STALE) touches neither name store and counts as stale. */
static course_use_t on_course(const st_sk_sub_t *sub, double v, const char *text, uint32_t id, const char *timestamp,
                              int64_t now_ms)
{
    const st_sk_course_t f = (st_sk_course_t)sub->course;
    /* Data: a number, a name, or a nextPoint object (named or not). A null or
     * an empty name only clears its field in the family in use. */
    const bool has_data = sub->role == ST_SK_ROLE_COURSE ? isfinite(v)
                          : sub->role == ST_SK_ROLE_WP_POINT ? text != NULL
                                                              : text && text[0];
    const char *name = text && text[0] ? text : NULL;
    bool is_new = false;
    if (sub->role != ST_SK_ROLE_COURSE) {
        const st_sk_wp_class_t wc =
            st_sk_wp_classify(&s_wp, (size_t)(sub - st_sk_subs(NULL)), id, timestamp, now_ms, s_stale_ms);
        if (wc == ST_SK_WP_STALE) {
            s_st.stale++; /* the previous waypoint, from a path that has not seen the change yet */
            return COURSE_STALE;
        }
        is_new = wc == ST_SK_WP_NEW;
        st_sk_wp_name_put(&s_wp, f, text, now_ms);
    } else if (has_data) {
        st_sk_wp_number_used(&s_wp, f, timestamp); /* for st_sk_wp_number_fresh after a change */
    }
    bool switched = false;
    esp_err_t name_err = ESP_FAIL; /* the name stored by change_leg(), if called */
    if (!st_sk_course_pick(&s_course, f, has_data, now_ms, s_stale_ms, &switched)) {
        s_st.filtered++;
        return COURSE_FILTERED;
    }
    if (switched) {
        /* Nothing of the previous family stays. This family's name comes
         * back (Signal K server v2 sends nextPoint only when it changes), with
         * the time it was received: as a change, so 82 waits for an 85 with
         * fresh numbers of this family. A name update brings its own. */
        int64_t name_ms = now_ms;
        if (sub->role == ST_SK_ROLE_COURSE) {
            name = st_sk_wp_name_get(&s_wp, f, now_ms, &name_ms);
        }
        name_err = change_leg(ST_SK_NEVER, name, name_ms);
    } else if (is_new) {
        /* A new waypoint: the numbers held are the old one's (except those of
         * the same update, listed before the destination). 85 (and so 82)
         * waits for fresh ones: 85 with them, then 82 with the new name. The
         * name is replaced in the same step, and always counts as a change
         * (it asks for the 85 lead) even when the new name stores the same
         * text as the old one (the store keeps only the last 16 bytes). */
        int64_t ts;
        name_err = change_leg(st_sk_parse_time(timestamp, &ts) ? ts : ST_SK_NEVER, name, now_ms);
    }
    if (sub->role == ST_SK_ROLE_COURSE) {
        set_course_q(sub->q, v, timestamp);
    } else if ((switched || is_new ? name_err : st_core_set_text(ST_Q_WAYPOINT_NAME, name)) == ESP_OK) {
        s_st.received++; /* the name of this update, set alone or with the change of leg */
    }
    return COURSE_USED;
}

/* An update of notifications.mob: who wrote it last, for the man overboard
 * clear (st_sk_alarms_mob_seen()). Our own updates are counted as own, as on
 * every path, but are read too. No source filter and no age check. */
static void on_mob_sk(const espos_sk_update_t *u, volatile in_count_t *c)
{
    const bool own = st_sk_is_own_source(u->source, s_host);
    if (own) {
        s_st.own_ignored++;
        c->own++;
    } else {
        c->used++;
    }
    const st_sk_mob_sk_t v = st_sk_parse_mob(u->value_json);
    uint32_t gen;
    (void)stream_conn(&gen); /* the connection this value came on */
    xSemaphoreTake(s_note_mtx, portMAX_DELAY);
    st_sk_alarms_mob_seen(&s_alarms, own, v, gen);
    xSemaphoreGive(s_note_mtx);
}

static void on_sk(const espos_sk_update_t *u, void *arg)
{
    const st_sk_sub_t *sub = (const st_sk_sub_t *)arg;
    if (!u || !u->value_json || !sub) { /* meta item */
        return;
    }
    take_drops();
    const size_t idx = (size_t)(sub - st_sk_subs(NULL));
    volatile in_count_t *c = &s_in[idx];
    c->received++;
    if (sub->role == ST_SK_ROLE_MOB) {
        on_mob_sk(u, c);
        return;
    }
    if (st_sk_is_own_source(u->source, s_host)) {
        s_st.own_ignored++;
        c->own++;
        return;
    }
    if (!filter_allows(sub, u->source)) {
        s_st.filtered++;
        c->filtered++;
        return;
    }
    double v = 0, v2 = 0;
    char text[ST_SK_WP_NAME_MAX + 1] = "";
    uint32_t id = 0;
    const st_sk_val_t kind = parse_update(sub->role, u->value_json, &v, &v2, text, sizeof text, &id);
    if (kind == ST_SK_VAL_BAD) {
        s_st.bad_value++;
        c->bad++;
        return;
    }
    if (kind == ST_SK_VAL_NULL && sub->role == ST_SK_ROLE_VARIATION) {
        c->used++;
        s_var_ms = ST_SK_NEVER; /* clearing is always safe: not held to the age check */
        set_q(ST_Q_MAGNETIC_VARIATION, NAN);
        return;
    }
    const int64_t now_ms = esp_timer_get_time() / 1000;
    const uint32_t limit_ms = sub->role == ST_SK_ROLE_VARIATION ? ST_SK_VARIATION_MAX_AGE_MS : s_stale_ms;
    /* A course number older than the family's last change of destination is
     * of the previous leg (and would release the new name with 82). */
    if (sub->role == ST_SK_ROLE_COURSE &&
        !st_sk_wp_number_fresh(&s_wp, (st_sk_course_t)sub->course, u->timestamp, now_ms, s_stale_ms)) {
        s_st.stale++;
        c->stale++;
        return;
    }
    if (st_sk_age_checked(sub->role) &&
        !st_sk_age_fresh(&s_age[st_sk_age_index(sub)], &s_newest_off, u->source, u->timestamp, now_ms, limit_ms)) {
        s_st.stale++;
        c->stale++;
        return;
    }
    const bool course = sub->role == ST_SK_ROLE_COURSE || sub->role == ST_SK_ROLE_WP_NAME ||
                        sub->role == ST_SK_ROLE_WP_POINT;
    if (!course) {
        c->used++; /* course paths: counted by on_course()'s family choice below */
    }
    const bool is_null = kind == ST_SK_VAL_NULL;

    switch (sub->role) {
    case ST_SK_ROLE_DIRECT: {
        const double val = is_null ? NAN : v;
        if (!is_null) {
            if (sub->q == ST_Q_HEADING_MAGNETIC) {
                s_mag[0].mag_ms = now_ms;
            } else if (sub->q == ST_Q_COURSE_OVER_GROUND_MAGNETIC) {
                s_mag[1].mag_ms = now_ms;
            }
        }
        if (sub->q == ST_Q_SPEED_THROUGH_WATER || sub->q == ST_Q_HEADING_MAGNETIC) {
            set_native(sub->q, val, now_ms);
        } else {
            set_q(sub->q, val);
        }
        if (sub->q == ST_Q_SPEED_OVER_GROUND || sub->q == ST_Q_COURSE_OVER_GROUND_MAGNETIC) {
            substitute(sub->q, val, now_ms);
        }
        break;
    }
    case ST_SK_ROLE_VARIATION:
        s_var_ms = is_null ? ST_SK_NEVER : now_ms;
        s_var = v;
        set_q(ST_Q_MAGNETIC_VARIATION, is_null ? NAN : v); /* 99, and the stale check stops it with the source */
        break;
    case ST_SK_ROLE_POSITION: /* both halves from this one value */
        set_q(ST_Q_LATITUDE, is_null ? NAN : v);
        set_q(ST_Q_LONGITUDE, is_null ? NAN : v2);
        break;
    case ST_SK_ROLE_DATETIME: /* unix seconds in both, see st_codec.h */
        set_q(ST_Q_TIME, is_null ? NAN : v);
        set_q(ST_Q_DATE, is_null ? NAN : v);
        break;
    case ST_SK_ROLE_MOB: /* on_mob_sk() */
        break;
    case ST_SK_ROLE_COURSE:
    case ST_SK_ROLE_WP_NAME:
    case ST_SK_ROLE_WP_POINT:
        switch (on_course(sub, is_null ? NAN : v, is_null ? NULL : text, is_null ? 0 : id, u->timestamp, now_ms)) {
        case COURSE_USED:
            c->used++;
            break;
        case COURSE_FILTERED:
            c->filtered++;
            break;
        case COURSE_STALE:
            c->stale++;
            break;
        }
        break;
    case ST_SK_ROLE_TRUE_HDG:
    case ST_SK_ROLE_TRUE_COG: {
        mag_state_t *m = &s_mag[sub->role == ST_SK_ROLE_TRUE_HDG ? 0 : 1];
        if (is_null) {
            m->true_ms = ST_SK_NEVER;
            break;
        }
        m->true_v = v;
        m->true_ms = now_ms;
        double bus_var;
        int64_t bus_var_ms;
        portENTER_CRITICAL(&s_mux);
        bus_var = s_bus_var;
        bus_var_ms = s_bus_var_ms;
        portEXIT_CRITICAL(&s_mux);
        /* Signal K variation wins while it is fresh, else the one from the bus. */
        double var = 0.0;
        int64_t var_ms = ST_SK_NEVER;
        double mag;
        if (st_sk_pick_variation(now_ms, s_var, s_var_ms, bus_var, bus_var_ms, &var, &var_ms) &&
            st_sk_derive_mag(s_mag_fallback, now_ms, v, m->mag_ms, var, var_ms, s_stale_ms, &mag)) {
            s_st.mag_derived++;
            if (sub->role == ST_SK_ROLE_TRUE_HDG) {
                set_native(sub->q, mag, now_ms);
            } else {
                set_q(sub->q, mag);
                substitute(sub->q, mag, now_ms);
            }
        }
        break;
    }
    }
}

/* ----------------------------------------------------- lamp level PUT */

/* PUT on ST_SK_PATH_LAMP_LEVEL, registered only while config "lamp_put" is
 * on. Runs on the Signal K stream task: parses, queues one 30 and returns at
 * once (espos_sk answers: ESP_OK = 200, ESP_ERR_INVALID_ARG = 400, anything
 * else = 502). 200 means the datagram was queued for the bus; it expires
 * after ST_CORE_ONCE_MAX_AGE_MS, so a command that cannot go out within that
 * time is dropped (once_expired), never sent later. The expiry is the only
 * limit: a Signal K reconnect does not cancel a command still queued. */
static esp_err_t on_lamp_put(const char *path, const char *value_json, void *arg)
{
    (void)path;
    (void)arg;
    if (!s_lamp_put) {
        return ESP_ERR_NOT_SUPPORTED; /* turned off while the request was on its way */
    }
    int level = -1;
    if (!st_sk_parse_lamp_level(value_json, &level)) {
        ESP_LOGW(TAG, "PUT %s: %.16s is not a lamp level 0..%d", ST_SK_PATH_LAMP_LEVEL,
                 value_json ? value_json : "(none)", ST_CODEC_LAMP_MAX);
        return ESP_ERR_INVALID_ARG;
    }
    uint8_t b[3];
    if (st_codec_encode_lamp(level, b) != sizeof b) {
        return ESP_FAIL; /* cannot happen after the parse: not the client's fault */
    }
    /* Once, not periodically: NORMAL priority, the default expiry. Queued
     * and remembered in one s_note_mtx section: once queued, st_task may send
     * it and receive another device's 30 at once, and its lamp_set() then
     * waits here, so that newer level is published after ours, never
     * overwritten by it. st_core_send_once() does not block (a short
     * st_core lock, which st_core never holds while it calls on_rx()). A
     * refused command changes nothing. */
    xSemaphoreTake(s_note_mtx, portMAX_DELAY);
    const esp_err_t err = st_core_send_once(b, sizeof b, ST_PRIO_NORMAL);
    if (err == ESP_OK) {
        lamp_set_locked(level);
    }
    xSemaphoreGive(s_note_mtx);
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "PUT %s = %d not sent: %s", ST_SK_PATH_LAMP_LEVEL, level, esp_err_to_name(err));
        return err == ESP_ERR_INVALID_ARG ? ESP_FAIL : err; /* a 502, never a 400 */
    }
    ESP_LOGI(TAG, "PUT %s = %d: 30 %02X %02X queued", ST_SK_PATH_LAMP_LEVEL, level, b[1], b[2]);
    return ESP_OK;
}

/* ------------------------------------------------- autopilot key PUT */

/* A queued key is done (st_task, outside st_core's lock). arg: the key's
 * s_ap_seq << 8 | key code. A key on the bus starts the check against the
 * next status. */
static void ap_key_done(st_once_step_t outcome, int64_t tx_us, void *arg)
{
    const uint32_t id = (uint32_t)((uintptr_t)arg >> 8);
    const int key = (int)((uintptr_t)arg & 0xFF);
    xSemaphoreTake(s_note_mtx, portMAX_DELAY);
    const int64_t now_ms = esp_timer_get_time() / 1000;
    /* When it went on the bus (the start of the last attempt), not now:
     * the pilot's reply may have arrived while the send finished. */
    const int64_t sent_ms = tx_us ? tx_us / 1000 : now_ms;
    if (id == s_ap_inflight) {
        s_ap_inflight = 0;
    }
    /* First the statuses kept while this key was queued that belong to the
     * previous key's check: the ones before this key went out (all of them
     * if it never did), and before another device's key if one came. */
    const int64_t upto = tx_us ? sent_ms : INT64_MAX;
    if (s_ap_unsure_ms != ST_SK_NEVER && s_ap_unsure_ms < upto &&
        (s_ap_fed_ms == ST_SK_NEVER || s_ap_unsure_ms > s_ap_fed_ms)) {
        ap_replay(s_ap_unsure_ms);
        ap_count_verdict(st_sk_ap_check_abandon(&s_ap_check, s_ap_unsure_ms));
    }
    ap_replay(upto);
    if (outcome == ST_ONCE_SENT) {
        s_ap.sent++;
        if (s_ap_check.v == ST_SK_AP_WAIT) {
            /* the previous key had no verdict yet: its check ends unanswered,
             * and whether it moved the pilot is open, so the next ±1/±10
             * needs a status 3 s after it (whatever this key's check says) */
            s_ap.superseded++;
            ap_mark_unsure(s_ap_check.since_ms);
        }
        if (id == s_ap_seq) {
            s_ap.last_result = st_sk_ap_verdict_name(ST_SK_AP_WAIT);
        }
        /* Measured from the last status that arrived before the key went
         * out; an unsettled previous key (or one that maybe went out) makes
         * it a doubtful start for a ±1/±10 (st_sk_ap_baseline_ok()): then it
         * is unchecked. */
        const st_sk_ap_status_t *base = st_sk_ap_hist_base(&s_ap_hist, sent_ms);
        const st_sk_ap_status_t *before = st_sk_ap_baseline_ok(&s_ap_check, base, s_ap_unsure_ms) ? base : NULL;
        s_ap_check_id = id;
        ap_count_verdict(st_sk_ap_check_start(&s_ap_check, key, sent_ms, before));
        if (s_ap_unsure_ms != ST_SK_NEVER && s_ap_unsure_ms > sent_ms) {
            /* another device's key came in after ours went out (drained
             * before this callback): the replies before it still count,
             * after it the next status can show either */
            ap_replay(s_ap_unsure_ms);
            ap_count_verdict(st_sk_ap_check_abandon(&s_ap_check, s_ap_unsure_ms));
        }
        /* Replies that came in before this callback: judged now, in the
         * order they arrived. */
        ap_replay(INT64_MAX);
    } else {
        const char *what = outcome == ST_ONCE_GONE ? "expired" : "dropped";
        if (outcome == ST_ONCE_GONE) {
            s_ap.expired++;
        } else {
            s_ap.dropped++;
        }
        if (tx_us) {
            /* it was on the bus (a collision or no echo): the pilot may have
             * taken it all the same, so the next ±1/±10 needs a newer status */
            ap_mark_unsure(sent_ms);
            /* and a check still waiting could be "confirmed" by this one */
            ap_count_verdict(st_sk_ap_check_abandon(&s_ap_check, sent_ms));
        }
        ap_replay(INT64_MAX); /* moves past the rest: no check is waiting for them */
        if (id == s_ap_seq) {
            s_ap.last_result = what;
        }
        ESP_LOGW(TAG, "autopilot key %02X not sent (%s): not repeated", (unsigned)key, what);
    }
    ap_count_verdict(st_sk_ap_check_tick(&s_ap_check, now_ms)); /* held back while it was queued */
    xSemaphoreGive(s_note_mtx);
}

/* PUT on one of k_ap_paths, registered only while config "ap_put" is on.
 * Runs on the Signal K stream task and never blocks: parses, queues ONE key
 * and returns (ESP_OK = 200 queued, ESP_ERR_INVALID_ARG = 400, anything else
 * = 502 with the error's name). Never a retry after a collision (a pilot
 * that took a collided +10 would turn twice), an expiry of
 * ST_SK_AP_MAX_AGE_MS, and one key at a time: while the previous one can
 * still go out, ESP_ERR_NOT_FINISHED. */
static esp_err_t on_ap_put(const char *path, const char *value_json, void *arg)
{
    const uintptr_t which = (uintptr_t)arg; /* index in k_ap_paths */
    if (which >= sizeof k_ap_parse / sizeof k_ap_parse[0]) {
        return ESP_FAIL;
    }
    int key = -1;
    uint8_t b[4];
    if (!k_ap_parse[which](value_json, &key) || st_codec_encode_ap_key(key, b) != sizeof b) {
        ESP_LOGW(TAG, "PUT %s: %.24s is not an accepted value", path, value_json ? value_json : "(none)");
        return ESP_ERR_INVALID_ARG;
    }
    esp_err_t err = ESP_ERR_NOT_FINISHED;
    xSemaphoreTake(s_note_mtx, portMAX_DELAY);
    /* read under the lock: a wait for it must not make the key look older */
    const int64_t now_ms = esp_timer_get_time() / 1000;
    if (!s_ap_put) {
        /* Turned off (or not fully on yet): checked under the lock that
         * apply_config() changes it under, so no key is queued after. */
        err = ESP_ERR_NOT_SUPPORTED;
    } else if (s_ap_inflight == 0 || now_ms >= s_ap_inflight_until_ms) {
        uint32_t id = (s_ap_seq + 1) & 0xFFFFFF; /* fits in the callback arg with the key */
        if (id == 0) {
            id = 1; /* 0 = none */
        }
        const st_core_once_opts_t opts = {.max_age_ms = ST_SK_AP_MAX_AGE_MS,
                                          .max_retries = 0,
                                          .done = ap_key_done,
                                          .done_arg = (void *)(((uintptr_t)id << 8) | (uintptr_t)key)};
        /* Under s_note_mtx, so ap_key_done() for this key (st_task) waits
         * until it is marked in flight. Lock order as on_lamp_put(). */
        err = st_core_send_once_opts(b, sizeof b, ST_PRIO_HIGH, &opts);
        if (err == ESP_OK) {
            s_ap_seq = id; /* only a queued key takes the number */
            s_ap_inflight = id;
            /* In flight until its outcome callback, which every queued
             * one-off gets: not until its expiry, as a stalled st_task could
             * still start it after that and the next key would follow it.
             * The stuck limit is a safety net only. */
            s_ap_inflight_until_ms = now_ms + AP_INFLIGHT_STUCK_MS;
            s_ap.puts++;
            s_ap.last_key = key;
            s_ap.last_result = "queued";
        }
    }
    if (err != ESP_OK) {
        s_ap.refused++;
    }
    xSemaphoreGive(s_note_mtx);
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "PUT %s = %.16s not sent: %s", path, value_json, esp_err_to_name(err));
        return err == ESP_ERR_INVALID_ARG ? ESP_FAIL : err; /* a 502, never a 400 */
    }
    ESP_LOGI(TAG, "PUT %s = %.16s: 86 %02X %02X %02X queued", path, value_json, b[1], b[2], b[3]);
    return ESP_OK;
}

/* --------------------------------------------------------------- config */

static void apply_config(void)
{
    int32_t idle_us = 30000, jitter_us = 4000, stale_ms = 5000;
    bool mag_fb = true;
    (void)espos_config_get_i32(CFG_NS, "idle_us", &idle_us);
    (void)espos_config_get_i32(CFG_NS, "jitter_us", &jitter_us);
    (void)espos_config_get_i32(CFG_NS, "stale_ms", &stale_ms);
    (void)espos_config_get_bool(CFG_NS, "mag_fallback", &mag_fb);
    st_core_set_idle((uint32_t)idle_us, (uint32_t)jitter_us);
    bool rx_only = false;
    (void)espos_config_get_bool(CFG_NS, "rx_only", &rx_only);
    st_core_set_rx_only(rx_only);
    s_stale_ms = (uint32_t)stale_ms;
    s_mag_fallback = mag_fb;

    /* Lamp level PUT: the handler exists only while it is on, so a PUT to a
     * bridge with it off is answered 405 by espos_sk. */
    /* 83's turn confirmations: applied with m_83 below (set_note_on()). */
    bool track_confirm = false;
    (void)espos_config_get_bool(CFG_NS, "track_confirm", &track_confirm);
    s_track_cfg = track_confirm;

    bool lamp_put = false;
    (void)espos_config_get_bool(CFG_NS, "lamp_put", &lamp_put);
    s_lamp_put = lamp_put;
    if (lamp_put != s_lamp_registered) {
        const esp_err_t err = lamp_put ? espos_sk_put_handler_register(ST_SK_PATH_LAMP_LEVEL, on_lamp_put, NULL)
                                       : espos_sk_put_handler_unregister(ST_SK_PATH_LAMP_LEVEL);
        if (err == ESP_OK || (!lamp_put && err == ESP_ERR_NOT_FOUND)) {
            s_lamp_registered = lamp_put;
            ESP_LOGI(TAG, "lamp level PUT on %s %s", ST_SK_PATH_LAMP_LEVEL, lamp_put ? "enabled" : "disabled");
        } else {
            ESP_LOGW(TAG, "lamp level PUT handler not %s: %s", lamp_put ? "registered" : "removed",
                     esp_err_to_name(err));
        }
    }

    /* Autopilot key PUTs: like the lamp, handlers only while it is on. */
    bool ap_put = false;
    (void)espos_config_get_bool(CFG_NS, "ap_put", &ap_put);
    if (!ap_put) {
        /* Closed under s_note_mtx before the handlers go: a PUT already in
         * on_ap_put() then queues nothing. */
        xSemaphoreTake(s_note_mtx, portMAX_DELAY);
        s_ap_put = false;
        xSemaphoreGive(s_note_mtx);
    }
    if (ap_put != s_ap_registered) {
        bool all = true;
        for (size_t i = 0; i < sizeof k_ap_paths / sizeof k_ap_paths[0]; i++) {
            const esp_err_t err = ap_put ? espos_sk_put_handler_register(k_ap_paths[i], on_ap_put, (void *)(uintptr_t)i)
                                         : espos_sk_put_handler_unregister(k_ap_paths[i]);
            if (err != ESP_OK && (ap_put || err != ESP_ERR_NOT_FOUND)) {
                all = false;
                ESP_LOGW(TAG, "autopilot PUT handler %s not %s: %s", k_ap_paths[i], ap_put ? "registered" : "removed",
                         esp_err_to_name(err));
            }
        }
        if (ap_put && !all) {
            /* Never half on: take back the ones that did register. */
            for (size_t i = 0; i < sizeof k_ap_paths / sizeof k_ap_paths[0]; i++) {
                (void)espos_sk_put_handler_unregister(k_ap_paths[i]);
            }
        } else {
            s_ap_registered = ap_put;
            ESP_LOGI(TAG, "autopilot key PUTs %s", ap_put ? "enabled" : "disabled");
        }
    }
    if (ap_put && s_ap_registered) {
        /* Opened only once all three handlers are registered. */
        xSemaphoreTake(s_note_mtx, portMAX_DELAY);
        s_ap_put = true;
        xSemaphoreGive(s_note_mtx);
    }

    static const struct {
        const char *key;
        volatile st_sk_subst_t *dst;
    } subst_keys[] = {{"stw_from_sog", &s_stw_subst}, {"hdg_from_cog", &s_hdg_subst}};
    for (size_t i = 0; i < sizeof subst_keys / sizeof subst_keys[0]; i++) {
        char val[16] = "";
        size_t len = 0;
        st_sk_subst_t m = ST_SK_SUBST_OFF;
        if (espos_config_get_str(CFG_NS, subst_keys[i].key, val, sizeof val, &len) != ESP_OK ||
            !st_sk_subst_from_name(val, &m)) {
            ESP_LOGW(TAG, "%s: unreadable value '%s', using off", subst_keys[i].key, val);
            m = ST_SK_SUBST_OFF;
        }
        *subst_keys[i].dst = m;
    }

    uint8_t n = 0;
    const st_dgram_info_t *tab = st_codec_table(&n);
    for (uint8_t i = 0; i < n; i++) {
        const st_dgram_info_t *t = &tab[i];
        char key[16];
        char val[16] = "";
        size_t len = 0;
        st_dgram_cfg_t c = {
            .mode = st_sk_default_mode(t->cmd), .period_ms = t->default_period_ms, .stale_ms = (uint32_t)stale_ms};
        if (t->cmd == 0x99) {
            /* Signal K sends variation only when it changes, which can be
             * minutes apart: hold it as long as the magnetic fallback does. */
            c.stale_ms = ST_SK_VARIATION_MAX_AGE_MS;
        } else if (t->cmd == 0x82) {
            c.stale_ms = ST_SK_WP_NAME_MAX_AGE_MS; /* the v2 nextPoint comes only on a change */
        }

        snprintf(key, sizeof key, "m_%02x", t->cmd);
        if (espos_config_get_str(CFG_NS, key, val, sizeof val, &len) != ESP_OK || !st_mode_from_name(val, &c.mode)) {
            c.mode = st_sk_default_mode(t->cmd);
            ESP_LOGW(TAG, "%s: unreadable mode '%s', using %s", key, val, st_mode_name(c.mode));
        }
        if (t->can_encode) {
            int32_t p = (int32_t)t->default_period_ms;
            snprintf(key, sizeof key, "p_%02x", t->cmd);
            (void)espos_config_get_i32(CFG_NS, key, &p);
            c.period_ms = (uint32_t)p;
        } else {
            c.period_ms = 0;
        }
        /* A notification gate (A2, an alarm group) on: set before st_core,
         * so a datagram forwarded right after the mode changes is not dropped
         * (an A2 sent once would raise nothing). Off: after st_core, so none
         * is forwarded once the state is cleared. The gates are written only
         * by this task, so reading one here needs no lock. */
        const bool *gate = note_gate(t->cmd);
        const bool gate_was = gate && *gate;
        const bool fwd = c.mode != ST_MODE_OFF && c.mode != ST_MODE_TO_BUS;
        if (gate && fwd) {
            set_note_on(t->cmd, true);
        }
        const esp_err_t err = st_core_set_dgram_cfg(t->cmd, &c);
        if (err != ESP_OK) {
            ESP_LOGW(TAG, "datagram %02X (%s): st_core refused mode %s period %u ms: %s", t->cmd, t->name,
                     st_mode_name(c.mode), (unsigned)c.period_ms, esp_err_to_name(err));
            if (gate && fwd && !gate_was) {
                set_note_on(t->cmd, false); /* st_core kept the old mode, which is off */
            }
        } else if (gate && !fwd) {
            set_note_on(t->cmd, false);
        }
    }

    for (int f = 0; f < ST_SK_N_SRC; f++) {
        char key[16];
        char val[FILTER_MAX + 1] = "";
        size_t len = 0;
        snprintf(key, sizeof key, "src_%s", st_sk_src_name_at(f));
        if (espos_config_get_str(CFG_NS, key, val, sizeof val, &len) != ESP_OK) {
            val[0] = '\0';
        }
        /* This task is the only writer of s_filter, so reading it here
         * needs no lock. */
        const unsigned drop = st_sk_src_drop_on_change(f, s_filter[f], val);
        /* Updates of the old source are filtered once the new filter is in,
         * so they can neither refresh nor clear what they left: values held
         * for minutes (99, 82) go now, not when their stale_ms runs out.
         * Order matters: clear first, then publish the filter. Cleared after
         * the publish, a value the stream task already accepted from the new
         * source (an 82 name sent only on a change) would be lost. An old
         * source update slipping in between still passes the old filter; its
         * values are dropped by the stream task (apply_drops()), which takes
         * the drop bits together with the new filter, before it uses any
         * update of the new source. */
        if (drop & ST_SK_SRC_DROP_VARIATION) {
            (void)st_core_set_value(ST_Q_MAGNETIC_VARIATION, NAN);
        }
        if (drop & ST_SK_SRC_DROP_COURSE) {
            /* All course numbers and the name in one step (not change_leg():
             * s_course_ts belongs to the stream task, apply_drops() resets it). */
            (void)st_core_change_leg(k_course_q, N_COURSE_Q, ST_Q_WAYPOINT_NAME, NULL, 0);
        }
        portENTER_CRITICAL(&s_mux);
        memcpy(s_filter[f], val, sizeof val);
        s_drop_pending |= drop; /* with the filter: see filter_allows() */
        portEXIT_CRITICAL(&s_mux);
    }
}

/* The descriptor is static JSON written by hand from st_codec_table(): make
 * a mismatch loud at start (a missing key would silently run on defaults). */
static void check_descriptor(void)
{
    const espos_cfg_ns_t *ns = espos_config_find_ns(CFG_NS);
    if (!ns) {
        ESP_LOGE(TAG, "config namespace '%s' is not registered", CFG_NS);
        return;
    }
    int missing = 0;
    char key[16];
    uint8_t n = 0;
    const st_dgram_info_t *tab = st_codec_table(&n);
    for (uint8_t i = 0; i < n; i++) {
        snprintf(key, sizeof key, "m_%02x", tab[i].cmd);
        if (!espos_config_find_key(ns, key)) {
            ESP_LOGE(TAG, "descriptor lacks key %s (%s)", key, tab[i].name);
            missing++;
        }
        if (tab[i].can_encode) {
            snprintf(key, sizeof key, "p_%02x", tab[i].cmd);
            if (!espos_config_find_key(ns, key)) {
                ESP_LOGE(TAG, "descriptor lacks key %s (%s)", key, tab[i].name);
                missing++;
            }
        }
    }
    static const char *const extra[] = {"rx_only", "idle_us", "jitter_us", "stale_ms", "mag_fallback", "stw_from_sog",
                                        "hdg_from_cog", "lamp_put", "track_confirm", "ap_put"};
    for (size_t i = 0; i < sizeof extra / sizeof extra[0]; i++) {
        if (!espos_config_find_key(ns, extra[i])) {
            ESP_LOGE(TAG, "descriptor lacks key %s", extra[i]);
            missing++;
        }
    }
    for (int f = 0; f < ST_SK_N_SRC; f++) {
        snprintf(key, sizeof key, "src_%s", st_sk_src_name_at(f));
        if (!espos_config_find_key(ns, key)) {
            ESP_LOGE(TAG, "descriptor lacks key %s", key);
            missing++;
        }
    }
    if (missing) {
        ESP_LOGE(TAG, "%d config keys missing: those settings run on their defaults", missing);
    }
}

static void on_config_change(const char *ns, const char *key, void *arg)
{
    (void)key;
    (void)arg;
    if (ns && strcmp(ns, CFG_NS) == 0 && s_task) {
        xTaskNotifyGive(s_task);
    }
}

/* ---------------------------------------------------------- diagnostics */

typedef struct {
    const char *name;
    const char *units; /* "" = none */
    const char *desc;
} diag_t;

enum { D_TX_OK, D_TX_COLL, D_TX_DROP, D_TX_BUSY, D_RX_DG, D_RX_FLAG, D_RX_INC, D_LOAD, D_SK_PUB, D_SK_RX, D_SK_OWN, D_COUNT };

static const diag_t k_diag[D_COUNT] = {
    [D_TX_OK] = {"txOk", "", "SeaTalk datagrams sent without collision since start"},
    [D_TX_COLL] = {"txCollisions", "", "SeaTalk send attempts that collided"},
    [D_TX_DROP] = {"txDropped", "", "SeaTalk datagrams given up after retries"},
    [D_TX_BUSY] = {"txBusBusy", "", "Send attempts that found no quiet gap on the bus"},
    [D_RX_DG] = {"rxDatagrams", "", "Valid SeaTalk datagrams from other devices"},
    [D_RX_FLAG] = {"rxFlagged", "", "SeaTalk datagrams dropped for a doubtful byte"},
    [D_RX_INC] = {"rxIncomplete", "", "Partial SeaTalk datagrams"},
    [D_LOAD] = {"busLoad", "ratio", "SeaTalk bus load over the last 10 s (0 to 1)"},
    [D_SK_PUB] = {"skPublished", "", "Values sent to Signal K"},
    [D_SK_RX] = {"skReceived", "", "Signal K values handed to the SeaTalk side"},
    [D_SK_OWN] = {"skOwnIgnored", "", "Signal K values ignored because they came from this device"},
};

static char s_diag_base[48];

static void declare_diag_meta(void)
{
    int declared = 0;
    for (int i = 0; i < D_COUNT; i++) {
        char path[PATH_MAX_LEN];
        char meta[160];
        snprintf(path, sizeof path, "%s%s", s_diag_base, k_diag[i].name);
        if (k_diag[i].units[0]) {
            snprintf(meta, sizeof meta, "{\"units\":\"%s\",\"description\":\"%s\"}", k_diag[i].units, k_diag[i].desc);
        } else {
            snprintf(meta, sizeof meta, "{\"description\":\"%s\"}", k_diag[i].desc);
        }
        if (espos_sk_declare_meta(path, meta, DIAG_PERIOD_MS) == ESP_OK) {
            declared++;
        } else {
            ESP_LOGW(TAG, "meta for %s not declared (table full?)", path);
        }
    }
    ESP_LOGI(TAG, "%d meta entries declared (espOS health uses 9 more; limit %d)", declared, ESPOS_SK_MAX_META);
}

static void pub(int i, double v)
{
    char path[PATH_MAX_LEN];
    snprintf(path, sizeof path, "%s%s", s_diag_base, k_diag[i].name);
    (void)espos_sk_publish_number(path, v);
}

/* Called every DIAG_PERIOD_MS. The bus-load baseline is updated on every
 * call so busLoad always covers the last period; send=false (stream down)
 * skips only the publishing. */
static void publish_diag(bool send)
{
    static st_core_stats_t cs; /* only this task uses it */
    static uint64_t prev_bytes;
    static int64_t prev_us;
    st_core_get_stats(&cs);
    const uint64_t bytes = (uint64_t)cs.own_bytes + cs.foreign_bytes;
    const int64_t now_us = esp_timer_get_time();
    double load = 0;
    if (prev_us && bytes >= prev_bytes && now_us > prev_us) {
        load = (double)(bytes - prev_bytes) * (double)ST_CHAR_US / (double)(now_us - prev_us);
        if (load > 1.0) {
            load = 1.0;
        }
    }
    prev_bytes = bytes;
    prev_us = now_us;
    if (!send) {
        return;
    }

    pub(D_TX_OK, cs.tx_ok);
    pub(D_TX_COLL, cs.tx_collisions);
    pub(D_TX_DROP, cs.tx_dropped);
    pub(D_TX_BUSY, cs.tx_bus_busy);
    pub(D_RX_DG, cs.link.datagrams);
    pub(D_RX_FLAG, cs.link.flagged);
    pub(D_RX_INC, cs.link.incomplete);
    pub(D_LOAD, load);
    pub(D_SK_PUB, s_st.published);
    pub(D_SK_RX, s_st.received);
    pub(D_SK_OWN, s_st.own_ignored);
}

/* espOS health condition while the bus driver is deaf (#45). Level-triggered
 * and idempotent: re-reported every HOUSEKEEP_MS, sinks see only changes. No
 * reboot flag: a restart does not fix an RX line. */
static void report_health(void)
{
#ifdef ESPOS_SEATALK_HAVE_HEALTH
    st_core_stats_t cs;
    st_core_get_stats(&cs);
    const esp_err_t err = espos_health_report(
        ST_SK_HEALTH_DEAF, cs.deaf ? ESPOS_HEALTH_WARN : ESPOS_HEALTH_NORMAL,
        cs.deaf ? "SeaTalk RX hears nothing (no echo, no traffic): sending stopped" : NULL);
    static bool warned;
    if (err != ESP_OK && !warned) {
        warned = true;
        ESP_LOGW(TAG, "health condition %s not reported: %s", ST_SK_HEALTH_DEAF, esp_err_to_name(err));
    }
#endif
}

static int32_t ticks_until(TickType_t now, TickType_t t)
{
    return (int32_t)(t - now);
}

static void sk_task(void *arg)
{
    (void)arg;
    const TickType_t diag_every = pdMS_TO_TICKS(DIAG_PERIOD_MS);
    const TickType_t t0 = xTaskGetTickCount();
    TickType_t next_diag = t0 + diag_every;
    const TickType_t house_every = pdMS_TO_TICKS(HOUSEKEEP_MS);
    TickType_t next_house = t0 + house_every;
    const TickType_t hwm_at = t0 + pdMS_TO_TICKS(HWM_LOG_MS);
    bool hwm_done = false;

    for (;;) {
        TickType_t now = xTaskGetTickCount();
        int32_t wait = ticks_until(now, next_diag);
        if (!hwm_done && ticks_until(now, hwm_at) < wait) {
            wait = ticks_until(now, hwm_at);
        }
        if (ticks_until(now, next_house) < wait) {
            wait = ticks_until(now, next_house);
        }
        if (wait < 0) {
            wait = 0;
        }
        if (ulTaskNotifyTake(pdTRUE, (TickType_t)wait) > 0) {
            vTaskDelay(pdMS_TO_TICKS(CFG_DEBOUNCE_MS)); /* let an import finish */
            (void)ulTaskNotifyTake(pdTRUE, 0);
            apply_config();
            ESP_LOGI(TAG, "config applied");
        }
        now = xTaskGetTickCount();
        if (ticks_until(now, next_house) <= 0) {
            report_health();
            xSemaphoreTake(s_note_mtx, portMAX_DELAY);
            notification_housekeeping(esp_timer_get_time() / 1000);
            xSemaphoreGive(s_note_mtx);
            next_house += house_every;
            if (ticks_until(now, next_house) < 0) {
                next_house = now + house_every;
            }
        }
        if (ticks_until(now, next_diag) <= 0) {
            /* Only while the stream is up: offline, every diag delta would sit
             * in espos_sk's offline ring (~600 B per period) until it fills,
             * which on an ESP32 without PSRAM starves Wi-Fi/TLS and ends in an
             * espos_health restart. Only the latest diag values matter. */
            espos_sk_ws_status_t ws;
            publish_diag(espos_sk_ws_get_status(&ws) == ESP_OK && ws.connected);
            next_diag += diag_every;
            if (ticks_until(now, next_diag) < 0) {
                next_diag = now + diag_every;
            }
        }
        if (!hwm_done && ticks_until(now, hwm_at) <= 0) {
            hwm_done = true;
            ESP_LOGI(TAG, "task stack: %u of %u bytes never used", (unsigned)uxTaskGetStackHighWaterMark(NULL),
                     (unsigned)TASK_STACK);
        }
    }
}

/* ---------------------------------------------------------------- start */

/* st_sk_start() failed after apply_config(): take back the PUT handlers
 * it registered, so no PUT is answered 200 by a bridge whose st_sk task
 * does not run. */
static void put_handlers_off(void)
{
    xSemaphoreTake(s_note_mtx, portMAX_DELAY);
    s_ap_put = false;
    s_lamp_put = false;
    xSemaphoreGive(s_note_mtx);
    if (s_ap_registered) {
        for (size_t i = 0; i < sizeof k_ap_paths / sizeof k_ap_paths[0]; i++) {
            (void)espos_sk_put_handler_unregister(k_ap_paths[i]);
        }
        s_ap_registered = false;
    }
    if (s_lamp_registered) {
        (void)espos_sk_put_handler_unregister(ST_SK_PATH_LAMP_LEVEL);
        s_lamp_registered = false;
    }
}

esp_err_t st_sk_start(void)
{
    if (s_started) {
        return ESP_ERR_INVALID_STATE;
    }
    espos_net_status_t net;
    s_host[0] = '\0';
    if (espos_net_get_status(&net) == ESP_OK) {
        snprintf(s_host, sizeof s_host, "%s", net.hostname);
    }
    if (!s_host[0]) {
        snprintf(s_host, sizeof s_host, "espos-%s", espos_net_short_id());
    }
    snprintf(s_diag_base, sizeof s_diag_base, "espos.%s.seatalk.", s_host);
    ESP_LOGI(TAG, "own Signal K source: %s (and %s.*)", s_host, s_host);

    /* Before apply_config(): it takes it, and it may register the lamp PUT
     * handler, which publishes under it. */
    if (!s_note_mtx) {
        s_note_mtx = xSemaphoreCreateMutex();
        if (!s_note_mtx) {
            ESP_LOGE(TAG, "mutex create failed");
            return ESP_ERR_NO_MEM;
        }
    }
    check_descriptor();
    apply_config();
    esp_err_t err = st_core_add_rx(on_rx, NULL);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "st_core_add_rx failed: %s", esp_err_to_name(err));
        put_handlers_off();
        return err;
    }

    declare_diag_meta();

    size_t n = 0;
    const st_sk_sub_t *subs = st_sk_subs(&n);
    int ok = 0;
    for (size_t i = 0; i < n; i++) {
        if (espos_sk_subscribe(subs[i].path, subs[i].period_ms, on_sk, (void *)&subs[i]) > 0) {
            ok++;
        } else {
            ESP_LOGW(TAG, "subscribe %s failed", subs[i].path);
        }
    }
    ESP_LOGI(TAG, "%d of %u Signal K subscriptions", ok, (unsigned)n);

    if (xTaskCreate(sk_task, "st_sk", TASK_STACK, NULL, TASK_PRIO, &s_task) != pdPASS) {
        ESP_LOGE(TAG, "task create failed");
        put_handlers_off();
        return ESP_ERR_NO_MEM;
    }
    err = espos_config_subscribe(on_config_change, NULL);
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "config subscribe failed (%s): changes apply after a restart", esp_err_to_name(err));
    }
    s_started = true;
    return ESP_OK;
}

void st_sk_get_stats(st_sk_stats_t *out)
{
    if (!out) {
        return;
    }
    out->published = s_st.published;
    out->received = s_st.received;
    out->own_ignored = s_st.own_ignored;
    out->filtered = s_st.filtered;
    out->mag_derived = s_st.mag_derived;
    out->bad_value = s_st.bad_value;
    out->substituted = s_st.substituted;
    out->native_dropped = s_st.native_dropped;
    out->stale = s_st.stale;
}

size_t st_sk_get_in_stats(st_sk_in_stats_t *out, size_t max)
{
    size_t n = 0;
    const st_sk_sub_t *subs = st_sk_subs(&n);
    if (!out) {
        return 0;
    }
    if (n > max) {
        n = max;
    }
    for (size_t i = 0; i < n; i++) {
        const volatile in_count_t *c = &s_in[i];
        out[i] = (st_sk_in_stats_t){
            .path = subs[i].path,
            .received = c->received,
            .used = c->used,
            .own = c->own,
            .filtered = c->filtered,
            .stale = c->stale,
            .bad = c->bad,
        };
    }
    return n;
}

size_t st_sk_get_out_stats(st_sk_out_stats_t *out, size_t max)
{
    if (!out) {
        return 0;
    }
    const size_t n = ST_SK_N_OUT < max ? ST_SK_N_OUT : max;
    for (size_t i = 0; i < n; i++) {
        out[i] = (st_sk_out_stats_t){.path = st_sk_out_path(i), .published = s_out[i]};
    }
    return n;
}

const char *st_sk_own_label(void)
{
    return s_host;
}

void st_sk_get_ap_stats(st_sk_ap_stats_t *out)
{
    if (!out) {
        return;
    }
    /* Under the writers' lock, so last_key and last_result belong together
     * (before st_sk_start() there is no lock and nothing writes). */
    if (s_note_mtx) {
        xSemaphoreTake(s_note_mtx, portMAX_DELAY);
    }
    memcpy(out, (const void *)&s_ap, sizeof *out);
    if (s_note_mtx) {
        xSemaphoreGive(s_note_mtx);
    }
}

#else /* !ESPOS_SEATALK_HAVE_SK */

#include <string.h>

esp_err_t st_sk_start(void)
{
    return ESP_ERR_NOT_SUPPORTED;
}

void st_sk_get_stats(st_sk_stats_t *out)
{
    if (out) {
        memset(out, 0, sizeof *out);
    }
}

size_t st_sk_get_in_stats(st_sk_in_stats_t *out, size_t max)
{
    (void)out;
    (void)max;
    return 0;
}

size_t st_sk_get_out_stats(st_sk_out_stats_t *out, size_t max)
{
    (void)out;
    (void)max;
    return 0;
}

const char *st_sk_own_label(void)
{
    return "";
}

void st_sk_get_ap_stats(st_sk_ap_stats_t *out)
{
    if (out) {
        memset(out, 0, sizeof *out);
        out->last_key = -1;
        out->last_rx_key = -1;
        out->last_result = "";
    }
}

#endif /* ESPOS_SEATALK_HAVE_SK */

/* Outside the #ifdef: the table lives in st_sk_map.c, which every build has. */
#include "st_sk_map.h"

_Static_assert(ST_SK_N_SUBS == ST_SK_MAX_IN_PATHS, "update ST_SK_MAX_IN_PATHS in st_sk.h");
#ifdef ESPOS_SEATALK_HAVE_SK /* espOS's limit: only where espos_sk.h is there */
_Static_assert(ST_SK_N_SUBS <= ESPOS_SK_MAX_SUBS, "more subscriptions than espOS allows");
#endif
_Static_assert(ST_SK_N_OUT == ST_SK_MAX_OUT_PATHS, "update ST_SK_MAX_OUT_PATHS in st_sk.h");

const char *st_sk_src_name(st_quantity_t q)
{
    return st_sk_src_name_of(q);
}
