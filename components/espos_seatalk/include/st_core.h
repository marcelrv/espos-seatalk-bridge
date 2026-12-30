/*
 * SPDX-FileCopyrightText: 2026 Marcel Verpaalen
 * SPDX-License-Identifier: Apache-2.0
 *
 * SeaTalk core (spec section 2): the one task that runs the bus.
 *
 * st_task owns st_phy, st_link and st_sched:
 *   RX  : st_phy chars -> st_link datagrams -> st_codec values -> rx callback
 *         (with a "forward to Signal K" verdict from the per-type mode)
 *   TX  : one-off queue (HIGH first) and st_sched's periodic slots ->
 *         polite idle wait (idle_us + random 0..jitter_us of quiet bus) ->
 *         st_phy_send -> retry after a collision with a random 2..15 ms
 *         back-off on top of the idle wait, at most 5 retries
 *   SAFETY: no-echo pauses sending for 5 s, longer after repeated ones
 *         (st_sched_no_echo_pause_ms); no echo and nothing received at all
 *         for a while (st_sched_deaf) stops sending until a valid datagram
 *         is heard; a bus held low for ST_CORE_BUS_LOW_MS stops sending
 *         until it is released; receive only (st_core_set_rx_only) stops it.
 *
 * All functions are thread-safe unless noted. Adapters (Signal K, NMEA 0183,
 * bench console) use only this API.
 */
#pragma once

#include "esp_err.h"
#include "st_codec.h"
#include "st_link.h"
#include "st_phy.h"
#include "st_sched.h"

#ifdef __cplusplus
extern "C" {
#endif

#define ST_CORE_BUS_LOW_MS 10000      /* spec 3.2 rule 5 */
/* rule 3 (report, pause, try again later): the NO-ECHO pause, its back-off
 * and the deaf state are ST_SCHED_NO_ECHO_* / ST_SCHED_DEAF_* in st_sched.h. */
#define ST_CORE_BACKOFF_MIN_US 2000   /* rule 2 */
#define ST_CORE_BACKOFF_MAX_US 15000
#define ST_CORE_QUIET_TIMEOUT_MS 2000 /* no quiet gap this long: bus-busy */
#define ST_CORE_WAIT_SLICE_MS 50      /* RX is drained at least this often while waiting */
#define ST_CORE_ONCE_QUEUE 8

typedef struct {
    st_phy_config_t phy;
    uint32_t idle_us;   /* quiet bus before sending (spec 5.2 rule 1): 30000 */
    uint32_t jitter_us; /* + random 0..jitter_us: 4000 */
    int task_core;      /* core for st_task (and so the UART ISR); -1 = no affinity */
    int task_prio;
    uint32_t task_stack;
    bool rx_only;       /* start in receive only (seatalk.rx_only), before TX is enabled */
} st_core_config_t;

#define ST_CORE_CONFIG_DEFAULT()                                                         \
    {                                                                                    \
        .phy = ST_PHY_CONFIG_DEFAULT(), .idle_us = 30000, .jitter_us = 4000, .task_core = 1, \
        .task_prio = 10, .task_stack = 6144                                              \
    }

/* Start st_task: init the PHY on task_core, route TX, run. Call once, after
 * st_phy_tx_idle() at the top of app_main. */
esp_err_t st_core_start(const st_core_config_t *cfg);

/* RX callback, called from st_task for every link event:
 *  ev == ST_LINK_DATAGRAM: a valid foreign datagram; ds/dec hold the decode
 *        result, forward says whether the type's mode sends it to Signal K;
 *  ev == ST_LINK_FLAGGED / ST_LINK_INCOMPLETE: diagnostics only, dec is NULL,
 *        forward is false. Never decode these.
 * Keep it short: it runs on the bus task. */
typedef void (*st_rx_cb_t)(st_link_event_t ev, const st_datagram_t *dg, st_dec_status_t ds,
                           const st_decoded_t *dec, bool forward, void *arg);
#define ST_CORE_MAX_RX_CB 4
/* Add a listener (bench monitor, Signal K adapter, $STALK ...), called in
 * registration order. ESP_ERR_NO_MEM when ST_CORE_MAX_RX_CB are registered. */
esp_err_t st_core_add_rx(st_rx_cb_t cb, void *arg);

/* TX tap, called from st_task right after every send attempt that put bytes
 * on the bus: r is ST_TX_OK (b[0..len) went out and echoed), ST_TX_COLLISION
 * or ST_TX_NO_ECHO (len is then the bytes that left, up to and including the
 * failing one). t_us is the esp_timer time the send started. Sends that never
 * started (busy bus, blocked, expired) are not reported. Keep it short: it
 * runs on the bus task. One tap (the bus capture): a later call replaces it,
 * NULL removes it. ESP_ERR_INVALID_STATE before st_core_start(). */
typedef void (*st_tx_tap_t)(const uint8_t *b, uint8_t len, st_tx_result_t r, int64_t t_us, void *arg);
esp_err_t st_core_set_tx_tap(st_tx_tap_t cb, void *arg);

/* Value for the bus direction, timestamped now. NaN clears it. */
esp_err_t st_core_set_value(st_quantity_t q, double value);

/* Text for the bus direction (the waypoint name), timestamped now. NULL
 * clears it. See st_sched_set_text(); ESP_ERR_NO_MEM when no text slot is
 * free for q. */
esp_err_t st_core_set_text(st_quantity_t q, const char *text);
/* A change of leg as ONE step for the bus task (under one lock): the values
 * clear[0..n_clear) are cleared and the text q is cleared, then set to text
 * (NULL leaves it cleared; so a text is always a change, even the same one),
 * received at text_ms (esp_timer_get_time() / 1000; the name of a
 * course family used again keeps its original receipt time and goes stale
 * from then; one in the future counts as now). The scheduler sees all of
 * the old leg or all of the new one, never the old numbers with the new name
 * or a half-cleared course. ESP_ERR_NO_MEM as st_core_set_text (the values
 * are cleared anyway). */
esp_err_t st_core_change_leg(const st_quantity_t *clear, size_t n_clear, st_quantity_t q, const char *text,
                             int64_t text_ms);

esp_err_t st_core_set_dgram_cfg(uint8_t cmd, const st_dgram_cfg_t *cfg);
esp_err_t st_core_get_dgram_cfg(uint8_t cmd, st_dgram_cfg_t *cfg);
/* Copy of one slot (config, state, per-type stats). */
esp_err_t st_core_get_slot(uint8_t cmd, st_slot_t *out);
/* True when the values cmd's datagram needs are present and fresh right now
 * (st_sched_has_value under the core's lock). */
bool st_core_slot_ready(uint8_t cmd);
/* True while AUTO holds cmd back; *by gets the type that holds it
 * (st_sched_held_by under the core's lock). */
bool st_core_held_by(uint8_t cmd, uint8_t *by);
double st_core_planned_rate(void);

/* Queue one datagram (e.g. autopilot key 0x86 at HIGH, $STALK at NORMAL,
 * the lamp level 30 from Signal K). Sent politely, before periodic slots of
 * the same or lower priority, with the same retry rules (see
 * st_core_send_once_opts() for fewer retries and a completion callback).
 *
 * A one-off is a command for now, never for later: it expires max_age_ms
 * after this call. An item still queued then (sending was blocked: bus held
 * low, the no-echo pause, a busy bus) is dropped and counted as once_expired,
 * and no attempt or collision retry starts after it; the quiet-bus wait of an
 * attempt is cut short at the expiry too. So nothing is sent more than
 * max_age_ms late, and nothing is replayed when sending resumes.
 *
 * ESP_OK means queued, not sent: the outcome shows only in the once_*
 * counters. ESP_ERR_INVALID_ARG for a bad datagram or max_age_ms 0;
 * ESP_ERR_INVALID_STATE when the core is not running or sending is stopped
 * right now (bus held low, no-echo pause), so the caller can report it;
 * ESP_ERR_NO_MEM when the queue is full. Neither st_core_pause() nor the
 * per-type mode applies: the caller checks its own enable setting. */
esp_err_t st_core_send_once_ex(const uint8_t *b, uint8_t len, st_prio_t prio, uint32_t max_age_ms);

/* Called on st_task once a one-off queued by st_core_send_once_opts() is
 * done: ST_ONCE_SENT, ST_ONCE_DROPPED (failed, not retried further) or
 * ST_ONCE_GONE (expired, never sent). tx_us: esp_timer time when its last
 * attempt started sending (0 = no byte went on the bus, also for DROPPED
 * without an attempt); a datagram received before it came before the send.
 * Datagrams received up to the call are delivered to the RX callbacks
 * before it, possibly also replies that started after tx_us. Keep it short and non-blocking; it runs
 * outside st_core's lock. An item still queued while sending is blocked (bus
 * held low, no-echo pause, receive only, deaf) reports GONE at its expiry
 * (within about 100 ms after it, or later behind an older queued item);
 * a caller still must not rely on it arriving exactly at the expiry. Never called when queueing failed. */
typedef void (*st_core_once_done_fn)(st_once_step_t outcome, int64_t tx_us, void *arg);

typedef struct {
    uint32_t max_age_ms;         /* > 0: expiry, as st_core_send_once_ex() */
    uint8_t max_retries;         /* collision retries: ST_SCHED_MAX_RETRIES, or 0 for a
                                  * command that must never act twice (autopilot keys) */
    st_core_once_done_fn done;   /* NULL = none */
    void *done_arg;
} st_core_once_opts_t;

/* st_core_send_once_ex() with the retries and callback of opts; the same
 * return values (ESP_ERR_INVALID_ARG also for a NULL opts). */
esp_err_t st_core_send_once_opts(const uint8_t *b, uint8_t len, st_prio_t prio, const st_core_once_opts_t *opts);

/* st_core_send_once_ex() with max_age_ms = ST_CORE_ONCE_MAX_AGE_MS. */
#define ST_CORE_ONCE_MAX_AGE_MS 2000
esp_err_t st_core_send_once(const uint8_t *b, uint8_t len, st_prio_t prio);

/* Stop / resume periodic sending (one-offs and RX keep running). */
void st_core_pause(bool pause);
bool st_core_paused(void);

/* Receive only (seatalk.rx_only): nothing at all is sent, neither periodic
 * datagrams nor one-offs (refused with ESP_ERR_INVALID_STATE) nor the
 * self-test; RX keeps running. Best effort for the send in progress: each
 * send checks it right before the PHY write, so only a frame that passed
 * that check (or is already going out) still goes. Not locked across the
 * PHY write on purpose: that would block st_core's lock for a whole frame. */
void st_core_set_rx_only(bool rx_only);
bool st_core_rx_only(void);

/* Change the idle wait at run time (spec: measure other devices first). */
void st_core_set_idle(uint32_t idle_us, uint32_t jitter_us);

typedef struct {
    uint32_t tx_ok;
    uint32_t tx_retried_ok;
    uint32_t tx_collisions;
    uint32_t tx_no_echo;
    uint32_t tx_bus_busy;    /* no quiet gap within ST_CORE_QUIET_TIMEOUT_MS */
    uint32_t tx_dropped;
    uint32_t stale_skips;
    uint32_t native_pauses;
    uint32_t once_sent;
    uint32_t once_dropped;
    uint32_t once_queue_full;
    uint32_t once_expired;   /* one-offs dropped at their expiry, never sent */
    uint32_t idle_wait_max_us; /* longest wait for a quiet gap */
    bool bus_held_low;
    bool no_echo_pause;      /* NO-ECHO pause running now */
    bool paused;
    bool rx_only;
    bool deaf;               /* RX hears nothing: sending stopped (st_sched_deaf) */
    st_tx_state_t tx_state;  /* what blocks sending now, see st_sched_tx_state() */
    uint32_t no_echo_streak; /* NO-ECHO results in a row */
    uint32_t no_echo_pause_ms; /* length of the latest NO-ECHO pause (0 = none yet) */
    int32_t rx_idle_s;       /* seconds since the last byte received; -1 = none since start */
    uint32_t deaf_count;     /* times the deaf state was entered */
    uint32_t own_bytes;      /* bus load accounting since reset */
    uint32_t foreign_bytes;
    int64_t since_us;        /* esp_timer time of the last reset */
    st_link_stats_t link;
    st_phy_stats_t phy;
} st_core_stats_t;

void st_core_get_stats(st_core_stats_t *out);
void st_core_reset_stats(void);

/* idle-before diagnostics per foreign datagram type (spec 9): count and
 * minimum quiet gap before that device started talking. */
void st_core_idle_before(uint8_t cmd, uint32_t *count, uint32_t *min_us, uint32_t *max_us);

/* Bench self-test (spec 10 test 1): 16 datagrams of 18 bytes covering every
 * byte value, command 0xF0 / 0xF1 alternating (both parities of a
 * command byte), sent politely. Runs inside st_task with periodic
 * sending paused; blocks the caller until done. */
typedef struct {
    uint8_t ok, collision, no_echo, busy;
    uint32_t echo_bad, ambiguous, frame_err;
    bool pass;
} st_selftest_result_t;
esp_err_t st_core_selftest(st_selftest_result_t *out);

#ifdef __cplusplus
}
#endif
