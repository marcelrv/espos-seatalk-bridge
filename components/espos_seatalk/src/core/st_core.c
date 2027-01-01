/*
 * SPDX-FileCopyrightText: 2026 Marcel Verpaalen
 * SPDX-License-Identifier: Apache-2.0
 *
 * SeaTalk core task: RX path, polite TX with retries, safety (spec 2, 3.2, 5).
 */
#include "st_core.h"

#include <math.h>
#include <string.h>

#include "esp_log.h"
#include "esp_random.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/semphr.h"
#include "freertos/task.h"

static const char *TAG = "st_core";

#define SELFTEST_DATAGRAMS 16
#define SELFTEST_LEN 18
#define LOOP_MAX_SLEEP_MS 100

typedef struct {
    uint8_t len;
    uint8_t b[ST_MAX_DATAGRAM];
    uint8_t max_retries; /* collision retries (0 = none) */
    int64_t expires_us; /* esp_timer time; no attempt starts at or after it */
    st_core_once_done_fn done; /* NULL = none */
    void *done_arg;
} once_item_t;

/* SEND_STALE: a periodic 82/85 frame no longer matched what is held after
 * the quiet-bus wait (st_sched_recheck), or a datagram is held by now: not
 * sent, nothing counted.
 * SEND_EXPIRED: a one-off reached its expiry while waiting: not sent.
 * SEND_BLOCKED: sending was stopped during the wait (receive only, deaf,
 * bus held low): not sent, not counted as a fault. */
typedef enum { SEND_OK, SEND_COLLISION, SEND_NO_ECHO, SEND_BUSY, SEND_STALE, SEND_EXPIRED, SEND_BLOCKED } send_result_t;

static st_core_config_t s_cfg;
static SemaphoreHandle_t s_lock; /* guards everything below except the task-only state */
static TaskHandle_t s_task;
static QueueHandle_t s_once_hi, s_once_lo;
static SemaphoreHandle_t s_started;
static esp_err_t s_start_err;

/* guarded by s_lock */
static st_sched_t s_sched;
static st_core_stats_t s_st;
static struct {
    st_rx_cb_t cb;
    void *arg;
} s_rx[ST_CORE_MAX_RX_CB];
static volatile uint8_t s_n_rx;
static st_tx_tap_t s_tx_tap; /* bus capture, see st_core_set_tx_tap() */
static void *s_tx_tap_arg;
static uint32_t s_idle_n[256], s_idle_min[256], s_idle_max[256];
static uint32_t s_idle_us, s_jitter_us;
static volatile bool s_paused;
static volatile bool s_rx_only;
/* TX safety (#45), guarded by s_lock */
static uint32_t s_no_echo_streak;   /* NO-ECHO results in a row */
static uint32_t s_no_echo_pause_ms; /* length of the latest NO-ECHO pause */
static bool s_deaf;
static bool s_rx_any;               /* a byte was received since start */
static int64_t s_rx_last_ms;        /* last byte received, or the start time */

/* task-only */
static st_link_t s_link;
static int64_t s_low_since_ms; /* 0 = line not low */
static int64_t s_no_echo_until_ms; /* written by the task under s_lock; st_core_send_once_ex() reads it under s_lock */
static int64_t s_tx_start_us;      /* esp_timer time of the last st_phy_send() start */

/* self-test handshake */
static SemaphoreHandle_t s_selftest_done;
static st_selftest_result_t *volatile s_selftest_req;

#define LOCK() xSemaphoreTake(s_lock, portMAX_DELAY)
#define UNLOCK() xSemaphoreGive(s_lock)

static int64_t now_ms(void)
{
    return esp_timer_get_time() / 1000;
}

static uint32_t rand_range(uint32_t lo, uint32_t hi)
{
    return hi > lo ? lo + esp_random() % (hi - lo + 1) : lo;
}

/* ------------------------------------------------------------------ RX */

static void process_rx(void)
{
    st_rx_char_t c;
    st_datagram_t dg;
    while (st_phy_rx_pop(&c)) {
        LOCK(); /* st_link's stats are read and reset from other tasks */
        const st_link_event_t ev = st_link_feed(&s_link, &c, &dg);
        if (c.flags & ST_F_ECHO) {
            s_st.own_bytes++;
        } else {
            s_st.foreign_bytes++;
        }
        s_rx_any = true;
        s_rx_last_ms = now_ms();
        /* A valid datagram from another device proves the RX path: leave the
         * deaf state; the next send is the echo test. */
        const bool undeaf = ev == ST_LINK_DATAGRAM && s_deaf;
        if (undeaf) {
            s_deaf = false;
            s_no_echo_streak = 0;
            s_st.no_echo_pause = false;
        }
        UNLOCK();
        if (undeaf) {
            ESP_LOGW(TAG, "bus heard again (datagram %02X): sending allowed, the next send tests the echo", dg.b[0]);
        }
        if (ev == ST_LINK_NONE) {
            continue;
        }

        st_decoded_t dec;
        st_dec_status_t ds = ST_DEC_UNKNOWN;
        bool forward = false;
        if (ev == ST_LINK_DATAGRAM) {
            ds = st_codec_decode(dg.b, dg.len, &dec);
        }
        LOCK();
        if (ev == ST_LINK_DATAGRAM) {
            const bool has_value = ds == ST_DEC_OK && dec.n > 0;
            forward = st_sched_on_foreign(&s_sched, dg.b[0], has_value, now_ms()) && ds == ST_DEC_OK;
            const uint8_t cmd = dg.b[0];
            if (s_idle_n[cmd] == 0 || dg.idle_before_us < s_idle_min[cmd]) {
                s_idle_min[cmd] = dg.idle_before_us;
            }
            if (dg.idle_before_us > s_idle_max[cmd]) {
                s_idle_max[cmd] = dg.idle_before_us;
            }
            s_idle_n[cmd]++;
        }
        const uint8_t n_cb = s_n_rx;
        UNLOCK();

        /* Outside the lock: a callback may call st_core_set_value(). The
         * table only grows and entries never change once set, so reading
         * the first n_cb entries without the lock is safe. */
        for (uint8_t i = 0; i < n_cb; i++) {
            s_rx[i].cb(ev, &dg, ds, ev == ST_LINK_DATAGRAM ? &dec : NULL, forward, s_rx[i].arg);
        }
    }
}

/* ------------------------------------------------------------------ safety */

static void check_bus_low(void)
{
    const bool low = st_phy_line_low();
    const int64_t t = now_ms();
    bool changed = false, held = false;
    if (low) {
        if (s_low_since_ms == 0) {
            s_low_since_ms = t;
        } else if (t - s_low_since_ms > ST_CORE_BUS_LOW_MS) {
            LOCK();
            changed = !s_st.bus_held_low;
            s_st.bus_held_low = true;
            UNLOCK();
            held = true;
        }
    } else {
        s_low_since_ms = 0;
        LOCK();
        changed = s_st.bus_held_low;
        s_st.bus_held_low = false;
        UNLOCK();
    }
    if (changed) {
        if (held) {
            ESP_LOGW(TAG, "bus held low for > %d s (no 12 V? short?): sending stopped",
                     ST_CORE_BUS_LOW_MS / 1000);
        } else {
            ESP_LOGW(TAG, "bus released: sending resumes");
        }
    }
}

static bool may_send(void)
{
    LOCK();
    const int64_t t = now_ms();
    const bool held = s_st.bus_held_low;
    bool no_echo = s_st.no_echo_pause;
    bool went_deaf = false;
    if (!s_deaf && st_sched_deaf(s_no_echo_streak, t - s_rx_last_ms)) {
        s_deaf = went_deaf = true;
        s_st.deaf_count++;
    }
    const bool deaf = s_deaf;
    const uint32_t streak = s_no_echo_streak;
    bool resumed = false;
    if (!deaf && no_echo && t >= s_no_echo_until_ms) {
        s_st.no_echo_pause = no_echo = false;
        resumed = true;
    }
    UNLOCK();
    if (went_deaf) {
        ESP_LOGE(TAG, "%u sends without echo and nothing received for %d s: RX path dead? "
                      "Sending stopped until the bus is heard",
                 (unsigned)streak, ST_SCHED_DEAF_RX_IDLE_MS / 1000);
    }
    if (resumed) {
        ESP_LOGI(TAG, "no-echo pause over: trying again");
    }
    return !held && !no_echo && !deaf && !s_rx_only;
}

/* ------------------------------------------------------------------ TX */

/* Polite idle wait, then one attempt. retries > 0 adds the collision back-off
 * on top of the idle wait (spec 5.2 rule 2). recheck: b is a periodic
 * datagram of the scheduler (b holds ST_MAX_DATAGRAM bytes); after the wait,
 * which can be long, st_sched_recheck() refuses it (SEND_STALE) when AUTO
 * holds it by now, and re-encodes an 82/85 from what is held now (or refuses
 * that too). For that check RX is drained inside the wait, and the quiet bus
 * is checked again after the drain. One-off items never use recheck.
 * expires_us (0 = none) cuts the wait short: a one-off whose expiry passes
 * while it waits for a quiet bus, or before st_phy_send(), gives SEND_EXPIRED
 * and is not sent. */
static send_result_t send_polite(uint8_t *b, uint8_t len, uint8_t retries, bool recheck, int64_t expires_us)
{
    LOCK();
    uint32_t quiet = s_idle_us + rand_range(0, s_jitter_us);
    UNLOCK();
    if (retries) {
        quiet += rand_range(ST_CORE_BACKOFF_MIN_US, ST_CORE_BACKOFF_MAX_US);
    }
    /* Wait in short slices and drain RX in between: foreign datagrams are
     * handled promptly, and the PHY's RX ring never has to hold more than
     * one slice of a busy bus (it is sized for that, see st_phy.c). */
    const int64_t t0 = esp_timer_get_time();
    int64_t deadline = t0 + (int64_t)ST_CORE_QUIET_TIMEOUT_MS * 1000;
    const bool expiry_first = expires_us > 0 && expires_us < deadline;
    if (expiry_first) {
        deadline = expires_us;
    }
    bool quiet_ok = false;
    for (;;) {
        const bool gap = st_phy_wait_quiet(quiet, ST_CORE_WAIT_SLICE_MS);
        if (!gap || recheck) {
            process_rx();
        }
        /* The drain runs the RX callbacks, which take time: the quiet bus is
         * the last thing checked, and nothing received may be left unread. */
        if (gap && (!recheck || (st_phy_quiet_us() >= quiet && st_phy_rx_pending() == 0))) {
            quiet_ok = true;
            break;
        }
        if (esp_timer_get_time() >= deadline) {
            break;
        }
    }
    const uint32_t waited = (uint32_t)(esp_timer_get_time() - t0);
    if (!quiet_ok && expiry_first) {
        return SEND_EXPIRED; /* the bus was not shown busy for the full timeout */
    }

    LOCK();
    if (waited > s_st.idle_wait_max_us) {
        s_st.idle_wait_max_us = waited;
    }
    /* Sending stopped during the wait: blocked, not a busy bus. */
    const bool stopped = s_rx_only || s_deaf || s_st.bus_held_low;
    if (!quiet_ok && !stopped) {
        s_st.tx_bus_busy++;
    }
    UNLOCK();
    if (!quiet_ok) {
        return stopped ? SEND_BLOCKED : SEND_BUSY;
    }
    if (recheck) {
        LOCK();
        len = st_sched_recheck(&s_sched, b[0], now_ms(), b, len);
        UNLOCK();
        if (!len) {
            return SEND_STALE;
        }
    }
    /* The bus can go quiet only after the expiry, or the task can be
     * preempted after the checks: never send an expired one-off. */
    const int64_t start_us = esp_timer_get_time(); /* one reading: checked and recorded */
    if (expires_us > 0 && start_us >= expires_us) {
        return SEND_EXPIRED;
    }
    /* The wait can be long: receive only may have been switched on, or the
     * board gone deaf, after may_send() admitted this send. */
    LOCK();
    const bool blocked = s_rx_only || s_deaf || s_st.bus_held_low;
    UNLOCK();
    if (blocked) {
        return SEND_BLOCKED;
    }

    s_tx_start_us = start_us;
    uint8_t fail_idx = 0;
    const st_tx_result_t r = st_phy_send(b, len, &fail_idx);
    if (r == ST_TX_OK || r == ST_TX_COLLISION || r == ST_TX_NO_ECHO) {
        LOCK();
        const st_tx_tap_t tap = s_tx_tap;
        void *const tap_arg = s_tx_tap_arg;
        UNLOCK();
        if (tap) { /* outside the lock, like the RX callbacks */
            const uint8_t out = r == ST_TX_OK || fail_idx >= len ? len : (uint8_t)(fail_idx + 1);
            tap(b, out, r, start_us, tap_arg);
        }
    }
    switch (r) {
    case ST_TX_OK:
        return SEND_OK;
    case ST_TX_COLLISION:
        LOCK();
        s_st.tx_collisions++;
        s_no_echo_streak = 0; /* garbled, but the echo came back */
        UNLOCK();
        return SEND_COLLISION;
    default: {
        LOCK();
        s_st.tx_no_echo++;
        const bool start = !s_st.no_echo_pause;
        uint32_t pause_ms = 0, streak = 0;
        if (start) {
            if (s_no_echo_streak < UINT32_MAX) {
                s_no_echo_streak++;
            }
            streak = s_no_echo_streak;
            pause_ms = s_no_echo_pause_ms = st_sched_no_echo_pause_ms(streak);
            s_st.no_echo_pause = true;
            s_no_echo_until_ms = now_ms() + pause_ms;
        }
        UNLOCK();
        if (start) {
            ESP_LOGW(TAG, "no echo from the bus (%s, %u in a row): pausing TX for %u s", st_tx_result_name(r),
                     (unsigned)streak, (unsigned)(pause_ms / 1000));
        }
        return SEND_NO_ECHO;
    }
    }
}

/* An echoed send ends the NO-ECHO streak (a collision does in send_polite()). */
static void note_echo(send_result_t r)
{
    if (r == SEND_OK) {
        LOCK();
        s_no_echo_streak = 0;
        UNLOCK();
    }
}

static void count_result(send_result_t r, uint8_t retries, uint8_t max_retries)
{
    LOCK();
    if (r == SEND_OK) {
        s_st.tx_ok++;
        if (retries) {
            s_st.tx_retried_ok++;
        }
    } else if (r != SEND_COLLISION || retries >= max_retries) {
        s_st.tx_dropped++;
    }
    UNLOCK();
}

static st_once_result_t once_result(send_result_t r)
{
    switch (r) {
    case SEND_OK: return ST_ONCE_OK;
    case SEND_COLLISION: return ST_ONCE_COLLISION;
    case SEND_EXPIRED: return ST_ONCE_EXPIRED;
    default: return ST_ONCE_FAILED; /* no echo, bus busy, blocked (SEND_STALE is periodic only) */
    }
}

/* One-off datagram: retried after a collision up to its max_retries, but no
 * attempt (first or retry) once it has expired (st_sched_once_step). RX is
 * drained before each decision: before an attempt (and its expiry check),
 * and before the done callback, so a datagram that completed during the
 * last quiet-bus wait (send_polite() does not drain after a successful wait)
 * is delivered first. A reply that already arrived after the send may be
 * delivered then too: the callback gets the send's start time, and the
 * receivers judge datagrams by their receive timestamp. */
static void send_once_item(const once_item_t *it)
{
    st_once_result_t last = ST_ONCE_NONE;
    uint8_t retries = 0;
    int64_t tx_us = 0;
    for (;;) {
        process_rx();
        const st_once_step_t step =
            st_sched_once_step(last, retries, it->max_retries, esp_timer_get_time(), it->expires_us);
        if (step == ST_ONCE_ATTEMPT) {
            if (last == ST_ONCE_COLLISION) {
                retries++;
            }
            uint8_t b[sizeof it->b];
            memcpy(b, it->b, sizeof b);
            const send_result_t r = send_polite(b, it->len, retries, false, it->expires_us);
            note_echo(r);
            if (r != SEND_EXPIRED && r != SEND_BLOCKED) {
                count_result(r, retries, it->max_retries);
            }
            if (r == SEND_OK || r == SEND_COLLISION || r == SEND_NO_ECHO) {
                tx_us = s_tx_start_us; /* bytes went on the bus */
            }
            last = once_result(r);
            continue;
        }
        LOCK();
        if (step == ST_ONCE_SENT) {
            s_st.once_sent++;
        } else if (step == ST_ONCE_GONE) {
            s_st.once_expired++;
        } else {
            s_st.once_dropped++;
        }
        UNLOCK();
        if (step == ST_ONCE_GONE) {
            ESP_LOGW(TAG, "one-off %02X expired before it could be sent: dropped", it->b[0]);
        } else if (step == ST_ONCE_DROPPED && last == ST_ONCE_COLLISION && it->max_retries == 0) {
            ESP_LOGW(TAG, "one-off %02X collided: dropped, not retried", it->b[0]);
        }
        if (it->done) {
            it->done(step, tx_us, it->done_arg); /* outside the lock */
        }
        return;
    }
}

/* Sending is stopped (receive only and deaf can last indefinitely): a
 * one-off at the head of a queue that has expired is taken out and finished
 * as GONE, so its callback still comes at its expiry. send_once_item() sees
 * the expiry first and never sends it. Items that are still valid stay
 * queued. Returns true when one was finished. */
static bool expire_queued(void)
{
    QueueHandle_t qs[] = {s_once_hi, s_once_lo};
    for (size_t i = 0; i < sizeof qs / sizeof qs[0]; i++) {
        once_item_t it;
        if (xQueuePeek(qs[i], &it, 0) == pdTRUE && esp_timer_get_time() >= it.expires_us &&
            xQueueReceive(qs[i], &it, 0) == pdTRUE) {
            send_once_item(&it);
            return true;
        }
    }
    return false;
}

/* One periodic datagram, if one is due. Returns true when something was
 * attempted; *next_due gets the earliest upcoming due time. */
static bool send_periodic(int64_t *next_due)
{
    uint8_t buf[ST_MAX_DATAGRAM];
    uint8_t cmd = 0;
    LOCK();
    const uint8_t len = st_sched_next(&s_sched, now_ms(), buf, &cmd, next_due);
    const uint8_t retries = len ? st_sched_retries(&s_sched, cmd) : 0;
    UNLOCK();
    if (!len) {
        return false;
    }

    const send_result_t r = send_polite(buf, len, retries, true, 0);
    note_echo(r);
    if (r == SEND_STALE || r == SEND_BLOCKED) {
        return true; /* the slot stays due: st_sched_next() decides again */
    }
    count_result(r, retries, ST_SCHED_MAX_RETRIES);
    st_tx_result_t tr;
    switch (r) {
    case SEND_OK:
        tr = ST_TX_OK;
        break;
    case SEND_COLLISION:
        tr = ST_TX_COLLISION;
        break;
    case SEND_NO_ECHO:
        tr = ST_TX_NO_ECHO;
        break;
    default:
        tr = ST_TX_NOT_READY; /* bus busy: dropped, next period */
        break;
    }
    LOCK();
    st_sched_done(&s_sched, cmd, tr, now_ms());
    UNLOCK();
    return true;
}

/* ------------------------------------------------------------------ self-test */

static void run_selftest(st_selftest_result_t *res)
{
    st_phy_stats_t before, after;
    uint8_t buf[SELFTEST_LEN];
    memset(res, 0, sizeof(*res));
    process_rx();
    st_phy_get_stats(&before);
    for (int idx = 0; idx < SELFTEST_DATAGRAMS; idx++) {
        /* Not instrument datagrams: displays ignore them. 0xF0 has even and
         * 0xF1 odd 8-bit parity: both parity branches of a command byte. */
        buf[0] = (idx & 1) ? 0xF1 : 0xF0;
        buf[1] = 0x0F;
        for (int i = 0; i < 16; i++) {
            buf[2 + i] = (uint8_t)(idx * 16 + i);
        }
        const send_result_t r = may_send() ? send_polite(buf, SELFTEST_LEN, 0, false, 0) : SEND_BUSY;
        note_echo(r);
        switch (r) {
        case SEND_OK:
            res->ok++;
            break;
        case SEND_COLLISION:
            res->collision++;
            break;
        case SEND_NO_ECHO:
            res->no_echo++;
            break;
        default:
            res->busy++;
            break;
        }
        process_rx();
    }
    st_phy_get_stats(&after);
    res->echo_bad = after.echo_bad - before.echo_bad;
    res->ambiguous = after.ambiguous - before.ambiguous;
    res->frame_err = after.frame_err - before.frame_err;
    res->pass = res->ok == SELFTEST_DATAGRAMS && res->echo_bad == 0 && res->ambiguous == 0 &&
                res->frame_err == 0;
}

/* ------------------------------------------------------------------ task */

static void st_task(void *arg)
{
    (void)arg;
    s_start_err = st_phy_init(&s_cfg.phy); /* ISR on this task's core */
    if (s_start_err == ESP_OK) {
        st_phy_set_rx_task(xTaskGetCurrentTaskHandle());
        s_start_err = st_phy_tx_enable(true);
    }
    xSemaphoreGive(s_started);
    if (s_start_err != ESP_OK) {
        ESP_LOGE(TAG, "PHY start failed: %s", esp_err_to_name(s_start_err));
        vTaskDelete(NULL);
        return;
    }
    ESP_LOGI(TAG, "running on core %d: idle %u us + 0..%u us jitter, planned %.1f datagrams/s",
             xPortGetCoreID(), (unsigned)s_idle_us, (unsigned)s_jitter_us, st_core_planned_rate());

    for (;;) {
        process_rx();
        check_bus_low();

        st_selftest_result_t *req = s_selftest_req;
        if (req) {
            run_selftest(req);
            s_selftest_req = NULL;
            xSemaphoreGive(s_selftest_done);
            continue;
        }

        int64_t next_due = INT64_MAX;
        if (may_send()) {
            once_item_t it;
            if (xQueueReceive(s_once_hi, &it, 0) == pdTRUE) {
                send_once_item(&it);
                continue;
            }
            /* NORMAL/LOW one-offs ($STALK) before periodic data. */
            if (xQueueReceive(s_once_lo, &it, 0) == pdTRUE) {
                send_once_item(&it);
                continue;
            }
            if (!s_paused && send_periodic(&next_due)) {
                continue;
            }
        } else if (expire_queued()) {
            continue;
        }

        /* Nothing to send now: sleep until the next due slot, a received
         * character or LOOP_MAX_SLEEP_MS (bus-low check, queues). */
        int64_t sleep_ms = LOOP_MAX_SLEEP_MS;
        if (next_due != INT64_MAX) {
            const int64_t d = next_due - now_ms();
            if (d < sleep_ms) {
                sleep_ms = d < 1 ? 1 : d;
            }
        }
        TickType_t ticks = pdMS_TO_TICKS(sleep_ms);
        ulTaskNotifyTake(pdTRUE, ticks ? ticks : 1);
    }
}

/* ------------------------------------------------------------------ API */

esp_err_t st_core_start(const st_core_config_t *cfg)
{
    if (s_task) {
        return ESP_ERR_INVALID_STATE;
    }
    s_cfg = *cfg;
    s_idle_us = cfg->idle_us;
    s_jitter_us = cfg->jitter_us;
    s_rx_only = cfg->rx_only; /* before the task enables TX */
    s_lock = xSemaphoreCreateMutex();
    s_started = xSemaphoreCreateBinary();
    s_selftest_done = xSemaphoreCreateBinary();
    s_once_hi = xQueueCreate(ST_CORE_ONCE_QUEUE, sizeof(once_item_t));
    s_once_lo = xQueueCreate(ST_CORE_ONCE_QUEUE, sizeof(once_item_t));
    if (!s_lock || !s_started || !s_selftest_done || !s_once_hi || !s_once_lo) {
        return ESP_ERR_NO_MEM;
    }
    st_link_init(&s_link);
    /* The schedule starts at a random phase of 0-5 s. Bridges powered up
     * together would otherwise send in step, and one could win the 21 and the
     * other the 22: then neither sends the 25. Holds for the default periods: a
     * shorter one set by the user loses part of the phase. */
    st_sched_init(&s_sched, now_ms() + rand_range(0, 5000));
    memset(&s_st, 0, sizeof(s_st));
    s_st.since_us = esp_timer_get_time();
    s_rx_last_ms = now_ms(); /* deaf counts silence from the start */

    const BaseType_t core = cfg->task_core < 0 ? tskNO_AFFINITY : cfg->task_core;
    if (xTaskCreatePinnedToCore(st_task, "st_task", cfg->task_stack, NULL, cfg->task_prio, &s_task,
                                core) != pdPASS) {
        return ESP_ERR_NO_MEM;
    }
    xSemaphoreTake(s_started, portMAX_DELAY);
    if (s_start_err != ESP_OK) {
        s_task = NULL; /* it deleted itself: API calls must see "not running" */
    }
    return s_start_err;
}

esp_err_t st_core_set_tx_tap(st_tx_tap_t cb, void *arg)
{
    if (!s_lock) {
        return ESP_ERR_INVALID_STATE; /* call after st_core_start() */
    }
    LOCK();
    s_tx_tap = cb;
    s_tx_tap_arg = arg;
    UNLOCK();
    return ESP_OK;
}

esp_err_t st_core_add_rx(st_rx_cb_t cb, void *arg)
{
    if (!cb) {
        return ESP_ERR_INVALID_ARG;
    }
    if (!s_lock) {
        return ESP_ERR_INVALID_STATE; /* call after st_core_start() */
    }
    esp_err_t err = ESP_OK;
    LOCK();
    if (s_n_rx >= ST_CORE_MAX_RX_CB) {
        err = ESP_ERR_NO_MEM;
    } else {
        s_rx[s_n_rx].cb = cb;
        s_rx[s_n_rx].arg = arg;
        __asm__ __volatile__("memw"); /* entry visible before the count */
        s_n_rx = s_n_rx + 1;
    }
    UNLOCK();
    return err;
}

esp_err_t st_core_set_value(st_quantity_t q, double value)
{
    if ((int)q <= ST_Q_NONE || (int)q >= ST_Q_COUNT) {
        return ESP_ERR_INVALID_ARG;
    }
    if (!s_lock) {
        return ESP_ERR_INVALID_STATE;
    }
    LOCK();
    if (isnan(value)) {
        st_sched_clear_value(&s_sched, q);
    } else {
        st_sched_set_value(&s_sched, q, value, now_ms());
    }
    UNLOCK();
    if (s_task) {
        xTaskNotifyGive(s_task); /* a slot may have become sendable */
    }
    return ESP_OK;
}

static bool q_valid(st_quantity_t q)
{
    return (int)q > ST_Q_NONE && (int)q < ST_Q_COUNT;
}

/* Under the lock: text q = text received at t_ms, NULL clears it. */
static bool put_text(st_quantity_t q, const char *text, int64_t t_ms)
{
    if (!text) {
        st_sched_clear_text(&s_sched, q);
        return true;
    }
    return st_sched_set_text(&s_sched, q, text, t_ms);
}

esp_err_t st_core_set_text(st_quantity_t q, const char *text)
{
    if (!q_valid(q)) {
        return ESP_ERR_INVALID_ARG;
    }
    if (!s_lock) {
        return ESP_ERR_INVALID_STATE;
    }
    LOCK();
    const bool ok = put_text(q, text, now_ms());
    UNLOCK();
    if (s_task) {
        xTaskNotifyGive(s_task);
    }
    return ok ? ESP_OK : ESP_ERR_NO_MEM;
}

esp_err_t st_core_change_leg(const st_quantity_t *clear, size_t n_clear, st_quantity_t q, const char *text,
                             int64_t text_ms)
{
    if (!q_valid(q) || (n_clear && !clear)) {
        return ESP_ERR_INVALID_ARG;
    }
    for (size_t i = 0; i < n_clear; i++) {
        if (!q_valid(clear[i])) {
            return ESP_ERR_INVALID_ARG;
        }
    }
    if (!s_lock) {
        return ESP_ERR_INVALID_STATE;
    }
    LOCK();
    const int64_t now = now_ms();
    for (size_t i = 0; i < n_clear; i++) {
        st_sched_clear_value(&s_sched, clear[i]);
    }
    /* Cleared first: the text of a new leg is always a change (it asks for
     * its lead), even when it stores the same bytes as the previous one. A
     * receipt time in the future counts as now. */
    st_sched_clear_text(&s_sched, q);
    const bool ok = put_text(q, text, text_ms < now ? text_ms : now);
    UNLOCK();
    if (s_task) {
        xTaskNotifyGive(s_task);
    }
    return ok ? ESP_OK : ESP_ERR_NO_MEM;
}

esp_err_t st_core_set_dgram_cfg(uint8_t cmd, const st_dgram_cfg_t *cfg)
{
    LOCK();
    const bool ok = st_sched_set_cfg(&s_sched, cmd, cfg, now_ms());
    UNLOCK();
    if (s_task) {
        xTaskNotifyGive(s_task);
    }
    return ok ? ESP_OK : ESP_ERR_INVALID_ARG;
}

esp_err_t st_core_get_dgram_cfg(uint8_t cmd, st_dgram_cfg_t *cfg)
{
    LOCK();
    const bool ok = st_sched_get_cfg(&s_sched, cmd, cfg);
    UNLOCK();
    return ok ? ESP_OK : ESP_ERR_NOT_FOUND;
}

esp_err_t st_core_get_slot(uint8_t cmd, st_slot_t *out)
{
    LOCK();
    const st_slot_t *sl = st_sched_slot(&s_sched, cmd);
    if (sl) {
        *out = *sl;
    }
    UNLOCK();
    return sl ? ESP_OK : ESP_ERR_NOT_FOUND;
}

bool st_core_slot_ready(uint8_t cmd)
{
    LOCK();
    const bool ready = st_sched_has_value(&s_sched, cmd, now_ms());
    UNLOCK();
    return ready;
}

bool st_core_held_by(uint8_t cmd, uint8_t *by)
{
    LOCK();
    const bool held = st_sched_held_by(&s_sched, cmd, now_ms(), by);
    UNLOCK();
    return held;
}

double st_core_planned_rate(void)
{
    LOCK();
    const double r = st_sched_planned_rate(&s_sched);
    UNLOCK();
    return r;
}

esp_err_t st_core_send_once_opts(const uint8_t *b, uint8_t len, st_prio_t prio, const st_core_once_opts_t *opts)
{
    if (!b || !opts || len < 3 || len > ST_MAX_DATAGRAM || len != st_datagram_len(b[1]) || opts->max_age_ms == 0) {
        return ESP_ERR_INVALID_ARG;
    }
    if (!s_task) {
        return ESP_ERR_INVALID_STATE;
    }
    /* Sending stopped right now: refuse instead of queueing a command that
     * would only expire. The task ends a no-echo pause lazily (may_send()),
     * so an elapsed one does not count. */
    LOCK();
    const bool stopped = s_rx_only || s_deaf || s_st.bus_held_low ||
                         (s_st.no_echo_pause && now_ms() < s_no_echo_until_ms);
    UNLOCK();
    if (stopped) {
        return ESP_ERR_INVALID_STATE;
    }
    once_item_t it = {.len = len,
                      .max_retries = opts->max_retries,
                      .expires_us = esp_timer_get_time() + (int64_t)opts->max_age_ms * 1000,
                      .done = opts->done,
                      .done_arg = opts->done_arg};
    memcpy(it.b, b, len);
    if (xQueueSend(prio == ST_PRIO_HIGH ? s_once_hi : s_once_lo, &it, 0) != pdTRUE) {
        LOCK();
        s_st.once_queue_full++;
        UNLOCK();
        return ESP_ERR_NO_MEM;
    }
    xTaskNotifyGive(s_task);
    return ESP_OK;
}

esp_err_t st_core_send_once_ex(const uint8_t *b, uint8_t len, st_prio_t prio, uint32_t max_age_ms)
{
    const st_core_once_opts_t opts = {.max_age_ms = max_age_ms, .max_retries = ST_SCHED_MAX_RETRIES};
    return st_core_send_once_opts(b, len, prio, &opts);
}

esp_err_t st_core_send_once(const uint8_t *b, uint8_t len, st_prio_t prio)
{
    return st_core_send_once_ex(b, len, prio, ST_CORE_ONCE_MAX_AGE_MS);
}

void st_core_pause(bool pause)
{
    s_paused = pause;
    if (s_task) {
        xTaskNotifyGive(s_task);
    }
}

bool st_core_paused(void)
{
    return s_paused;
}

void st_core_set_rx_only(bool rx_only)
{
    if (rx_only != s_rx_only) {
        ESP_LOGW(TAG, "receive only %s: %s", rx_only ? "on" : "off",
                 rx_only ? "nothing is sent on the bus" : "sending allowed");
    }
    s_rx_only = rx_only;
    if (s_task) {
        xTaskNotifyGive(s_task);
    }
}

bool st_core_rx_only(void)
{
    return s_rx_only;
}

void st_core_set_idle(uint32_t idle_us, uint32_t jitter_us)
{
    LOCK();
    s_idle_us = idle_us;
    s_jitter_us = jitter_us;
    UNLOCK();
}

void st_core_get_stats(st_core_stats_t *out)
{
    LOCK();
    *out = s_st;
    out->paused = s_paused;
    out->rx_only = s_rx_only;
    out->deaf = s_deaf;
    const int64_t t = now_ms();
    /* The task ends an elapsed pause lazily (may_send()): report what holds now. */
    out->no_echo_pause = s_st.no_echo_pause && !s_deaf && t < s_no_echo_until_ms;
    out->no_echo_streak = s_no_echo_streak;
    out->no_echo_pause_ms = s_no_echo_pause_ms;
    if (s_rx_any) {
        const int64_t idle_s = (t - s_rx_last_ms) / 1000;
        out->rx_idle_s = idle_s > INT32_MAX ? INT32_MAX : (int32_t)idle_s;
    } else {
        out->rx_idle_s = -1;
    }
    out->tx_state = st_sched_tx_state(s_rx_only, s_st.bus_held_low, s_deaf, out->no_echo_pause, s_paused);
    out->stale_skips = 0;
    out->native_pauses = 0;
    for (uint8_t i = 0; i < s_sched.n_slots; i++) {
        out->stale_skips += s_sched.slot[i].st.stale_skips;
        out->native_pauses += s_sched.slot[i].st.native_pauses;
    }
    out->link = s_link.st;
    UNLOCK();
    st_phy_get_stats(&out->phy);
}

void st_core_reset_stats(void)
{
    LOCK();
    const bool held = s_st.bus_held_low, ne = s_st.no_echo_pause;
    memset(&s_st, 0, sizeof(s_st));
    s_st.bus_held_low = held;
    s_st.no_echo_pause = ne;
    s_st.since_us = esp_timer_get_time();
    st_sched_reset_stats(&s_sched);
    st_link_reset_stats(&s_link);
    memset(s_idle_n, 0, sizeof(s_idle_n));
    memset(s_idle_min, 0, sizeof(s_idle_min));
    memset(s_idle_max, 0, sizeof(s_idle_max));
    UNLOCK();
    st_phy_reset_stats();
}

void st_core_idle_before(uint8_t cmd, uint32_t *count, uint32_t *min_us, uint32_t *max_us)
{
    LOCK();
    if (count) {
        *count = s_idle_n[cmd];
    }
    if (min_us) {
        *min_us = s_idle_min[cmd];
    }
    if (max_us) {
        *max_us = s_idle_max[cmd];
    }
    UNLOCK();
}

esp_err_t st_core_selftest(st_selftest_result_t *out)
{
    if (!s_task || !out) {
        return ESP_ERR_INVALID_STATE;
    }
    if (xTaskGetCurrentTaskHandle() == s_task) {
        return ESP_ERR_INVALID_STATE; /* would deadlock */
    }
    LOCK();
    const bool busy = s_selftest_req != NULL;
    if (!busy) {
        s_selftest_req = out;
    }
    UNLOCK();
    if (busy) {
        return ESP_ERR_INVALID_STATE; /* another self-test is running */
    }
    xTaskNotifyGive(s_task);
    xSemaphoreTake(s_selftest_done, portMAX_DELAY);
    return ESP_OK;
}
