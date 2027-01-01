/*
 * SPDX-FileCopyrightText: 2026 Marcel Verpaalen
 * SPDX-License-Identifier: Apache-2.0
 */
/* Host unit tests for the SeaTalk 1 scheduler logic. */
#include <math.h>
#include <stdbool.h>
#include <stdint.h>
#include <string.h>

#include "st_sched.h"
#include "test_util.h"

#define CHECK_NEAR(a, b, eps)                                                    \
    do {                                                                         \
        const double va_ = (double)(a);                                          \
        const double vb_ = (double)(b);                                          \
        if (!(fabs(va_ - vb_) <= (double)(eps))) {                               \
            printf("%s:%d: CHECK_NEAR failed: %s ~ %s\n    expected %.9g, actual %.9g (eps %g)\n", \
                   __FILE__, __LINE__, #a, #b, vb_, va_, (double)(eps));         \
            g_failures++;                                                        \
        }                                                                        \
    } while (0)

#define MAX_LOG 4096

typedef struct {
    int64_t t[MAX_LOG];
    uint8_t cmd[MAX_LOG];
    int n;
} send_log_t;

static send_log_t g_log;

static void set_all_values(st_sched_t *s, int64_t t)
{
    st_sched_set_value(s, ST_Q_DEPTH_BELOW_TRANSDUCER, 5.0, t);
    st_sched_set_value(s, ST_Q_WIND_ANGLE_APPARENT, 0.5, t);
    st_sched_set_value(s, ST_Q_WIND_SPEED_APPARENT, 5.0, t);
    st_sched_set_value(s, ST_Q_SPEED_THROUGH_WATER, 3.0, t);
    st_sched_set_value(s, ST_Q_TRIP_LOG, 1000.0, t);
    st_sched_set_value(s, ST_Q_TOTAL_LOG, 50000.0, t);
    st_sched_set_value(s, ST_Q_WATER_TEMPERATURE, 290.0, t);
    st_sched_set_value(s, ST_Q_SPEED_OVER_GROUND, 3.0, t);
    st_sched_set_value(s, ST_Q_COURSE_OVER_GROUND_MAGNETIC, 1.0, t);
    st_sched_set_value(s, ST_Q_HEADING_MAGNETIC, 2.0, t);
    st_sched_set_value(s, ST_Q_RUDDER_ANGLE, 0.1, t);
    st_sched_set_value(s, ST_Q_LATITUDE, 52.0, t);
    st_sched_set_value(s, ST_Q_LONGITUDE, 4.5, t);
    st_sched_set_value(s, ST_Q_TIME, 1765280000.0, t); /* unix seconds */
    st_sched_set_value(s, ST_Q_DATE, 1765280000.0, t);
    st_sched_set_value(s, ST_Q_MAGNETIC_VARIATION, 0.02, t);
    st_sched_set_value(s, ST_Q_CROSS_TRACK_ERROR, -100.0, t);
    st_sched_set_value(s, ST_Q_WAYPOINT_BEARING_MAGNETIC, 1.0, t);
    st_sched_set_value(s, ST_Q_WAYPOINT_DISTANCE, 2000.0, t);
    st_sched_set_text(s, ST_Q_WAYPOINT_NAME, "WP1", t); /* the same name: refreshed, not changed */
}

/* Run t in [t0, t1) in 1 ms steps; every returned datagram is logged and
 * completed with OK. refresh: re-set all values every ms. Also checks that
 * a slot is never returned twice in one ms. */
static void sim(st_sched_t *s, int64_t t0, int64_t t1, bool refresh)
{
    int64_t t;
    g_log.n = 0;
    for (t = t0; t < t1; t++) {
        uint8_t last[ST_SCHED_MAX_SLOTS];
        int nlast = 0;
        if (refresh) set_all_values(s, t);
        for (;;) {
            uint8_t buf[24], cmd = 0;
            uint8_t len = st_sched_next(s, t, buf, &cmd, NULL);
            int i;
            if (len == 0) break;
            for (i = 0; i < nlast; i++) CHECK(last[i] != cmd);
            if (nlast < ST_SCHED_MAX_SLOTS) last[nlast++] = cmd;
            if (g_log.n < MAX_LOG) {
                g_log.t[g_log.n] = t;
                g_log.cmd[g_log.n] = cmd;
                g_log.n++;
            }
            st_sched_done(s, cmd, ST_TX_OK, t);
            if (nlast >= ST_SCHED_MAX_SLOTS) break;
        }
    }
}

static int log_count(uint8_t cmd, int64_t from, int64_t to)
{
    int i, c = 0;
    for (i = 0; i < g_log.n; i++) {
        if (g_log.cmd[i] == cmd && g_log.t[i] >= from && g_log.t[i] < to) c++;
    }
    return c;
}

/* Everything OFF except 'cmd' (keeps its default config). */
static void isolate(st_sched_t *s, uint8_t cmd)
{
    uint8_t i;
    for (i = 0; i < s->n_slots; i++) {
        if (s->slot[i].cmd != cmd) {
            st_dgram_cfg_t c = s->slot[i].cfg;
            c.mode = ST_MODE_OFF;
            CHECK(st_sched_set_cfg(s, s->slot[i].cmd, &c, 0));
        }
    }
}

static void test_init(void)
{
    st_sched_t s;
    uint8_t n = 0;
    const st_dgram_info_t *tab = st_codec_table(&n);
    uint8_t i;
    st_sched_init(&s, 0);
    CHECK_EQ_INT(s.n_slots, n);
    for (i = 0; i < n; i++) {
        CHECK_EQ_INT(s.slot[i].cmd, tab[i].cmd);
        CHECK_EQ_INT(s.slot[i].cfg.mode, ST_MODE_AUTO);
        CHECK_EQ_INT(s.slot[i].cfg.period_ms, tab[i].default_period_ms);
        CHECK_EQ_INT(s.slot[i].cfg.stale_ms, ST_SCHED_DEFAULT_STALE_MS);
        CHECK(s.slot[i].native_seen_ms == INT64_MIN);
    }
    CHECK_EQ_INT(st_sched_slot(&s, 0x00)->cfg.period_ms, 1000);
    CHECK_EQ_INT(st_sched_slot(&s, 0x10)->cfg.period_ms, 500);
    CHECK_EQ_INT(st_sched_slot(&s, 0x25)->cfg.period_ms, 5000);
    CHECK_EQ_INT(st_sched_slot(&s, 0x21)->cfg.period_ms, 5000);
    CHECK_EQ_INT(st_sched_slot(&s, 0x50)->cfg.period_ms, 1000);
    CHECK_EQ_INT(st_sched_slot(&s, 0x85)->cfg.period_ms, 1000);
    CHECK_EQ_INT(st_sched_slot(&s, 0x30)->cfg.period_ms, 0); /* never periodic */
    CHECK_EQ_INT(st_sched_slot(&s, 0x25)->prio, ST_PRIO_LOW);
    CHECK_EQ_INT(st_sched_slot(&s, 0x27)->prio, ST_PRIO_LOW);
    CHECK_EQ_INT(st_sched_slot(&s, 0x00)->prio, ST_PRIO_NORMAL);
    CHECK(st_sched_slot(&s, 0x77) == NULL);
    CHECK_NEAR(st_sched_planned_rate(&s), 16.1, 1e-9);
}

static void test_nothing_due_early_and_rates(void)
{
    st_sched_t s;
    uint8_t buf[24], cmd;
    uint8_t i;
    int total = 0;
    st_sched_init(&s, 0);
    set_all_values(&s, 0);
    CHECK_EQ_INT(st_sched_next(&s, 0, buf, &cmd, NULL), 0);
    CHECK_EQ_INT(st_sched_next(&s, 20, buf, &cmd, NULL), 0);

    sim(&s, 0, 60000, true);
    for (i = 0; i < s.n_slots; i++) {
        uint32_t p = s.slot[i].cfg.period_ms;
        int c = log_count(s.slot[i].cmd, 0, 60000);
        total += c;
        if (p) {
            int expect = (int)(60000 / p);
            CHECK(c >= expect - 1 && c <= expect + 1);
            CHECK_EQ_INT(s.slot[i].st.sent, c);
        } else {
            CHECK_EQ_INT(c, 0);
        }
    }
    CHECK(fabs((double)total - 16.1 * 60.0) <= 20.0);
    CHECK_EQ_INT(g_log.n, total);
}

static void test_priority(void)
{
    st_sched_t s;
    uint8_t buf[24], cmd = 0;
    st_sched_init(&s, 0);
    set_all_values(&s, 100);
    isolate(&s, 0x00);
    /* NORMAL (0x00) vs LOW (0x27), LOW is due earlier */
    {
        st_dgram_cfg_t c = *(&st_sched_slot(&s, 0x27)->cfg);
        c.mode = ST_MODE_AUTO;
        CHECK(st_sched_set_cfg(&s, 0x27, &c, 0));
    }
    ((st_slot_t *)st_sched_slot(&s, 0x00))->due_ms = 100;
    ((st_slot_t *)st_sched_slot(&s, 0x27))->due_ms = 50;
    CHECK(st_sched_next(&s, 100, buf, &cmd, NULL) > 0);
    CHECK_EQ_INT(cmd, 0x00);
    st_sched_done(&s, cmd, ST_TX_OK, 100);
    CHECK(st_sched_next(&s, 100, buf, &cmd, NULL) > 0);
    CHECK_EQ_INT(cmd, 0x27);
    st_sched_done(&s, cmd, ST_TX_OK, 100);
    CHECK_EQ_INT(st_sched_next(&s, 100, buf, &cmd, NULL), 0);

    /* equal priority: earlier due first */
    {
        st_dgram_cfg_t c = st_sched_slot(&s, 0x10)->cfg;
        c.mode = ST_MODE_AUTO;
        CHECK(st_sched_set_cfg(&s, 0x10, &c, 0));
    }
    ((st_slot_t *)st_sched_slot(&s, 0x00))->due_ms = 200;
    ((st_slot_t *)st_sched_slot(&s, 0x10))->due_ms = 150;
    set_all_values(&s, 300);
    CHECK(st_sched_next(&s, 300, buf, &cmd, NULL) > 0);
    CHECK_EQ_INT(cmd, 0x10);
    st_sched_done(&s, cmd, ST_TX_OK, 300);
    CHECK(st_sched_next(&s, 300, buf, &cmd, NULL) > 0);
    CHECK_EQ_INT(cmd, 0x00);
}

static void test_stale(void)
{
    st_sched_t s;
    int64_t t;
    int sent_before;
    st_sched_init(&s, 0);
    isolate(&s, 0x00);
    st_sched_set_value(&s, ST_Q_DEPTH_BELOW_TRANSDUCER, 4.0, 0);

    sim(&s, 0, 5001, false);
    CHECK_EQ_INT(log_count(0x00, 0, 5001), 5);
    CHECK_EQ_INT(st_sched_slot(&s, 0x00)->st.stale_skips, 0);

    sim(&s, 5001, 9000, false);
    CHECK_EQ_INT(g_log.n, 0);
    CHECK(st_sched_slot(&s, 0x00)->st.stale_skips >= 3);

    st_sched_set_value(&s, ST_Q_DEPTH_BELOW_TRANSDUCER, 4.0, 9000);
    sent_before = (int)st_sched_slot(&s, 0x00)->st.sent;
    for (t = 9000; t < 10000; t++) {
        uint8_t buf[24], cmd;
        if (st_sched_next(&s, t, buf, &cmd, NULL)) st_sched_done(&s, cmd, ST_TX_OK, t);
    }
    CHECK_EQ_INT(st_sched_slot(&s, 0x00)->st.sent, sent_before + 1);

    /* missing value: never sent */
    st_sched_init(&s, 0);
    isolate(&s, 0x00);
    sim(&s, 0, 4000, false);
    CHECK_EQ_INT(g_log.n, 0);
    CHECK_EQ_INT(st_sched_slot(&s, 0x00)->st.stale_skips, 4);

    /* 25 needs both total and trip */
    st_sched_init(&s, 0);
    isolate(&s, 0x25);
    st_sched_set_value(&s, ST_Q_TOTAL_LOG, 1000.0, 0);
    sim(&s, 0, 4000, false);
    CHECK_EQ_INT(g_log.n, 0);
    CHECK(st_sched_slot(&s, 0x25)->st.stale_skips >= 1);
    st_sched_set_value(&s, ST_Q_TRIP_LOG, 10.0, 4000);
    st_sched_set_value(&s, ST_Q_TOTAL_LOG, 1000.0, 4000);
    sim(&s, 4000, 12000, false);
    CHECK(log_count(0x25, 4000, 12000) >= 1);
}

static void test_native_hold(void)
{
    st_sched_t s;
    const st_slot_t *d;
    st_dgram_cfg_t c;
    st_sched_init(&s, 0);
    isolate(&s, 0x00);
    d = st_sched_slot(&s, 0x00);

    sim(&s, 0, 3000, true);
    CHECK(log_count(0x00, 0, 3000) >= 2);
    CHECK(st_sched_on_foreign(&s, 0x00, true, 3000));
    CHECK(st_sched_native_active(&s, 0x00, 3000));
    CHECK(st_sched_native_active(&s, 0x00, 12999));
    CHECK(!st_sched_native_active(&s, 0x00, 13000));
    sim(&s, 3000, 8000, true);
    CHECK_EQ_INT(g_log.n, 0);
    CHECK(d->st.native_pauses > 0);
    /* a new foreign datagram extends the hold */
    CHECK(st_sched_on_foreign(&s, 0x00, true, 8000));
    sim(&s, 8000, 18000, true);
    CHECK_EQ_INT(g_log.n, 0);
    sim(&s, 18000, 21000, true);
    CHECK(g_log.n >= 2);
    CHECK_EQ_INT(d->st.rx_foreign, 2);

    /* BOTH ignores foreign datagrams */
    c = d->cfg;
    c.mode = ST_MODE_BOTH;
    CHECK(st_sched_set_cfg(&s, 0x00, &c, 21000));
    CHECK(st_sched_on_foreign(&s, 0x00, true, 21000));
    sim(&s, 21000, 24000, true);
    CHECK(g_log.n >= 2);

    /* TO_SK never sends, forwards */
    c.mode = ST_MODE_TO_SK;
    CHECK(st_sched_set_cfg(&s, 0x00, &c, 24000));
    CHECK(st_sched_on_foreign(&s, 0x00, true, 24000));
    sim(&s, 24000, 30000, true);
    CHECK_EQ_INT(g_log.n, 0);

    /* OFF never sends, no forward */
    c.mode = ST_MODE_OFF;
    CHECK(st_sched_set_cfg(&s, 0x00, &c, 30000));
    CHECK(!st_sched_on_foreign(&s, 0x00, true, 30000));
    sim(&s, 30000, 34000, true);
    CHECK_EQ_INT(g_log.n, 0);

    /* TO_BUS: not forwarded */
    c.mode = ST_MODE_TO_BUS;
    CHECK(st_sched_set_cfg(&s, 0x00, &c, 34000));
    CHECK(!st_sched_on_foreign(&s, 0x00, true, 34000));

    /* unknown type */
    CHECK(!st_sched_on_foreign(&s, 0x77, true, 34000));
}

/* Issue #92: an instrument sends the boat speed only as 20, once a second.
 * The bridge must not add the same speed as 26. */
static void test_native_holds_same_quantity(void)
{
    st_sched_t s;
    int64_t sec;
    int n20 = 0, n26 = 0;
    st_sched_init(&s, 0);
    for (sec = 0; sec < 60; sec++) {
        CHECK(st_sched_on_foreign(&s, 0x20, true, sec * 1000));
        sim(&s, sec * 1000, (sec + 1) * 1000, true);
        n20 += log_count(0x20, 0, 60000);
        n26 += log_count(0x26, 0, 60000);
    }
    CHECK_EQ_INT(n20, 0);
    CHECK_EQ_INT(n26, 0);
}

/* The pairs where a type T another device sends also holds type X (besides
 * X itself). Nothing else, whatever rows the codec table gains. */
static const uint8_t k_holds[][2] = {
    {0x20, 0x26}, {0x26, 0x20}, {0x23, 0x27}, {0x27, 0x23}, {0x21, 0x25},
    {0x25, 0x21}, {0x22, 0x25}, {0x25, 0x22}, {0x89, 0x9C},
};

static bool expect_holds(uint8_t t, uint8_t x)
{
    size_t i;
    for (i = 0; i < sizeof k_holds / sizeof k_holds[0]; i++) {
        if (k_holds[i][0] == t && k_holds[i][1] == x) return true;
    }
    return false;
}

static void test_hold_matrix(void)
{
    uint8_t n = 0, i, k;
    const st_dgram_info_t *tab = st_codec_table(&n);
    for (i = 0; i < n; i++) { /* T: what the other device sends */
        st_sched_t s;
        st_sched_init(&s, 0);
        CHECK(st_sched_on_foreign(&s, tab[i].cmd, true, 0));
        for (k = 0; k < n; k++) { /* X: what the bridge would send */
            const uint8_t t = tab[i].cmd, x = tab[k].cmd;
            const bool want = st_sched_slot(&s, x)->cfg.period_ms > 0 && tab[k].can_encode &&
                              (t == x || expect_holds(t, x));
            uint8_t by = 0xEE;
            const bool held = st_sched_held_by(&s, x, 0, &by);
            if (held != want) printf("    T=%02X X=%02X: held %d, expected %d\n", t, x, held, want);
            CHECK_EQ_INT(held, want);
            CHECK_EQ_INT(by, want ? t : 0xEE); /* untouched when not held */
        }
        st_sched_init(&s, 0);
        CHECK(st_sched_on_foreign(&s, tab[i].cmd, false, 0));
        for (k = 0; k < n; k++) { /* without a value: nothing but itself */
            const bool want = tab[k].cmd == tab[i].cmd && tab[k].can_encode;
            CHECK_EQ_INT(st_sched_held_by(&s, tab[k].cmd, 0, NULL), want);
        }
    }
}

static void test_held_by(void)
{
    st_sched_t s;
    st_dgram_cfg_t c;
    uint8_t by = 0xEE;
    st_sched_init(&s, 0);
    CHECK(!st_sched_held_by(&s, 0x26, 0, &by));

    /* release exactly at 10 s; a new datagram extends the hold */
    st_sched_on_foreign(&s, 0x20, true, 1000);
    CHECK(st_sched_held_by(&s, 0x26, 10999, &by));
    CHECK_EQ_INT(by, 0x20);
    CHECK(!st_sched_held_by(&s, 0x26, 11000, NULL));
    st_sched_on_foreign(&s, 0x20, true, 5000);
    CHECK(st_sched_held_by(&s, 0x26, 14999, NULL));
    CHECK(!st_sched_held_by(&s, 0x26, 15000, NULL));
    CHECK(!st_sched_native_active(&s, 0x26, 5000)); /* 26 itself was not heard */

    /* the type itself first, else the first in table order */
    st_sched_on_foreign(&s, 0x22, true, 5000);
    st_sched_on_foreign(&s, 0x21, true, 5000);
    CHECK(st_sched_held_by(&s, 0x25, 5000, &by));
    CHECK_EQ_INT(by, 0x21);
    st_sched_on_foreign(&s, 0x25, true, 5000);
    CHECK(st_sched_held_by(&s, 0x25, 5000, &by));
    CHECK_EQ_INT(by, 0x25);

    /* the holder's own mode and period do not matter */
    st_sched_init(&s, 0);
    c = st_sched_slot(&s, 0x20)->cfg;
    c.mode = ST_MODE_OFF;
    c.period_ms = 0;
    CHECK(st_sched_set_cfg(&s, 0x20, &c, 0));
    st_sched_on_foreign(&s, 0x20, true, 0);
    CHECK(st_sched_held_by(&s, 0x26, 0, &by));
    CHECK_EQ_INT(by, 0x20);
    CHECK(!st_sched_held_by(&s, 0x20, 0, NULL)); /* off: nothing to hold */

    /* only auto with a period is held */
    c = st_sched_slot(&s, 0x26)->cfg;
    c.mode = ST_MODE_BOTH;
    CHECK(st_sched_set_cfg(&s, 0x26, &c, 0));
    CHECK(!st_sched_held_by(&s, 0x26, 0, NULL));
    c.mode = ST_MODE_TO_BUS;
    CHECK(st_sched_set_cfg(&s, 0x26, &c, 0));
    CHECK(!st_sched_held_by(&s, 0x26, 0, NULL));
    c.mode = ST_MODE_TO_SK;
    CHECK(st_sched_set_cfg(&s, 0x26, &c, 0));
    CHECK(!st_sched_held_by(&s, 0x26, 0, NULL));
    c.mode = ST_MODE_AUTO;
    c.period_ms = 0;
    CHECK(st_sched_set_cfg(&s, 0x26, &c, 0));
    CHECK(!st_sched_held_by(&s, 0x26, 0, NULL));

    /* 84 and 95 (receive only) hold neither 89 nor 9C, and are never held */
    st_sched_init(&s, 0);
    st_sched_on_foreign(&s, 0x84, true, 0);
    st_sched_on_foreign(&s, 0x95, true, 0);
    CHECK(!st_sched_held_by(&s, 0x89, 0, NULL));
    CHECK(!st_sched_held_by(&s, 0x9C, 0, NULL));
    CHECK(!st_sched_held_by(&s, 0x84, 0, NULL));
    CHECK(!st_sched_held_by(&s, 0x77, 0, NULL));

    /* 00 is a type: by = 0 is not "none" */
    st_sched_on_foreign(&s, 0x00, true, 0);
    by = 0xEE;
    CHECK(st_sched_held_by(&s, 0x00, 0, &by));
    CHECK_EQ_INT(by, 0x00);
}

/* One foreign datagram as st_core reports it: decoded first. */
static void hear(st_sched_t *s, const uint8_t *b, uint8_t len, int64_t now_ms)
{
    st_decoded_t dec;
    CHECK_EQ_INT(st_codec_decode(b, len, &dec), ST_DEC_OK);
    st_sched_on_foreign(s, b[0], dec.n > 0, now_ms);
}

/* A datagram that carries no value (26 with an invalid speed, 23 with a
 * defective sensor) holds its own type, not the other type with that value. */
static void test_hold_needs_a_value(void)
{
    static const uint8_t f26_none[] = {0x26, 0x04, 0x39, 0x00, 0x39, 0x00, 0x00};
    static const uint8_t f26_value[] = {0x26, 0x04, 0x64, 0x00, 0x00, 0x00, 0x40};
    static const uint8_t f23_none[] = {0x23, 0x41, 0x13, 0x41};
    static const struct {
        const uint8_t *b;
        uint8_t len, other;
    } none[] = {{f26_none, sizeof f26_none, 0x20}, {f23_none, sizeof f23_none, 0x27}};
    st_sched_t s;
    size_t i;
    for (i = 0; i < sizeof none / sizeof none[0]; i++) {
        st_sched_init(&s, 0);
        hear(&s, none[i].b, none[i].len, 0);
        CHECK(!st_sched_held_by(&s, none[i].other, 0, NULL));
        CHECK(st_sched_held_by(&s, none[i].b[0], 0, NULL));
        CHECK(st_sched_native_active(&s, none[i].b[0], 0));
    }

    st_sched_init(&s, 0);
    hear(&s, f26_value, sizeof f26_value, 1000);
    CHECK(st_sched_held_by(&s, 0x20, 1000, NULL));
    /* then only frames without a value: the 20 is free 10 s after the last value */
    hear(&s, f26_none, sizeof f26_none, 5000);
    hear(&s, f26_none, sizeof f26_none, 10000);
    CHECK(st_sched_held_by(&s, 0x20, 10999, NULL));
    CHECK(!st_sched_held_by(&s, 0x20, 11000, NULL));
    CHECK(st_sched_held_by(&s, 0x26, 19999, NULL));
    CHECK(!st_sched_held_by(&s, 0x26, 20000, NULL));
}

/* A datagram given up because its slot is held or has no value takes its
 * retries with it: the next one gets the full number. */
static void test_retries_reset_when_skipped(void)
{
    int stale;
    for (stale = 0; stale < 2; stale++) {
        st_sched_t s;
        uint8_t buf[ST_SCHED_ENCODE_MAX], cmd = 0;
        const st_slot_t *d;
        int64_t t;
        int i;
        st_sched_init(&s, 0);
        isolate(&s, 0x00);
        d = st_sched_slot(&s, 0x00);
        t = d->due_ms;
        set_all_values(&s, t);
        for (i = 0; i < ST_SCHED_MAX_RETRIES; i++) {
            CHECK(st_sched_next(&s, t, buf, &cmd, NULL) > 0);
            st_sched_done(&s, 0x00, ST_TX_COLLISION, t);
        }
        CHECK_EQ_INT(st_sched_retries(&s, 0x00), ST_SCHED_MAX_RETRIES);

        if (stale) {
            st_sched_clear_value(&s, ST_Q_DEPTH_BELOW_TRANSDUCER);
        } else {
            st_sched_on_foreign(&s, 0x00, true, t);
        }
        CHECK_EQ_INT(st_sched_next(&s, t, buf, &cmd, NULL), 0);
        CHECK_EQ_INT(st_sched_retries(&s, 0x00), 0);

        t += ST_SCHED_NATIVE_HOLD_MS;
        set_all_values(&s, t);
        CHECK(st_sched_next(&s, t, buf, &cmd, NULL) > 0);
        CHECK_EQ_INT(st_sched_retries(&s, 0x00), 0);
        st_sched_done(&s, 0x00, ST_TX_COLLISION, t);
        CHECK_EQ_INT(d->st.dropped, 0);
        CHECK_EQ_INT(st_sched_retries(&s, 0x00), 1);
    }
}

/* 'both' and 'to_bus' keep sending whatever another device sends. */
static void test_other_modes_not_held(void)
{
    const st_mode_t modes[] = {ST_MODE_BOTH, ST_MODE_TO_BUS};
    size_t m;
    for (m = 0; m < 2; m++) {
        st_sched_t s;
        st_dgram_cfg_t c;
        int64_t sec;
        int n26 = 0;
        st_sched_init(&s, 0);
        c = st_sched_slot(&s, 0x26)->cfg;
        c.mode = modes[m];
        CHECK(st_sched_set_cfg(&s, 0x26, &c, 0));
        for (sec = 0; sec < 20; sec++) {
            st_sched_on_foreign(&s, 0x20, true, sec * 1000);
            sim(&s, sec * 1000, (sec + 1) * 1000, true);
            n26 += log_count(0x26, 0, 60000);
        }
        CHECK_EQ_INT(n26, 10);
    }
}

/* A 20 waiting for a quiet bus hears another bridge's 26: sending it anyway
 * would make each hold the other. */
static void test_recheck_same_quantity(void)
{
    st_sched_t s;
    uint8_t buf[ST_SCHED_ENCODE_MAX], copy[ST_SCHED_ENCODE_MAX], cmd = 0, len;
    const st_slot_t *d;
    int64_t due;
    st_sched_init(&s, 0);
    isolate(&s, 0x20);
    d = st_sched_slot(&s, 0x20);
    due = d->due_ms;
    set_all_values(&s, due);
    len = st_sched_next(&s, due, buf, &cmd, NULL);
    CHECK(len > 0);
    CHECK_EQ_INT(cmd, 0x20);

    /* not held: len and out untouched */
    memset(buf, 0x5A, sizeof buf);
    memcpy(copy, buf, sizeof buf);
    CHECK_EQ_INT(st_sched_recheck(&s, 0x20, due + 30, buf, len), len);
    CHECK(memcmp(buf, copy, sizeof buf) == 0);

    st_sched_on_foreign(&s, 0x26, true, due + 10);
    CHECK_EQ_INT(st_sched_recheck(&s, 0x20, due + 30, buf, len), 0);
    CHECK_EQ_INT(d->due_ms, due); /* still due */
    CHECK_EQ_INT(d->st.sent, 0);
    CHECK_EQ_INT(d->st.dropped, 0);
    CHECK_EQ_INT(d->st.native_pauses, 0);
    CHECK_EQ_INT(st_sched_next(&s, due + 30, buf, &cmd, NULL), 0);
    CHECK_EQ_INT(d->st.native_pauses, 1);
}

/* ---- two bridges in auto on one bus ---- */

typedef struct {
    st_sched_t s;
    int64_t start_ms, stop_ms; /* runs in [start_ms, stop_ms) */
    int64_t next_due;
    int64_t send_at; /* waiting for a quiet bus until then */
    uint8_t cmd, len; /* len 0 = nothing waiting */
    uint8_t buf[ST_SCHED_ENCODE_MAX];
    uint32_t rnd;
    int refused; /* frames st_sched_recheck() stopped */
    bool stw_only; /* only 20 and 26 on */
    int64_t phase_ms; /* the schedule starts this long after start_ms (st_core) */
    uint32_t seed; /* of the quiet-bus wait jitter */
} bridge_t;

typedef struct {
    int count[2][256]; /* sends per bridge and cmd in the counted window */
    int64_t last[2][256]; /* last send, -1 = never */
    int64_t first_after[2][256]; /* first send at or after the other stopped */
} bus_t;

/* Run both bridges to end_ms on one bus, all values fresh. A bridge picks a
 * frame, waits 30..39 ms for a quiet bus, rechecks it (core drains RX first)
 * and sends; the other bridge then has it. */
static void two_bridges(bridge_t b[2], bus_t *bus, int64_t count_from, int64_t end_ms)
{
    int64_t t;
    int k, c;
    memset(bus, 0, sizeof *bus);
    for (k = 0; k < 2; k++) {
        for (c = 0; c < 256; c++) bus->last[k][c] = bus->first_after[k][c] = -1;
        st_sched_init(&b[k].s, b[k].start_ms + b[k].phase_ms);
        b[k].next_due = b[k].start_ms;
        b[k].len = 0;
        b[k].rnd = 12345u + (uint32_t)k + b[k].seed * 2654435761u;
        b[k].refused = 0;
        for (c = 0; b[k].stw_only && c < b[k].s.n_slots; c++) {
            st_slot_t *sl = &b[k].s.slot[c];
            if (sl->cmd != 0x20 && sl->cmd != 0x26) sl->cfg.mode = ST_MODE_OFF;
        }
    }
    for (t = 0; t < end_ms; t++) {
        for (k = 0; k < 2; k++) {
            bridge_t *me = &b[k], *other = &b[1 - k];
            if (t < me->start_ms || t >= me->stop_ms) continue;
            if ((t - me->start_ms) % 1000 == 0) set_all_values(&me->s, t);
            if (!me->len) {
                if (t < me->next_due) continue;
                me->len = st_sched_next(&me->s, t, me->buf, &me->cmd, &me->next_due);
                if (!me->len) continue;
                me->rnd = me->rnd * 1103515245u + 12345u;
                me->send_at = t + 30 + (int64_t)((me->rnd >> 16) % 10u);
            }
            if (t < me->send_at) continue;
            if (st_sched_recheck(&me->s, me->cmd, t, me->buf, me->len) == 0) {
                me->refused++;
            } else {
                st_sched_done(&me->s, me->cmd, ST_TX_OK, t);
                if (t >= other->start_ms && t < other->stop_ms) st_sched_on_foreign(&other->s, me->cmd, true, t);
                if (t >= count_from) bus->count[k][me->cmd]++;
                bus->last[k][me->cmd] = t;
                if (t >= other->stop_ms && bus->first_after[k][me->cmd] < 0) bus->first_after[k][me->cmd] = t;
            }
            me->len = 0;
            me->next_due = t;
        }
    }
}

/* The bridge that alone sends cmd in the counted window, at its full rate:
 * 0 or 1; -1 = neither sends it; -2 = both do, or one only now and then. */
static int sender(const bus_t *bus, uint8_t cmd, uint32_t period_ms, int64_t window_ms)
{
    const int a = bus->count[0][cmd], b = bus->count[1][cmd];
    const int full = (int)(window_ms / period_ms);
    if (a == 0 && b == 0) return -1;
    if (a && b) return -2;
    return (a + b >= full - 2 && a + b <= full + 1) ? (a ? 0 : 1) : -2;
}
#define SETTLE_MS 30000
#define WINDOW_MS 60000

/* Every type has one sender and keeps it. 25 is left out: the callers say. */
static void check_one_sender_each(const bus_t *bus)
{
    uint8_t n = 0, i;
    const st_dgram_info_t *tab = st_codec_table(&n);
    for (i = 0; i < n; i++) {
        const uint8_t cmd = tab[i].cmd;
        int w;
        if (!tab[i].can_encode || cmd == 0x25) continue;
        w = sender(bus, cmd, tab[i].default_period_ms, WINDOW_MS);
        if (w < 0) printf("    %02X: sends %d / %d\n", cmd, bus->count[0][cmd], bus->count[1][cmd]);
        CHECK(w >= 0);
    }
    /* one bridge has both types of a pair; the 89's bridge has the 9C too */
    CHECK_EQ_INT(sender(bus, 0x20, 1000, WINDOW_MS), sender(bus, 0x26, 2000, WINDOW_MS));
    CHECK_EQ_INT(sender(bus, 0x23, 5000, WINDOW_MS), sender(bus, 0x27, 5000, WINDOW_MS));
    CHECK_EQ_INT(sender(bus, 0x89, 1000, WINDOW_MS), sender(bus, 0x9C, 1000, WINDOW_MS));
}

static void run_pair(bridge_t b[2], bus_t *bus, int64_t offset_ms)
{
    b[0].start_ms = 0;
    b[1].start_ms = offset_ms;
    b[0].stop_ms = b[1].stop_ms = INT64_MAX;
    two_bridges(b, bus, offset_ms + SETTLE_MS, offset_ms + SETTLE_MS + WINDOW_MS);
}

static bridge_t g_bridge[2];
static bus_t g_bus;

static void test_two_bridges(void)
{
    static const int64_t offsets[] = {0, 30, 111, 389, 650, 999, 1000, 2500, 4321, 5650, 7777, 12345};
    size_t i;
    for (i = 0; i < sizeof offsets / sizeof offsets[0]; i++) {
        const int before = g_failures;
        run_pair(g_bridge, &g_bus, offsets[i]);
        check_one_sender_each(&g_bus);
        CHECK(sender(&g_bus, 0x25, 5000, WINDOW_MS) >= 0);
        if (g_failures != before) printf("    at offset %d ms\n", (int)offsets[i]);
    }
}

/* The first 26 of one bridge and the first 20 of the other are due together,
 * neither has heard the other: the recheck stops the second one. */
static void test_two_bridges_same_wait(void)
{
    st_sched_t s;
    st_sched_init(&s, 0);
    g_bridge[0].stw_only = g_bridge[1].stw_only = true;
    run_pair(g_bridge, &g_bus, st_sched_slot(&s, 0x26)->due_ms - st_sched_slot(&s, 0x20)->due_ms);
    g_bridge[0].stw_only = g_bridge[1].stw_only = false;
    CHECK_EQ_INT(g_bridge[0].refused + g_bridge[1].refused, 1);
    CHECK(sender(&g_bus, 0x20, 1000, WINDOW_MS) >= 0);
    CHECK_EQ_INT(sender(&g_bus, 0x20, 1000, WINDOW_MS), sender(&g_bus, 0x26, 2000, WINDOW_MS));
}

/* Known limit: 21 and 22 don't hold each other. When the two schedules run in
 * step (to some ms, modulo their 5 s period), the wait jitter can give one
 * bridge the 21 and the other the 22; then each holds the other's 25. Both
 * logs are still on the bus, in 21 and 22. st_core starts each schedule at a
 * random phase, so this is rare (test_two_bridges_random_phase). */
static void test_two_bridges_log_split(void)
{
    int w21, w22;
    run_pair(g_bridge, &g_bus, 5000);
    check_one_sender_each(&g_bus);
    w21 = sender(&g_bus, 0x21, 5000, WINDOW_MS);
    w22 = sender(&g_bus, 0x22, 5000, WINDOW_MS);
    CHECK(w21 >= 0 && w22 >= 0 && w21 != w22);
    CHECK_EQ_INT(sender(&g_bus, 0x25, 5000, WINDOW_MS), -1);
}

/* Both powered up together, each schedule at a random phase of 0-5 s as
 * st_core starts it, with varying wait jitter. The 21/22 split happened in 17
 * of 20000 runs (under 0.1 %; in step, about half); the bound here is 1 %.
 * Everything else always has one sender. */
static void test_two_bridges_random_phase(void)
{
    const int runs = 1000;
    uint32_t rnd = 1;
    int i, split = 0;
    for (i = 0; i < runs; i++) {
        const int before = g_failures;
        int k;
        for (k = 0; k < 2; k++) {
            rnd = rnd * 1103515245u + 12345u;
            g_bridge[k].phase_ms = (int64_t)((rnd >> 16) % 5001u);
            g_bridge[k].seed = (uint32_t)i + 1u;
        }
        run_pair(g_bridge, &g_bus, 0);
        check_one_sender_each(&g_bus);
        if (sender(&g_bus, 0x25, 5000, WINDOW_MS) < 0) {
            split++;
            CHECK(sender(&g_bus, 0x21, 5000, WINDOW_MS) != sender(&g_bus, 0x22, 5000, WINDOW_MS));
        }
        if (g_failures != before) {
            printf("    at run %d\n", i);
            break;
        }
    }
    for (i = 0; i < 2; i++) {
        g_bridge[i].phase_ms = 0;
        g_bridge[i].seed = 0;
    }
    CHECK(split <= runs / 100);
}

/* The sending bridge stops: the other takes over 10 s after its last datagram. */
static void test_two_bridges_takeover(void)
{
    static const int64_t offsets[] = {30, 650, 2500};
    const int64_t stop = 60000;
    uint8_t n = 0, i;
    const st_dgram_info_t *tab = st_codec_table(&n);
    size_t o;
    for (o = 0; o < sizeof offsets / sizeof offsets[0]; o++) {
        int gone;
        run_pair(g_bridge, &g_bus, offsets[o]);
        gone = sender(&g_bus, 0x20, 1000, WINDOW_MS);
        CHECK(gone >= 0);
        if (gone < 0) continue;
        g_bridge[gone].stop_ms = stop;
        two_bridges(g_bridge, &g_bus, stop, stop + 30000);
        for (i = 0; i < n; i++) {
            const uint8_t cmd = tab[i].cmd;
            const int64_t last = g_bus.last[gone][cmd], first = g_bus.first_after[1 - gone][cmd];
            if (!tab[i].can_encode) continue;
            CHECK(g_bus.last[1 - gone][cmd] > stop); /* sent by the one left */
            if (last < 0) continue; /* it was the other's already */
            CHECK(first >= last + ST_SCHED_NATIVE_HOLD_MS);
            CHECK(first <= stop + ST_SCHED_NATIVE_HOLD_MS + (int64_t)tab[i].default_period_ms + 100);
        }
    }
}

/* One-off datagrams: expiry and retries (st_sched_once_step, run by
 * st_core for st_core_send_once_*). Times in us. */
static void test_once_step(void)
{
    const int64_t exp = 1000000;
    /* first attempt only before the expiry */
    CHECK_EQ_INT(st_sched_once_step(ST_ONCE_NONE, 0, 5, 0, exp), ST_ONCE_ATTEMPT);
    CHECK_EQ_INT(st_sched_once_step(ST_ONCE_NONE, 0, 5, exp - 1, exp), ST_ONCE_ATTEMPT);
    /* queued while sending was blocked (bus held low, no-echo pause) and
     * taken from the queue after its expiry: gone, never sent late */
    CHECK_EQ_INT(st_sched_once_step(ST_ONCE_NONE, 0, 5, exp, exp), ST_ONCE_GONE);
    CHECK_EQ_INT(st_sched_once_step(ST_ONCE_NONE, 0, 0, exp + 60000000, exp), ST_ONCE_GONE);
    /* outcomes */
    CHECK_EQ_INT(st_sched_once_step(ST_ONCE_OK, 0, 5, 0, exp), ST_ONCE_SENT);
    CHECK_EQ_INT(st_sched_once_step(ST_ONCE_OK, 3, 5, exp + 1, exp), ST_ONCE_SENT); /* finished just after */
    CHECK_EQ_INT(st_sched_once_step(ST_ONCE_EXPIRED, 0, 5, 0, exp), ST_ONCE_GONE);
    CHECK_EQ_INT(st_sched_once_step(ST_ONCE_FAILED, 0, 5, 0, exp), ST_ONCE_DROPPED); /* no echo: no retry */
    /* collisions: retried up to max_retries, and only before the expiry */
    for (uint8_t r = 0; r < ST_SCHED_MAX_RETRIES; r++) {
        CHECK_EQ_INT(st_sched_once_step(ST_ONCE_COLLISION, r, ST_SCHED_MAX_RETRIES, 0, exp), ST_ONCE_ATTEMPT);
    }
    CHECK_EQ_INT(st_sched_once_step(ST_ONCE_COLLISION, ST_SCHED_MAX_RETRIES, ST_SCHED_MAX_RETRIES, 0, exp),
                 ST_ONCE_DROPPED);
    CHECK_EQ_INT(st_sched_once_step(ST_ONCE_COLLISION, 1, ST_SCHED_MAX_RETRIES, exp, exp), ST_ONCE_GONE);
    /* max_retries 0 (autopilot keys): a collision is never retried */
    CHECK_EQ_INT(st_sched_once_step(ST_ONCE_COLLISION, 0, 0, 0, exp), ST_ONCE_DROPPED);
    CHECK_EQ_INT(st_sched_once_step(ST_ONCE_COLLISION, 0, 0, exp, exp), ST_ONCE_DROPPED);
    /* unknown result: dropped, never retried */
    CHECK_EQ_INT(st_sched_once_step((st_once_result_t)99, 0, 5, 0, exp), ST_ONCE_DROPPED);
}

static void test_tx_safety(void)
{
    /* back-off: 5 s for the first three, then doubling up to 300 s */
    CHECK_EQ_INT(st_sched_no_echo_pause_ms(0), 5000);
    CHECK_EQ_INT(st_sched_no_echo_pause_ms(1), 5000);
    CHECK_EQ_INT(st_sched_no_echo_pause_ms(3), 5000);
    CHECK_EQ_INT(st_sched_no_echo_pause_ms(4), 10000);
    CHECK_EQ_INT(st_sched_no_echo_pause_ms(5), 20000);
    CHECK_EQ_INT(st_sched_no_echo_pause_ms(8), 160000);
    CHECK_EQ_INT(st_sched_no_echo_pause_ms(9), 300000);
    CHECK_EQ_INT(st_sched_no_echo_pause_ms(100), 300000);
    CHECK_EQ_INT(st_sched_no_echo_pause_ms(UINT32_MAX), 300000);
    /* deaf: needs both the streak and the silence */
    CHECK(!st_sched_deaf(0, 1000000));
    CHECK(!st_sched_deaf(2, 1000000));
    CHECK(!st_sched_deaf(3, 29999));
    CHECK(st_sched_deaf(3, 30000));
    CHECK(st_sched_deaf(50, 30000));
    /* state priority */
    CHECK_EQ_INT(st_sched_tx_state(false, false, false, false, false), ST_TX_STATE_OK);
    CHECK_EQ_INT(st_sched_tx_state(true, true, true, true, true), ST_TX_STATE_RX_ONLY);
    CHECK_EQ_INT(st_sched_tx_state(false, true, true, true, true), ST_TX_STATE_BUS_HELD_LOW);
    CHECK_EQ_INT(st_sched_tx_state(false, false, true, true, true), ST_TX_STATE_DEAF);
    CHECK_EQ_INT(st_sched_tx_state(false, false, false, true, true), ST_TX_STATE_NO_ECHO);
    CHECK_EQ_INT(st_sched_tx_state(false, false, false, false, true), ST_TX_STATE_PAUSED);
    CHECK(strcmp(st_tx_state_name(ST_TX_STATE_DEAF), "deaf") == 0);
    CHECK(strcmp(st_tx_state_name(ST_TX_STATE_RX_ONLY), "rx_only") == 0);
    CHECK(strcmp(st_tx_state_name((st_tx_state_t)99), "?") == 0);
}

static void test_retries(void)
{
    st_sched_t s;
    uint8_t buf[24], cmd = 0;
    const st_slot_t *d;
    int64_t due;
    int i;
    st_sched_init(&s, 0);
    isolate(&s, 0x00);
    set_all_values(&s, 0);
    d = st_sched_slot(&s, 0x00);
    due = d->due_ms;

    CHECK(st_sched_next(&s, due, buf, &cmd, NULL) > 0);
    CHECK_EQ_INT(st_sched_retries(&s, 0x00), 0);
    for (i = 1; i <= ST_SCHED_MAX_RETRIES; i++) {
        st_sched_done(&s, 0x00, ST_TX_COLLISION, due);
        CHECK_EQ_INT(st_sched_retries(&s, 0x00), i);
        CHECK_EQ_INT(d->due_ms, due);
        CHECK(st_sched_next(&s, due, buf, &cmd, NULL) > 0);
        CHECK_EQ_INT(cmd, 0x00);
    }
    CHECK_EQ_INT(d->st.collisions, ST_SCHED_MAX_RETRIES);
    CHECK_EQ_INT(d->st.dropped, 0);
    st_sched_done(&s, 0x00, ST_TX_COLLISION, due);
    CHECK_EQ_INT(d->st.dropped, 1);
    CHECK_EQ_INT(d->st.collisions, ST_SCHED_MAX_RETRIES + 1);
    CHECK_EQ_INT(st_sched_retries(&s, 0x00), 0);
    CHECK_EQ_INT(d->due_ms, due + 1000);
    CHECK_EQ_INT(st_sched_next(&s, due, buf, &cmd, NULL), 0);

    /* success after 2 collisions */
    due = d->due_ms;
    set_all_values(&s, due);
    CHECK(st_sched_next(&s, due, buf, &cmd, NULL) > 0);
    st_sched_done(&s, 0x00, ST_TX_COLLISION, due);
    st_sched_done(&s, 0x00, ST_TX_COLLISION, due);
    CHECK_EQ_INT(st_sched_retries(&s, 0x00), 2);
    st_sched_done(&s, 0x00, ST_TX_OK, due);
    CHECK_EQ_INT(d->st.sent, 1);
    CHECK_EQ_INT(d->st.retried_ok, 1);
    CHECK_EQ_INT(st_sched_retries(&s, 0x00), 0);
    CHECK_EQ_INT(d->due_ms, due + 1000);

    /* NO_ECHO and NOT_READY: dropped, next period */
    due = d->due_ms;
    set_all_values(&s, due);
    CHECK(st_sched_next(&s, due, buf, &cmd, NULL) > 0);
    st_sched_done(&s, 0x00, ST_TX_NO_ECHO, due);
    CHECK_EQ_INT(d->st.dropped, 2);
    CHECK_EQ_INT(d->due_ms, due + 1000);
    due = d->due_ms;
    set_all_values(&s, due);
    CHECK(st_sched_next(&s, due, buf, &cmd, NULL) > 0);
    st_sched_done(&s, 0x00, ST_TX_NOT_READY, due);
    CHECK_EQ_INT(d->st.dropped, 3);
    CHECK_EQ_INT(d->due_ms, due + 1000);

    /* unknown cmd is ignored */
    st_sched_done(&s, 0x77, ST_TX_OK, due);
    CHECK_EQ_INT(d->st.sent, 1);
}

static void test_no_catch_up(void)
{
    st_sched_t s;
    uint8_t buf[24], cmd = 0;
    const st_slot_t *d;
    int64_t due, now;
    st_sched_init(&s, 0);
    isolate(&s, 0x00);
    d = st_sched_slot(&s, 0x00);
    due = d->due_ms;
    set_all_values(&s, due);
    CHECK(st_sched_next(&s, due, buf, &cmd, NULL) > 0);
    now = due + 10000;
    st_sched_done(&s, 0x00, ST_TX_OK, now);
    CHECK_EQ_INT(d->due_ms, now + 1000);
    set_all_values(&s, now);
    CHECK_EQ_INT(st_sched_next(&s, now, buf, &cmd, NULL), 0);
    CHECK_EQ_INT(st_sched_next(&s, now + 999, buf, &cmd, NULL), 0);
    CHECK(st_sched_next(&s, now + 1000, buf, &cmd, NULL) > 0);
}

static void test_set_cfg(void)
{
    st_sched_t s;
    st_dgram_cfg_t c, g;
    st_mode_t m;
    int i;
    const char *names[] = {"off", "to_sk", "to_bus", "both", "auto"};

    st_sched_init(&s, 0);
    c.mode = ST_MODE_AUTO;
    c.period_ms = 1000;
    c.stale_ms = 5000;
    CHECK(!st_sched_set_cfg(&s, 0x77, &c, 0));
    c.mode = (st_mode_t)9;
    CHECK(!st_sched_set_cfg(&s, 0x00, &c, 0));
    c.mode = ST_MODE_TO_BUS;
    CHECK(!st_sched_set_cfg(&s, 0x30, &c, 0));
    c.mode = ST_MODE_TO_SK;
    CHECK(st_sched_set_cfg(&s, 0x30, &c, 0));
    CHECK(st_sched_get_cfg(&s, 0x30, &g));
    CHECK_EQ_INT(g.mode, ST_MODE_TO_SK);
    CHECK_EQ_INT(g.period_ms, 1000);
    c.mode = ST_MODE_TO_BUS;
    c.period_ms = 0;
    CHECK(st_sched_set_cfg(&s, 0x30, &c, 0));
    CHECK(!st_sched_get_cfg(&s, 0x77, &g));

    /* prio follows the period */
    st_sched_init(&s, 0);
    c.mode = ST_MODE_AUTO;
    c.stale_ms = 5000;
    c.period_ms = 6000;
    CHECK(st_sched_set_cfg(&s, 0x00, &c, 0));
    CHECK_EQ_INT(st_sched_slot(&s, 0x00)->prio, ST_PRIO_LOW);
    c.period_ms = 1000;
    CHECK(st_sched_set_cfg(&s, 0x00, &c, 0));
    CHECK_EQ_INT(st_sched_slot(&s, 0x00)->prio, ST_PRIO_NORMAL);

    /* 0x10: 500 ms -> 2000 ms */
    st_sched_init(&s, 0);
    sim(&s, 0, 60000, true);
    {
        int before = log_count(0x10, 0, 60000);
        CHECK(before >= 119 && before <= 121);
        st_sched_init(&s, 0);
        c.period_ms = 2000;
        CHECK(st_sched_set_cfg(&s, 0x10, &c, 0));
        CHECK_NEAR(st_sched_planned_rate(&s), 16.1 - 2.0 + 0.5, 1e-9);
        sim(&s, 0, 60000, true);
        {
            int after = log_count(0x10, 0, 60000);
            CHECK(after >= 29 && after <= 31);
        }
    }

    for (i = 0; i < 5; i++) {
        CHECK(strcmp(st_mode_name((st_mode_t)i), names[i]) == 0);
        CHECK(st_mode_from_name(names[i], &m));
        CHECK_EQ_INT(m, i);
    }
    CHECK(!st_mode_from_name("bogus", &m));
    CHECK(!st_mode_from_name(NULL, &m));
    CHECK(strcmp(st_mode_name((st_mode_t)42), "?") == 0);
}

static void test_next_due(void)
{
    st_sched_t s;
    uint8_t buf[24], cmd;
    int64_t nd = 0, min_due = INT64_MAX;
    uint8_t i;
    st_sched_init(&s, 0);
    set_all_values(&s, 0);
    CHECK_EQ_INT(st_sched_next(&s, 0, buf, &cmd, &nd), 0);
    for (i = 0; i < s.n_slots; i++) {
        if (s.slot[i].cfg.period_ms && s.slot[i].due_ms < min_due) min_due = s.slot[i].due_ms;
    }
    CHECK(nd == min_due);
    CHECK(nd > 0 && nd < 500);

    /* after serving the first, the next one is reported */
    CHECK(st_sched_next(&s, nd, buf, &cmd, &nd) > 0);
    CHECK(nd <= 500);
    st_sched_done(&s, cmd, ST_TX_OK, min_due);

    /* all OFF */
    for (i = 0; i < s.n_slots; i++) {
        st_dgram_cfg_t c = s.slot[i].cfg;
        c.mode = ST_MODE_OFF;
        CHECK(st_sched_set_cfg(&s, s.slot[i].cmd, &c, 0));
    }
    CHECK_EQ_INT(st_sched_next(&s, 100000, buf, &cmd, &nd), 0);
    CHECK(nd == INT64_MAX);
    CHECK_NEAR(st_sched_planned_rate(&s), 0.0, 1e-12);

    /* stale skip moves due before next_due is computed */
    st_sched_init(&s, 0);
    isolate(&s, 0x00);
    nd = 0;
    CHECK_EQ_INT(st_sched_next(&s, 5000, buf, &cmd, &nd), 0);
    CHECK(nd > 5000);
    CHECK(st_sched_slot(&s, 0x00)->st.stale_skips == 1);
}

static void test_heading_only(void)
{
    st_sched_t s;
    uint8_t buf[24], cmd = 0;
    int64_t due;
    st_sched_init(&s, 0);
    {
        /* 9C is off by default (the ST50 reads heading from 89): enable it. */
        const st_dgram_cfg_t on = {ST_MODE_AUTO, 1000, ST_SCHED_DEFAULT_STALE_MS};
        CHECK(st_sched_set_cfg(&s, 0x9C, &on, 0));
    }
    isolate(&s, 0x9C);
    st_sched_set_value(&s, ST_Q_HEADING_MAGNETIC, 1.0, 0);
    due = st_sched_slot(&s, 0x9C)->due_ms;
    CHECK_EQ_INT(st_sched_next(&s, due, buf, &cmd, NULL), 4);
    CHECK_EQ_INT(cmd, 0x9C);
    CHECK_EQ_INT(buf[0], 0x9C);
}

static void test_has_value(void)
{
    st_sched_t s;
    st_sched_init(&s, 0);
    /* No value yet: nothing to encode. */
    CHECK(!st_sched_has_value(&s, 0x52, 0));
    st_sched_set_value(&s, ST_Q_SPEED_OVER_GROUND, 3.0, 1000);
    CHECK(st_sched_has_value(&s, 0x52, 1000));
    /* stale_ms itself still counts, one ms more does not. */
    CHECK(st_sched_has_value(&s, 0x52, 1000 + ST_SCHED_DEFAULT_STALE_MS));
    CHECK(!st_sched_has_value(&s, 0x52, 1001 + ST_SCHED_DEFAULT_STALE_MS));
    /* 25 needs both total and trip. */
    st_sched_set_value(&s, ST_Q_TOTAL_LOG, 50000.0, 1000);
    CHECK(!st_sched_has_value(&s, 0x25, 1000));
    st_sched_set_value(&s, ST_Q_TRIP_LOG, 1000.0, 1000);
    CHECK(st_sched_has_value(&s, 0x25, 1000));
    /* Receive-only and unknown types never have one. */
    CHECK(!st_sched_has_value(&s, 0x84, 1000));
    CHECK(!st_sched_has_value(&s, 0xF0, 1000));
    /* It only looks: the same as what st_sched_next() then does with it. */
    {
        uint8_t buf[24], cmd = 0;
        const int64_t due = st_sched_slot(&s, 0x52)->due_ms;
        isolate(&s, 0x52);
        st_sched_set_value(&s, ST_Q_SPEED_OVER_GROUND, 3.0, due);
        CHECK(st_sched_has_value(&s, 0x52, due));
        CHECK(st_sched_next(&s, due, buf, &cmd, NULL) > 0);
        CHECK_EQ_INT(cmd, 0x52);
    }
}

/* ---- text values and the 85 -> 82 order -------------------------------- */

static void test_text_store(void)
{
    st_sched_t s;
    st_dgram_cfg_t c = {ST_MODE_AUTO, 0, 1000000000u};
    st_sched_init(&s, 0);
    /* 82 needs 85's data too (see test_waypoint_order): keep it fresh here */
    CHECK(st_sched_set_cfg(&s, 0x85, &c, 0));
    st_sched_set_value(&s, ST_Q_CROSS_TRACK_ERROR, 10.0, 0);
    CHECK(!st_sched_has_value(&s, 0x82, 0));
    CHECK(st_sched_set_text(&s, ST_Q_WAYPOINT_NAME, "WP1", 1000));
    CHECK(st_sched_has_value(&s, 0x82, 1000));
    CHECK(st_sched_has_value(&s, 0x82, 1000 + ST_SCHED_DEFAULT_STALE_MS));
    CHECK(!st_sched_has_value(&s, 0x82, 1001 + ST_SCHED_DEFAULT_STALE_MS)); /* stale like a number */
    CHECK(s.txt[0].changed);
    /* the same text again: still the one change, not a new one */
    s.txt[0].changed = false;
    CHECK(st_sched_set_text(&s, ST_Q_WAYPOINT_NAME, "WP1", 2000));
    CHECK(!s.txt[0].changed);
    CHECK(st_sched_has_value(&s, 0x82, 2000 + ST_SCHED_DEFAULT_STALE_MS));
    CHECK(st_sched_set_text(&s, ST_Q_WAYPOINT_NAME, "WP2", 2000));
    CHECK(s.txt[0].changed);
    /* the slot is taken: another quantity gets none; bad input is refused */
    CHECK(!st_sched_set_text(&s, ST_Q_DEPTH_BELOW_TRANSDUCER, "x", 2000));
    CHECK(!st_sched_set_text(&s, ST_Q_NONE, "x", 2000));
    CHECK(!st_sched_set_text(&s, ST_Q_COUNT, "x", 2000));
    CHECK(!st_sched_set_text(&s, ST_Q_WAYPOINT_NAME, NULL, 2000));
    CHECK(strcmp(s.txt[0].text, "WP2") == 0);
    /* a long text keeps its end, never half a UTF-8 character */
    CHECK(st_sched_set_text(&s, ST_Q_WAYPOINT_NAME, "0123456789abcdefWXYZ", 3000));
    CHECK(strcmp(s.txt[0].text, "456789abcdefWXYZ") == 0);
    CHECK(st_sched_set_text(&s, ST_Q_WAYPOINT_NAME, "0123\xC3\xA4" "56789abcdefWXYZ", 3000)); /* 21 bytes */
    CHECK(strcmp(s.txt[0].text, "56789abcdefWXYZ") == 0); /* the cut fell inside the character */
    CHECK(st_sched_set_text(&s, ST_Q_WAYPOINT_NAME, "012\xC3\xA4" "56789abcdefXYZ", 3000)); /* 19 bytes */
    CHECK(strcmp(s.txt[0].text, "\xC3\xA4" "56789abcdefXYZ") == 0); /* it did not */
    /* clearing: nothing to send, the slot keeps its quantity; the next text is a change */
    st_sched_clear_text(&s, ST_Q_WAYPOINT_NAME);
    CHECK(!st_sched_has_value(&s, 0x82, 3000));
    CHECK(!s.txt[0].changed);
    CHECK(!st_sched_set_text(&s, ST_Q_DEPTH_BELOW_TRANSDUCER, "x", 3000));
    CHECK(st_sched_set_text(&s, ST_Q_WAYPOINT_NAME, "56789abcdefWXYZ", 4000));
    CHECK(s.txt[0].changed);
    st_sched_clear_text(&s, ST_Q_NONE);  /* ignored */
    st_sched_clear_text(&s, ST_Q_COUNT); /* ignored */
    CHECK(st_sched_has_value(&s, 0x82, 4000));
}

static void set_course(st_sched_t *s, int64_t t)
{
    st_sched_set_value(s, ST_Q_CROSS_TRACK_ERROR, -100.0, t);
    st_sched_set_value(s, ST_Q_WAYPOINT_BEARING_MAGNETIC, 1.0, t);
    st_sched_set_value(s, ST_Q_WAYPOINT_DISTANCE, 2000.0, t);
}

/* Run [t0, t1) in 1 ms steps, logging; course: refresh 85's values every ms. */
static void sim_wp(st_sched_t *s, int64_t t0, int64_t t1, bool course)
{
    g_log.n = 0;
    for (int64_t t = t0; t < t1; t++) {
        if (course) set_course(s, t);
        for (int guard = 0; guard < 4; guard++) {
            uint8_t buf[24], cmd = 0;
            if (st_sched_next(s, t, buf, &cmd, NULL) == 0) break;
            if (g_log.n < MAX_LOG) {
                g_log.t[g_log.n] = t;
                g_log.cmd[g_log.n] = cmd;
                g_log.n++;
            }
            st_sched_done(s, cmd, ST_TX_OK, t);
        }
    }
}

static int first_in_log(uint8_t cmd)
{
    for (int i = 0; i < g_log.n; i++) {
        if (g_log.cmd[i] == cmd) return i;
    }
    return -1;
}

static void test_waypoint_order(void)
{
    st_sched_t s;
    st_dgram_cfg_t c = {ST_MODE_TO_BUS, 1000, 60000};
    int i82, i85;

    st_sched_init(&s, 0);
    isolate(&s, 0x82);
    CHECK(st_sched_set_cfg(&s, 0x82, &c, 0));
    {
        /* from period 0, so 85's first send is a full 5000 ms away (not its
         * staggered default due time) */
        const st_dgram_cfg_t off = {ST_MODE_OFF, 0, 5000};
        CHECK(st_sched_set_cfg(&s, 0x85, &off, 0));
    }
    c.period_ms = 5000; /* 85 slower than 82: without the rule 82 would go first */
    c.stale_ms = 5000;
    CHECK(st_sched_set_cfg(&s, 0x85, &c, 0));
    CHECK(st_sched_set_text(&s, ST_Q_WAYPOINT_NAME, "WP1", 0));

    /* A new name: the first 82 comes right after an 85. */
    sim_wp(&s, 0, 12000, true);
    i82 = first_in_log(0x82);
    i85 = first_in_log(0x85);
    CHECK(i82 > 0 && i85 >= 0 && i85 < i82);
    if (i82 > 0) {
        CHECK_EQ_INT(g_log.cmd[i82 - 1], 0x85);
        CHECK(g_log.t[i82] - g_log.t[i82 - 1] <= 1);
    }
    CHECK(!s.txt[0].changed);
    CHECK(log_count(0x82, 0, 12000) >= 10); /* then at its own period */

    /* The same name again: no 85 pulled forward. */
    CHECK(st_sched_set_text(&s, ST_Q_WAYPOINT_NAME, "WP1", 12000));
    sim_wp(&s, 12000, 24000, true);
    CHECK(log_count(0x85, 12000, 24000) <= 3);
    CHECK(log_count(0x82, 12000, 24000) >= 11);

    /* A waypoint change: 85, then 82. */
    CHECK(st_sched_set_text(&s, ST_Q_WAYPOINT_NAME, "WP2", 24000));
    sim_wp(&s, 24000, 30000, true);
    i82 = first_in_log(0x82);
    CHECK(i82 > 0);
    if (i82 > 0) CHECK_EQ_INT(g_log.cmd[i82 - 1], 0x85);
    CHECK(!s.txt[0].changed);

    /* 85 has nothing fresh: no 82 either (a name alone is not sent), counted as a skip. */
    st_sched_clear_value(&s, ST_Q_CROSS_TRACK_ERROR);
    st_sched_clear_value(&s, ST_Q_WAYPOINT_BEARING_MAGNETIC);
    st_sched_clear_value(&s, ST_Q_WAYPOINT_DISTANCE);
    CHECK(st_sched_set_text(&s, ST_Q_WAYPOINT_NAME, "WP3", 30000));
    CHECK(!st_sched_has_value(&s, 0x82, 30000));
    {
        const uint32_t skips = st_sched_slot(&s, 0x82)->st.stale_skips;
        sim_wp(&s, 30000, 32000, false);
        CHECK_EQ_INT(g_log.n, 0);
        CHECK(st_sched_slot(&s, 0x82)->st.stale_skips >= skips + 1);
    }
    /* bearing and distance without the cross-track error: 85 is not sent
     * (Knauf: F = 6 is a data error), so neither is 82 */
    st_sched_set_value(&s, ST_Q_WAYPOINT_DISTANCE, 2000.0, 32000);
    st_sched_set_value(&s, ST_Q_WAYPOINT_BEARING_MAGNETIC, 1.0, 32000);
    CHECK(!st_sched_has_value(&s, 0x82, 32000));
    st_sched_clear_value(&s, ST_Q_WAYPOINT_DISTANCE);
    st_sched_clear_value(&s, ST_Q_WAYPOINT_BEARING_MAGNETIC);
    /* the cross-track error alone is enough */
    st_sched_set_value(&s, ST_Q_CROSS_TRACK_ERROR, -100.0, 32000);
    CHECK(st_sched_has_value(&s, 0x82, 32000));
    /* and it goes stale with the lead slot's stale_ms (5 s), not 82's own (60 s) */
    CHECK(st_sched_has_value(&s, 0x82, 32000 + 5000));
    CHECK(!st_sched_has_value(&s, 0x82, 32001 + 5000));
    CHECK(s.txt[0].changed);
    st_sched_clear_value(&s, ST_Q_CROSS_TRACK_ERROR);
    CHECK(st_sched_set_text(&s, ST_Q_WAYPOINT_NAME, "WP3b", 32000));

    /* 85 not sent at all (period 0) but its data fresh: 82 goes on its own. */
    c.period_ms = 0;
    CHECK(st_sched_set_cfg(&s, 0x85, &c, 32000));
    CHECK(st_sched_set_text(&s, ST_Q_WAYPOINT_NAME, "WP4", 32000));
    sim_wp(&s, 32000, 34000, true);
    CHECK(first_in_log(0x82) >= 0);
    CHECK_EQ_INT(first_in_log(0x85), -1);

    /* 85 held back for a native talker (AUTO): the same. */
    const uint32_t skips82 = st_sched_slot(&s, 0x82)->st.stale_skips;
    c.mode = ST_MODE_AUTO;
    c.period_ms = 5000;
    CHECK(st_sched_set_cfg(&s, 0x85, &c, 34000));
    CHECK(st_sched_on_foreign(&s, 0x85, true, 34000));
    CHECK(st_sched_set_text(&s, ST_Q_WAYPOINT_NAME, "WP5", 34000));
    sim_wp(&s, 34000, 36000, true);
    CHECK(first_in_log(0x82) >= 0);
    CHECK_EQ_INT(first_in_log(0x85), -1);
    CHECK_EQ_INT(st_sched_slot(&s, 0x82)->st.stale_skips, skips82);

    /* The 85 goes but collides: 82 waits until an 85 has been sent. */
    st_sched_init(&s, 0);
    isolate(&s, 0x82);
    c.mode = ST_MODE_TO_BUS;
    c.period_ms = 1000;
    c.stale_ms = 60000;
    CHECK(st_sched_set_cfg(&s, 0x82, &c, 0));
    c.period_ms = 5000;
    c.stale_ms = 5000;
    CHECK(st_sched_set_cfg(&s, 0x85, &c, 0));
    set_course(&s, 0);
    CHECK(st_sched_set_text(&s, ST_Q_WAYPOINT_NAME, "WP6", 0));
    {
        uint8_t buf[24], cmd = 0;
        const int64_t due = st_sched_slot(&s, 0x82)->due_ms;
        CHECK(due <= 1000);
        CHECK(st_sched_next(&s, due, buf, &cmd, NULL) == 9);
        CHECK_EQ_INT(cmd, 0x85);
        st_sched_done(&s, 0x85, ST_TX_COLLISION, due);
        CHECK(s.txt[0].changed);
        CHECK(st_sched_next(&s, due + 20, buf, &cmd, NULL) == 9);
        CHECK_EQ_INT(cmd, 0x85); /* the retry, still before 82 */
        st_sched_done(&s, 0x85, ST_TX_OK, due + 20);
        CHECK(!s.txt[0].changed);
        CHECK(st_sched_next(&s, due + 40, buf, &cmd, NULL) == 8);
        CHECK_EQ_INT(cmd, 0x82);
    }
}

/* Two slots 82 (1 s) and 85 (5 s), TO_BUS, course values fresh at 0. */
static void wp_setup(st_sched_t *s)
{
    st_dgram_cfg_t c = {ST_MODE_TO_BUS, 1000, 60000};
    st_sched_init(s, 0);
    isolate(s, 0x82);
    CHECK(st_sched_set_cfg(s, 0x82, &c, 0));
    c.period_ms = 5000;
    c.stale_ms = 60000;
    CHECK(st_sched_set_cfg(s, 0x85, &c, 0));
    set_course(s, 0);
}

/* The name changes while the 85 for the old one is on the bus (st_core sends
 * outside its lock): that 85 does not release the new name. */
static void test_waypoint_change_in_flight(void)
{
    st_sched_t s;
    uint8_t buf[24], cmd = 0;
    int64_t t;
    wp_setup(&s);
    CHECK(st_sched_set_text(&s, ST_Q_WAYPOINT_NAME, "A", 0));
    t = st_sched_slot(&s, 0x82)->due_ms;
    CHECK(st_sched_next(&s, t, buf, &cmd, NULL) == 9 && cmd == 0x85); /* 85 for A, on the bus... */
    CHECK(st_sched_set_text(&s, ST_Q_WAYPOINT_NAME, "B", t + 5));     /* ...when B arrives */
    st_sched_done(&s, 0x85, ST_TX_OK, t + 30);
    CHECK(s.txt[0].changed);
    /* next: an 85 for B first, then 82 */
    CHECK(st_sched_next(&s, t + 31, buf, &cmd, NULL) == 9 && cmd == 0x85);
    st_sched_done(&s, 0x85, ST_TX_OK, t + 60);
    CHECK(!s.txt[0].changed);
    CHECK(st_sched_next(&s, t + 61, buf, &cmd, NULL) == 8 && cmd == 0x82);
}

/* st_core's quiet-bus wait can be long: before the PHY handoff the frame is
 * checked again against what is held now (st_sched_recheck). */
static void test_waypoint_recheck(void)
{
    st_sched_t s;
    uint8_t buf[24], cmd = 0;
    int64_t t;
    wp_setup(&s);
    CHECK(st_sched_set_text(&s, ST_Q_WAYPOINT_NAME, "A", 0));
    t = st_sched_slot(&s, 0x82)->due_ms;

    /* An 85 for A, then a new destination clears the course during the
     * wait: the frame is refused and nothing is counted or released. */
    CHECK(st_sched_next(&s, t, buf, &cmd, NULL) == 9 && cmd == 0x85);
    st_sched_clear_value(&s, ST_Q_CROSS_TRACK_ERROR);
    st_sched_clear_value(&s, ST_Q_WAYPOINT_BEARING_MAGNETIC);
    st_sched_clear_value(&s, ST_Q_WAYPOINT_DISTANCE);
    CHECK(st_sched_set_text(&s, ST_Q_WAYPOINT_NAME, "B", t + 5));
    CHECK_EQ_INT(st_sched_recheck(&s, 0x85, t + 30, buf, 9), 0);
    CHECK_EQ_INT(st_sched_slot(&s, 0x85)->st.sent, 0);
    CHECK(s.txt[0].changed);
    CHECK(st_sched_next(&s, t + 31, buf, &cmd, NULL) == 0); /* no course: neither 85 nor 82 */

    /* New numbers: the 85 goes; the name changes during the wait, but the
     * numbers held are the new ones: the re-encoded 85 releases the newer name. */
    set_course(&s, t + 40);
    t = st_sched_slot(&s, 0x82)->due_ms > t + 40 ? st_sched_slot(&s, 0x82)->due_ms : t + 40;
    CHECK(st_sched_next(&s, t, buf, &cmd, NULL) == 9 && cmd == 0x85);
    CHECK(st_sched_set_text(&s, ST_Q_WAYPOINT_NAME, "C", t + 5));
    st_sched_set_value(&s, ST_Q_WAYPOINT_DISTANCE, 3704.0, t + 6); /* 2 nm */
    memset(buf, 0, sizeof buf);
    CHECK_EQ_INT(st_sched_recheck(&s, 0x85, t + 30, buf, 9), 9);
    CHECK_EQ_INT(buf[0], 0x85);
    CHECK_EQ_INT(((unsigned)buf[5] << 4) | (buf[4] >> 4), 200); /* the distance held now */
    st_sched_done(&s, 0x85, ST_TX_OK, t + 60);
    CHECK(!s.txt[0].changed);

    /* An 82 whose name changes during the wait: refused, its new name asks
     * for a lead first. */
    CHECK(st_sched_next(&s, t + 61, buf, &cmd, NULL) == 8 && cmd == 0x82);
    CHECK(st_sched_set_text(&s, ST_Q_WAYPOINT_NAME, "D", t + 62));
    CHECK_EQ_INT(st_sched_recheck(&s, 0x82, t + 90, buf, 8), 0);
    CHECK_EQ_INT(st_sched_slot(&s, 0x82)->st.sent, 0);
    CHECK(st_sched_next(&s, t + 91, buf, &cmd, NULL) == 9 && cmd == 0x85);
    st_sched_done(&s, 0x85, ST_TX_OK, t + 120);
    CHECK(st_sched_next(&s, t + 121, buf, &cmd, NULL) == 8 && cmd == 0x82);
    /* the same name, but the course went stale during the wait: refused */
    CHECK_EQ_INT(st_sched_recheck(&s, 0x82, t + 40 + 60001, buf, 8), 0);
    /* still eligible: the same frame */
    CHECK_EQ_INT(st_sched_recheck(&s, 0x82, t + 150, buf, 8), 8);
    CHECK_EQ_INT(buf[0], 0x82);
    st_sched_done(&s, 0x82, ST_TX_OK, t + 150);
    CHECK_EQ_INT(st_sched_slot(&s, 0x82)->st.sent, 1);

    /* any other datagram: untouched */
    memset(buf, 0xAA, sizeof buf);
    CHECK_EQ_INT(st_sched_recheck(&s, 0x10, t, buf, 4), 4);
    CHECK_EQ_INT(buf[0], 0xAA);
    CHECK_EQ_INT(st_sched_recheck(&s, 0xEE, t, buf, 4), 4); /* unknown */
}

/* AUTO mode: a native 85 seen during the quiet-bus wait holds the bridge's
 * 85 at the recheck. A native 85 does not hold the 82, which goes alone. */
static void test_waypoint_recheck_native(void)
{
    st_sched_t s;
    uint8_t buf[24], cmd = 0;
    int64_t t;
    st_dgram_cfg_t c;
    wp_setup(&s);
    c = st_sched_slot(&s, 0x85)->cfg;
    c.mode = ST_MODE_AUTO;
    CHECK(st_sched_set_cfg(&s, 0x85, &c, 0));
    c = st_sched_slot(&s, 0x82)->cfg;
    c.mode = ST_MODE_AUTO;
    CHECK(st_sched_set_cfg(&s, 0x82, &c, 0));
    CHECK(st_sched_set_text(&s, ST_Q_WAYPOINT_NAME, "A", 0));
    t = st_sched_slot(&s, 0x82)->due_ms;

    CHECK(st_sched_next(&s, t, buf, &cmd, NULL) == 9 && cmd == 0x85);
    CHECK(st_sched_on_foreign(&s, 0x85, true, t + 10)); /* native 85 during the wait */
    CHECK_EQ_INT(st_sched_recheck(&s, 0x85, t + 30, buf, 9), 0);
    CHECK_EQ_INT(st_sched_slot(&s, 0x85)->st.sent, 0);
    CHECK(s.txt[0].changed); /* nothing released */
    /* the 82 goes on its own; st_sched_next() pauses the 85 */
    CHECK(st_sched_next(&s, t + 31, buf, &cmd, NULL) == 8 && cmd == 0x82);
    CHECK_EQ_INT(st_sched_recheck(&s, 0x82, t + 40, buf, 8), 8);
    CHECK_EQ_INT(buf[0], 0x82);
    st_sched_done(&s, 0x82, ST_TX_OK, t + 40);
    CHECK_EQ_INT(st_sched_slot(&s, 0x82)->st.sent, 1);
    CHECK(st_sched_next(&s, t + 41, buf, &cmd, NULL) == 0);
    CHECK(st_sched_slot(&s, 0x85)->st.native_pauses > 0);
    CHECK_EQ_INT(st_sched_slot(&s, 0x85)->st.sent, 0);

    /* a native 82 during the wait holds the 82 */
    t = st_sched_slot(&s, 0x82)->due_ms;
    CHECK(st_sched_next(&s, t, buf, &cmd, NULL) == 8 && cmd == 0x82);
    CHECK(st_sched_on_foreign(&s, 0x82, true, t + 10));
    CHECK_EQ_INT(st_sched_recheck(&s, 0x82, t + 30, buf, 8), 0);
    CHECK_EQ_INT(st_sched_slot(&s, 0x82)->st.sent, 1);
}

/* A pulled-forward 85 that fails keeps its own failure policy: no storm of
 * 85s from the waiting 82. 82 follows the next successful 85. */
static void test_waypoint_lead_fails(void)
{
    static const st_tx_result_t fails[] = {ST_TX_NO_ECHO, ST_TX_COLLISION};
    for (int f = 0; f < 2; f++) {
        st_sched_t s;
        uint8_t buf[24], cmd = 0;
        int64_t t, next85;
        wp_setup(&s);
        CHECK(st_sched_set_text(&s, ST_Q_WAYPOINT_NAME, "A", 0));
        t = st_sched_slot(&s, 0x82)->due_ms;
        CHECK(st_sched_next(&s, t, buf, &cmd, NULL) == 9 && cmd == 0x85);
        if (fails[f] == ST_TX_COLLISION) {
            /* retries exhausted */
            for (int r = 0; r <= ST_SCHED_MAX_RETRIES; r++) {
                st_sched_done(&s, 0x85, ST_TX_COLLISION, t);
                if (r < ST_SCHED_MAX_RETRIES) CHECK(st_sched_next(&s, t, buf, &cmd, NULL) == 9 && cmd == 0x85);
            }
        } else {
            st_sched_done(&s, 0x85, fails[f], t);
        }
        next85 = st_sched_slot(&s, 0x85)->due_ms;
        CHECK(next85 >= t + 5000);
        CHECK(s.txt[0].changed);
        /* until then: neither 85 nor 82 */
        set_course(&s, t);
        sim_wp(&s, t + 1, next85, false);
        CHECK_EQ_INT(g_log.n, 0);
        /* then 85 at its own time, 82 right after */
        sim_wp(&s, next85, next85 + 10, true);
        CHECK(g_log.n >= 2 && g_log.cmd[0] == 0x85 && g_log.t[0] == next85 && g_log.cmd[1] == 0x82);
        /* a new change asks for its lead at once again */
        CHECK(st_sched_set_text(&s, ST_Q_WAYPOINT_NAME, "B", next85 + 10));
        t = st_sched_slot(&s, 0x82)->due_ms;
        sim_wp(&s, next85 + 10, t + 5, true);
        CHECK(g_log.n >= 2 && g_log.cmd[0] == 0x85 && g_log.t[0] == t && g_log.cmd[1] == 0x82);
    }
}

/* What the Signal K adapter does on a new name: it clears the course numbers
 * (they belong to the old waypoint), so nothing goes until fresh numbers
 * arrive, and then 85 with them before 82 with the new name. */
static void test_waypoint_new_name_waits_for_numbers(void)
{
    st_sched_t s;
    int64_t t;
    wp_setup(&s);
    CHECK(st_sched_set_text(&s, ST_Q_WAYPOINT_NAME, "A", 0));
    sim_wp(&s, 0, 6000, true);
    CHECK(log_count(0x82, 0, 6000) >= 4);
    /* B arrives: the adapter clears the numbers, then sets the name */
    st_sched_clear_value(&s, ST_Q_CROSS_TRACK_ERROR);
    st_sched_clear_value(&s, ST_Q_WAYPOINT_BEARING_TRUE);
    st_sched_clear_value(&s, ST_Q_WAYPOINT_BEARING_MAGNETIC);
    st_sched_clear_value(&s, ST_Q_WAYPOINT_DISTANCE);
    CHECK(st_sched_set_text(&s, ST_Q_WAYPOINT_NAME, "B", 6000));
    sim_wp(&s, 6000, 8000, false);
    CHECK_EQ_INT(g_log.n, 0); /* no old 85, no 82 */
    /* fresh numbers for B */
    t = 8000;
    sim_wp(&s, t, t + 2000, true);
    CHECK(g_log.n >= 2 && g_log.cmd[0] == 0x85 && g_log.cmd[1] == 0x82);
    CHECK(!s.txt[0].changed);
}

/* A new waypoint whose name keeps the same last 16 bytes as the old one:
 * the stored text does not change, so only the adapter clearing the name
 * first makes the set count as a change that asks for the 85 lead. */
static void test_waypoint_new_same_stored_name(void)
{
    st_sched_t s;
    wp_setup(&s);
    CHECK(st_sched_set_text(&s, ST_Q_WAYPOINT_NAME, "North harbour entrance", 0));
    sim_wp(&s, 0, 6000, true);
    CHECK(!s.txt[0].changed);
    /* without the clear: the same stored text, no change */
    CHECK(st_sched_set_text(&s, ST_Q_WAYPOINT_NAME, "South harbour entrance", 6000));
    CHECK(!s.txt[0].changed);
    /* what the adapter does: numbers and name cleared, then the new name */
    st_sched_clear_value(&s, ST_Q_CROSS_TRACK_ERROR);
    st_sched_clear_value(&s, ST_Q_WAYPOINT_BEARING_TRUE);
    st_sched_clear_value(&s, ST_Q_WAYPOINT_BEARING_MAGNETIC);
    st_sched_clear_value(&s, ST_Q_WAYPOINT_DISTANCE);
    st_sched_clear_text(&s, ST_Q_WAYPOINT_NAME);
    CHECK(st_sched_set_text(&s, ST_Q_WAYPOINT_NAME, "North harbour entrance", 6000));
    CHECK(s.txt[0].changed);
    sim_wp(&s, 6000, 8000, false);
    CHECK_EQ_INT(g_log.n, 0); /* no old-leg 85, no 82 */
    sim_wp(&s, 8000, 10000, true);
    CHECK(g_log.n >= 2 && g_log.cmd[0] == 0x85 && g_log.cmd[1] == 0x82);
    CHECK(!s.txt[0].changed);
}

/* 85 held for a native talker (AUTO): 82 goes on its own. If that 82 is not
 * delivered, the name stays new, so once 85 may go again it leads. */
static void test_waypoint_standalone_fails(void)
{
    st_sched_t s;
    uint8_t buf[24], cmd = 0;
    st_dgram_cfg_t c = {ST_MODE_AUTO, 5000, 60000};
    int64_t t;
    wp_setup(&s);
    CHECK(st_sched_set_cfg(&s, 0x85, &c, 0));
    CHECK(st_sched_on_foreign(&s, 0x85, true, 0)); /* held until ST_SCHED_NATIVE_HOLD_MS */
    CHECK(st_sched_set_text(&s, ST_Q_WAYPOINT_NAME, "A", 0));
    t = st_sched_slot(&s, 0x82)->due_ms;
    CHECK(st_sched_next(&s, t, buf, &cmd, NULL) == 8 && cmd == 0x82); /* on its own */
    CHECK(s.txt[0].changed);                                         /* not delivered yet */
    st_sched_done(&s, 0x82, ST_TX_NO_ECHO, t);
    CHECK(s.txt[0].changed);
    /* the hold is over: 85 first, then 82 */
    sim_wp(&s, ST_SCHED_NATIVE_HOLD_MS + 500, ST_SCHED_NATIVE_HOLD_MS + 510, true);
    CHECK(g_log.n >= 2 && g_log.cmd[0] == 0x85 && g_log.cmd[1] == 0x82);
    CHECK(!s.txt[0].changed);

    /* a standalone 82 that is sent delivers its name */
    wp_setup(&s);
    CHECK(st_sched_set_cfg(&s, 0x85, &c, 0));
    CHECK(st_sched_on_foreign(&s, 0x85, true, 0));
    CHECK(st_sched_set_text(&s, ST_Q_WAYPOINT_NAME, "A", 0));
    t = st_sched_slot(&s, 0x82)->due_ms;
    CHECK(st_sched_next(&s, t, buf, &cmd, NULL) == 8 && cmd == 0x82);
    st_sched_done(&s, 0x82, ST_TX_OK, t + 20);
    CHECK(!s.txt[0].changed);

    /* ...but not a name that changed while it was on the bus */
    CHECK(st_sched_set_text(&s, ST_Q_WAYPOINT_NAME, "B", t + 30));
    t = st_sched_slot(&s, 0x82)->due_ms;
    CHECK(st_sched_next(&s, t, buf, &cmd, NULL) == 8 && cmd == 0x82); /* B, on its own */
    CHECK(st_sched_set_text(&s, ST_Q_WAYPOINT_NAME, "C", t + 5));
    st_sched_done(&s, 0x82, ST_TX_OK, t + 20);
    CHECK(s.txt[0].changed);
}

/* After a failed lead, 82 waits for the lead's next period. A new name ends
 * that wait: it asks for its own lead at once. A retry of the same name
 * keeps waiting. */
static void test_waypoint_new_name_cancels_lead_wait(void)
{
    st_sched_t s;
    uint8_t buf[24], cmd = 0;
    st_dgram_cfg_t c = {ST_MODE_TO_BUS, 60000, 60000};
    int64_t t;
    wp_setup(&s);
    CHECK(st_sched_set_cfg(&s, 0x85, &c, 0));
    CHECK(st_sched_set_text(&s, ST_Q_WAYPOINT_NAME, "A", 0));
    t = st_sched_slot(&s, 0x82)->due_ms;
    CHECK(st_sched_next(&s, t, buf, &cmd, NULL) == 9 && cmd == 0x85); /* the lead, pulled forward */
    st_sched_done(&s, 0x85, ST_TX_NO_ECHO, t);
    CHECK(st_sched_slot(&s, 0x85)->due_ms >= t + 60000);
    /* 82 now waits for the lead's next period */
    set_course(&s, t + 1);
    CHECK(st_sched_next(&s, t + 1, buf, &cmd, NULL) == 0);
    CHECK(st_sched_slot(&s, 0x82)->due_ms > t + 60000);
    /* the same name again: still waiting */
    CHECK(st_sched_set_text(&s, ST_Q_WAYPOINT_NAME, "A", t + 500));
    CHECK(st_sched_next(&s, t + 500, buf, &cmd, NULL) == 0);
    /* B: its own lead now, then 82 */
    CHECK(st_sched_set_text(&s, ST_Q_WAYPOINT_NAME, "B", t + 1000));
    sim_wp(&s, t + 1000, t + 1010, true);
    CHECK(g_log.n >= 2 && g_log.cmd[0] == 0x85 && g_log.t[0] == t + 1000 && g_log.cmd[1] == 0x82);
    CHECK(!s.txt[0].changed);
}

/* 82 waits for a lead after a failed attempt; when the lead stops being
 * sendable (disabled, period 0, not to the bus), 82 is due at once and goes
 * on its own. */
static void test_waypoint_lead_disabled_releases_wait(void)
{
    static const st_dgram_cfg_t off[] = {
        {ST_MODE_TO_BUS, 0, 60000},     /* period 0 */
        {ST_MODE_OFF, 60000, 60000},    /* disabled */
        {ST_MODE_TO_SK, 60000, 60000},  /* not to the bus */
    };
    for (size_t k = 0; k < sizeof off / sizeof off[0]; k++) {
        st_sched_t s;
        uint8_t buf[24], cmd = 0;
        st_dgram_cfg_t c = {ST_MODE_TO_BUS, 60000, 60000};
        int64_t t;
        wp_setup(&s);
        CHECK(st_sched_set_cfg(&s, 0x85, &c, 0));
        CHECK(st_sched_set_text(&s, ST_Q_WAYPOINT_NAME, "A", 0));
        t = st_sched_slot(&s, 0x82)->due_ms;
        CHECK(st_sched_next(&s, t, buf, &cmd, NULL) == 9 && cmd == 0x85);
        st_sched_done(&s, 0x85, ST_TX_NO_ECHO, t);
        set_course(&s, t + 1);
        CHECK(st_sched_next(&s, t + 1, buf, &cmd, NULL) == 0);
        CHECK(st_sched_slot(&s, 0x82)->lead_wait && st_sched_slot(&s, 0x82)->due_ms > t + 60000);
        /* the lead goes away: 82 due now, alone */
        CHECK(st_sched_set_cfg(&s, 0x85, &off[k], t + 100));
        CHECK(!st_sched_slot(&s, 0x82)->lead_wait && st_sched_slot(&s, 0x82)->due_ms <= t + 100);
        CHECK(st_sched_next(&s, t + 100, buf, &cmd, NULL) == 8 && cmd == 0x82);
    }
}

/* 82 waits for the lead's next period after a failed attempt. When the lead
 * goes out earlier (its period shortened) and is sent, 82 follows at once
 * instead of waiting for the old deadline. */
static void test_waypoint_lead_ok_releases_wait(void)
{
    st_sched_t s;
    uint8_t buf[24], cmd = 0;
    st_dgram_cfg_t c = {ST_MODE_TO_BUS, 60000, 60000};
    int64_t t, t85;
    wp_setup(&s);
    CHECK(st_sched_set_cfg(&s, 0x85, &c, 0));
    CHECK(st_sched_set_text(&s, ST_Q_WAYPOINT_NAME, "A", 0));
    t = st_sched_slot(&s, 0x82)->due_ms;
    CHECK(st_sched_next(&s, t, buf, &cmd, NULL) == 9 && cmd == 0x85);
    st_sched_done(&s, 0x85, ST_TX_NO_ECHO, t);
    set_course(&s, t + 1);
    CHECK(st_sched_next(&s, t + 1, buf, &cmd, NULL) == 0);
    CHECK(st_sched_slot(&s, 0x82)->lead_wait && st_sched_slot(&s, 0x82)->due_ms > t + 60000);
    /* a shorter lead period: 85 is due well before 82's wait ends */
    c.period_ms = 1000;
    CHECK(st_sched_set_cfg(&s, 0x85, &c, t + 2));
    t85 = st_sched_slot(&s, 0x85)->due_ms;
    CHECK(t85 <= t + 1002);
    set_course(&s, t85);
    CHECK(st_sched_next(&s, t85, buf, &cmd, NULL) == 9 && cmd == 0x85);
    CHECK(st_sched_slot(&s, 0x82)->lead_wait); /* not yet: the lead is on the bus */
    st_sched_done(&s, 0x85, ST_TX_OK, t85 + 10);
    CHECK(!st_sched_slot(&s, 0x82)->lead_wait && st_sched_slot(&s, 0x82)->due_ms <= t85 + 10);
    CHECK(!s.txt[0].changed);
    CHECK(st_sched_next(&s, t85 + 10, buf, &cmd, NULL) == 8 && cmd == 0x82);

    /* a name that changed while the lead was on the bus is not released by
     * it: it asks for its own lead */
    wp_setup(&s);
    c.period_ms = 60000;
    CHECK(st_sched_set_cfg(&s, 0x85, &c, 0));
    CHECK(st_sched_set_text(&s, ST_Q_WAYPOINT_NAME, "A", 0));
    t = st_sched_slot(&s, 0x82)->due_ms;
    CHECK(st_sched_next(&s, t, buf, &cmd, NULL) == 9 && cmd == 0x85);
    CHECK(st_sched_set_text(&s, ST_Q_WAYPOINT_NAME, "B", t + 5));
    st_sched_done(&s, 0x85, ST_TX_OK, t + 10);
    CHECK(s.txt[0].changed);
}

int main(void)
{
    RUN(test_init);
    RUN(test_nothing_due_early_and_rates);
    RUN(test_priority);
    RUN(test_stale);
    RUN(test_native_hold);
    RUN(test_native_holds_same_quantity);
    RUN(test_hold_matrix);
    RUN(test_held_by);
    RUN(test_hold_needs_a_value);
    RUN(test_retries_reset_when_skipped);
    RUN(test_other_modes_not_held);
    RUN(test_recheck_same_quantity);
    RUN(test_two_bridges);
    RUN(test_two_bridges_same_wait);
    RUN(test_two_bridges_log_split);
    RUN(test_two_bridges_random_phase);
    RUN(test_two_bridges_takeover);
    RUN(test_retries);
    RUN(test_once_step);
    RUN(test_tx_safety);
    RUN(test_no_catch_up);
    RUN(test_set_cfg);
    RUN(test_next_due);
    RUN(test_heading_only);
    RUN(test_has_value);
    RUN(test_text_store);
    RUN(test_waypoint_order);
    RUN(test_waypoint_change_in_flight);
    RUN(test_waypoint_recheck);
    RUN(test_waypoint_recheck_native);
    RUN(test_waypoint_lead_fails);
    RUN(test_waypoint_new_name_waits_for_numbers);
    RUN(test_waypoint_new_same_stored_name);
    RUN(test_waypoint_standalone_fails);
    RUN(test_waypoint_new_name_cancels_lead_wait);
    RUN(test_waypoint_lead_disabled_releases_wait);
    RUN(test_waypoint_lead_ok_releases_wait);
    return test_report();
}
