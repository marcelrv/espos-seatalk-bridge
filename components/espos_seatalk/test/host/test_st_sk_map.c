/*
 * SPDX-FileCopyrightText: 2026 Marcel Verpaalen
 * SPDX-License-Identifier: Apache-2.0
 */
/* Host unit tests for the Signal K adapter's pure part, and a check that
 * config/seatalk.json agrees with st_codec_table(). */
#define _CRT_SECURE_NO_WARNINGS
#include <math.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "st_sk_map.h"
#include "test_util.h"

#define PI 3.14159265358979323846

#define CHECK_NEAR(a, b, eps)                                                    \
    do {                                                                         \
        const double va_ = (double)(a);                                          \
        const double vb_ = (double)(b);                                          \
        if (!(fabs(va_ - vb_) <= (double)(eps))) {                               \
            printf("%s:%d: CHECK_NEAR failed: %s ~ %s\n    expected %.9g, actual %.9g\n", \
                   __FILE__, __LINE__, #a, #b, vb_, va_);                        \
            g_failures++;                                                        \
        }                                                                        \
    } while (0)

static void test_path_table(void)
{
    CHECK(strcmp(st_sk_path_of(ST_Q_DEPTH_BELOW_TRANSDUCER), "environment.depth.belowTransducer") == 0);
    CHECK(strcmp(st_sk_path_of(ST_Q_WIND_ANGLE_APPARENT), "environment.wind.angleApparent") == 0);
    CHECK(strcmp(st_sk_path_of(ST_Q_WIND_SPEED_APPARENT), "environment.wind.speedApparent") == 0);
    CHECK(strcmp(st_sk_path_of(ST_Q_SPEED_THROUGH_WATER), "navigation.speedThroughWater") == 0);
    CHECK(strcmp(st_sk_path_of(ST_Q_TRIP_LOG), "navigation.trip.log") == 0);
    CHECK(strcmp(st_sk_path_of(ST_Q_TOTAL_LOG), "navigation.log") == 0);
    CHECK(strcmp(st_sk_path_of(ST_Q_WATER_TEMPERATURE), "environment.water.temperature") == 0);
    CHECK(strcmp(st_sk_path_of(ST_Q_SPEED_OVER_GROUND), "navigation.speedOverGround") == 0);
    CHECK(strcmp(st_sk_path_of(ST_Q_COURSE_OVER_GROUND_MAGNETIC), "navigation.courseOverGroundMagnetic") == 0);
    CHECK(strcmp(st_sk_path_of(ST_Q_HEADING_MAGNETIC), "navigation.headingMagnetic") == 0);
    CHECK(strcmp(st_sk_path_of(ST_Q_RUDDER_ANGLE), "steering.rudderAngle") == 0);
    CHECK(st_sk_path_of(ST_Q_LAMP_LEVEL) == NULL);
    CHECK(st_sk_path_of(ST_Q_NONE) == NULL);

    /* At most one row per quantity; every row with a src has its own filter. */
    size_t n = 0;
    const st_sk_qpath_t *t = st_sk_qpaths(&n);
    CHECK_EQ_INT(n, 11);
    int with_src = 0;
    for (size_t i = 0; i < n; i++) {
        CHECK(t[i].q > ST_Q_NONE && t[i].q < ST_Q_COUNT);
        CHECK(t[i].path != NULL && t[i].path[0] != '\0');
        for (size_t j = i + 1; j < n; j++) {
            CHECK(t[i].q != t[j].q);
        }
        if (t[i].src) { /* NULL = decode-only */
            CHECK(strlen(t[i].src) + 4 <= 15); /* "src_<short>" fits an NVS key */
            CHECK_EQ_INT(st_sk_src_index(t[i].q), with_src);
            with_src++;
        } else {
            CHECK_EQ_INT(st_sk_src_index(t[i].q), -1);
        }
    }
    CHECK_EQ_INT(with_src, ST_SK_N_SRC);
    CHECK_EQ_INT(st_sk_src_index(ST_Q_LAMP_LEVEL), -1);
    CHECK_EQ_INT(st_sk_src_index(ST_Q_NONE), -1);
}

static void test_subs(void)
{
    size_t n = 0;
    const st_sk_sub_t *s = st_sk_subs(&n);
    CHECK_EQ_INT(n, 14);
    CHECK_EQ_INT(n, ST_SK_N_SUBS);
    int direct = 0, hdg = 0, cog = 0, var = 0;
    for (size_t i = 0; i < n; i++) {
        switch (s[i].role) {
        case ST_SK_ROLE_DIRECT:
            direct++;
            CHECK(strcmp(s[i].path, st_sk_path_of(s[i].q)) == 0);
            break;
        case ST_SK_ROLE_TRUE_HDG:
            hdg++;
            CHECK_EQ_INT(s[i].q, ST_Q_HEADING_MAGNETIC);
            CHECK(strcmp(s[i].path, "navigation.headingTrue") == 0);
            break;
        case ST_SK_ROLE_TRUE_COG:
            cog++;
            CHECK_EQ_INT(s[i].q, ST_Q_COURSE_OVER_GROUND_MAGNETIC);
            CHECK(strcmp(s[i].path, "navigation.courseOverGroundTrue") == 0);
            break;
        case ST_SK_ROLE_VARIATION:
            var++;
            CHECK(strcmp(s[i].path, "navigation.magneticVariation") == 0);
            break;
        }
        const bool wind = s[i].q == ST_Q_WIND_ANGLE_APPARENT || s[i].q == ST_Q_WIND_SPEED_APPARENT;
        CHECK_EQ_INT(s[i].period_ms, wind ? 500 : 1000);
    }
    CHECK_EQ_INT(direct, 11);
    CHECK_EQ_INT(hdg, 1);
    CHECK_EQ_INT(cog, 1);
    CHECK_EQ_INT(var, 1);
}

static void test_own_source(void)
{
    CHECK(st_sk_is_own_source("espos-f768", "espos-f768"));
    CHECK(st_sk_is_own_source("espos-f768.XX", "espos-f768"));
    CHECK(st_sk_is_own_source("espos-f768.", "espos-f768"));
    CHECK(!st_sk_is_own_source("espos-f7680", "espos-f768"));
    CHECK(!st_sk_is_own_source("espos-f76", "espos-f768"));
    CHECK(!st_sk_is_own_source("espos-f768x.XX", "espos-f768"));
    CHECK(!st_sk_is_own_source("can0.115", "espos-f768"));
    CHECK(!st_sk_is_own_source("", "espos-f768"));
    CHECK(!st_sk_is_own_source(NULL, "espos-f768")); /* NULL source is foreign */
    CHECK(!st_sk_is_own_source("espos-f768", NULL));
    CHECK(!st_sk_is_own_source("espos-f768", ""));
}

static void test_wrap(void)
{
    CHECK_NEAR(st_sk_wrap_2pi(0.0), 0.0, 1e-12);
    CHECK_NEAR(st_sk_wrap_2pi(1.0), 1.0, 1e-12);
    CHECK_NEAR(st_sk_wrap_2pi(-0.5), 2 * PI - 0.5, 1e-12);
    CHECK_NEAR(st_sk_wrap_2pi(2 * PI + 0.25), 0.25, 1e-12);
    CHECK_NEAR(st_sk_wrap_2pi(-2 * PI - 0.25), 2 * PI - 0.25, 1e-12);
    CHECK_NEAR(st_sk_wrap_2pi(2 * PI), 0.0, 1e-12);
    for (double x = -20; x < 20; x += 0.37) {
        const double w = st_sk_wrap_2pi(x);
        CHECK(w >= 0.0 && w < 2 * PI);
    }
    /* A tiny negative value must not round up to exactly 2pi. */
    CHECK(st_sk_wrap_2pi(-1e-18) < 2 * PI);
}

static void test_parse_value(void)
{
    double v = -1;
    CHECK_EQ_INT(st_sk_parse_value("1.5", &v), ST_SK_VAL_NUMBER);
    CHECK_NEAR(v, 1.5, 1e-12);
    CHECK_EQ_INT(st_sk_parse_value("-0.25", &v), ST_SK_VAL_NUMBER);
    CHECK_NEAR(v, -0.25, 1e-12);
    CHECK_EQ_INT(st_sk_parse_value("3", &v), ST_SK_VAL_NUMBER);
    CHECK_NEAR(v, 3.0, 1e-12);
    CHECK_EQ_INT(st_sk_parse_value("1e2", &v), ST_SK_VAL_NUMBER);
    CHECK_NEAR(v, 100.0, 1e-9);
    CHECK_EQ_INT(st_sk_parse_value(" 7 ", &v), ST_SK_VAL_NUMBER);
    CHECK_NEAR(v, 7.0, 1e-12);
    CHECK_EQ_INT(st_sk_parse_value("null", &v), ST_SK_VAL_NULL);
    CHECK_EQ_INT(st_sk_parse_value("null ", &v), ST_SK_VAL_NULL);

    CHECK_EQ_INT(st_sk_parse_value("1.5x", &v), ST_SK_VAL_BAD);
    CHECK_EQ_INT(st_sk_parse_value("1.5 2", &v), ST_SK_VAL_BAD);
    CHECK_EQ_INT(st_sk_parse_value("", &v), ST_SK_VAL_BAD);
    CHECK_EQ_INT(st_sk_parse_value("-", &v), ST_SK_VAL_BAD);
    CHECK_EQ_INT(st_sk_parse_value("\"1.5\"", &v), ST_SK_VAL_BAD);
    CHECK_EQ_INT(st_sk_parse_value("{\"value\":1}", &v), ST_SK_VAL_BAD);
    CHECK_EQ_INT(st_sk_parse_value("[1]", &v), ST_SK_VAL_BAD);
    CHECK_EQ_INT(st_sk_parse_value("true", &v), ST_SK_VAL_BAD);
    CHECK_EQ_INT(st_sk_parse_value("nullx", &v), ST_SK_VAL_BAD);
    CHECK_EQ_INT(st_sk_parse_value("NaN", &v), ST_SK_VAL_BAD);
    CHECK_EQ_INT(st_sk_parse_value("Infinity", &v), ST_SK_VAL_BAD);
    CHECK_EQ_INT(st_sk_parse_value("-inf", &v), ST_SK_VAL_BAD);
    CHECK_EQ_INT(st_sk_parse_value("0x10", &v), ST_SK_VAL_BAD);
    CHECK_EQ_INT(st_sk_parse_value("1e999", &v), ST_SK_VAL_BAD); /* overflows to inf */
    CHECK_EQ_INT(st_sk_parse_value(NULL, &v), ST_SK_VAL_BAD);
}

static void test_derive_mag(void)
{
    double m = -1;
    const int64_t now = 1000000;
    const double var = 0.05;

    /* Normal case: no direct value ever, variation fresh. */
    CHECK(st_sk_derive_mag(true, now, 1.0, ST_SK_NEVER, var, now - 1000, 5000, &m));
    CHECK_NEAR(m, 0.95, 1e-12);

    /* Wraps below zero and above 2pi. */
    CHECK(st_sk_derive_mag(true, now, 0.02, ST_SK_NEVER, var, now, 5000, &m));
    CHECK_NEAR(m, 2 * PI - 0.03, 1e-12);
    CHECK(st_sk_derive_mag(true, now, 2 * PI - 0.01, ST_SK_NEVER, -var, now, 5000, &m));
    CHECK_NEAR(m, 0.04, 1e-12);

    /* Disabled. */
    CHECK(!st_sk_derive_mag(false, now, 1.0, ST_SK_NEVER, var, now, 5000, &m));

    /* Direct magnetic fresh (<= stale_ms) always wins; stale it does not. */
    CHECK(!st_sk_derive_mag(true, now, 1.0, now - 5000, var, now, 5000, &m));
    CHECK(!st_sk_derive_mag(true, now, 1.0, now - 100, var, now, 5000, &m));
    CHECK(st_sk_derive_mag(true, now, 1.0, now - 5001, var, now, 5000, &m));

    /* Variation unknown, too old (> 10 min), or just inside. */
    CHECK(!st_sk_derive_mag(true, now, 1.0, ST_SK_NEVER, var, ST_SK_NEVER, 5000, &m));
    CHECK(!st_sk_derive_mag(true, now, 1.0, ST_SK_NEVER, var, now - ST_SK_VARIATION_MAX_AGE_MS - 1, 5000, &m));
    CHECK(st_sk_derive_mag(true, now, 1.0, ST_SK_NEVER, var, now - ST_SK_VARIATION_MAX_AGE_MS, 5000, &m));

    /* Non-finite inputs. */
    CHECK(!st_sk_derive_mag(true, now, NAN, ST_SK_NEVER, var, now, 5000, &m));
    CHECK(!st_sk_derive_mag(true, now, 1.0, ST_SK_NEVER, NAN, now, 5000, &m));
}

static int64_t tms(const char *s)
{
    int64_t v = -1;
    CHECK(st_sk_parse_time(s, &v));
    return v;
}

static void test_parse_time(void)
{
    CHECK(tms("1970-01-01T00:00:00Z") == 0);
    CHECK(tms("2000-03-01T00:00:00Z") == 951868800000LL);
    CHECK(tms("2024-02-29T12:34:56.789Z") == 1709210096789LL);
    CHECK(tms("2026-11-30T22:36:07.693Z") == 1796078167693LL);
    CHECK(tms("2026-11-30T22:36:07.6Z") == 1796078167600LL);
    CHECK(tms("2026-11-30T22:36:07.693999Z") == 1796078167693LL);
    CHECK(tms("2026-12-01T00:36:07.693+02:00") == 1796078167693LL);
    CHECK(tms("2026-11-30T17:06:07.693-05:30") == 1796078167693LL);
    CHECK(tms("2026-11-30t22:36:07.693z") == 1796078167693LL);
    CHECK(tms("2027-01-01T00:00:00Z") - tms("2026-12-31T23:59:59Z") == 1000);

    static const char *const bad[] = {"", "2026", "2026-11-30", "2026-11-30T22:36:07", "2026-11-30 22:36:07Z",
                                      "2026-13-01T00:00:00Z", "2026-00-01T00:00:00Z", "2026-02-29T00:00:00Z",
                                      "2026-01-00T00:00:00Z", "2026-01-01T24:00:00Z", "2026-01-01T00:60:00Z",
                                      "2026-01-01T00:00:61Z", "2026-01-01T00:00:00.Z", "2026-01-01T00:00:00Zx",
                                      "2026-01-01T00:00:00+2:00", "2026-01-01T00:00:00+02:60", "1969-12-31T23:59:59Z",
                                      "-026-01-01T00:00:00Z"};
    int64_t v = 7;
    for (size_t i = 0; i < sizeof bad / sizeof bad[0]; i++) {
        CHECK(!st_sk_parse_time(bad[i], &v));
    }
    CHECK(!st_sk_parse_time(NULL, &v));
    CHECK(v == 7); /* untouched */
}

#define OLD_TS "2026-11-30T22:36:07.693Z"

static const char *iso_at(int sec)
{
    static char b[48];
    snprintf(b, sizeof b, "2026-12-01T21:%02d:%02d.000Z", sec / 60, sec % 60);
    return b;
}

static const char *iso_ms(int64_t ms)
{
    static char b[48];
    snprintf(b, sizeof b, "2026-12-01T21:%02d:%02d.%03dZ", (int)(ms / 60000), (int)(ms / 1000 % 60), (int)(ms % 1000));
    return b;
}

/* The case from the bench: one live source, and one that recomputes a value
 * with the timestamp of yesterday, in either order. */
static void test_age_two_sources(void)
{
    for (int old_first = 0; old_first < 2; old_first++) {
        st_sk_age_t a;
        int64_t newest = ST_SK_NEVER;
        int old_ok = 0;
        memset(&a, 0, sizeof a);
        for (int s = 0; s < 60; s++) {
            const int64_t now = 1000000 + s * 1000;
            if (old_first && st_sk_age_fresh(&a, &newest, "derived-data", OLD_TS, now, 5000)) old_ok++;
            CHECK(st_sk_age_fresh(&a, &newest, "sksim", iso_at(s), now + 1, 5000));
            if (!old_first && st_sk_age_fresh(&a, &newest, "derived-data", OLD_TS, now + 2, 5000)) old_ok++;
        }
        /* Live first: never. Old first: once, with nothing to compare with. */
        CHECK_EQ_INT(old_ok, old_first ? 1 : 0);
    }
}

static void test_age_rules(void)
{
    st_sk_age_t a;
    int64_t newest = ST_SK_NEVER;
    memset(&a, 0, sizeof a);

    /* No usable timestamp: always accepted, and nothing is remembered. */
    CHECK(st_sk_age_fresh(&a, &newest, "x", NULL, 0, 5000));
    CHECK(st_sk_age_fresh(&a, &newest, "x", "soon", 99999, 5000));
    CHECK(newest == ST_SK_NEVER && !a.e[0].used);

    /* Same timestamp: fresh until the limit, boundary included; advancing
     * makes it fresh again. A NULL source is a source like any other. */
    CHECK(st_sk_age_fresh(&a, &newest, NULL, iso_at(0), 1000, 5000));
    CHECK(st_sk_age_fresh(&a, &newest, NULL, iso_at(0), 6000, 5000));
    CHECK(!st_sk_age_fresh(&a, &newest, NULL, iso_at(0), 6001, 5000));
    CHECK(!st_sk_age_fresh(&a, &newest, NULL, iso_at(0), 900000, 5000));
    CHECK(st_sk_age_fresh(&a, &newest, NULL, iso_at(1), 901000, 5000));
    CHECK(st_sk_age_fresh(&a, &newest, NULL, iso_at(60), 960000, 5000));

    /* A slightly older timestamp (out of order) does not renew the age. */
    CHECK(st_sk_age_fresh(&a, &newest, NULL, iso_at(58), 960100, 5000));
    CHECK(!st_sk_age_fresh(&a, &newest, NULL, iso_at(59), 965001, 5000));

    /* A clock that is behind: the first update is refused, the rest pass. */
    CHECK(!st_sk_age_fresh(&a, &newest, "slow", "2026-12-01T19:00:00Z", 965100, 5000));
    CHECK(!st_sk_age_fresh(&a, &newest, "slow", "2026-12-01T19:00:00z", 965200, 5000));
    CHECK(st_sk_age_fresh(&a, &newest, "slow", "2026-12-01T19:00:01Z", 966100, 5000));

    /* A clock far in the future blocks nobody who advances. */
    CHECK(st_sk_age_fresh(&a, &newest, "future", "2036-01-01T00:00:00Z", 966200, 5000));
    CHECK(st_sk_age_fresh(&a, &newest, NULL, iso_at(61), 966300, 5000));
    CHECK(st_sk_age_fresh(&a, &newest, "slow", "2026-12-01T19:00:02Z", 966400, 5000));
    /* When it is corrected, its updates are lost for the limit after the
     * jump, then pass and keep passing. */
    CHECK(!st_sk_age_fresh(&a, &newest, "future", iso_at(62), 967000, 5000));
    CHECK(!st_sk_age_fresh(&a, &newest, "future", iso_at(63), 968000, 5000));
    CHECK(!st_sk_age_fresh(&a, &newest, "future", iso_at(66), 971200, 5000));
    CHECK(!st_sk_age_fresh(&a, &newest, "future", iso_at(67), 972000, 5000));
    CHECK(st_sk_age_fresh(&a, &newest, "future", iso_at(68), 972100, 5000));
    for (int s = 1; s < 60; s++) {
        CHECK(st_sk_age_fresh(&a, &newest, "future", iso_at(68 + s), 972100 + s * 1000, 5000));
    }
    /* A clock that is set forward (faster than time) is a jump as well. */
    CHECK(!st_sk_age_fresh(&a, &newest, "future", iso_at(400), 1032100, 5000));
    for (int s = 1; s < 6; s++) {
        CHECK(!st_sk_age_fresh(&a, &newest, "future", iso_at(400 + s), 1032100 + s * 1000, 5000));
    }
    for (int s = 6; s < 30; s++) {
        CHECK(st_sk_age_fresh(&a, &newest, "future", iso_at(400 + s), 1032100 + s * 1000, 5000));
    }

    /* One source alternating between two old timestamps never renews itself. */
    memset(&a, 0, sizeof a);
    newest = ST_SK_NEVER;
    CHECK(st_sk_age_fresh(&a, &newest, "x", iso_at(100), 0, 5000));
    for (int t = 6000; t < 60000; t += 1000) {
        CHECK(!st_sk_age_fresh(&a, &newest, "x", iso_at(90), t, 5000));
        CHECK(!st_sk_age_fresh(&a, &newest, "x", iso_at(100), t + 500, 5000));
    }
    /* A live source that mixes in an old backlog under the same label: the
     * old part is never accepted. The live part passes again once the
     * backlog stops. */
    for (int s = 0; s < 30; s++) {
        st_sk_age_fresh(&a, &newest, "x", iso_at(200 + s), 100000 + s * 1000, 5000);
        CHECK(!st_sk_age_fresh(&a, &newest, "x", iso_at(120 + s), 100500 + s * 1000, 5000));
    }
    CHECK(!st_sk_age_fresh(&a, &newest, "x", iso_at(230), 130000, 5000));
    for (int s = 31; s < 60; s++) {
        CHECK_EQ_INT(st_sk_age_fresh(&a, &newest, "x", iso_at(200 + s), 100000 + s * 1000, 5000), s > 35);
    }

    /* More sources than entries. Fixed timestamps: each is accepted for the
     * limit at most, whoever comes round. Advancing: the first four are. */
    for (int adv = 0; adv < 2; adv++) {
        int late = 0, first4 = 0, fifth = 0;
        memset(&a, 0, sizeof a);
        newest = ST_SK_NEVER;
        for (int s = 0; s < 30; s++) {
            for (int i = 0; i < 5; i++) {
                char name[16];
                snprintf(name, sizeof name, "s%d", i);
                const bool ok = st_sk_age_fresh(&a, &newest, name, iso_at(adv ? 100 + s : 100), s * 1000 + i, 5000);
                if (ok && s > 5) late++;
                if (ok && i < 4) first4++;
                if (ok && i == 4) fifth++;
            }
        }
        CHECK_EQ_INT(fifth, 0);
        CHECK_EQ_INT(late, adv ? 24 * 4 : 0);
        if (adv) CHECK_EQ_INT(first4, 30 * 4);
    }
    /* A quiet source gives up its entry; heard again it counts as new, so an
     * old value stays refused. */
    CHECK(st_sk_age_fresh(&a, &newest, "late", iso_at(200), 60000, 5000));
    CHECK(!st_sk_age_fresh(&a, &newest, "s0", iso_at(100), 60100, 5000));

    /* The limit is per call: variation is slow. */
    memset(&a, 0, sizeof a);
    newest = ST_SK_NEVER;
    CHECK(st_sk_age_fresh(&a, &newest, "v", iso_at(0), 0, ST_SK_VARIATION_MAX_AGE_MS));
    CHECK(st_sk_age_fresh(&a, &newest, "v", iso_at(0), ST_SK_VARIATION_MAX_AGE_MS, ST_SK_VARIATION_MAX_AGE_MS));
    CHECK(!st_sk_age_fresh(&a, &newest, "v", iso_at(0), ST_SK_VARIATION_MAX_AGE_MS + 1, ST_SK_VARIATION_MAX_AGE_MS));
}

/* Buffered readings sent in a burst after the live one are never accepted. */
static void test_age_buffered(void)
{
    st_sk_age_t a;
    int64_t newest = ST_SK_NEVER;
    int ok = 0;
    memset(&a, 0, sizeof a);
    CHECK(st_sk_age_fresh(&a, &newest, "x", iso_at(100), 0, 5000));
    for (int k = 1; k < 40; k++) {
        if (st_sk_age_fresh(&a, &newest, "x", iso_at(80), k * 1000, 5000)) ok++;
        if (st_sk_age_fresh(&a, &newest, "x", iso_at(90), k * 1000 + 100, 5000)) ok++;
    }
    CHECK_EQ_INT(ok, 0);
}

/* Sources that keep sending a frozen timestamp give up their entries. */
static void test_age_frozen(void)
{
    st_sk_age_t a;
    int64_t newest = ST_SK_NEVER;
    int frozen_late = 0, live_ok = 0;
    memset(&a, 0, sizeof a);
    for (int s = 0; s < 60; s++) {
        for (int i = 0; i < 4; i++) {
            char name[16];
            snprintf(name, sizeof name, "f%d", i);
            const bool ok = st_sk_age_fresh(&a, &newest, name, iso_at(100), s * 1000 + i, 5000);
            if (ok && s >= 6) frozen_late++;
        }
        if (st_sk_age_fresh(&a, &newest, "live", iso_at(200 + s), s * 1000 + 10, 5000)) live_ok++;
    }
    CHECK_EQ_INT(frozen_late, 0);
    CHECK_EQ_INT(live_ok, 55); /* from 5 s on, when the frozen ones have expired */
}

/* A source silent for ten minutes that resumes in real time is accepted. */
static void test_age_silent(void)
{
    st_sk_age_t a;
    int64_t newest = ST_SK_NEVER;
    memset(&a, 0, sizeof a);
    for (int s = 0; s < 6; s++) {
        CHECK(st_sk_age_fresh(&a, &newest, "x", iso_at(s), s * 1000, 5000));
    }
    CHECK(st_sk_age_fresh(&a, &newest, "x", iso_at(605), 605000, 5000));
    CHECK(st_sk_age_fresh(&a, &newest, "x", iso_at(606), 606000, 5000));
}

/* The edges of an advance and of out of order. */
static void test_age_edges(void)
{
    st_sk_age_t a;
    int64_t newest = ST_SK_NEVER;
    memset(&a, 0, sizeof a);
    CHECK(st_sk_age_fresh(&a, &newest, "x", iso_ms(10000), 0, 5000));
    /* 3000 ms after its last advance: up to 8000 ms ahead is an advance,
     * one more is a jump. */
    CHECK(st_sk_age_fresh(&a, &newest, "x", iso_ms(10500), 500, 5000));
    CHECK(st_sk_age_fresh(&a, &newest, "x", iso_ms(18500), 3500, 5000));
    CHECK(st_sk_age_fresh(&a, &newest, "x", iso_ms(19500), 4500, 5000));
    memset(&a, 0, sizeof a);
    newest = ST_SK_NEVER;
    CHECK(st_sk_age_fresh(&a, &newest, "x", iso_ms(10000), 0, 5000));
    CHECK(st_sk_age_fresh(&a, &newest, "x", iso_ms(10500), 500, 5000));
    CHECK(!st_sk_age_fresh(&a, &newest, "x", iso_ms(18501), 3500, 5000)); /* a jump */
    CHECK(!st_sk_age_fresh(&a, &newest, "x", iso_ms(19501), 4500, 5000));
    /* The same on a first sighting is no jump: judged as a new source. */
    memset(&a, 0, sizeof a);
    newest = ST_SK_NEVER;
    CHECK(st_sk_age_fresh(&a, &newest, "x", iso_ms(10000), 0, 5000));
    CHECK(st_sk_age_fresh(&a, &newest, "x", iso_ms(18001), 3000, 5000));
    /* Back by the limit is out of order, by more is a jump. */
    memset(&a, 0, sizeof a);
    newest = ST_SK_NEVER;
    CHECK(st_sk_age_fresh(&a, &newest, "x", iso_ms(10000), 0, 5000));
    CHECK(st_sk_age_fresh(&a, &newest, "x", iso_ms(5000), 1000, 5000));
    CHECK(st_sk_age_fresh(&a, &newest, "x", iso_ms(10500), 2000, 5000));
    memset(&a, 0, sizeof a);
    newest = ST_SK_NEVER;
    CHECK(st_sk_age_fresh(&a, &newest, "x", iso_ms(10000), 0, 5000));
    CHECK(st_sk_age_fresh(&a, &newest, "x", iso_ms(10500), 500, 5000));
    CHECK(st_sk_age_fresh(&a, &newest, "x", iso_ms(5500), 1000, 5000)); /* out of order */
    CHECK(!st_sk_age_fresh(&a, &newest, "x", iso_ms(5499), 1500, 5000)); /* a jump */
}

/* The first value from a source can be an old one from the server's cache. */
static void test_age_cached(void)
{
    for (int other = 0; other < 2; other++) {
        st_sk_age_t a;
        int64_t newest = ST_SK_NEVER;
        memset(&a, 0, sizeof a);
        if (other) { /* another path has live data: its own table, the same newest */
            st_sk_age_t other_path;
            memset(&other_path, 0, sizeof other_path);
            CHECK(st_sk_age_fresh(&other_path, &newest, "gps", iso_at(500), 0, 5000));
        }
        CHECK_EQ_INT(st_sk_age_fresh(&a, &newest, "x", iso_at(320), 100, 5000), !other);
        for (int s = 1; s < 30; s++) {
            CHECK(st_sk_age_fresh(&a, &newest, "x", iso_at(500 + s), 100 + s * 1000, 5000));
        }
    }

    /* A slow source: the live value comes well after the cached one, and the
     * new timestamp then ages like any other. */
    st_sk_age_t a;
    int64_t newest = ST_SK_NEVER;
    memset(&a, 0, sizeof a);
    CHECK(st_sk_age_fresh(&a, &newest, "x", iso_at(320), 0, 5000));
    CHECK(st_sk_age_fresh(&a, &newest, "x", iso_at(500), 8000, 5000));
    CHECK(st_sk_age_fresh(&a, &newest, "x", iso_at(500), 13000, 5000));
    CHECK(!st_sk_age_fresh(&a, &newest, "x", iso_at(500), 13001, 5000));

    /* Old at first, then a step forward that is still old: refused. */
    memset(&a, 0, sizeof a);
    newest = ST_SK_NEVER;
    CHECK(st_sk_age_fresh(&a, &newest, "gps", iso_at(500), 0, 5000));
    CHECK(!st_sk_age_fresh(&a, &newest, "x", iso_at(100), 100, 5000));
    CHECK(!st_sk_age_fresh(&a, &newest, "x", iso_at(160), 1100, 5000));
    CHECK(!st_sk_age_fresh(&a, &newest, "x", iso_at(220), 2100, 5000));
}

/* A server that repeats the last timestamp for a minute: live again at real
 * time is accepted at once. */
static void test_age_repeat(void)
{
    st_sk_age_t a;
    int64_t newest = ST_SK_NEVER;
    memset(&a, 0, sizeof a);
    for (int s = 0; s < 20; s++) {
        CHECK(st_sk_age_fresh(&a, &newest, "x", iso_at(s), s * 1000, 5000));
    }
    for (int s = 20; s < 80; s++) {
        st_sk_age_fresh(&a, &newest, "x", iso_at(19), s * 1000, 5000);
    }
    for (int s = 80; s < 100; s++) {
        CHECK(st_sk_age_fresh(&a, &newest, "x", iso_at(s), s * 1000, 5000));
    }
}

/* Both spellings of the date separator and the zone are one timestamp. */
static void test_age_spelling(void)
{
    st_sk_age_t a;
    int64_t newest = ST_SK_NEVER;
    memset(&a, 0, sizeof a);
    CHECK(st_sk_age_fresh(&a, &newest, "x", "2026-12-01T21:00:00Z", 0, 5000));
    CHECK(st_sk_age_fresh(&a, &newest, "x", "2026-12-01t21:00:00z", 5000, 5000));
    CHECK(!st_sk_age_fresh(&a, &newest, "x", "2026-12-01t21:00:00Z", 5001, 5000));
    CHECK(!st_sk_age_fresh(&a, &newest, "x", "2026-12-01T21:00:00z", 9000, 5000));
    CHECK(st_sk_age_fresh(&a, &newest, "x", "2026-12-01t21:00:01Z", 9100, 5000));
}

/* A jump ends only with an update that advances after the limit. */
static void test_age_jump_release(void)
{
    st_sk_age_t a;
    int64_t newest = ST_SK_NEVER;
    memset(&a, 0, sizeof a);
    CHECK(st_sk_age_fresh(&a, &newest, "x", iso_at(100), 0, 5000));
    CHECK(!st_sk_age_fresh(&a, &newest, "x", iso_at(50), 1000, 5000)); /* rewind */
    CHECK(!st_sk_age_fresh(&a, &newest, "x", iso_at(51), 2000, 5000)); /* one advance */
    for (int t = 3000; t <= 7000; t += 500) { /* then repeats, also after the limit */
        CHECK(!st_sk_age_fresh(&a, &newest, "x", iso_at(51), t, 5000));
    }

    memset(&a, 0, sizeof a);
    newest = ST_SK_NEVER;
    CHECK(st_sk_age_fresh(&a, &newest, "x", iso_at(100), 0, 5000));
    for (int s = 1; s < 30; s++) { /* rewound, and advancing steadily */
        CHECK_EQ_INT(st_sk_age_fresh(&a, &newest, "x", iso_at(50 + s), s * 1000, 5000), s > 6);
    }
}

/* A stranger that would be refused as too old takes no entry. */
static void test_age_no_evict(void)
{
    st_sk_age_t a, before;
    int64_t newest = ST_SK_NEVER;
    memset(&a, 0, sizeof a);
    CHECK(st_sk_age_fresh(&a, &newest, "frozen", iso_at(100), 0, 5000));
    for (int s = 1; s <= 10; s++) {
        for (int i = 1; i < 4; i++) {
            char name[16];
            snprintf(name, sizeof name, "a%d", i);
            CHECK(st_sk_age_fresh(&a, &newest, name, iso_at(200 + s), s * 1000, 5000));
        }
    }
    before = a;
    CHECK(!st_sk_age_fresh(&a, &newest, "old", iso_at(100), 10500, 5000));
    CHECK(memcmp(&a, &before, sizeof a) == 0); /* nothing evicted, nothing noted */
    CHECK(!a.evicted);
    CHECK(st_sk_age_fresh(&a, &newest, "live", iso_at(211), 10600, 5000));
    CHECK(a.evicted);

    /* Exactly the limit older is not too old: it takes the entry. */
    memset(&a, 0, sizeof a);
    newest = ST_SK_NEVER;
    CHECK(st_sk_age_fresh(&a, &newest, "frozen", iso_at(100), 0, 5000));
    for (int s = 1; s <= 10; s++) {
        for (int i = 1; i < 4; i++) {
            char name[16];
            snprintf(name, sizeof name, "a%d", i);
            st_sk_age_fresh(&a, &newest, name, iso_at(200 + s), s * 1000, 5000);
        }
    }
    CHECK(st_sk_age_fresh(&a, &newest, "edge", iso_at(205), 10500, 5000));
    CHECK(a.evicted);

    /* With a free entry it is stored, and still refused. */
    memset(&a, 0, sizeof a);
    newest = ST_SK_NEVER;
    CHECK(st_sk_age_fresh(&a, &newest, "gps", iso_at(200), 0, 5000));
    CHECK(!st_sk_age_fresh(&a, &newest, "old", iso_at(100), 100, 5000));
    CHECK(a.e[1].used);
}

/* The entry whose timestamp changed longest ago is the one to give up, and
 * a jump counts as a change. */
static void test_age_evict_order(void)
{
    static const int ts[4] = {100, 102, 101, 103};
    int64_t ms[4];
    st_sk_age_t a;
    int64_t newest = ST_SK_NEVER;
    memset(&a, 0, sizeof a);
    for (int i = 0; i < 4; i++) {
        char name[16];
        snprintf(name, sizeof name, "a%d", i);
        CHECK(st_sk_parse_time(iso_at(ts[i]), &ms[i]));
        CHECK(st_sk_age_fresh(&a, &newest, name, iso_at(ts[i]), i, 5000));
    }
    CHECK(!st_sk_age_fresh(&a, &newest, "n0", iso_at(200), 5000, 5000)); /* none past the limit */
    CHECK(!a.evicted);
    st_sk_age_fresh(&a, &newest, "n0", iso_at(200), 5010, 5000); /* takes a0 */
    CHECK(a.evicted && a.evicted_ms == ms[0]);
    st_sk_age_fresh(&a, &newest, "n1", iso_at(201), 5011, 5000); /* takes a1 */
    CHECK(a.evicted_ms == ms[1]);
    st_sk_age_fresh(&a, &newest, "n2", iso_at(202), 5012, 5000); /* takes a2 */
    CHECK(a.evicted_ms == ms[1]); /* the newest of them stays */

    /* A source that was frozen and jumps is not eligible at once. */
    memset(&a, 0, sizeof a);
    newest = ST_SK_NEVER;
    CHECK(st_sk_age_fresh(&a, &newest, "frozen", iso_at(100), 0, 5000));
    CHECK(st_sk_age_fresh(&a, &newest, "frozen", iso_at(101), 1000, 5000));
    for (int s = 1; s <= 100; s++) {
        for (int i = 1; i < 4; i++) {
            char name[16];
            snprintf(name, sizeof name, "a%d", i);
            st_sk_age_fresh(&a, &newest, name, iso_at(100 + s), s * 1000, 5000);
        }
    }
    CHECK(!st_sk_age_fresh(&a, &newest, "frozen", iso_at(500), 100500, 5000));
    CHECK(!st_sk_age_fresh(&a, &newest, "n", iso_at(900), 100600, 5000));
    CHECK(!a.evicted);
}

/* A frozen timestamp gets no new window by its entry being evicted. */
static void test_age_evicted(void)
{
    st_sk_age_t a;
    int64_t newest = ST_SK_NEVER;
    memset(&a, 0, sizeof a);
    for (int k = 0; k < 100; k++) { /* one source every 6 s: each evicts another */
        char name[16];
        snprintf(name, sizeof name, "s%d", k % 5);
        const bool ok = st_sk_age_fresh(&a, &newest, name, iso_at(100), k * 6000, 5000);
        CHECK_EQ_INT(ok, k < 4); /* until the first eviction */
    }
    CHECK(a.evicted);

    /* An evicted source that is alive comes back and is accepted once its
     * timestamp has advanced. */
    CHECK(!st_sk_age_fresh(&a, &newest, "s0", iso_at(100), 700000, 5000));
    CHECK(st_sk_age_fresh(&a, &newest, "s0", iso_at(101), 701000, 5000));
    CHECK(st_sk_age_fresh(&a, &newest, "s0", iso_at(102), 702000, 5000));
}

/* A replay must not pass as an advance, a corrected clock that advances
 * at real time must. */
static void test_age_replay(void)
{
    st_sk_age_t a;
    int64_t newest = ST_SK_NEVER;
    int top_ok = 0;
    memset(&a, 0, sizeof a);
    for (int c = 0; c < 50; c++) {
        const int64_t t = (int64_t)c * 8000;
        if (st_sk_age_fresh(&a, &newest, "x", iso_at(100), t, 5000)) top_ok++;
        if (st_sk_age_fresh(&a, &newest, "x", iso_at(90), t + 6000, 5000)) top_ok++;
        if (st_sk_age_fresh(&a, &newest, "x", iso_at(91), t + 7000, 5000)) top_ok++;
    }
    CHECK_EQ_INT(top_ok, 1); /* the very first */

    /* Clock 20 s ahead (221 at 1 s), corrected to 201, then advancing 1 s
     * per s, past the old top. Accepted throughout once recovered. */
    memset(&a, 0, sizeof a);
    newest = ST_SK_NEVER;
    int lost = 0;
    CHECK(st_sk_age_fresh(&a, &newest, "x", iso_at(220), 0, 5000));
    CHECK(st_sk_age_fresh(&a, &newest, "x", iso_at(221), 1000, 5000));
    for (int s = 2; s < 100; s++) {
        const bool ok = st_sk_age_fresh(&a, &newest, "x", iso_at(200 + s), s * 1000, 5000);
        if (s >= 20 && !ok) lost++;
    }
    CHECK_EQ_INT(lost, 0);
}

static void test_subst(void)
{
    st_sk_subst_t m = ST_SK_SUBST_REPLACE;
    CHECK(st_sk_subst_from_name("off", &m) && m == ST_SK_SUBST_OFF);
    CHECK(st_sk_subst_from_name("fallback", &m) && m == ST_SK_SUBST_FALLBACK);
    CHECK(st_sk_subst_from_name("replace", &m) && m == ST_SK_SUBST_REPLACE);
    CHECK(!st_sk_subst_from_name("Replace", &m));
    CHECK(!st_sk_subst_from_name("", &m));
    CHECK(!st_sk_subst_from_name(NULL, &m));

    const int64_t now = 1000000;
    CHECK(!st_sk_use_subst(ST_SK_SUBST_OFF, now, ST_SK_NEVER, 5000));
    CHECK(st_sk_use_subst(ST_SK_SUBST_REPLACE, now, now, 5000));
    /* fallback: only while the native value is missing or stale */
    CHECK(st_sk_use_subst(ST_SK_SUBST_FALLBACK, now, ST_SK_NEVER, 5000));
    CHECK(!st_sk_use_subst(ST_SK_SUBST_FALLBACK, now, now - 5000, 5000));
    CHECK(st_sk_use_subst(ST_SK_SUBST_FALLBACK, now, now - 5001, 5000));
}

static void test_defective(void)
{
    CHECK(strcmp(st_sk_defective_path(0x00), "environment.depth.belowTransducer") == 0);
    CHECK(strcmp(st_sk_defective_path(0x23), "environment.water.temperature") == 0);
    CHECK(st_sk_defective_path(0x27) == NULL);
    CHECK(st_sk_defective_path(0x10) == NULL);
}

static st_value_t text_value(const char *bytes, size_t n)
{
    st_value_t v;
    memset(&v, 0, sizeof v);
    v.kind = ST_V_TEXT;
    memcpy(v.text, bytes, n);
    return v;
}

static void test_format_json(void)
{
    char b[64];
    st_value_t v = text_value("WP01", 4);
    CHECK_EQ_INT(st_sk_format_json(&v, b, sizeof b), 6);
    CHECK(strcmp(b, "\"WP01\"") == 0);
    v = text_value("", 0);
    CHECK_EQ_INT(st_sk_format_json(&v, b, sizeof b), 2);
    CHECK(strcmp(b, "\"\"") == 0);
    v = text_value("A\\\"B", 4);
    CHECK_EQ_INT(st_sk_format_json(&v, b, sizeof b), 8);
    CHECK(strcmp(b, "\"A\\\\\\\"B\"") == 0);

    /* Buffer sizes: exactly enough, one short, tiny. */
    v = text_value("WP01", 4);
    CHECK_EQ_INT(st_sk_format_json(&v, b, 7), 6);
    memset(b, 'x', sizeof b);
    CHECK_EQ_INT(st_sk_format_json(&v, b, 6), 0);
    CHECK(b[0] == '\0' && b[6] == 'x'); /* nothing past the end */
    CHECK_EQ_INT(st_sk_format_json(&v, b, 2), 0);
    CHECK_EQ_INT(st_sk_format_json(&v, b, 0), 0);
    CHECK_EQ_INT(st_sk_format_json(&v, NULL, 10), 0);
    CHECK_EQ_INT(st_sk_format_json(NULL, b, sizeof b), 0);

    /* The longest text, all escaped, fits ST_SK_JSON_TEXT_MAX. */
    v = text_value("\"\"\"\"\"\"\"\"", ST_TEXT_MAX);
    CHECK_EQ_INT(st_sk_format_json(&v, b, ST_SK_JSON_TEXT_MAX), ST_SK_JSON_TEXT_MAX - 1);

    /* Unterminated, control and non-ASCII bytes are refused. */
    v = text_value("123456789", ST_TEXT_MAX + 1);
    CHECK_EQ_INT(st_sk_format_json(&v, b, sizeof b), 0);
    v = text_value("A\x1f", 2);
    CHECK_EQ_INT(st_sk_format_json(&v, b, sizeof b), 0);
    v = text_value("A\x7f", 2);
    CHECK_EQ_INT(st_sk_format_json(&v, b, sizeof b), 0);
    v = text_value("A\xe9", 2);
    CHECK_EQ_INT(st_sk_format_json(&v, b, sizeof b), 0);
    CHECK(b[0] == '\0');

    /* Unknown code, and kinds that are not strings. */
    memset(&v, 0, sizeof v);
    v.kind = ST_V_CODE;
    v.code = 1;
    CHECK(st_sk_code_name(ST_Q_NONE, 1) == NULL);
    CHECK_EQ_INT(st_sk_format_json(&v, b, sizeof b), 0);
    v.kind = ST_V_NUMBER;
    CHECK_EQ_INT(st_sk_format_json(&v, b, sizeof b), 0);
    v.kind = ST_V_DATE;
    CHECK_EQ_INT(st_sk_format_json(&v, b, sizeof b), 0);
    v.kind = ST_V_TIME;
    CHECK_EQ_INT(st_sk_format_json(&v, b, sizeof b), 0);
}

/* ---- descriptor vs codec table ---- */

static char *s_json;

static bool load_json(void)
{
    FILE *f = fopen(ST_SK_DESCRIPTOR, "rb");
    if (!f) {
        return false;
    }
    fseek(f, 0, SEEK_END);
    long n = ftell(f);
    fseek(f, 0, SEEK_SET);
    s_json = (char *)malloc((size_t)n + 1);
    if (!s_json || fread(s_json, 1, (size_t)n, f) != (size_t)n) {
        fclose(f);
        return false;
    }
    s_json[n] = '\0';
    fclose(f);
    return true;
}

/* The descriptor has one key object per line. */
static const char *find_key_line(const char *name)
{
    char pat[48];
    snprintf(pat, sizeof pat, "{\"name\": \"%s\"", name);
    return strstr(s_json, pat);
}

static bool line_has(const char *line, const char *text)
{
    const char *eol = strchr(line, '\n');
    const char *p = strstr(line, text);
    return p && (!eol || p < eol);
}

static long line_number_after(const char *line, const char *label)
{
    const char *eol = strchr(line, '\n');
    const char *p = strstr(line, label);
    if (!p || (eol && p > eol)) {
        return -1;
    }
    return strtol(p + strlen(label), NULL, 10);
}

static void test_descriptor_matches_codec(void)
{
    CHECK(load_json());
    if (!s_json) {
        return;
    }
    uint8_t n = 0;
    const st_dgram_info_t *tab = st_codec_table(&n);
    CHECK_EQ_INT(n, 15);
    for (uint8_t i = 0; i < n; i++) {
        char key[16], grp[48];
        snprintf(grp, sizeof grp, "\"group\": \"%02X %s\"", tab[i].cmd, tab[i].name);
        snprintf(key, sizeof key, "m_%02x", tab[i].cmd);
        const char *m = find_key_line(key);
        CHECK(m != NULL);
        if (m) {
            CHECK(line_has(m, "\"enum\": [\"off\", \"to_sk\", \"to_bus\", \"both\", \"auto\"]"));
            CHECK(line_has(m, "\"default\": \"auto\""));
            CHECK(line_has(m, grp));
        }
        snprintf(key, sizeof key, "p_%02x", tab[i].cmd);
        const char *p = find_key_line(key);
        if (tab[i].can_encode) {
            CHECK(p != NULL);
            if (p) {
                CHECK_EQ_INT(line_number_after(p, "\"default\": "), tab[i].default_period_ms);
                CHECK_EQ_INT(line_number_after(p, "\"min\": "), 0);
                CHECK_EQ_INT(line_number_after(p, "\"max\": "), 60000);
                CHECK(line_has(p, grp));
            }
        } else {
            CHECK(p == NULL); /* decode-only: mode only */
        }
    }
    /* Quantity source filters and the general keys. */
    size_t nq = 0;
    const st_sk_qpath_t *qp = st_sk_qpaths(&nq);
    for (size_t i = 0; i < nq; i++) {
        char key[24];
        if (!qp[i].src) {
            continue;
        }
        snprintf(key, sizeof key, "src_%s", qp[i].src);
        const char *k = find_key_line(key);
        CHECK(k != NULL);
        if (k) {
            CHECK(line_has(k, "\"maxLength\": 64"));
            CHECK(line_has(k, "\"group\": \"Sources\""));
            CHECK(line_has(k, "\"default\": \"\""));
        }
    }
    const char *k = find_key_line("idle_us");
    CHECK(k && line_number_after(k, "\"default\": ") == 30000 && line_number_after(k, "\"min\": ") == 20000 &&
          line_number_after(k, "\"max\": ") == 100000 && line_has(k, "\"displayMultiplier\": 0.001"));
    k = find_key_line("jitter_us");
    CHECK(k && line_number_after(k, "\"default\": ") == 4000 && line_number_after(k, "\"max\": ") == 20000);
    k = find_key_line("stale_ms");
    CHECK(k && line_number_after(k, "\"default\": ") == 5000 && line_number_after(k, "\"min\": ") == 1000 &&
          line_number_after(k, "\"max\": ") == 60000);
    k = find_key_line("mag_fallback");
    CHECK(k && line_has(k, "\"type\": \"bool\"") && line_has(k, "\"default\": true"));

    static const char *const subst[] = {"stw_from_sog", "hdg_from_cog"};
    for (int i = 0; i < 2; i++) {
        k = find_key_line(subst[i]);
        CHECK(k && line_has(k, "\"type\": \"string\"") && line_has(k, "\"default\": \"off\"") &&
              line_has(k, "\"enum\": [\"off\", \"fallback\", \"replace\"]"));
    }

    /* Key count: 4 general + 2 substitutes + 15 modes + 14 periods + 11 sources. */
    int keys = 0;
    for (const char *p = s_json; (p = strstr(p, "{\"name\": \"")) != NULL; p++) {
        keys++;
    }
    CHECK_EQ_INT(keys, 4 + 2 + 15 + 14 + 11);
    free(s_json);
}

int main(void)
{
    RUN(test_path_table);
    RUN(test_subs);
    RUN(test_own_source);
    RUN(test_wrap);
    RUN(test_parse_value);
    RUN(test_derive_mag);
    RUN(test_parse_time);
    RUN(test_age_two_sources);
    RUN(test_age_rules);
    RUN(test_age_evicted);
    RUN(test_age_replay);
    RUN(test_age_buffered);
    RUN(test_age_frozen);
    RUN(test_age_silent);
    RUN(test_age_edges);
    RUN(test_age_evict_order);
    RUN(test_age_cached);
    RUN(test_age_repeat);
    RUN(test_age_spelling);
    RUN(test_age_jump_release);
    RUN(test_age_no_evict);
    RUN(test_subst);
    RUN(test_defective);
    RUN(test_format_json);
    RUN(test_descriptor_matches_codec);
    return test_report();
}
