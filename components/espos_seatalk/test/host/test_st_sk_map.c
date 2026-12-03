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
    CHECK(strcmp(st_sk_path_of(ST_Q_AUTOPILOT_TARGET_HEADING_MAGNETIC), "steering.autopilot.target.headingMagnetic") == 0);
    CHECK(strcmp(st_sk_path_of(ST_Q_AUTOPILOT_STATE), "steering.autopilot.state") == 0);
    CHECK(st_sk_src_name_of(ST_Q_AUTOPILOT_TARGET_HEADING_MAGNETIC) == NULL); /* decode-only */
    CHECK(st_sk_src_name_of(ST_Q_AUTOPILOT_STATE) == NULL);
    CHECK(strcmp(st_sk_path_of(ST_Q_MAGNETIC_VARIATION), "navigation.magneticVariation") == 0);
    CHECK(st_sk_src_name_of(ST_Q_MAGNETIC_VARIATION) == NULL);
    CHECK_EQ_INT(st_sk_src_index(ST_Q_MAGNETIC_VARIATION), -1);
    {
        static const struct {
            st_quantity_t q;
            const char *path;
        } wp[] = {
            {ST_Q_CROSS_TRACK_ERROR, "navigation.courseRhumbline.crossTrackError"},
            {ST_Q_WAYPOINT_BEARING_TRUE, "navigation.courseRhumbline.nextPoint.bearingTrue"},
            {ST_Q_WAYPOINT_BEARING_MAGNETIC, "navigation.courseRhumbline.nextPoint.bearingMagnetic"},
            {ST_Q_WAYPOINT_DISTANCE, "navigation.courseRhumbline.nextPoint.distance"},
            {ST_Q_WAYPOINT_NAME, "navigation.courseRhumbline.nextPoint.ID"},
        };
        for (size_t i = 0; i < sizeof wp / sizeof wp[0]; i++) {
            CHECK(strcmp(st_sk_path_of(wp[i].q), wp[i].path) == 0);
            CHECK(st_sk_src_name_of(wp[i].q) == NULL); /* decode-only */
            CHECK_EQ_INT(st_sk_src_index(wp[i].q), -1);
        }
    }
    /* The satellites have a path (decode-only); positions, time, date, HDOP and quality have none. */
    CHECK(strcmp(st_sk_path_of(ST_Q_SATELLITES), "navigation.gnss.satellites") == 0);
    CHECK(st_sk_src_name_of(ST_Q_SATELLITES) == NULL);
    CHECK_EQ_INT(st_sk_src_index(ST_Q_SATELLITES), -1);
    {
        static const st_quantity_t none[] = {ST_Q_LATITUDE,  ST_Q_LONGITUDE, ST_Q_LATITUDE_RAW, ST_Q_LONGITUDE_RAW,
                                             ST_Q_TIME,      ST_Q_DATE,      ST_Q_HDOP_RAW,     ST_Q_GNSS_QUALITY};
        for (size_t i = 0; i < sizeof none / sizeof none[0]; i++) {
            CHECK(st_sk_path_of(none[i]) == NULL);
        }
    }
    CHECK(st_sk_path_of(ST_Q_LAMP_LEVEL) == NULL);
    CHECK(st_sk_path_of(ST_Q_NONE) == NULL);

    /* At most one row per quantity; every row with a src has its own filter. */
    size_t n = 0;
    const st_sk_qpath_t *t = st_sk_qpaths(&n);
    CHECK_EQ_INT(n, 20);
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
    CHECK_EQ_INT(n, 16);
    CHECK_EQ_INT(n, ST_SK_N_SUBS);
    int direct = 0, hdg = 0, cog = 0, var = 0, pos = 0, dt = 0;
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
        case ST_SK_ROLE_POSITION:
            pos++;
            CHECK_EQ_INT(s[i].q, ST_Q_LATITUDE);
            CHECK(strcmp(s[i].path, "navigation.position") == 0);
            break;
        case ST_SK_ROLE_DATETIME:
            dt++;
            CHECK_EQ_INT(s[i].q, ST_Q_TIME);
            CHECK(strcmp(s[i].path, "navigation.datetime") == 0);
            break;
        }
        const bool wind = s[i].q == ST_Q_WIND_ANGLE_APPARENT || s[i].q == ST_Q_WIND_SPEED_APPARENT;
        CHECK_EQ_INT(s[i].period_ms, wind ? 500 : 1000);
    }
    CHECK_EQ_INT(direct, 11);
    CHECK_EQ_INT(hdg, 1);
    CHECK_EQ_INT(cog, 1);
    CHECK_EQ_INT(var, 1);
    CHECK_EQ_INT(pos, 1);
    CHECK_EQ_INT(dt, 1);
}

static void test_parse_position(void)
{
    double la = 99, lo = 99;
    CHECK(st_sk_parse_position("{\"latitude\":52.5,\"longitude\":4.9}", &la, &lo));
    CHECK_NEAR(la, 52.5, 1e-12);
    CHECK_NEAR(lo, 4.9, 1e-12);
    /* order, spaces, extra members (also nested) */
    CHECK(st_sk_parse_position(" { \"longitude\" : -123.1234567 , \"latitude\" : -45.5 } ", &la, &lo));
    CHECK_NEAR(la, -45.5, 1e-12);
    CHECK_NEAR(lo, -123.1234567, 1e-12);
    CHECK(st_sk_parse_position("{\"longitude\":1,\"altitude\":{\"a\":[1,2,{\"b\":\"}\"}]},\"latitude\":2,\"x\":\"y z\"}", &la, &lo));
    CHECK_NEAR(la, 2, 1e-12);
    CHECK_NEAR(lo, 1, 1e-12);
    /* the edges are valid, 0 too */
    CHECK(st_sk_parse_position("{\"latitude\":90,\"longitude\":-180}", &la, &lo) && la == 90 && lo == -180);
    CHECK(st_sk_parse_position("{\"latitude\":-90,\"longitude\":180}", &la, &lo) && la == -90 && lo == 180);
    CHECK(st_sk_parse_position("{\"latitude\":0,\"longitude\":0}", &la, &lo) && la == 0 && lo == 0);
    CHECK(st_sk_parse_position("{\"latitude\":1e1,\"longitude\":-1.5E+1}", &la, &lo) && la == 10 && lo == -15);

    la = 7;
    lo = 8;
    {
        static const char *const bad[] = {
            "", "null", "5", "\"x\"", "[]", "{}", "{", "{\"latitude\":1}", "{\"longitude\":1}",
            "{\"latitude\":1,\"longitude\":}", "{\"latitude\":90.0001,\"longitude\":0}",
            "{\"latitude\":-90.0001,\"longitude\":0}", "{\"latitude\":0,\"longitude\":180.0001}",
            "{\"latitude\":0,\"longitude\":-180.1}", "{\"latitude\":null,\"longitude\":1}",
            "{\"latitude\":\"1\",\"longitude\":1}", "{\"latitude\":1,\"longitude\":true}",
            "{\"latitude\":NaN,\"longitude\":1}", "{\"latitude\":1e999,\"longitude\":1}",
            "{\"latitude\":0x10,\"longitude\":1}", "{\"latitude\":1,\"latitude\":2,\"longitude\":1}",
            "{\"latitude\":1,\"longitude\":2,}", "{\"latitude\":1,\"longitude\":2} x",
            "{\"latitude\":1 \"longitude\":2}", "{latitude:1,\"longitude\":2}", "{\"latitude\":1,\"longitude\":2",
            "{\"latitude\":[1],\"longitude\":2}", "{\"lat\":1,\"lon\":2}", "{\"latitude\":--1,\"longitude\":2}",
            "{\"latitude\":1,\"longitude\":2,\"x\":\"a\\",
        };
        for (size_t i = 0; i < sizeof bad / sizeof bad[0]; i++) {
            if (st_sk_parse_position(bad[i], &la, &lo)) {
                printf("  accepted: %s\n", bad[i]);
                CHECK(0);
            }
        }
    }
    CHECK(la == 7 && lo == 8); /* untouched on failure */
    /* escaped member names are decoded: they match, and count as duplicates */
    CHECK(st_sk_parse_position("{\"lat\\u0069tude\":52.5,\"longitude\":4.9}", &la, &lo) && la == 52.5 && lo == 4.9);
    CHECK(st_sk_parse_position("{\"latitude\":1,\"longitud\\u0065\":2}", &la, &lo) && la == 1 && lo == 2);
    CHECK(!st_sk_parse_position("{\"latitude\":1,\"lat\\u0069tude\":3,\"longitude\":2}", &la, &lo));
    CHECK(!st_sk_parse_position("{\"lat\\u00\":1,\"longitude\":2}", &la, &lo));
    CHECK(!st_sk_parse_position("{\"lat\\q\":1,\"latitude\":1,\"longitude\":2}", &la, &lo));
    CHECK(st_sk_parse_position("{\"a\\u00e9\\ud83d\\ude00 very long name indeed\":1,\"latitude\":1,\"longitude\":2}", &la, &lo) && la == 1);
    /* a long but valid number token */
    CHECK(st_sk_parse_position("{\"latitude\":52.5000000000000000000000000000000000000000,\"longitude\":-4.25000000000000000000000000000000}", &la, &lo) &&
          la == 52.5 && lo == -4.25);
    /* escapes in other members (and keys) are stepped over */
    CHECK(st_sk_parse_position("{\"x\":\"a\\\"b\\\\\",\"la\\u0074\":0,\"latitude\":1,\"longitude\":2}", &la, &lo) &&
          la == 1 && lo == 2);
    CHECK(!st_sk_parse_position(NULL, &la, &lo));
    CHECK(!st_sk_parse_position("{\"latitude\":1,\"longitude\":2}", NULL, &lo));
    CHECK(!st_sk_parse_position("{\"latitude\":1,\"longitude\":2}", &la, NULL));
}

static void test_parse_datetime(void)
{
    double t = 0;
    /* 2026-12-02 17:05:15 UTC = 1796231115 */
    CHECK(st_sk_parse_datetime("\"2026-12-02T17:05:15Z\"", &t) && t == 1796231115.0);
    CHECK(st_sk_parse_datetime("\"2026-12-02T17:05:15.888Z\"", &t));
    CHECK_NEAR(t, 1796231115.888, 1e-6);
    CHECK(st_sk_parse_datetime(" \"2026-12-02T17:05:15+00:00\" ", &t) && t == 1796231115.0);
    /* an offset is converted: 18:05:15+01:00 is 17:05:15 UTC, 12:05:15-05:00 too */
    CHECK(st_sk_parse_datetime("\"2026-12-02T18:05:15+01:00\"", &t) && t == 1796231115.0);
    CHECK(st_sk_parse_datetime("\"2026-12-02T12:05:15-05:00\"", &t) && t == 1796231115.0);
    CHECK(st_sk_parse_datetime("\"2026-12-02T17:05:15.5+00:00\"", &t));
    CHECK_NEAR(t, 1796231115.5, 1e-6);
    CHECK(st_sk_parse_datetime("\"1970-01-01T00:00:00Z\"", &t) && t == 0.0);
    CHECK(st_sk_parse_datetime("\"2028-02-29T23:59:59Z\"", &t) && t == 1835481599.0);
    CHECK(st_sk_parse_datetime("\"2099-12-31T23:59:59.999Z\"", &t));

    t = 5;
    {
        static const char *const bad[] = {
            "", "null", "5", "{}", "\"\"", "\"x\"", "2026-12-02T17:05:15Z", "\"2026-12-02T17:05:15Z",
            "\"2026-12-02T17:05:15\"", "\"2026-12-02 17:05:15Z\"", "\"2026-13-02T17:05:15Z\"",
            "\"2026-02-29T17:05:15Z\"", "\"2026-04-31T17:05:15Z\"", "\"2026-12-02T24:05:15Z\"",
            "\"2026-12-02T17:60:15Z\"", "\"2026-12-02T17:05:60Z\"", "\"1969-12-31T23:59:59Z\"",
            "\"2026-12-02T17:05:15.Z\"", "\"2026-12-02T17:05:15+0100\"", "\"2026-12-02T17:05:15+24:00\"",
            "\"2026-12-02T17:05:15Z\" x", "\"2026-12-02T17:05:15Z\\u0000\"",
            "\"2026-12-02T17:05:15.1234567890123456789012345678901234567890Z\"",
        };
        for (size_t i = 0; i < sizeof bad / sizeof bad[0]; i++) {
            if (st_sk_parse_datetime(bad[i], &t)) {
                printf("  accepted: %s\n", bad[i]);
                CHECK(0);
            }
        }
    }
    CHECK(t == 5.0);
    CHECK(!st_sk_parse_datetime(NULL, &t));
    CHECK(!st_sk_parse_datetime("\"2026-12-02T17:05:15Z\"", NULL));
}

/* Variation and the magnetic fallback (protocol.md 7.2): a 99 that the bridge
 * sends is never read back as the bus variation, because st_link drops the
 * echo of our own bytes (see test_st_link). What is left is the pick rule:
 * the bus value only counts when no Signal K value is known. */
static void test_variation_loop(void)
{
    double v = 0;
    int64_t ms = 0;
    CHECK(st_sk_pick_variation(1000, 0.05, 900, 0.5, 950, &v, &ms) && v == 0.05 && ms == 900);
    CHECK(st_sk_pick_variation(1000, 0.05, ST_SK_NEVER, 0.5, 950, &v, &ms) && v == 0.5 && ms == 950);
    CHECK(!st_sk_pick_variation(1000, 0.05, ST_SK_NEVER, 0.5, ST_SK_NEVER, &v, &ms));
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

static void test_pick_variation(void)
{
    const int64_t now = 10000000, lim = ST_SK_VARIATION_MAX_AGE_MS;
    const int64_t fresh = now - 1000, edge = now - lim, old = now - lim - 1;
    double v = 99.0;
    int64_t ms = 77;

    /* both fresh: Signal K wins */
    CHECK(st_sk_pick_variation(now, 0.1, fresh, 0.2, now, &v, &ms) && v == 0.1 && ms == fresh);
    /* Signal K only, bus only */
    CHECK(st_sk_pick_variation(now, 0.1, fresh, 0.2, ST_SK_NEVER, &v, &ms) && v == 0.1 && ms == fresh);
    CHECK(st_sk_pick_variation(now, 0.1, ST_SK_NEVER, 0.2, fresh, &v, &ms) && v == 0.2 && ms == fresh);
    /* Signal K old: bus wins; bus old: Signal K wins */
    CHECK(st_sk_pick_variation(now, 0.1, old, 0.2, fresh, &v, &ms) && v == 0.2 && ms == fresh);
    CHECK(st_sk_pick_variation(now, 0.1, fresh, 0.2, old, &v, &ms) && v == 0.1 && ms == fresh);
    /* the age limit itself is valid, one ms more is not */
    CHECK(st_sk_pick_variation(now, 0.1, edge, 0.2, ST_SK_NEVER, &v, &ms) && v == 0.1 && ms == edge);
    CHECK(st_sk_pick_variation(now, 0.1, old, 0.2, edge, &v, &ms) && v == 0.2 && ms == edge);
    CHECK(st_sk_pick_variation(now, 0.1, edge, 0.2, edge, &v, &ms) && v == 0.1);
    /* both old, both unknown: none, outputs untouched */
    v = 99.0; ms = 77;
    CHECK(!st_sk_pick_variation(now, 0.1, old, 0.2, old, &v, &ms) && v == 99.0 && ms == 77);
    CHECK(!st_sk_pick_variation(now, 0.1, ST_SK_NEVER, 0.2, ST_SK_NEVER, &v, &ms) && v == 99.0 && ms == 77);
    /* non-finite counts as unknown */
    CHECK(st_sk_pick_variation(now, NAN, fresh, 0.2, fresh, &v, &ms) && v == 0.2);
    CHECK(st_sk_pick_variation(now, INFINITY, fresh, 0.2, fresh, &v, &ms) && v == 0.2);
    CHECK(st_sk_pick_variation(now, 0.1, fresh, NAN, fresh, &v, &ms) && v == 0.1);
    CHECK(!st_sk_pick_variation(now, NAN, fresh, -INFINITY, fresh, &v, &ms));
    /* a zero variation is a value */
    CHECK(st_sk_pick_variation(now, 0.0, fresh, 0.2, fresh, &v, &ms) && v == 0.0);
    /* NULL outputs */
    CHECK(!st_sk_pick_variation(now, 0.1, fresh, 0.2, fresh, NULL, &ms));
    CHECK(!st_sk_pick_variation(now, 0.1, fresh, 0.2, fresh, &v, NULL));

    /* a picked bus value feeds the derivation: magnetic = true - variation */
    {
        double mag, pv;
        int64_t pms;
        CHECK(st_sk_pick_variation(now, 0.5, old, 0.1, fresh, &pv, &pms));
        CHECK(st_sk_derive_mag(true, now, 1.0, ST_SK_NEVER, pv, pms, 5000, &mag));
        CHECK(fabs(mag - 0.9) < 1e-12);
        CHECK(st_sk_pick_variation(now, 0.5, old, 0.1, edge, &pv, &pms));
        CHECK(st_sk_derive_mag(true, now, 1.0, ST_SK_NEVER, pv, pms, 5000, &mag));
        CHECK(!st_sk_derive_mag(true, now + 1, 1.0, ST_SK_NEVER, pv, pms, 5000, &mag));
    }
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
                                      "2026-01-01T00:00:60Z", "2026-01-01T00:00:61Z", "2026-01-01T00:00:00.Z",
                                      "2026-01-01T00:00:00Zx",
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

/* Limit 5000 ms in every test but the last. */
static bool age(st_sk_age_t *a, int64_t *newest, const char *source, const char *ts, int64_t now)
{
    return st_sk_age_fresh(a, newest, source, ts, now, 5000);
}

/* A timestamp of the given hour (a clock that is behind) and sec seconds. */
static const char *iso_zone(int sec, const char *hh)
{
    static char b[48];
    snprintf(b, sizeof b, "2026-12-01T%s:%02d:%02dZ", hh, sec / 60, sec % 60);
    return b;
}

/* The case from the bench: one live source, and one that recomputes a value
 * with the timestamp of yesterday, in either order. The old one is accepted
 * once if it came first, and never if the live one did. */
static void test_age_two_sources(void)
{
    for (int old_first = 0; old_first < 2; old_first++) {
        st_sk_age_t a;
        int64_t newest = ST_SK_NEVER;
        int old_ok = 0;
        memset(&a, 0, sizeof a);
        for (int s = 0; s < 60; s++) {
            const int64_t now = 1000000 + s * 1000;
            if (old_first && age(&a, &newest, "derived-data", OLD_TS, now)) old_ok++;
            CHECK(age(&a, &newest, "sksim", iso_at(s), now + 1));
            if (!old_first && age(&a, &newest, "derived-data", OLD_TS, now + 2)) old_ok++;
        }
        CHECK_EQ_INT(old_ok, old_first ? 1 : 0);
    }
}

static void test_age_rules(void)
{
    st_sk_age_t a;
    int64_t newest = ST_SK_NEVER;
    memset(&a, 0, sizeof a);

    /* No usable timestamp: always accepted, and nothing is remembered. */
    CHECK(age(&a, &newest, "x", NULL, 0));
    CHECK(age(&a, &newest, "x", "soon", 99999));
    CHECK(newest == ST_SK_NEVER && !a.e[0].used);

    /* Same timestamp: fresh until the limit, boundary included. A NULL
     * source is a source like any other. */
    CHECK(age(&a, &newest, NULL, iso_at(0), 1000));
    CHECK(age(&a, &newest, NULL, iso_at(0), 6000));
    CHECK(!age(&a, &newest, NULL, iso_at(0), 6001));
    CHECK(!age(&a, &newest, NULL, iso_at(0), 900000));
    /* After a long silence it is fresh again once it is in step with the
     * clock. */
    CHECK(age(&a, &newest, NULL, iso_at(900), 901000));

    /* A slightly older timestamp (out of order) does not renew the age. */
    CHECK(age(&a, &newest, NULL, iso_at(898), 901100));
    CHECK(!age(&a, &newest, NULL, iso_at(899), 906001));

    /* A clock that is behind: refused until it has kept pace for the limit. */
    for (int k = 0; k < 10; k++) {
        CHECK_EQ_INT(age(&a, &newest, "slow", iso_zone(k, "19"), 910000 + k * 1000), k >= 5);
    }

    /* A source alternating between two old timestamps never renews itself. */
    memset(&a, 0, sizeof a);
    newest = ST_SK_NEVER;
    CHECK(age(&a, &newest, "x", iso_at(100), 0));
    for (int t = 6000; t < 60000; t += 1000) {
        CHECK(!age(&a, &newest, "x", iso_at(90), t));
        CHECK(!age(&a, &newest, "x", iso_at(100), t + 500));
    }

    /* A live source that mixes in an old backlog under the same label: the
     * backlog is never accepted, the live part is. */
    memset(&a, 0, sizeof a);
    newest = ST_SK_NEVER;
    for (int s = 0; s < 30; s++) {
        CHECK(age(&a, &newest, "x", iso_at(200 + s), 100000 + s * 1000));
        CHECK(!age(&a, &newest, "x", iso_at(120 + s), 100500 + s * 1000));
    }
    for (int s = 30; s < 60; s++) {
        CHECK(age(&a, &newest, "x", iso_at(200 + s), 100000 + s * 1000));
    }

    /* More sources than entries. Fixed timestamps: each is accepted for the
     * limit at most. Advancing: the first four are. The fifth never gets an
     * entry while the others are heard. */
    for (int adv = 0; adv < 2; adv++) {
        int late = 0, first4 = 0, fifth = 0;
        memset(&a, 0, sizeof a);
        newest = ST_SK_NEVER;
        for (int s = 0; s < 30; s++) {
            for (int i = 0; i < 5; i++) {
                char name[16];
                snprintf(name, sizeof name, "s%d", i);
                const bool ok = age(&a, &newest, name, iso_at(adv ? 100 + s : 100), s * 1000 + i);
                if (ok && s > 5) late++;
                if (ok && i < 4) first4++;
                if (ok && i == 4) fifth++;
            }
        }
        CHECK_EQ_INT(fifth, 0);
        CHECK_EQ_INT(late, adv ? 24 * 4 : 0);
        CHECK_EQ_INT(first4, adv ? 30 * 4 : 6 + 3 * 5); /* a frozen one is also held to the newest */
    }
    /* Quiet sources give up their entry: a newcomer in step is accepted, a
     * returning old value counts as new and is refused. */
    CHECK(age(&a, &newest, "late", iso_at(200), 60000)); /* off 140000, newest 99996 */
    CHECK(!age(&a, &newest, "s0", iso_at(100), 60100));

    /* The limit is per call: variation is slow. */
    memset(&a, 0, sizeof a);
    newest = ST_SK_NEVER;
    CHECK(st_sk_age_fresh(&a, &newest, "v", iso_at(0), 0, ST_SK_VARIATION_MAX_AGE_MS));
    CHECK(st_sk_age_fresh(&a, &newest, "v", iso_at(0), ST_SK_VARIATION_MAX_AGE_MS, ST_SK_VARIATION_MAX_AGE_MS));
    CHECK(!st_sk_age_fresh(&a, &newest, "v", iso_at(0), ST_SK_VARIATION_MAX_AGE_MS + 1, ST_SK_VARIATION_MAX_AGE_MS));
}

/* Clocks that are wrong, set, or corrected. */
static void test_age_clocks(void)
{
    st_sk_age_t a, other;
    int64_t newest = ST_SK_NEVER;
    memset(&a, 0, sizeof a);
    memset(&other, 0, sizeof other);

    /* A clock far in the future on another path blocks nobody for good: the
     * correct clock is accepted once it has kept pace for the limit. */
    CHECK(age(&other, &newest, "future", "2036-01-01T00:00:00Z", 0));
    for (int k = 0; k < 12; k++) {
        CHECK_EQ_INT(age(&a, &newest, "x", iso_at(k), 1000 + k * 1000), k >= 5);
    }

    /* A clock that was ahead and is corrected: refused for the limit, then
     * accepted, and it stays so. */
    memset(&a, 0, sizeof a);
    newest = ST_SK_NEVER;
    CHECK(age(&a, &newest, "x", iso_at(220), 0));
    CHECK(age(&a, &newest, "x", iso_at(221), 1000));
    for (int s = 2; s < 100; s++) {
        CHECK_EQ_INT(age(&a, &newest, "x", iso_at(200 + s), s * 1000), s >= 7);
    }

    /* A clock set forward is accepted at once; set back to the right time
     * it is refused for the limit. */
    memset(&a, 0, sizeof a);
    newest = ST_SK_NEVER;
    for (int s = 0; s < 10; s++) {
        CHECK(age(&a, &newest, "x", iso_at(s), s * 1000));
    }
    for (int s = 10; s < 20; s++) {
        CHECK(age(&a, &newest, "x", iso_at(400 + s), s * 1000));
    }
    for (int s = 20; s < 40; s++) {
        CHECK_EQ_INT(age(&a, &newest, "x", iso_at(s), s * 1000), s >= 25);
    }

    /* A source that advances 6 s per second is taken for a clock set forward
     * every time (the documented limit). */
    memset(&a, 0, sizeof a);
    newest = ST_SK_NEVER;
    for (int s = 0; s < 10; s++) {
        CHECK(age(&a, &newest, "x", iso_at(6 * s), s * 1000));
    }

    /* Rewound, silent for 5001 ms, then +1 ms: still refused. The offset
     * moved, so the run starts over. */
    memset(&a, 0, sizeof a);
    newest = ST_SK_NEVER;
    CHECK(age(&a, &newest, "x", iso_ms(100000 % 3600000), 0));
    CHECK(!age(&a, &newest, "x", iso_ms(50000), 1000));
    CHECK(!age(&a, &newest, "x", iso_ms(50001), 6001));
    CHECK(!age(&a, &newest, "x", iso_ms(50002), 6002));
}

/* The edges of freshness and of stability, limit 5000, with the best off at
 * 100000. */
static void test_age_edges(void)
{
    st_sk_age_t a;
    int64_t newest;
    /* Fresh down to exactly limit below the best. */
    memset(&a, 0, sizeof a);
    newest = ST_SK_NEVER;
    CHECK(age(&a, &newest, "x", iso_ms(100000), 0));
    CHECK(age(&a, &newest, "x", iso_ms(96000), 1000));
    memset(&a, 0, sizeof a);
    newest = ST_SK_NEVER;
    CHECK(age(&a, &newest, "x", iso_ms(100000), 0));
    CHECK(!age(&a, &newest, "x", iso_ms(95999), 1000));
    /* A new source exactly limit below the newest is accepted, 1 ms more is
     * refused. */
    memset(&a, 0, sizeof a);
    newest = ST_SK_NEVER;
    CHECK(age(&a, &newest, "x", iso_ms(100000), 0));
    CHECK(age(&a, &newest, "y", iso_ms(95000), 0));
    CHECK(!age(&a, &newest, "z", iso_ms(94999), 0));

    /* Stability: from a rewind (best 100000, off 49000 from 1000 on),
     * off may wander 1000 and the run must last the limit. */
    for (int c = 0; c < 5; c++) {
        memset(&a, 0, sizeof a);
        newest = ST_SK_NEVER;
        CHECK(age(&a, &newest, "x", iso_ms(100000), 0));
        CHECK(!age(&a, &newest, "x", iso_ms(50000), 1000)); /* off 49000: run starts */
        switch (c) {
        case 0: /* exactly 1000 off and exactly the limit: accepted */
            CHECK(age(&a, &newest, "x", iso_ms(56000), 6000));
            break;
        case 1: /* run one ms short */
            CHECK(!age(&a, &newest, "x", iso_ms(55999), 5999));
            CHECK(age(&a, &newest, "x", iso_ms(56000), 6000));
            break;
        case 2: /* wandered 1001: the run starts over at 6000 (off 50001) */
            CHECK(!age(&a, &newest, "x", iso_ms(56001), 6000));
            CHECK(!age(&a, &newest, "x", iso_ms(61000), 10999));
            CHECK(age(&a, &newest, "x", iso_ms(61001), 11000));
            break;
        case 3: /* a wander of less than 1000 in between does not matter */
            CHECK(!age(&a, &newest, "x", iso_ms(50500), 1500)); /* off 49000 */
            CHECK(age(&a, &newest, "x", iso_ms(55000), 6000));  /* off 49000 */
            break;
        default: /* once accepted, the new best is the rebased off */
            CHECK(age(&a, &newest, "x", iso_ms(55000), 6000));
            CHECK(age(&a, &newest, "x", iso_ms(56000), 7000));
            CHECK(!age(&a, &newest, "x", iso_ms(56000), 12001));
            break;
        }
    }
}

/* Buffered readings sent in a burst after the live one are never accepted. */
static void test_age_buffered(void)
{
    st_sk_age_t a;
    int64_t newest = ST_SK_NEVER;
    int ok = 0;
    memset(&a, 0, sizeof a);
    CHECK(age(&a, &newest, "x", iso_at(100), 0));
    for (int k = 1; k < 40; k++) {
        if (age(&a, &newest, "x", iso_at(80), k * 1000)) ok++;
        if (age(&a, &newest, "x", iso_at(90), k * 1000 + 100)) ok++;
    }
    CHECK_EQ_INT(ok, 0);
}

/* Frozen sources are accepted for the limit. While they are heard they keep
 * their entries; once they are quiet a live newcomer takes one. */
static void test_age_frozen(void)
{
    st_sk_age_t a;
    int64_t newest = ST_SK_NEVER;
    int frozen_late = 0, live_ok = 0;
    memset(&a, 0, sizeof a);
    for (int s = 0; s < 10; s++) {
        for (int i = 0; i < 4; i++) {
            char name[16];
            snprintf(name, sizeof name, "f%d", i);
            const bool ok = age(&a, &newest, name, iso_at(100), s * 1000 + i);
            if (ok && s >= 6) frozen_late++;
            CHECK_EQ_INT(ok, s <= (i == 0 ? 5 : 4));
        }
        if (age(&a, &newest, "live", iso_at(100 + s), s * 1000 + 10)) live_ok++;
    }
    CHECK_EQ_INT(frozen_late, 0);
    CHECK_EQ_INT(live_ok, 0); /* no entry free, none quiet */
    for (int s = 10; s < 30; s++) { /* the frozen ones went quiet at 9 s */
        CHECK_EQ_INT(age(&a, &newest, "live", iso_at(100 + s), s * 1000 + 10), s >= 14);
    }
}

/* A source silent for ten minutes that resumes in real time is accepted. */
static void test_age_silent(void)
{
    st_sk_age_t a;
    int64_t newest = ST_SK_NEVER;
    memset(&a, 0, sizeof a);
    for (int s = 0; s < 6; s++) {
        CHECK(age(&a, &newest, "x", iso_at(s), s * 1000));
    }
    CHECK(age(&a, &newest, "x", iso_at(605), 605000));
    CHECK(age(&a, &newest, "x", iso_at(606), 606000));
}

/* The first value from a source can be an old one from the server's cache. */
static void test_age_cached(void)
{
    st_sk_age_t a, other;
    int64_t newest = ST_SK_NEVER;
    memset(&a, 0, sizeof a);
    CHECK(age(&a, &newest, "x", iso_at(320), 100));
    for (int s = 1; s < 30; s++) {
        CHECK(age(&a, &newest, "x", iso_at(500 + s), 100 + s * 1000));
    }

    /* With a newer one on another path the cached value is refused, and the
     * live ones are accepted from the first. */
    memset(&a, 0, sizeof a);
    memset(&other, 0, sizeof other);
    newest = ST_SK_NEVER;
    CHECK(age(&other, &newest, "gps", iso_at(500), 0));
    CHECK(!age(&a, &newest, "x", iso_at(320), 100));
    for (int s = 1; s < 30; s++) {
        CHECK(age(&a, &newest, "x", iso_at(500 + s), 100 + s * 1000));
    }

    /* A slow source: the live value comes well after the cached one, and the
     * new timestamp then ages like any other. */
    memset(&a, 0, sizeof a);
    newest = ST_SK_NEVER;
    CHECK(age(&a, &newest, "x", iso_at(320), 0));
    CHECK(age(&a, &newest, "x", iso_at(500), 8000));
    CHECK(age(&a, &newest, "x", iso_at(500), 13000));
    CHECK(!age(&a, &newest, "x", iso_at(500), 13001));

    /* Old at first, then a step forward that is still old: refused. */
    memset(&a, 0, sizeof a);
    memset(&other, 0, sizeof other);
    newest = ST_SK_NEVER;
    CHECK(age(&other, &newest, "gps", iso_at(500), 0));
    CHECK(!age(&a, &newest, "x", iso_at(100), 100));
    CHECK(!age(&a, &newest, "x", iso_at(160), 1100));
    CHECK(!age(&a, &newest, "x", iso_at(220), 2100));
}

/* A server that repeats the last timestamp for a minute: live again at real
 * time is accepted at once. */
static void test_age_repeat(void)
{
    st_sk_age_t a;
    int64_t newest = ST_SK_NEVER;
    memset(&a, 0, sizeof a);
    for (int s = 0; s < 20; s++) {
        CHECK(age(&a, &newest, "x", iso_at(s), s * 1000));
    }
    for (int s = 20; s < 80; s++) {
        CHECK_EQ_INT(age(&a, &newest, "x", iso_at(19), s * 1000), s <= 24);
    }
    for (int s = 80; s < 100; s++) {
        CHECK(age(&a, &newest, "x", iso_at(s), s * 1000));
    }
}

/* Both spellings of the date separator and the zone are one timestamp. */
static void test_age_spelling(void)
{
    st_sk_age_t a;
    int64_t newest = ST_SK_NEVER;
    memset(&a, 0, sizeof a);
    CHECK(age(&a, &newest, "x", "2026-12-01T21:00:00Z", 0));
    CHECK(age(&a, &newest, "x", "2026-12-01t21:00:00z", 5000));
    CHECK(!age(&a, &newest, "x", "2026-12-01t21:00:00Z", 5001));
    CHECK(!age(&a, &newest, "x", "2026-12-01T21:00:00z", 9000));
    CHECK(age(&a, &newest, "x", "2026-12-01t21:00:09.1z", 9100));
}

/* A source is compared with the newest off on any path until it has kept
 * pace for the limit. */
static void test_age_probation(void)
{
    st_sk_age_t a, other;
    int64_t newest;
    const char *far = "2036-01-01T00:00:00Z";
    for (int c = 0; c < 4; c++) {
        memset(&a, 0, sizeof a);
        memset(&other, 0, sizeof other);
        newest = ST_SK_NEVER;
        CHECK(age(&a, &newest, "x", iso_ms(0), 0));
        /* a stable off for exactly the limit: proven; 1 ms less: not yet */
        const int64_t t1 = c == 1 ? 4999 : 5000;
        const int64_t shift = c == 2 ? 1000 : c == 3 ? 1001 : 0; /* the off may wander 1000 */
        CHECK(age(&a, &newest, "x", iso_ms(t1 + shift), t1));
        CHECK(age(&other, &newest, "far", far, 5200));
        /* the newest is now far ahead */
        /* its off moves by 3 s: only a proven source is still taken */
        CHECK_EQ_INT(age(&a, &newest, "x", iso_ms(5500 + 3000), 5500), c == 0 || c == 2);
        CHECK(!age(&a, &newest, "new", iso_at(6), 6000));
    }

    /* Not proven: refused after the other path got ahead, accepted again once
     * it has kept pace for the limit. */
    memset(&a, 0, sizeof a);
    memset(&other, 0, sizeof other);
    newest = ST_SK_NEVER;
    CHECK(age(&a, &newest, "x", iso_at(0), 0));
    CHECK(age(&a, &newest, "x", iso_at(1), 1000));
    CHECK(age(&other, &newest, "far", far, 1500));
    for (int s = 2; s < 12; s++) {
        CHECK_EQ_INT(age(&a, &newest, "x", iso_at(s), s * 1000), s >= 5); /* the run began at 0 */
    }
}

/* Proven means a stable off for the limit, not just accepted for the limit. */
static void test_age_proven_stable(void)
{
    const uint32_t lim = 600000; /* variation */
    st_sk_age_t a;
    int64_t newest = ST_SK_NEVER;
    memset(&a, 0, sizeof a);
    CHECK(st_sk_age_fresh(&a, &newest, "A", iso_at(100), 0, lim));
    CHECK(st_sk_age_fresh(&a, &newest, "A", iso_at(400), 600000, lim)); /* T + 300 s: fresh, not proven */
    /* B has current offsets and is well ahead of A's now. */
    CHECK(st_sk_age_fresh(&a, &newest, "B", iso_at(1100), 600500, lim));
    CHECK(!st_sk_age_fresh(&a, &newest, "A", iso_at(400), 601000, lim));
    CHECK(!st_sk_age_fresh(&a, &newest, "A", iso_at(400), 602000, lim));

    /* A live source with a constant off is proven at the limit: afterwards
     * it does not care about a path that is far ahead. */
    st_sk_age_t b;
    memset(&b, 0, sizeof b);
    newest = ST_SK_NEVER;
    for (int s = 0; s <= 700; s += 10) {
        CHECK(st_sk_age_fresh(&b, &newest, "x", iso_at(s), s * 1000, lim));
    }
    CHECK(st_sk_age_fresh(&a, &newest, "far", "2036-01-01T00:00:00Z", 701000, lim));
    CHECK(st_sk_age_fresh(&b, &newest, "x", iso_at(710), 710000, lim));
}

/* Which entry a newcomer takes, and when it takes none. */
static void test_age_evict_order(void)
{
    st_sk_age_t a, before;
    int64_t newest = ST_SK_NEVER;
    memset(&a, 0, sizeof a);
    for (int i = 0; i < 4; i++) {
        char name[16];
        snprintf(name, sizeof name, "a%d", i);
        CHECK(age(&a, &newest, name, iso_at(100), i));
    }
    before = a;
    const int64_t nbefore = newest;
    CHECK(!age(&a, &newest, "n0", iso_at(100), 5000)); /* the oldest is not past the limit */
    CHECK(memcmp(&a, &before, sizeof a) == 0 && newest == nbefore);
    CHECK(age(&a, &newest, "n0", iso_at(105), 5001)); /* takes a0: heard longest ago */
    CHECK(a.e[0].seen_ms == 5001 && a.e[1].seen_ms == 1 && a.e[2].seen_ms == 2 && a.e[3].seen_ms == 3);
    CHECK(age(&a, &newest, "n1", iso_at(105), 5002)); /* takes a1 */
    CHECK(a.e[1].seen_ms == 5002 && a.e[2].seen_ms == 2);
    CHECK(age(&a, &newest, "n2", iso_at(105), 5003)); /* takes a2 */
    CHECK(a.e[2].seen_ms == 5003 && a.e[3].seen_ms == 3);

    /* A free entry is used before a quiet one is given up. */
    memset(&a, 0, sizeof a);
    newest = ST_SK_NEVER;
    CHECK(age(&a, &newest, "a0", iso_at(100), 0));
    CHECK(age(&a, &newest, "n", iso_at(110), 10000));
    CHECK(a.e[0].seen_ms == 0 && a.e[1].seen_ms == 10000);

    /* An entry that keeps sending a frozen timestamp is still heard, so it
     * is not given up. */
    memset(&a, 0, sizeof a);
    newest = ST_SK_NEVER;
    for (int i = 0; i < 4; i++) {
        char name[16];
        snprintf(name, sizeof name, "a%d", i);
        age(&a, &newest, name, iso_at(100), i);
    }
    for (int s = 1; s <= 10; s++) {
        age(&a, &newest, "a0", iso_at(100), s * 1000);
    }
    CHECK(age(&a, &newest, "n", iso_at(110), 10010)); /* takes a1, not a0 */
    CHECK(a.e[0].seen_ms == 10000 && a.e[1].seen_ms == 10010);
}

/* Five sources in rotation, each every 6 s with the same timestamp: nothing
 * is accepted after the first. An evicted live one comes back in step. */
static void test_age_evicted(void)
{
    st_sk_age_t a;
    int64_t newest = ST_SK_NEVER;
    memset(&a, 0, sizeof a);
    for (int k = 0; k < 100; k++) {
        char name[16];
        snprintf(name, sizeof name, "s%d", k % 5);
        CHECK_EQ_INT(age(&a, &newest, name, iso_at(100), k * 6000), k == 0);
    }
    CHECK(age(&a, &newest, "s0", iso_at(800), 700000)); /* off 100000 again */
    CHECK(age(&a, &newest, "s0", iso_at(801), 701000));
}

/* A replay must not pass as an advance. */
static void test_age_replay(void)
{
    st_sk_age_t a;
    int64_t newest = ST_SK_NEVER;
    int ok = 0;
    memset(&a, 0, sizeof a);
    for (int c = 0; c < 50; c++) {
        const int64_t t = (int64_t)c * 8000;
        if (age(&a, &newest, "x", iso_at(100), t)) ok++;
        if (age(&a, &newest, "x", iso_at(90), t + 6000)) ok++;
        if (age(&a, &newest, "x", iso_at(91), t + 7000)) ok++;
    }
    CHECK_EQ_INT(ok, 1); /* the very first */
}

/* At the shortest timeout a frozen timestamp must still expire for good, and
 * an advancing one stay accepted. */
static void test_age_short_limit(void)
{
    for (int limit = 1000; limit <= 2000; limit += 1000) {
        st_sk_age_t a;
        int64_t newest = ST_SK_NEVER;
        int late = 0;
        memset(&a, 0, sizeof a);
        for (int s = 0; s < 60; s++) {
            if (st_sk_age_fresh(&a, &newest, "frozen", iso_at(100), (int64_t)s * 1000, (uint32_t)limit) &&
                s > limit / 1000) {
                late++;
            }
        }
        CHECK_EQ_INT(late, 0);
        memset(&a, 0, sizeof a);
        newest = ST_SK_NEVER;
        for (int s = 0; s < 60; s++) {
            CHECK(st_sk_age_fresh(&a, &newest, "live", iso_at(100 + s), (int64_t)s * 1000, (uint32_t)limit));
        }
    }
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

static void test_out_paths(void)
{
    size_t nq = 0;
    const st_sk_qpath_t *qp = st_sk_qpaths(&nq);
    CHECK_EQ_INT(nq, ST_SK_N_QPATHS);
    /* the table rows first, by pointer and by an equal string elsewhere */
    for (size_t i = 0; i < nq; i++) {
        CHECK(st_sk_out_path(i) == qp[i].path);
        CHECK_EQ_INT(st_sk_out_index(qp[i].path), (int)i);
        char copy[96];
        snprintf(copy, sizeof copy, "%s", qp[i].path);
        CHECK_EQ_INT(st_sk_out_index(copy), (int)i);
    }
    /* then position and date/time */
    CHECK_EQ_INT(st_sk_out_index(ST_SK_PATH_POSITION), ST_SK_N_QPATHS);
    CHECK_EQ_INT(st_sk_out_index(ST_SK_PATH_DATETIME), ST_SK_N_QPATHS + 1);
    CHECK(strcmp(st_sk_out_path(ST_SK_N_OUT - 1), ST_SK_PATH_DATETIME) == 0);
    CHECK(st_sk_out_path(ST_SK_N_OUT) == NULL);
    /* the defective-sensor paths count on their quantity's row */
    CHECK_EQ_INT(st_sk_out_index(st_sk_defective_path(0x00)), st_sk_out_index("environment.depth.belowTransducer"));
    CHECK_EQ_INT(st_sk_out_index(st_sk_defective_path(0x23)), st_sk_out_index("environment.water.temperature"));
    CHECK(st_sk_out_index(st_sk_defective_path(0x00)) >= 0);
    /* every path is listed once, and nothing else is found */
    for (size_t i = 0; i < ST_SK_N_OUT; i++) {
        for (size_t j = i + 1; j < ST_SK_N_OUT; j++) {
            CHECK(strcmp(st_sk_out_path(i), st_sk_out_path(j)) != 0);
        }
    }
    CHECK_EQ_INT(st_sk_out_index(NULL), -1);
    CHECK_EQ_INT(st_sk_out_index(""), -1);
    CHECK_EQ_INT(st_sk_out_index("navigation.headingTrue"), -1);
    CHECK_EQ_INT(st_sk_out_index("navigation.position.latitude"), -1);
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

    /* Waypoint names as 82 gives them (characters 0x30..0x6F), through the
     * codec, with a backslash that needs escaping. */
    {
        /* "A\\B1": values 17, 0x2C, 18, 1 packed by hand:
         * XX = 17 | ((0x2C & 3) << 6) = 0x11, YY = (0x2C >> 2) | ((18 & 0xF) << 4) = 0x0B | 0x20 = 0x2B,
         * ZZ = (18 >> 4) | (1 << 2) = 0x05 */
        static const uint8_t bs[] = {0x82, 0x05, 0x11, 0xEE, 0x2B, 0xD4, 0x05, 0xFA};
        /* "000\\": values 0, 0, 0, 0x2C: XX = 0, YY = 0, ZZ = 0x2C << 2 = 0xB0 */
        static const uint8_t b2[] = {0x82, 0x05, 0x00, 0xFF, 0x00, 0xFF, 0xB0, 0x4F};
        st_decoded_t d;
        CHECK_EQ_INT(st_codec_decode(bs, sizeof bs, &d), ST_DEC_OK);
        CHECK_EQ_INT(d.n, 1);
        CHECK(strcmp(d.v[0].text, "A\\B1") == 0);
        CHECK_EQ_INT(st_sk_format_json(&d.v[0], b, sizeof b), 7);
        CHECK(strcmp(b, "\"A\\\\B1\"") == 0);
        CHECK_EQ_INT(st_codec_decode(b2, sizeof b2, &d), ST_DEC_OK);
        CHECK(strcmp(d.v[0].text, "\\") == 0);
        CHECK_EQ_INT(st_sk_format_json(&d.v[0], b, sizeof b), 4);
        CHECK(strcmp(b, "\"\\\\\"") == 0);
    }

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

    /* Autopilot state codes. */
    {
        static const char *const want[] = {"\"standby\"", "\"auto\"", "\"wind\"", "\"route\""};
        v.q = ST_Q_AUTOPILOT_STATE;
        for (int c = 0; c < 4; c++) {
            v.code = c;
            CHECK_EQ_INT(st_sk_format_json(&v, b, sizeof b), strlen(want[c]));
            CHECK(strcmp(b, want[c]) == 0);
        }
        CHECK(strcmp(st_sk_code_name(ST_Q_AUTOPILOT_STATE, 0), "standby") == 0);
        CHECK(strcmp(st_sk_code_name(ST_Q_AUTOPILOT_STATE, 3), "route") == 0);
        for (int c = -1; c <= 5; c += 6) { /* -1 and 5: unknown */
            v.code = c;
            CHECK(st_sk_code_name(ST_Q_AUTOPILOT_STATE, c) == NULL);
            CHECK_EQ_INT(st_sk_format_json(&v, b, sizeof b), 0);
            CHECK(b[0] == '\0');
        }
        v.code = 4;
        CHECK_EQ_INT(st_sk_format_json(&v, b, sizeof b), 0);
        /* the same code under another quantity is not a state */
        v.q = ST_Q_HEADING_MAGNETIC;
        v.code = 1;
        CHECK_EQ_INT(st_sk_format_json(&v, b, sizeof b), 0);
        /* a buffer too small for "standby" */
        v.q = ST_Q_AUTOPILOT_STATE;
        v.code = 0;
        CHECK_EQ_INT(st_sk_format_json(&v, b, 9), 0);
        CHECK_EQ_INT(st_sk_format_json(&v, b, 10), 9);
        v.q = ST_Q_NONE;
        v.code = 1;
    }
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

/* ---- position, date and time ------------------------------------------- */

static void test_format_position(void)
{
    char b[ST_SK_JSON_POSITION_MAX];

    memset(b, 'X', sizeof b);
    CHECK_EQ_INT(st_sk_format_position(52.5, -4.25, b, sizeof b), 46);
    CHECK(strcmp(b, "{\"longitude\":-4.2500000,\"latitude\":52.5000000}") == 0);
    /* seven decimals, rounded: 52 + 30.5/60 and 4 + 53.2/60 */
    CHECK_EQ_INT(st_sk_format_position(52.0 + 30.5 / 60.0, 4.0 + 53.2 / 60.0, b, sizeof b), 45);
    CHECK(strcmp(b, "{\"longitude\":4.8866667,\"latitude\":52.5083333}") == 0);
    CHECK_EQ_INT(st_sk_format_position(0.0, 0.0, b, sizeof b), 44);
    CHECK(strcmp(b, "{\"longitude\":0.0000000,\"latitude\":0.0000000}") == 0);

    /* the longest one fits ST_SK_JSON_POSITION_MAX, and 90 / 180 exactly are valid */
    CHECK_EQ_INT(st_sk_format_position(-90.0, -180.0, b, sizeof b), 49);
    CHECK(strcmp(b, "{\"longitude\":-180.0000000,\"latitude\":-90.0000000}") == 0);
    CHECK_EQ_INT(st_sk_format_position(90.0, 180.0, b, sizeof b), 47);
    CHECK(sizeof b > 49);

    /* buffer sizes: exactly enough (length + NUL), one short, tiny, none */
    CHECK_EQ_INT(st_sk_format_position(-90.0, -180.0, b, 50), 49);
    memset(b, 'X', sizeof b);
    CHECK_EQ_INT(st_sk_format_position(-90.0, -180.0, b, 49), 0);
    CHECK_EQ_INT(b[0], 0);
    memset(b, 'X', sizeof b);
    CHECK_EQ_INT(st_sk_format_position(0.0, 0.0, b, 1), 0);
    CHECK_EQ_INT(b[0], 0);
    CHECK_EQ_INT(st_sk_format_position(0.0, 0.0, b, 0), 0);
    CHECK_EQ_INT(st_sk_format_position(0.0, 0.0, NULL, 10), 0);

    /* out of range or not a number: nothing */
    memset(b, 'X', sizeof b);
    CHECK_EQ_INT(st_sk_format_position(90.0000001, 0.0, b, sizeof b), 0);
    CHECK_EQ_INT(b[0], 0);
    CHECK_EQ_INT(st_sk_format_position(-90.0000001, 0.0, b, sizeof b), 0);
    CHECK_EQ_INT(st_sk_format_position(0.0, 180.0000001, b, sizeof b), 0);
    CHECK_EQ_INT(st_sk_format_position(0.0, -180.0000001, b, sizeof b), 0);
    CHECK_EQ_INT(st_sk_format_position(NAN, 0.0, b, sizeof b), 0);
    CHECK_EQ_INT(st_sk_format_position(0.0, NAN, b, sizeof b), 0);
    CHECK_EQ_INT(st_sk_format_position(INFINITY, 0.0, b, sizeof b), 0);
    CHECK_EQ_INT(st_sk_format_position(0.0, -INFINITY, b, sizeof b), 0);
}

static void test_format_datetime(void)
{
    char b[ST_SK_JSON_DATETIME_MAX];

    CHECK_EQ_INT(st_sk_format_datetime(2026, 12, 2, 12, 34, 56, b, sizeof b), 22);
    CHECK(strcmp(b, "\"2026-12-02T12:34:56Z\"") == 0);
    CHECK_EQ_INT(st_sk_format_datetime(2000, 1, 1, 0, 0, 0, b, sizeof b), 22);
    CHECK(strcmp(b, "\"2000-01-01T00:00:00Z\"") == 0);
    CHECK_EQ_INT(st_sk_format_datetime(9999, 1, 1, 0, 0, 0, b, sizeof b), 22);
    CHECK(strcmp(b, "\"9999-01-01T00:00:00Z\"") == 0);
    CHECK_EQ_INT(st_sk_format_datetime(2255, 12, 31, 23, 59, 59, b, sizeof b), 22);
    CHECK(strcmp(b, "\"2255-12-31T23:59:59Z\"") == 0);

    /* buffer sizes */
    CHECK_EQ_INT(st_sk_format_datetime(2026, 12, 2, 12, 34, 56, b, 23), 22);
    memset(b, 'X', sizeof b);
    CHECK_EQ_INT(st_sk_format_datetime(2026, 12, 2, 12, 34, 56, b, 22), 0);
    CHECK_EQ_INT(b[0], 0);
    CHECK_EQ_INT(st_sk_format_datetime(2026, 12, 2, 12, 34, 56, b, 1), 0);
    CHECK_EQ_INT(st_sk_format_datetime(2026, 12, 2, 12, 34, 56, b, 0), 0);
    CHECK_EQ_INT(st_sk_format_datetime(2026, 12, 2, 12, 34, 56, NULL, 24), 0);

    /* every field one past its range */
    memset(b, 'X', sizeof b);
    CHECK_EQ_INT(st_sk_format_datetime(10000, 12, 2, 12, 34, 56, b, sizeof b), 0);
    CHECK_EQ_INT(b[0], 0);
    CHECK_EQ_INT(st_sk_format_datetime(2026, 0, 2, 12, 34, 56, b, sizeof b), 0);
    CHECK_EQ_INT(st_sk_format_datetime(2026, 13, 2, 12, 34, 56, b, sizeof b), 0);
    CHECK_EQ_INT(st_sk_format_datetime(2026, 12, 0, 12, 34, 56, b, sizeof b), 0);
    CHECK_EQ_INT(st_sk_format_datetime(2026, 12, 32, 12, 34, 56, b, sizeof b), 0);
    CHECK_EQ_INT(st_sk_format_datetime(2026, 12, 2, 24, 34, 56, b, sizeof b), 0);
    CHECK_EQ_INT(st_sk_format_datetime(2026, 12, 2, 12, 60, 56, b, sizeof b), 0);
    CHECK_EQ_INT(st_sk_format_datetime(2026, 12, 2, 12, 34, 60, b, sizeof b), 0);
}

static void test_position_pairing(void)
{
    st_sk_pair_t p;
    double lat = 0.0, lon = 0.0;

    CHECK_EQ_INT(ST_SK_PAIR_MS, 2000);
    CHECK_EQ_INT(ST_SK_RAW_HOLD_MS, 5000);
    CHECK(strcmp(ST_SK_PATH_POSITION, "navigation.position") == 0);
    CHECK(strcmp(ST_SK_PATH_DATETIME, "navigation.datetime") == 0);

    /* a lone half publishes nothing, either one; the second completes the pair, in both orders */
    memset(&p, 0, sizeof p);
    CHECK(!st_sk_pair_filtered(&p, false, 52.5, 1000, &lat, &lon));
    CHECK(st_sk_pair_filtered(&p, true, 4.75, 2000, &lat, &lon));
    CHECK_NEAR(lat, 52.5, 0);
    CHECK_NEAR(lon, 4.75, 0);
    memset(&p, 0, sizeof p);
    CHECK(!st_sk_pair_filtered(&p, true, -4.75, 1000, &lat, &lon));
    CHECK(st_sk_pair_filtered(&p, false, -52.5, 1500, &lat, &lon));
    CHECK_NEAR(lat, -52.5, 0);
    CHECK_NEAR(lon, -4.75, 0);
    /* a second latitude within the window pairs with the same longitude */
    CHECK(st_sk_pair_filtered(&p, false, -52.25, 2500, &lat, &lon));
    CHECK_NEAR(lat, -52.25, 0);
    CHECK_NEAR(lon, -4.75, 0);

    /* the window: exactly 2000 ms old still pairs, 2001 does not, in both orders */
    memset(&p, 0, sizeof p);
    CHECK(!st_sk_pair_filtered(&p, false, 1.0, 10000, &lat, &lon));
    CHECK(st_sk_pair_filtered(&p, true, 2.0, 12000, &lat, &lon));
    memset(&p, 0, sizeof p);
    CHECK(!st_sk_pair_filtered(&p, false, 1.0, 10000, &lat, &lon));
    CHECK(!st_sk_pair_filtered(&p, true, 2.0, 12001, &lat, &lon));
    memset(&p, 0, sizeof p);
    CHECK(!st_sk_pair_filtered(&p, true, 2.0, 10000, &lat, &lon));
    CHECK(st_sk_pair_filtered(&p, false, 1.0, 12000, &lat, &lon));
    memset(&p, 0, sizeof p);
    CHECK(!st_sk_pair_filtered(&p, true, 2.0, 10000, &lat, &lon));
    CHECK(!st_sk_pair_filtered(&p, false, 1.0, 12001, &lat, &lon));

    /* an old half is never combined with a new one: the lone latitude of
     * t = 0 is not used with the longitude of t = 3000, but the pair is made
     * as soon as a latitude arrives while that longitude is still young */
    memset(&p, 0, sizeof p);
    CHECK(!st_sk_pair_filtered(&p, false, 10.0, 0, &lat, &lon));
    CHECK(!st_sk_pair_filtered(&p, true, 20.0, 3000, &lat, &lon));
    CHECK(st_sk_pair_filtered(&p, false, 11.0, 3500, &lat, &lon));
    CHECK_NEAR(lat, 11.0, 0);
    CHECK_NEAR(lon, 20.0, 0);
    /* and when that longitude is old, a new latitude alone is not enough */
    CHECK(!st_sk_pair_filtered(&p, false, 12.0, 5501, &lat, &lon));
    CHECK(st_sk_pair_filtered(&p, true, 21.0, 6000, &lat, &lon));
    CHECK_NEAR(lat, 12.0, 0);
    CHECK_NEAR(lon, 21.0, 0);

    /* a value that is not a number is ignored and keeps the state */
    memset(&p, 0, sizeof p);
    CHECK(!st_sk_pair_filtered(&p, false, 5.0, 0, &lat, &lon));
    CHECK(!st_sk_pair_filtered(&p, true, NAN, 100, &lat, &lon));
    CHECK(!st_sk_pair_filtered(&p, true, INFINITY, 100, &lat, &lon));
    CHECK(st_sk_pair_filtered(&p, true, 6.0, 200, &lat, &lon));
    CHECK(!st_sk_pair_filtered(NULL, true, 6.0, 200, &lat, &lon));
    CHECK(!st_sk_pair_filtered(&p, true, 6.0, 200, NULL, &lon));
    CHECK(!st_sk_pair_filtered(&p, true, 6.0, 200, &lat, NULL));

    /* raw (58) is due until a filtered pair was published, then for 5000 ms not */
    memset(&p, 0, sizeof p);
    CHECK(st_sk_pair_raw_due(&p, 0));
    CHECK(st_sk_pair_raw_due(&p, 123456));
    CHECK(!st_sk_pair_filtered(&p, false, 1.0, 1000, &lat, &lon));
    CHECK(st_sk_pair_raw_due(&p, 2000)); /* a lone filtered half does not hold it back */
    CHECK(st_sk_pair_filtered(&p, true, 2.0, 2000, &lat, &lon));
    /* pairing alone does not hold raw back: only a reported publish does */
    CHECK(st_sk_pair_raw_due(&p, 2000));
    CHECK(st_sk_pair_raw_due(&p, 6999));
    st_sk_pair_published(&p, 2000);
    CHECK(!st_sk_pair_raw_due(&p, 2000));
    CHECK(!st_sk_pair_raw_due(&p, 6999));
    CHECK(st_sk_pair_raw_due(&p, 7000));
    CHECK(st_sk_pair_raw_due(&p, 70000));
    /* a new filtered pair holds it back again, counted from that one */
    CHECK(!st_sk_pair_filtered(&p, false, 1.5, 8000, &lat, &lon)); /* the longitude of 2000 is too old */
    CHECK(st_sk_pair_filtered(&p, true, 2.5, 8500, &lat, &lon));
    CHECK(st_sk_pair_raw_due(&p, 8500)); /* publish failed or not reported: no new hold */
    st_sk_pair_published(&p, 8500);
    CHECK(!st_sk_pair_raw_due(&p, 13499));
    CHECK(st_sk_pair_raw_due(&p, 13500));
    /* a filtered position that did not pair (too old) does not count */
    memset(&p, 0, sizeof p);
    CHECK(!st_sk_pair_filtered(&p, false, 1.0, 0, &lat, &lon));
    CHECK(!st_sk_pair_filtered(&p, true, 2.0, 5000, &lat, &lon));
    CHECK(st_sk_pair_raw_due(&p, 5000));
    CHECK(!st_sk_pair_raw_due(NULL, 5000));
    st_sk_pair_published(NULL, 5000);
}

static void test_datetime_pairing(void)
{
    st_sk_dt_t d;
    char b[ST_SK_JSON_DATETIME_MAX];

    CHECK_EQ_INT(ST_SK_DATE_MAX_AGE_MS, 60000);
    CHECK_EQ_INT(ST_SK_MIDNIGHT_BACK_S, 43200);
    CHECK_EQ_INT(ST_SK_MIDNIGHT_HOLD_S, 3600);

    /* a time without a date publishes nothing; a date alone neither (it has no output) */
    memset(&d, 0, sizeof d);
    memset(b, 'X', sizeof b);
    CHECK_EQ_INT(st_sk_datetime_time(&d, 12, 0, 0, 1000, b, sizeof b), 0);
    CHECK_EQ_INT(b[0], 0);
    st_sk_datetime_date(&d, 2026, 12, 2, 2000);
    CHECK_EQ_INT(st_sk_datetime_time(&d, 12, 0, 1, 3000, b, sizeof b), 22);
    CHECK(strcmp(b, "\"2026-12-02T12:00:01Z\"") == 0);
    /* the date stays good: many times, a repeated time and a time a second back are all published */
    CHECK_EQ_INT(st_sk_datetime_time(&d, 12, 0, 2, 4000, b, sizeof b), 22);
    CHECK_EQ_INT(st_sk_datetime_time(&d, 12, 0, 2, 4500, b, sizeof b), 22);
    CHECK_EQ_INT(st_sk_datetime_time(&d, 12, 0, 1, 5000, b, sizeof b), 22);
    CHECK(strcmp(b, "\"2026-12-02T12:00:01Z\"") == 0);

    /* the date's age: exactly 60 s is fine, 60.001 s is too old until a new date comes */
    memset(&d, 0, sizeof d);
    st_sk_datetime_date(&d, 2026, 12, 2, 10000);
    CHECK_EQ_INT(st_sk_datetime_time(&d, 8, 0, 0, 70000, b, sizeof b), 22);
    memset(b, 'X', sizeof b);
    CHECK_EQ_INT(st_sk_datetime_time(&d, 8, 0, 1, 70001, b, sizeof b), 0);
    CHECK_EQ_INT(b[0], 0);
    st_sk_datetime_date(&d, 2026, 12, 2, 70002);
    CHECK_EQ_INT(st_sk_datetime_time(&d, 8, 0, 2, 70003, b, sizeof b), 22);
    /* a newer date replaces the old one */
    st_sk_datetime_date(&d, 2027, 1, 3, 70004);
    CHECK_EQ_INT(st_sk_datetime_time(&d, 8, 0, 3, 70005, b, sizeof b), 22);
    CHECK(strcmp(b, "\"2027-01-03T08:00:03Z\"") == 0);

    /* midnight: the time goes from 23:59:58 to 00:00:00, back by 86398 s: the
     * stored date is stale, also for the times after it, until a new date arrives */
    memset(&d, 0, sizeof d);
    st_sk_datetime_date(&d, 2026, 12, 2, 0);
    CHECK_EQ_INT(st_sk_datetime_time(&d, 23, 59, 58, 1000, b, sizeof b), 22);
    CHECK(strcmp(b, "\"2026-12-02T23:59:58Z\"") == 0);
    CHECK_EQ_INT(st_sk_datetime_time(&d, 23, 59, 59, 2000, b, sizeof b), 22);
    memset(b, 'X', sizeof b);
    CHECK_EQ_INT(st_sk_datetime_time(&d, 0, 0, 0, 3000, b, sizeof b), 0);
    CHECK_EQ_INT(b[0], 0);
    CHECK_EQ_INT(st_sk_datetime_time(&d, 0, 0, 1, 4000, b, sizeof b), 0);
    CHECK_EQ_INT(st_sk_datetime_time(&d, 0, 0, 2, 5000, b, sizeof b), 0);
    st_sk_datetime_date(&d, 2026, 12, 3, 5500);
    CHECK_EQ_INT(st_sk_datetime_time(&d, 0, 0, 3, 6000, b, sizeof b), 22);
    CHECK(strcmp(b, "\"2026-12-03T00:00:03Z\"") == 0);

    /* midnight, the new date first: 23:59:59, then 2026-12-03 arrives, then 00:00:00 publishes it */
    memset(&d, 0, sizeof d);
    st_sk_datetime_date(&d, 2026, 12, 2, 0);
    CHECK_EQ_INT(st_sk_datetime_time(&d, 23, 59, 59, 1000, b, sizeof b), 22);
    st_sk_datetime_date(&d, 2026, 12, 3, 1500);
    CHECK_EQ_INT(st_sk_datetime_time(&d, 0, 0, 0, 2000, b, sizeof b), 22);
    CHECK(strcmp(b, "\"2026-12-03T00:00:00Z\"") == 0);
    CHECK_EQ_INT(st_sk_datetime_time(&d, 0, 0, 1, 3000, b, sizeof b), 22); /* the date stays good */
    CHECK(strcmp(b, "\"2026-12-03T00:00:01Z\"") == 0);
    /* the new date after the midnight time: that time is dropped, the next ones use the new date */
    memset(&d, 0, sizeof d);
    st_sk_datetime_date(&d, 2026, 12, 2, 0);
    CHECK_EQ_INT(st_sk_datetime_time(&d, 23, 59, 59, 1000, b, sizeof b), 22);
    CHECK_EQ_INT(st_sk_datetime_time(&d, 0, 0, 0, 2000, b, sizeof b), 0);
    st_sk_datetime_date(&d, 2026, 12, 3, 2500);
    CHECK_EQ_INT(st_sk_datetime_time(&d, 0, 0, 1, 3000, b, sizeof b), 22);
    CHECK(strcmp(b, "\"2026-12-03T00:00:01Z\"") == 0);
    /* the old day's date arriving after 23:59:59 is not the new day's: 00:00:00 publishes nothing,
     * and the new date with 00:00:01 does */
    memset(&d, 0, sizeof d);
    st_sk_datetime_date(&d, 2026, 12, 2, 0);
    CHECK_EQ_INT(st_sk_datetime_time(&d, 23, 59, 59, 1000, b, sizeof b), 22);
    st_sk_datetime_date(&d, 2026, 12, 2, 1500);
    CHECK_EQ_INT(st_sk_datetime_time(&d, 0, 0, 0, 2000, b, sizeof b), 0);
    CHECK_EQ_INT(st_sk_datetime_time(&d, 0, 0, 1, 2500, b, sizeof b), 0);
    st_sk_datetime_date(&d, 2026, 12, 3, 2600);
    CHECK_EQ_INT(st_sk_datetime_time(&d, 0, 0, 2, 3000, b, sizeof b), 22);
    CHECK(strcmp(b, "\"2026-12-03T00:00:02Z\"") == 0);
    /* later means later in year, month or day: a date earlier in any of them is dropped, later in any is kept */
    {
        static const unsigned used[3] = {2026, 6, 15};
        static const unsigned cand[8][3] = {{2027, 1, 1}, {2026, 7, 1}, {2026, 6, 16}, {2026, 6, 15},
                                            {2026, 6, 14}, {2026, 5, 30}, {2025, 12, 31}, {2025, 12, 31}};
        static const bool keep[8] = {true, true, true, false, false, false, false, false};
        for (int i = 0; i < 8; i++) {
            memset(&d, 0, sizeof d);
            st_sk_datetime_date(&d, used[0], used[1], used[2], 0);
            CHECK_EQ_INT(st_sk_datetime_time(&d, 23, 59, 59, 1000, b, sizeof b), 22);
            st_sk_datetime_date(&d, cand[i][0], cand[i][1], cand[i][2], 1500);
            CHECK_EQ_INT(st_sk_datetime_time(&d, 0, 0, 0, 2000, b, sizeof b), keep[i] ? 22 : 0);
        }
    }
    /* no new date at all: the old one stays dropped, also after a date that came before the previous time */
    memset(&d, 0, sizeof d);
    st_sk_datetime_date(&d, 2026, 12, 2, 0);
    CHECK_EQ_INT(st_sk_datetime_time(&d, 23, 59, 58, 1000, b, sizeof b), 22);
    CHECK_EQ_INT(st_sk_datetime_time(&d, 23, 59, 59, 2000, b, sizeof b), 22);
    CHECK_EQ_INT(st_sk_datetime_time(&d, 0, 0, 0, 3000, b, sizeof b), 0);
    CHECK_EQ_INT(st_sk_datetime_time(&d, 0, 0, 1, 4000, b, sizeof b), 0);

    /* the 12 hour limit: back by exactly 43200 s is not midnight, 43201 s is */
    memset(&d, 0, sizeof d);
    st_sk_datetime_date(&d, 2026, 12, 2, 0);
    CHECK_EQ_INT(st_sk_datetime_time(&d, 12, 0, 0, 100, b, sizeof b), 22);
    CHECK_EQ_INT(st_sk_datetime_time(&d, 0, 0, 0, 200, b, sizeof b), 22);
    CHECK(strcmp(b, "\"2026-12-02T00:00:00Z\"") == 0);
    memset(&d, 0, sizeof d);
    st_sk_datetime_date(&d, 2026, 12, 2, 0);
    CHECK_EQ_INT(st_sk_datetime_time(&d, 12, 0, 1, 100, b, sizeof b), 22);
    CHECK_EQ_INT(st_sk_datetime_time(&d, 0, 0, 0, 200, b, sizeof b), 0);

    /* the weights of hours, minutes and seconds in the 12 hour check: 12:00:30 to 00:01:00 is 43170 s back */
    memset(&d, 0, sizeof d);
    st_sk_datetime_date(&d, 2026, 12, 2, 0);
    CHECK_EQ_INT(st_sk_datetime_time(&d, 12, 0, 30, 100, b, sizeof b), 22);
    CHECK_EQ_INT(st_sk_datetime_time(&d, 0, 1, 0, 200, b, sizeof b), 22);
    /* and 12:01:00 to 00:00:00 is 43260 s back */
    memset(&d, 0, sizeof d);
    st_sk_datetime_date(&d, 2026, 12, 2, 0);
    CHECK_EQ_INT(st_sk_datetime_time(&d, 12, 1, 0, 100, b, sizeof b), 22);
    CHECK_EQ_INT(st_sk_datetime_time(&d, 0, 0, 0, 200, b, sizeof b), 0);

    /* going forward by any amount, also across the whole day, is not midnight */
    memset(&d, 0, sizeof d);
    st_sk_datetime_date(&d, 2026, 12, 2, 0);
    CHECK_EQ_INT(st_sk_datetime_time(&d, 0, 0, 0, 100, b, sizeof b), 22);
    CHECK_EQ_INT(st_sk_datetime_time(&d, 23, 59, 59, 200, b, sizeof b), 22);

    /* bug: the next day's date arrives between two times before midnight. 23:59:59 still belongs to
     * Dec 2, and 00:00:00 publishes Dec 3 (the date is not dropped at midnight) */
    memset(&d, 0, sizeof d);
    st_sk_datetime_date(&d, 2026, 12, 2, 0);
    CHECK_EQ_INT(st_sk_datetime_time(&d, 23, 59, 58, 1000, b, sizeof b), 22);
    st_sk_datetime_date(&d, 2026, 12, 3, 1500);
    CHECK_EQ_INT(st_sk_datetime_time(&d, 23, 59, 59, 2000, b, sizeof b), 22);
    CHECK(strcmp(b, "\"2026-12-02T23:59:59Z\"") == 0);
    CHECK_EQ_INT(st_sk_datetime_time(&d, 0, 0, 0, 3000, b, sizeof b), 22);
    CHECK(strcmp(b, "\"2026-12-03T00:00:00Z\"") == 0);
    CHECK_EQ_INT(st_sk_datetime_time(&d, 0, 0, 1, 4000, b, sizeof b), 22);
    CHECK(strcmp(b, "\"2026-12-03T00:00:01Z\"") == 0);

    /* bug: a late Dec 2 date after midnight does not bring the old day back. It stays silent
     * until the Dec 3 date arrives */
    memset(&d, 0, sizeof d);
    st_sk_datetime_date(&d, 2026, 12, 2, 0);
    CHECK_EQ_INT(st_sk_datetime_time(&d, 23, 59, 59, 1000, b, sizeof b), 22);
    CHECK_EQ_INT(st_sk_datetime_time(&d, 0, 0, 0, 2000, b, sizeof b), 0);
    st_sk_datetime_date(&d, 2026, 12, 2, 2500);
    CHECK_EQ_INT(st_sk_datetime_time(&d, 0, 0, 1, 3000, b, sizeof b), 0);
    st_sk_datetime_date(&d, 2026, 12, 3, 3500);
    CHECK_EQ_INT(st_sk_datetime_time(&d, 0, 0, 2, 4000, b, sizeof b), 22);
    CHECK(strcmp(b, "\"2026-12-03T00:00:02Z\"") == 0);

    /* afternoon, no time near midnight: Dec 3 is held while Dec 2 keeps being the day. Once Dec 2
     * has not arrived for more than 60 s, Dec 3 takes over */
    memset(&d, 0, sizeof d);
    st_sk_datetime_date(&d, 2026, 12, 2, 0);
    CHECK_EQ_INT(st_sk_datetime_time(&d, 15, 0, 0, 1000, b, sizeof b), 22);
    st_sk_datetime_date(&d, 2026, 12, 2, 10000);
    st_sk_datetime_date(&d, 2026, 12, 3, 20000);
    CHECK_EQ_INT(st_sk_datetime_time(&d, 15, 0, 1, 30000, b, sizeof b), 22);
    CHECK(strcmp(b, "\"2026-12-02T15:00:01Z\"") == 0);
    st_sk_datetime_date(&d, 2026, 12, 3, 40000);
    CHECK_EQ_INT(st_sk_datetime_time(&d, 15, 0, 2, 70000, b, sizeof b), 22); /* exactly 60 s: still Dec 2 */
    CHECK(strcmp(b, "\"2026-12-02T15:00:02Z\"") == 0);
    CHECK_EQ_INT(st_sk_datetime_time(&d, 15, 0, 3, 70001, b, sizeof b), 22);
    CHECK(strcmp(b, "\"2026-12-03T15:00:03Z\"") == 0);

    /* a held next date that is older than 60 s at midnight is dropped, not promoted: a late Dec 2
     * date after midnight does not bring the old day back, only a fresh Dec 3 date publishes */
    memset(&d, 0, sizeof d);
    st_sk_datetime_date(&d, 2026, 12, 2, 0);
    CHECK_EQ_INT(st_sk_datetime_time(&d, 15, 0, 0, 1000, b, sizeof b), 22);
    st_sk_datetime_date(&d, 2026, 12, 3, 2000); /* held, then never refreshed */
    st_sk_datetime_date(&d, 2026, 12, 2, 100000);
    CHECK_EQ_INT(st_sk_datetime_time(&d, 20, 0, 0, 100500, b, sizeof b), 22);
    CHECK(strcmp(b, "\"2026-12-02T20:00:00Z\"") == 0);
    st_sk_datetime_date(&d, 2026, 12, 2, 200000);
    CHECK_EQ_INT(st_sk_datetime_time(&d, 23, 59, 59, 201000, b, sizeof b), 22);
    CHECK(strcmp(b, "\"2026-12-02T23:59:59Z\"") == 0);
    CHECK_EQ_INT(st_sk_datetime_time(&d, 0, 0, 0, 202000, b, sizeof b), 0); /* next is 200 s old */
    st_sk_datetime_date(&d, 2026, 12, 2, 202500);                          /* late old-day date */
    CHECK_EQ_INT(st_sk_datetime_time(&d, 0, 0, 1, 203000, b, sizeof b), 0);
    st_sk_datetime_date(&d, 2026, 12, 3, 203500);
    CHECK_EQ_INT(st_sk_datetime_time(&d, 0, 0, 2, 204000, b, sizeof b), 22);
    CHECK(strcmp(b, "\"2026-12-03T00:00:02Z\"") == 0);

    /* last hour of the day: a stale current date does not hand over to the held next date early,
     * it publishes nothing until midnight promotes the next one */
    memset(&d, 0, sizeof d);
    st_sk_datetime_date(&d, 2026, 12, 2, 0);
    CHECK_EQ_INT(st_sk_datetime_time(&d, 23, 57, 0, 1000, b, sizeof b), 22);
    st_sk_datetime_date(&d, 2026, 12, 2, 100000); /* the last Dec 2 date, 23:58:00 */
    CHECK_EQ_INT(st_sk_datetime_time(&d, 23, 58, 0, 100500, b, sizeof b), 22);
    st_sk_datetime_date(&d, 2026, 12, 3, 110000);
    st_sk_datetime_date(&d, 2026, 12, 3, 175500);
    CHECK_EQ_INT(st_sk_datetime_time(&d, 23, 59, 30, 176000, b, sizeof b), 0); /* cur is 76 s old */
    CHECK_EQ_INT(st_sk_datetime_time(&d, 0, 0, 0, 177000, b, sizeof b), 22);
    CHECK(strcmp(b, "\"2026-12-03T00:00:00Z\"") == 0);
    CHECK_EQ_INT(st_sk_datetime_time(&d, 0, 0, 1, 178000, b, sizeof b), 22);
    CHECK(strcmp(b, "\"2026-12-03T00:00:01Z\"") == 0);

    /* the hold is exactly the last hour: at 22:59:59 the stale promotion still works, at 23:00:00 not */
    memset(&d, 0, sizeof d);
    st_sk_datetime_date(&d, 2026, 12, 2, 0);
    CHECK_EQ_INT(st_sk_datetime_time(&d, 22, 59, 58, 1000, b, sizeof b), 22);
    st_sk_datetime_date(&d, 2026, 12, 3, 2000);
    st_sk_datetime_date(&d, 2026, 12, 3, 69000);
    CHECK_EQ_INT(st_sk_datetime_time(&d, 22, 59, 59, 70000, b, sizeof b), 22);
    CHECK(strcmp(b, "\"2026-12-03T22:59:59Z\"") == 0);
    memset(&d, 0, sizeof d);
    st_sk_datetime_date(&d, 2026, 12, 2, 0);
    CHECK_EQ_INT(st_sk_datetime_time(&d, 22, 59, 58, 1000, b, sizeof b), 22);
    st_sk_datetime_date(&d, 2026, 12, 3, 2000);
    st_sk_datetime_date(&d, 2026, 12, 3, 69000);
    CHECK_EQ_INT(st_sk_datetime_time(&d, 23, 0, 0, 70000, b, sizeof b), 0);

    /* morning: a later date is a correction and applies at once (no midnight is coming) */
    memset(&d, 0, sizeof d);
    st_sk_datetime_date(&d, 2026, 12, 2, 0);
    CHECK_EQ_INT(st_sk_datetime_time(&d, 8, 0, 0, 1000, b, sizeof b), 22);
    st_sk_datetime_date(&d, 2026, 12, 3, 1500);
    CHECK_EQ_INT(st_sk_datetime_time(&d, 8, 0, 1, 2000, b, sizeof b), 22);
    CHECK(strcmp(b, "\"2026-12-03T08:00:01Z\"") == 0);

    /* a date before the current one is a late frame: ignored. It replaces the current date only
     * when it keeps arriving for 60 s while the current date does not (a genuine step back, e.g. a
     * simulator reset). A single late frame is not enough, so Dec 1 is fed every second here. */
    memset(&d, 0, sizeof d);
    st_sk_datetime_date(&d, 2026, 12, 2, 0);
    CHECK_EQ_INT(st_sk_datetime_time(&d, 10, 0, 0, 1000, b, sizeof b), 22);
    for (int64_t t = 2000; t < 62000; t += 1000) st_sk_datetime_date(&d, 2026, 12, 1, t);
    CHECK_EQ_INT(st_sk_datetime_time(&d, 10, 0, 1, 3000, b, sizeof b), 22);
    CHECK(strcmp(b, "\"2026-12-02T10:00:01Z\"") == 0);
    CHECK_EQ_INT(st_sk_datetime_time(&d, 10, 0, 2, 60000, b, sizeof b), 22); /* Dec 2 is 60 s old */
    CHECK(strcmp(b, "\"2026-12-02T10:00:02Z\"") == 0);
    CHECK_EQ_INT(st_sk_datetime_time(&d, 10, 0, 3, 61000, b, sizeof b), 0); /* Dec 1 arrived for 59 s: not yet */
    st_sk_datetime_date(&d, 2026, 12, 1, 62000); /* 60 s since the first one */
    CHECK_EQ_INT(st_sk_datetime_time(&d, 10, 0, 4, 62001, b, sizeof b), 22);
    CHECK(strcmp(b, "\"2026-12-01T10:00:04Z\"") == 0);

    /* a single late old-day date after cur went stale (not midnight) is not taken either */
    memset(&d, 0, sizeof d);
    st_sk_datetime_date(&d, 2026, 12, 2, 0);
    CHECK_EQ_INT(st_sk_datetime_time(&d, 10, 0, 0, 1000, b, sizeof b), 22);
    st_sk_datetime_date(&d, 2026, 12, 1, 90000);
    CHECK_EQ_INT(st_sk_datetime_time(&d, 10, 0, 1, 90500, b, sizeof b), 0);

    /* after midnight a single late frame of the old day, even after cur is more than 60 s old,
     * does not bring it back */
    memset(&d, 0, sizeof d);
    st_sk_datetime_date(&d, 2026, 12, 2, 0);
    CHECK_EQ_INT(st_sk_datetime_time(&d, 23, 59, 0, 1000, b, sizeof b), 22);
    st_sk_datetime_date(&d, 2026, 12, 3, 2000); /* held as next */
    CHECK_EQ_INT(st_sk_datetime_time(&d, 0, 0, 0, 62001, b, sizeof b), 0); /* held date expired: dropped */
    st_sk_datetime_date(&d, 2026, 12, 2, 62500);
    CHECK_EQ_INT(st_sk_datetime_time(&d, 0, 0, 1, 63000, b, sizeof b), 0);
    /* Dec 2 keeps arriving every second: it is taken once it has arrived for 60 s (first at 62500) */
    for (int64_t t = 63500; t < 122500; t += 1000) {
        st_sk_datetime_date(&d, 2026, 12, 2, t);
        CHECK_EQ_INT(st_sk_datetime_time(&d, 0, 0, 2, t + 100, b, sizeof b), 0);
    }
    st_sk_datetime_date(&d, 2026, 12, 2, 121500); /* 59 s since the first */
    CHECK_EQ_INT(st_sk_datetime_time(&d, 0, 0, 3, 121600, b, sizeof b), 0);
    st_sk_datetime_date(&d, 2026, 12, 2, 122500); /* 60 s */
    CHECK_EQ_INT(st_sk_datetime_time(&d, 0, 0, 4, 122600, b, sizeof b), 22);
    CHECK(strcmp(b, "\"2026-12-02T00:00:04Z\"") == 0);

    /* a gap in the candidate: it starts over */
    memset(&d, 0, sizeof d);
    st_sk_datetime_date(&d, 2026, 12, 2, 0);
    CHECK_EQ_INT(st_sk_datetime_time(&d, 23, 59, 0, 1000, b, sizeof b), 22);
    st_sk_datetime_date(&d, 2026, 12, 3, 2000);
    CHECK_EQ_INT(st_sk_datetime_time(&d, 0, 0, 0, 62001, b, sizeof b), 0);
    st_sk_datetime_date(&d, 2026, 12, 2, 62500);
    st_sk_datetime_date(&d, 2026, 12, 2, 123500); /* 61 s of silence: a new candidate, not the old one */
    CHECK_EQ_INT(st_sk_datetime_time(&d, 0, 0, 1, 123600, b, sizeof b), 0);
    st_sk_datetime_date(&d, 2026, 12, 2, 150000); /* only 26.5 s since it started over */
    CHECK_EQ_INT(st_sk_datetime_time(&d, 0, 0, 2, 150100, b, sizeof b), 0);

    /* a refresh of cur drops the candidate: it has to start over */
    memset(&d, 0, sizeof d);
    st_sk_datetime_date(&d, 2026, 12, 2, 0);
    CHECK_EQ_INT(st_sk_datetime_time(&d, 10, 0, 0, 1000, b, sizeof b), 22);
    st_sk_datetime_date(&d, 2026, 12, 1, 2000); /* candidate starts */
    st_sk_datetime_date(&d, 2026, 12, 2, 3000); /* cur refreshed */
    st_sk_datetime_date(&d, 2026, 12, 1, 4000); /* candidate restarts here */
    for (int64_t t = 5000; t <= 60000; t += 1000) st_sk_datetime_date(&d, 2026, 12, 2, t);
    st_sk_datetime_date(&d, 2026, 12, 1, 63000);
    st_sk_datetime_date(&d, 2026, 12, 1, 64000);
    CHECK_EQ_INT(st_sk_datetime_time(&d, 10, 0, 1, 64100, b, sizeof b), 22);
    CHECK(strcmp(b, "\"2026-12-02T10:00:01Z\"") == 0);

    /* a new current date drops the candidate: Dec 1 arrived 2..40 s, then Dec 3 became cur (morning),
     * so Dec 1 has to start over when it comes back, and 41 s of it is not enough */
    memset(&d, 0, sizeof d);
    st_sk_datetime_date(&d, 2026, 12, 2, 0);
    CHECK_EQ_INT(st_sk_datetime_time(&d, 10, 0, 0, 1000, b, sizeof b), 22);
    for (int64_t t = 2000; t <= 40000; t += 1000) st_sk_datetime_date(&d, 2026, 12, 1, t);
    st_sk_datetime_date(&d, 2026, 12, 3, 41000);
    st_sk_datetime_date(&d, 2026, 12, 1, 61000);
    st_sk_datetime_date(&d, 2026, 12, 1, 102000);
    CHECK_EQ_INT(st_sk_datetime_time(&d, 10, 0, 1, 102100, b, sizeof b), 0);

    /* no time seen yet: the first date is taken, a later time publishes */
    memset(&d, 0, sizeof d);
    st_sk_datetime_date(&d, 2026, 12, 2, 500);
    CHECK_EQ_INT(st_sk_datetime_time(&d, 23, 0, 0, 1000, b, sizeof b), 22);
    CHECK(strcmp(b, "\"2026-12-02T23:00:00Z\"") == 0);

    /* a stale date (older than 60 s) publishes nothing */
    memset(&d, 0, sizeof d);
    st_sk_datetime_date(&d, 2026, 12, 2, 0);
    memset(b, 'X', sizeof b);
    CHECK_EQ_INT(st_sk_datetime_time(&d, 9, 0, 0, 60001, b, sizeof b), 0);
    CHECK_EQ_INT(b[0], 0);

    /* buffer too small, no state */
    memset(&d, 0, sizeof d);
    st_sk_datetime_date(&d, 2026, 12, 2, 0);
    memset(b, 'X', sizeof b);
    CHECK_EQ_INT(st_sk_datetime_time(&d, 1, 2, 3, 10, b, 22), 0);
    CHECK_EQ_INT(b[0], 0);
    CHECK_EQ_INT(st_sk_datetime_time(&d, 1, 2, 3, 10, b, 23), 22);
    CHECK_EQ_INT(st_sk_datetime_time(NULL, 1, 2, 3, 10, b, sizeof b), 0);
    CHECK_EQ_INT(st_sk_datetime_time(&d, 1, 2, 3, 10, NULL, 0), 0);
    st_sk_datetime_date(NULL, 2026, 12, 2, 0);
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
    CHECK_EQ_INT(n, 27);
    for (uint8_t i = 0; i < n; i++) {
        char key[16], grp[48];
        snprintf(grp, sizeof grp, "\"group\": \"%02X %s\"", tab[i].cmd, tab[i].name);
        snprintf(key, sizeof key, "m_%02x", tab[i].cmd);
        const char *m = find_key_line(key);
        CHECK(m != NULL);
        if (m) {
            /* Types the bridge cannot send offer receive-only modes. 0x30 was
             * released before this rule and keeps all five so saved settings
             * stay valid. */
            if (tab[i].can_encode || tab[i].cmd == 0x30) {
                CHECK(line_has(m, "\"enum\": [\"off\", \"to_sk\", \"to_bus\", \"both\", \"auto\"]"));
            } else {
                CHECK(line_has(m, "\"enum\": [\"off\", \"to_sk\", \"auto\"]"));
            }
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

    /* Key count: 4 general + 2 substitutes + 27 modes + 14 periods + 11 sources. */
    int keys = 0;
    for (const char *p = s_json; (p = strstr(p, "{\"name\": \"")) != NULL; p++) {
        keys++;
    }
    CHECK_EQ_INT(keys, 4 + 2 + 27 + 19 + 11);
    free(s_json);
}

int main(void)
{
    RUN(test_path_table);
    RUN(test_subs);
    RUN(test_parse_position);
    RUN(test_parse_datetime);
    RUN(test_variation_loop);
    RUN(test_own_source);
    RUN(test_wrap);
    RUN(test_parse_value);
    RUN(test_derive_mag);
    RUN(test_pick_variation);
    RUN(test_parse_time);
    RUN(test_age_two_sources);
    RUN(test_age_rules);
    RUN(test_age_clocks);
    RUN(test_age_edges);
    RUN(test_age_buffered);
    RUN(test_age_frozen);
    RUN(test_age_silent);
    RUN(test_age_cached);
    RUN(test_age_repeat);
    RUN(test_age_spelling);
    RUN(test_age_probation);
    RUN(test_age_proven_stable);
    RUN(test_age_evict_order);
    RUN(test_age_evicted);
    RUN(test_age_replay);
    RUN(test_age_short_limit);
    RUN(test_subst);
    RUN(test_defective);
    RUN(test_out_paths);
    RUN(test_format_json);
    RUN(test_format_position);
    RUN(test_format_datetime);
    RUN(test_position_pairing);
    RUN(test_datetime_pairing);
    RUN(test_descriptor_matches_codec);
    return test_report();
}
