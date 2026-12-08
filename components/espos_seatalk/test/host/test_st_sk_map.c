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

/* st_sk_map.c allocates through this (see CMakeLists.txt): fails while set. */
static bool g_malloc_fails;
void *st_sk_test_malloc(size_t n);
void *st_sk_test_malloc(size_t n)
{
    return g_malloc_fails ? NULL : malloc(n);
}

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
        }
    }
    /* The satellites have a path (decode-only); positions, time, date, HDOP and quality have none. */
    CHECK(strcmp(st_sk_path_of(ST_Q_SATELLITES), "navigation.gnss.satellites") == 0);
    CHECK(st_sk_src_name_of(ST_Q_SATELLITES) == NULL);
    CHECK_EQ_INT(st_sk_src_index(ST_Q_SATELLITES), -1);
    {
        static const st_quantity_t none[] = {ST_Q_LATITUDE,  ST_Q_LONGITUDE, ST_Q_LATITUDE_RAW, ST_Q_LONGITUDE_RAW,
                                             ST_Q_TIME,      ST_Q_DATE,      ST_Q_HDOP_RAW,     ST_Q_GNSS_QUALITY,
                                             /* joined or turned into notifications by the adapter */
                                             ST_Q_DEST_NAME_PART, ST_Q_DEST_NAME_RECORD, ST_Q_DEST_NAME_KEY,
                                             ST_Q_ARRIVAL_WAYPOINT, ST_Q_WIND_ALARM, ST_Q_ALARM_ACK};
        for (size_t i = 0; i < sizeof none / sizeof none[0]; i++) {
            CHECK(st_sk_path_of(none[i]) == NULL);
        }
    }
    /* The lamp level (30) has a bridge-specific path and no source filter: it
     * only goes to the bus as a one-off PUT. */
    CHECK(strcmp(st_sk_path_of(ST_Q_LAMP_LEVEL), "environment.seatalk.lampLevel") == 0);
    CHECK(strcmp(st_sk_path_of(ST_Q_LAMP_LEVEL), ST_SK_PATH_LAMP_LEVEL) == 0);
    CHECK(st_sk_src_name_of(ST_Q_LAMP_LEVEL) == NULL);
    CHECK_EQ_INT(st_sk_src_index(ST_Q_LAMP_LEVEL), -1);
    CHECK(st_sk_path_of(ST_Q_NONE) == NULL);

    /* At most one row per quantity. */
    size_t n = 0;
    const st_sk_qpath_t *t = st_sk_qpaths(&n);
    CHECK_EQ_INT(n, 21);
    for (size_t i = 0; i < n; i++) {
        CHECK(t[i].q > ST_Q_NONE && t[i].q < ST_Q_COUNT);
        CHECK(t[i].path != NULL && t[i].path[0] != '\0');
        for (size_t j = i + 1; j < n; j++) {
            CHECK(t[i].q != t[j].q);
        }
    }
}

static void test_src_filters(void)
{
    /* The original eleven keep their index (s_filter slot) and key; new ones go at the end. */
    static const char *const names[] = {"depth", "awa",    "aws",      "stw",      "trip",
                                        "log",   "wtemp",  "sog",      "cog",      "hdg",
                                        "rudder", "position", "datetime", "variation", "course"};
    CHECK_EQ_INT(sizeof names / sizeof names[0], ST_SK_N_SRC);
    for (int f = 0; f < ST_SK_N_SRC; f++) {
        CHECK(st_sk_src_name_at(f) && strcmp(st_sk_src_name_at(f), names[f]) == 0);
        CHECK(strlen(names[f]) + 4 <= 15); /* "src_<name>" fits an NVS key */
        for (int g = f + 1; g < ST_SK_N_SRC; g++) {
            CHECK(strcmp(names[f], names[g]) != 0);
        }
    }
    CHECK(st_sk_src_name_at(-1) == NULL);
    CHECK(st_sk_src_name_at(ST_SK_N_SRC) == NULL);

    static const struct {
        st_quantity_t q;
        int f;
    } qf[] = {
        {ST_Q_DEPTH_BELOW_TRANSDUCER, 0},
        {ST_Q_WIND_ANGLE_APPARENT, 1},
        {ST_Q_WIND_SPEED_APPARENT, 2},
        {ST_Q_SPEED_THROUGH_WATER, 3},
        {ST_Q_TRIP_LOG, 4},
        {ST_Q_TOTAL_LOG, 5},
        {ST_Q_WATER_TEMPERATURE, 6},
        {ST_Q_SPEED_OVER_GROUND, 7},
        {ST_Q_COURSE_OVER_GROUND_MAGNETIC, 8},
        {ST_Q_HEADING_MAGNETIC, 9},
        {ST_Q_RUDDER_ANGLE, 10},
        {ST_Q_LATITUDE, 11},
        {ST_Q_LONGITUDE, 11},
        {ST_Q_TIME, 12},
        {ST_Q_DATE, 12},
        {ST_Q_MAGNETIC_VARIATION, 13},
        {ST_Q_CROSS_TRACK_ERROR, 14},
        {ST_Q_WAYPOINT_BEARING_TRUE, 14},
        {ST_Q_WAYPOINT_BEARING_MAGNETIC, 14},
        {ST_Q_WAYPOINT_DISTANCE, 14},
        {ST_Q_WAYPOINT_NAME, 14},
    };
    for (size_t i = 0; i < sizeof qf / sizeof qf[0]; i++) {
        CHECK_EQ_INT(st_sk_src_index(qf[i].q), qf[i].f);
        CHECK(strcmp(st_sk_src_name_of(qf[i].q), names[qf[i].f]) == 0);
    }
    /* Decode-only quantities: no Signal K source to choose. */
    static const st_quantity_t none[] = {ST_Q_AUTOPILOT_TARGET_HEADING_MAGNETIC, ST_Q_AUTOPILOT_STATE, ST_Q_SATELLITES,
                                         ST_Q_LATITUDE_RAW, ST_Q_LONGITUDE_RAW, ST_Q_HDOP_RAW, ST_Q_GNSS_QUALITY,
                                         ST_Q_LAMP_LEVEL, ST_Q_NONE};
    for (size_t i = 0; i < sizeof none / sizeof none[0]; i++) {
        CHECK_EQ_INT(st_sk_src_index(none[i]), -1);
        CHECK(st_sk_src_name_of(none[i]) == NULL);
    }
    /* Every filter feeds a datagram that can be sent. */
    uint8_t nd = 0;
    const st_dgram_info_t *tab = st_codec_table(&nd);
    for (int f = 0; f < ST_SK_N_SRC; f++) {
        bool used = false;
        for (uint8_t i = 0; i < nd; i++) {
            for (int k = 0; k < ST_DGRAM_MAX_Q && tab[i].q[k] != ST_Q_NONE; k++) {
                if (st_sk_src_index(tab[i].q[k]) == f && tab[i].can_encode) {
                    used = true;
                }
            }
        }
        CHECK(used);
    }

    /* Per subscription: every one but notifications.mob has a filter (a
     * clear of a man overboard counts from any source). The variation (q =
     * NONE) has its own; every course path, of each family and the names too,
     * goes through "course"; the true paths through hdg / cog. */
    size_t n = 0;
    const st_sk_sub_t *s = st_sk_subs(&n);
    int per_f[ST_SK_N_SRC] = {0};
    for (size_t i = 0; i < n; i++) {
        const int f = st_sk_sub_src_index(&s[i]);
        if (s[i].role == ST_SK_ROLE_MOB) {
            CHECK_EQ_INT(f, -1);
            continue;
        }
        CHECK(f >= 0 && f < ST_SK_N_SRC);
        if (f < 0 || f >= ST_SK_N_SRC) {
            continue;
        }
        per_f[f]++;
        if (s[i].course != ST_SK_COURSE_NONE) {
            CHECK_EQ_INT(f, 14);
        } else if (s[i].role == ST_SK_ROLE_VARIATION) {
            CHECK_EQ_INT(f, 13);
        } else if (s[i].role == ST_SK_ROLE_POSITION) {
            CHECK_EQ_INT(f, 11);
        } else if (s[i].role == ST_SK_ROLE_DATETIME) {
            CHECK_EQ_INT(f, 12);
        } else if (s[i].role == ST_SK_ROLE_TRUE_HDG) {
            CHECK_EQ_INT(f, 9);
        } else if (s[i].role == ST_SK_ROLE_TRUE_COG) {
            CHECK_EQ_INT(f, 8);
        } else {
            CHECK_EQ_INT(f, st_sk_src_index(s[i].q));
        }
    }
    CHECK_EQ_INT(per_f[14], ST_SK_N_COURSE_SUBS);
    CHECK_EQ_INT(per_f[13], 1);
    CHECK_EQ_INT(per_f[11], 1);
    CHECK_EQ_INT(per_f[12], 1);
    CHECK_EQ_INT(per_f[9], 2); /* headingMagnetic and headingTrue */
    CHECK_EQ_INT(per_f[8], 2); /* courseOverGroundMagnetic and courseOverGroundTrue */
    CHECK_EQ_INT(st_sk_sub_src_index(NULL), -1);
}

static int src_slot(const char *name)
{
    for (int f = 0; f < ST_SK_N_SRC; f++) {
        if (strcmp(st_sk_src_name_at(f), name) == 0) {
            return f;
        }
    }
    return -1;
}

static void test_src_drop_on_change(void)
{
    const int var = src_slot("variation");
    const int course = src_slot("course");
    CHECK(var >= 0 && course >= 0);
    /* A change drops what is held long, from "" to a source, between two and back to "". */
    CHECK_EQ_INT(st_sk_src_drop_on_change(var, "", "gps.1"), ST_SK_SRC_DROP_VARIATION);
    CHECK_EQ_INT(st_sk_src_drop_on_change(var, "gps.1", "gps.2"), ST_SK_SRC_DROP_VARIATION);
    CHECK_EQ_INT(st_sk_src_drop_on_change(var, "gps.1", ""), ST_SK_SRC_DROP_VARIATION);
    CHECK_EQ_INT(st_sk_src_drop_on_change(course, "", "plotter.1"), ST_SK_SRC_DROP_COURSE);
    CHECK_EQ_INT(st_sk_src_drop_on_change(course, "plotter.1", NULL), ST_SK_SRC_DROP_COURSE);
    /* No change (an unrelated key was saved): keep it. NULL is "". */
    CHECK_EQ_INT(st_sk_src_drop_on_change(var, "gps.1", "gps.1"), ST_SK_SRC_DROP_NONE);
    CHECK_EQ_INT(st_sk_src_drop_on_change(var, "", ""), ST_SK_SRC_DROP_NONE);
    CHECK_EQ_INT(st_sk_src_drop_on_change(course, NULL, ""), ST_SK_SRC_DROP_NONE);
    CHECK_EQ_INT(st_sk_src_drop_on_change(course, "", NULL), ST_SK_SRC_DROP_NONE);
    CHECK_EQ_INT(st_sk_src_drop_on_change(course, "plotter.1", "plotter.1"), ST_SK_SRC_DROP_NONE);
    /* Labels differing only in case are different sources. */
    CHECK_EQ_INT(st_sk_src_drop_on_change(course, "Plotter.1", "plotter.1"), ST_SK_SRC_DROP_COURSE);
    /* The others feed values held stale_ms only: nothing to drop. */
    for (int f = 0; f < ST_SK_N_SRC; f++) {
        if (f != var && f != course) {
            CHECK_EQ_INT(st_sk_src_drop_on_change(f, "a.1", "b.1"), ST_SK_SRC_DROP_NONE);
        }
    }
    CHECK_EQ_INT(st_sk_src_drop_on_change(-1, "a.1", "b.1"), ST_SK_SRC_DROP_NONE);
    CHECK_EQ_INT(st_sk_src_drop_on_change(ST_SK_N_SRC, "a.1", "b.1"), ST_SK_SRC_DROP_NONE);
}

static void test_subs(void)
{
    size_t n = 0;
    const st_sk_sub_t *s = st_sk_subs(&n);
    CHECK_EQ_INT(n, 33);
    CHECK_EQ_INT(n, ST_SK_N_SUBS);
    int direct = 0, hdg = 0, cog = 0, var = 0, pos = 0, dt = 0, course = 0, name = 0, point = 0, mob = 0;
    int per_family[ST_SK_N_COURSE + 1][ST_Q_COUNT] = {{0}};
    for (size_t i = 0; i < n; i++) {
        for (size_t j = i + 1; j < n; j++) {
            CHECK(strcmp(s[i].path, s[j].path) != 0);
        }
        const bool is_course = s[i].role == ST_SK_ROLE_COURSE || s[i].role == ST_SK_ROLE_WP_NAME ||
                               s[i].role == ST_SK_ROLE_WP_POINT;
        CHECK_EQ_INT(s[i].course != ST_SK_COURSE_NONE, is_course);
        CHECK(s[i].course <= ST_SK_N_COURSE);
        if (is_course) {
            static const char *const prefix[] = {"", "navigation.courseRhumbline.", "navigation.courseGreatCircle.",
                                                 "navigation.course."};
            if (s[i].course <= ST_SK_N_COURSE) {
                CHECK(strncmp(s[i].path, prefix[s[i].course], strlen(prefix[s[i].course])) == 0);
                if (s[i].q < ST_Q_COUNT) per_family[s[i].course][s[i].q]++;
            }
        }
        switch (s[i].role) {
        case ST_SK_ROLE_COURSE:
            course++;
            CHECK(s[i].q == ST_Q_CROSS_TRACK_ERROR || s[i].q == ST_Q_WAYPOINT_BEARING_TRUE ||
                  s[i].q == ST_Q_WAYPOINT_BEARING_MAGNETIC || s[i].q == ST_Q_WAYPOINT_DISTANCE);
            if (s[i].course == ST_SK_COURSE_RHUMBLINE) {
                /* the paths the decoder publishes on */
                CHECK(strcmp(s[i].path, st_sk_path_of(s[i].q)) == 0);
            }
            break;
        case ST_SK_ROLE_WP_NAME: {
            name++;
            CHECK_EQ_INT(s[i].q, ST_Q_WAYPOINT_NAME);
            const size_t len = strlen(s[i].path);
            CHECK((len > 13 && strcmp(s[i].path + len - 13, ".nextPoint.ID") == 0) ||
                  (len > 15 && strcmp(s[i].path + len - 15, ".nextPoint.name") == 0));
            break;
        }
        case ST_SK_ROLE_WP_POINT:
            point++;
            CHECK_EQ_INT(s[i].q, ST_Q_WAYPOINT_NAME);
            CHECK_EQ_INT(s[i].course, ST_SK_COURSE_CALC);
            CHECK(strcmp(s[i].path, "navigation.course.nextPoint") == 0);
            break;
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
        case ST_SK_ROLE_MOB:
            mob++;
            CHECK_EQ_INT(s[i].q, ST_Q_NONE);
            CHECK(strcmp(s[i].path, st_sk_alarm_path(ST_SK_AL_MOB)) == 0);
            CHECK_EQ_INT(st_sk_sub_src_index(&s[i]), -1); /* no source filter */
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
    CHECK_EQ_INT(mob, 1);
    CHECK_EQ_INT(course, 12);
    CHECK_EQ_INT(name, 3);
    CHECK_EQ_INT(point, 1);
    /* every family has each number of 85 once */
    for (int f = 1; f <= ST_SK_N_COURSE; f++) {
        CHECK_EQ_INT(per_family[f][ST_Q_CROSS_TRACK_ERROR], 1);
        CHECK_EQ_INT(per_family[f][ST_Q_WAYPOINT_BEARING_TRUE], 1);
        CHECK_EQ_INT(per_family[f][ST_Q_WAYPOINT_BEARING_MAGNETIC], 1);
        CHECK_EQ_INT(per_family[f][ST_Q_WAYPOINT_DISTANCE], 1);
        CHECK(per_family[f][ST_Q_WAYPOINT_NAME] >= 1);
    }
    CHECK(strcmp(st_sk_path_of(ST_Q_WAYPOINT_NAME), "navigation.courseRhumbline.nextPoint.ID") == 0);

    /* The name paths skip the timestamp age check; every other role has it. */
    for (size_t i = 0; i < n; i++) {
        CHECK_EQ_INT(st_sk_age_checked(s[i].role), s[i].role != ST_SK_ROLE_WP_NAME &&
                                                       s[i].role != ST_SK_ROLE_WP_POINT && s[i].role != ST_SK_ROLE_MOB);
    }
    CHECK(!st_sk_age_checked(ST_SK_ROLE_WP_NAME) && !st_sk_age_checked(ST_SK_ROLE_WP_POINT) &&
          !st_sk_age_checked(ST_SK_ROLE_MOB));
    CHECK(st_sk_age_checked(ST_SK_ROLE_COURSE) && st_sk_age_checked(ST_SK_ROLE_DIRECT) &&
          st_sk_age_checked(ST_SK_ROLE_VARIATION));

    /* Age states: one per row, one per course family; the course rows come last. */
    CHECK_EQ_INT(course + name + point, ST_SK_N_COURSE_SUBS);
    CHECK_EQ_INT(ST_SK_N_AGE, 17 + 3);
    for (size_t i = 0; i < n; i++) {
        const size_t a = st_sk_age_index(&s[i]);
        CHECK(a < ST_SK_N_AGE);
        if (s[i].course == ST_SK_COURSE_NONE) {
            CHECK_EQ_INT(a, i);
            CHECK(i < ST_SK_N_SUBS - ST_SK_N_COURSE_SUBS);
        } else {
            CHECK_EQ_INT(a, ST_SK_N_SUBS - ST_SK_N_COURSE_SUBS + s[i].course - 1);
        }
    }
}

/* ---- waypoint names and the course family ---- */

static void test_parse_text(void)
{
    char b[ST_SK_WP_NAME_MAX + 1];
    CHECK(st_sk_parse_text("\"WP1\"", b, sizeof b) && strcmp(b, "WP1") == 0);
    CHECK(st_sk_parse_text(" \"Route 1 - WP 12\" ", b, sizeof b) && strcmp(b, "Route 1 - WP 12") == 0);
    CHECK(st_sk_parse_text("\"\"", b, sizeof b) && strcmp(b, "") == 0);
    CHECK(st_sk_parse_text("12", b, sizeof b) && strcmp(b, "12") == 0); /* a numeric ID */
    CHECK(st_sk_parse_text("007", b, sizeof b) && strcmp(b, "007") == 0);
    /* escapes: \" \\ \/ as themselves, white space as a space, \u to UTF-8 */
    CHECK(st_sk_parse_text("\"a\\\"b\\\\c\\/d\"", b, sizeof b) && strcmp(b, "a\"b\\c/d") == 0);
    CHECK(st_sk_parse_text("\"a\\tb\\nc\"", b, sizeof b) && strcmp(b, "a b c") == 0);
    /* \u control characters: the same as the short escapes; NUL refused (below) */
    CHECK(st_sk_parse_text("\"a\\u0009b\\u000Ac\\u0001d\\u001fe\"", b, sizeof b) && strcmp(b, "a b c d e") == 0);
    CHECK(st_sk_parse_text("\"pl\\u00e4tz\\u0041\"", b, sizeof b) && strcmp(b, "pl\xC3\xA4tzA") == 0);
    CHECK(st_sk_parse_text("\"\\u20AC\"", b, sizeof b) && strcmp(b, "\xE2\x82\xAC") == 0);
    /* raw UTF-8 is kept */
    CHECK(st_sk_parse_text("\"\xC3\xA4\"", b, sizeof b) && strcmp(b, "\xC3\xA4") == 0);
    /* longer than the buffer: the end is kept, never half a character */
    CHECK(st_sk_parse_text("\"0123456789abcdefWXYZ\"", b, sizeof b) && strcmp(b, "456789abcdefWXYZ") == 0);
    CHECK(st_sk_parse_text("\"0123\xC3\xA4" "56789abcdefWXYZ\"", b, sizeof b) && strcmp(b, "56789abcdefWXYZ") == 0);
    CHECK(st_sk_parse_text("123456789012345678901", b, sizeof b) && strcmp(b, "6789012345678901") == 0);
    {
        char small[3];
        CHECK(st_sk_parse_text("\"WP12\"", small, sizeof small) && strcmp(small, "12") == 0);
    }
    {
        static const char *const bad[] = {
            "", " ", "\"", "\"abc", "abc", "1.5", "-1", "1e3", "true", "{}", "[\"a\"]", "\"a\" x", "\"a\"\"b\"",
            "\"a\\q\"", "\"a\\u00\"", "\"a\\u00g1\"", "\"\\u0000\"", "\"a\\u0000b\"", "\"a\x01\"", "\"a\\\"",
        };
        for (size_t i = 0; i < sizeof bad / sizeof bad[0]; i++) {
            strcpy(b, "x");
            if (st_sk_parse_text(bad[i], b, sizeof b) || b[0] != '\0') {
                printf("  accepted: %s\n", bad[i]);
                CHECK(0);
            }
        }
    }
    /* surrogates: a pair is one 4-byte character, an unpaired one U+FFFD */
    CHECK(st_sk_parse_text("\"W\\ud83d\\ude00\"", b, sizeof b) && strcmp(b, "W\xF0\x9F\x98\x80") == 0);
    CHECK(st_sk_parse_text("\"\\uD83D\\uDE00\\ud800\"", b, sizeof b) && strcmp(b, "\xF0\x9F\x98\x80\xEF\xBF\xBD") == 0);
    CHECK(st_sk_parse_text("\"\\ud83dA\"", b, sizeof b) && strcmp(b, "\xEF\xBF\xBD" "A") == 0);
    CHECK(st_sk_parse_text("\"\\ude00\"", b, sizeof b) && strcmp(b, "\xEF\xBF\xBD") == 0);
    CHECK(st_sk_parse_text("\"\\ud83d\\u0041\"", b, sizeof b) && strcmp(b, "\xEF\xBF\xBD" "A") == 0);
    CHECK(!st_sk_parse_text("\"\\ud83d\\ude0\"", b, sizeof b)); /* bad hex after a high surrogate */
    {
        /* so a non-BMP character is one substitute in 82 */
        char c4[5];
        CHECK(st_sk_parse_text("\"WP\\ud83d\\ude001\"", b, sizeof b));
        CHECK(st_codec_name4(b, c4) && strcmp(c4, "WP_1") == 0);
        /* and a cut keeps it whole or drops it */
        CHECK(st_sk_parse_text("\"0123456789abcd\\ud83d\\ude00XY\"", b, sizeof b) &&
              strcmp(b, "456789abcd\xF0\x9F\x98\x80XY") == 0);
        CHECK(st_sk_parse_text("\"0123456789abcde\\ud83d\\ude00XY\"", b, sizeof b) &&
              strcmp(b, "56789abcde\xF0\x9F\x98\x80XY") == 0);
        CHECK(st_sk_parse_text("\"a\\ud83d\\ude000123456789abc\"", b, sizeof b) &&
              strcmp(b, "0123456789abc") == 0); /* the cut fell inside it: dropped */
    }
    CHECK(!st_sk_parse_text(NULL, b, sizeof b));
    CHECK(!st_sk_parse_text("\"a\"", NULL, 10));
    CHECK(!st_sk_parse_text("\"a\"", b, 1));
    /* a failure clears even a buffer too small to parse into */
    {
        char one[1] = {'x'};
        CHECK(!st_sk_parse_text("\"a\"", one, sizeof one) && one[0] == '\0');
        one[0] = 'x';
        CHECK(!st_sk_parse_text(NULL, one, sizeof one) && one[0] == '\0');
        one[0] = 'x';
        CHECK(!st_sk_parse_point_name("{\"name\":\"a\"}", one, sizeof one) && one[0] == '\0');
        one[0] = 'x';
        CHECK(!st_sk_parse_point_name(NULL, one, sizeof one) && one[0] == '\0');
    }
    /* trailing spaces are dropped before the end is kept */
    {
        char c4[5];
        uint32_t i1 = 0, i2 = 0;
        CHECK(st_sk_parse_text("\"WP01                \"", b, sizeof b) && strcmp(b, "WP01") == 0);
        CHECK(st_codec_name4(b, c4) && strcmp(c4, "WP01") == 0);
        CHECK(st_sk_parse_text("\"WP01\\t\\n \\u0009\"", b, sizeof b) && strcmp(b, "WP01") == 0);
        CHECK(st_sk_parse_text("\"0123456789abcdefWX  YZ   \"", b, sizeof b) && strcmp(b, "6789abcdefWX  YZ") == 0);
        CHECK(st_sk_parse_text("\"   \"", b, sizeof b) && b[0] == '\0'); /* only spaces: empty */
        CHECK(st_sk_parse_text("\" WP\"", b, sizeof b) && strcmp(b, " WP") == 0); /* leading ones stay */
        /* the identity is of the full text, spaces included */
        CHECK(st_sk_parse_text_id("\"WP01\"", b, sizeof b, &i1) && st_sk_parse_text_id("\"WP01 \"", b, sizeof b, &i2));
        CHECK(i1 != 0 && i2 != 0 && i1 != i2);
        CHECK(st_sk_parse_text_id("\"   \"", b, sizeof b, &i1) && i1 == 0);
    }
}

static void test_parse_point_name(void)
{
    char b[ST_SK_WP_NAME_MAX + 1];
    CHECK(st_sk_parse_point_name("{\"type\":\"RoutePoint\",\"position\":{\"latitude\":52.1,\"longitude\":4.2},"
                                 "\"href\":\"/resources/routes/x\",\"name\":\"WP 7\"}",
                                 b, sizeof b) &&
          strcmp(b, "WP 7") == 0);
    CHECK(st_sk_parse_point_name(" { \"name\" : \"A\" } ", b, sizeof b) && strcmp(b, "A") == 0);
    /* no name, a null one or an empty object: true, "" */
    strcpy(b, "x");
    CHECK(st_sk_parse_point_name("{\"type\":\"Location\",\"position\":{\"latitude\":1,\"longitude\":2}}", b, sizeof b) &&
          b[0] == '\0');
    strcpy(b, "x");
    CHECK(st_sk_parse_point_name("{\"name\":null}", b, sizeof b) && b[0] == '\0');
    strcpy(b, "x");
    CHECK(st_sk_parse_point_name("{}", b, sizeof b) && b[0] == '\0');
    /* an escaped member name matches; a longer name keeps its end */
    CHECK(st_sk_parse_point_name("{\"n\\u0061me\":\"B\"}", b, sizeof b) && strcmp(b, "B") == 0);
    /* a control character in a member name must be escaped (RFC 8259) */
    CHECK(!st_sk_parse_point_name("{\"a\tb\":1,\"name\":\"WP1\"}", b, sizeof b) && b[0] == '\0');
    CHECK(!st_sk_parse_point_name("{\"name\":\"WP1\",\"x\ny\":1}", b, sizeof b) && b[0] == '\0');
    CHECK(!st_sk_parse_point_name("{\"\x01\":1,\"name\":\"WP1\"}", b, sizeof b) && b[0] == '\0');
    CHECK(!st_sk_parse_position("{\"lat\titude\":1,\"longitude\":2}", &(double){0}, &(double){0}));
    CHECK(st_sk_parse_point_name("{\"a\\tb\":1,\"name\":\"WP1\"}", b, sizeof b) && strcmp(b, "WP1") == 0);
    CHECK(st_sk_parse_point_name("{\"a\\u0001b\":1,\"name\":\"WP1\"}", b, sizeof b) && strcmp(b, "WP1") == 0);
    CHECK(st_sk_parse_point_name("{\"name\":\"0123456789abcdefWXYZ\"}", b, sizeof b) && strcmp(b, "456789abcdefWXYZ") == 0);
    {
        static const char *const bad[] = {
            "", "null", "\"WP\"", "[]", "{", "{\"name\":}", "{\"name\":true}", "{\"name\":{\"a\":1}}",
            "{\"name\":\"a\",\"name\":\"b\"}", "{\"name\":\"a\"} x", "{\"name\":\"a\",}", "{\"name\":1.5}",
            /* invalid JSON in a member that is otherwise ignored */
            "{\"name\":\"WP1\",\"extra\":oops}", "{\"name\":\"WP1\",\"extra\":tru}", "{\"name\":\"WP1\",\"extra\":nul}",
            "{\"name\":\"WP1\",\"extra\":01}", "{\"name\":\"WP1\",\"extra\":1.}", "{\"name\":\"WP1\",\"extra\":-}",
            "{\"name\":\"WP1\",\"extra\":1e}", "{\"name\":\"WP1\",\"extra\":+1}", "{\"name\":\"WP1\",\"extra\":.5}",
            "{\"name\":\"WP1\",\"extra\":\"a\\q\"}", "{\"name\":\"WP1\",\"extra\":\"\\u12\"}",
            "{\"name\":\"WP1\",\"extra\":\"a\x01\"}", "{\"name\":\"WP1\",\"extra\":[1,]}", "{\"name\":\"WP1\",\"extra\":[1 2]}",
            "{\"name\":\"WP1\",\"extra\":{\"a\"}}", "{\"name\":\"WP1\",\"extra\":{\"a\":}}", "{\"name\":\"WP1\",\"extra\":{1:2}}",
            "{\"name\":\"WP1\",\"extra\":{\"a\":1,}}", "{\"name\":\"WP1\",\"extra\":[}", "{\"name\":\"WP1\",\"extra\":{]}",
            "{\"name\":\"WP1\",\"extra\":[[[[[[[[1]]]]]]]]}", /* deeper than 8 */
            "{\"name\":\"WP1\",\"position\":{\"latitude\":1,\"longitude\":2,\"x\":bad}}",
        };
        for (size_t i = 0; i < sizeof bad / sizeof bad[0]; i++) {
            strcpy(b, "x");
            if (st_sk_parse_point_name(bad[i], b, sizeof b) || b[0] != '\0') {
                printf("  accepted: %s\n", bad[i]);
                CHECK(0);
            }
        }
    }
    CHECK(!st_sk_parse_point_name(NULL, b, sizeof b));
    /* valid extra members of every kind, nested too, are still ignored */
    CHECK(st_sk_parse_point_name("{\"a\":true,\"b\":false,\"c\":null,\"d\":-0.5e+3,\"e\":0,\"f\":12E-2,"
                                 "\"g\":\"x\\\"y\\u00e4\\n\",\"h\":[],\"i\":{},\"j\":[1,{\"k\":[true,null]}, \"s\" ],"
                                 "\"name\":\"WP1\", \"l\" : { \"m\" : [ [ [ [ [ [ 1 ] ] ] ] ] ] } }", /* 8 deep */
                                 b, sizeof b) &&
          strcmp(b, "WP1") == 0);
    /* position parsing still rejects the empty object */
    {
        double la, lo;
        CHECK(!st_sk_parse_position("{}", &la, &lo));
        CHECK(!st_sk_parse_position(" { } ", &la, &lo));
        /* the nextPoint depth limit is not one for navigation.position: a
         * deeply nested member it ignores is skipped as before */
        la = lo = 0;
        CHECK(st_sk_parse_position("{\"latitude\":52.5,\"longitude\":4.9,\"extra\":[[[[[[[[0]]]]]]]]}", &la, &lo) &&
              la == 52.5 && lo == 4.9);
        CHECK(st_sk_parse_position("{\"extra\":[[[[[[[[[[[[[[[[[[[[{\"a\":[0]}]]]]]]]]]]]]]]]]]]]],\"latitude\":1,"
                                   "\"longitude\":2}",
                                   &la, &lo) &&
              la == 1 && lo == 2);
        CHECK(!st_sk_parse_position("{\"latitude\":1,\"longitude\":2,\"extra\":[[[0]]}", &la, &lo)); /* unbalanced */
    }
}

static size_t sub_index(const char *path)
{
    size_t n = 0;
    const st_sk_sub_t *s = st_sk_subs(&n);
    for (size_t i = 0; i < n; i++) {
        if (strcmp(s[i].path, path) == 0) {
            return i;
        }
    }
    CHECK(false);
    return 0;
}

/* st_sk_wp_classify without timestamps, all at one moment (the paths of the
 * current transition count as reporting). */
#define WP_HOLD_MS 5000
static st_sk_wp_class_t wpc(st_sk_wp_t *w, size_t i, uint32_t id)
{
    return st_sk_wp_classify(w, i, id, NULL, 0, WP_HOLD_MS);
}

static void test_wp_identity(void)
{
    char b[ST_SK_WP_NAME_MAX + 1];
    uint32_t a = 0, a2 = 0, z = 0;
    static st_sk_wp_t w;
    memset(&w, 0, sizeof w);
    const size_t gc = sub_index("navigation.courseGreatCircle.nextPoint.name"); /* the family's only name path */

    /* names: the identity is of the full text */
    CHECK(st_sk_parse_text_id("\"WP1\"", b, sizeof b, &a) && a != 0);
    CHECK(st_sk_parse_text_id("\"WP1\"", b, sizeof b, &a2) && a2 == a);
    CHECK(st_sk_parse_text_id("\"WP2\"", b, sizeof b, &z) && z != a);
    CHECK(st_sk_parse_text_id("12", b, sizeof b, &z) && z != 0);
    /* two long names with the same last 16 bytes: same text kept, different identity */
    CHECK(st_sk_parse_text_id("\"Harbour A 0123456789abcdef\"", b, sizeof b, &a));
    CHECK(strcmp(b, "0123456789abcdef") == 0);
    CHECK(st_sk_parse_text_id("\"Harbour B 0123456789abcdef\"", b, sizeof b, &a2));
    CHECK(strcmp(b, "0123456789abcdef") == 0);
    CHECK(a != 0 && a2 != 0 && a != a2);
    /* empty or failed: 0 */
    z = 5;
    CHECK(st_sk_parse_text_id("\"\"", b, sizeof b, &z) && z == 0);
    z = 5;
    CHECK(!st_sk_parse_text_id("\"a", b, sizeof b, &z) && z == 0);

    /* a position token longer than the parser's stack buffer keeps its identity */
    {
        uint32_t s1 = 0, l1 = 0, l2 = 0;
        CHECK(st_sk_parse_point_id("{\"position\":{\"latitude\":52.1,\"longitude\":4.2}}", b, sizeof b, &s1) && s1 != 0);
        CHECK(st_sk_parse_point_id("{\"position\":{\"latitude\":52.1000000000000000000000000000000000000000000000000000000000,"
                                   "\"longitude\":4.20000000000000000000000000000000000000000000000000000000000000000}}",
                                   b, sizeof b, &l1) &&
              l1 == s1);
        CHECK(st_sk_parse_point_id("{\"position\":{\"latitude\":53.1000000000000000000000000000000000000000000000000000000000,"
                                   "\"longitude\":4.20000000000000000000000000000000000000000000000000000000000000000}}",
                                   b, sizeof b, &l2) &&
              l2 != 0 && l2 != l1);
    }
    /* nextPoint: a name alone has the name's identity */
    CHECK(st_sk_parse_point_id("{\"name\":\"WP1\"}", b, sizeof b, &z) && strcmp(b, "WP1") == 0);
    CHECK(st_sk_parse_text_id("\"WP1\"", b, sizeof b, &a) && z == a);
    /* a named point with a position: the same name elsewhere is another destination */
    {
        uint32_t p1 = 0, p1b = 0, p2 = 0, h1 = 0, h2 = 0, h1b = 0, hn = 0;
        CHECK(st_sk_parse_point_id("{\"name\":\"WP1\",\"position\":{\"latitude\":1,\"longitude\":2}}", b, sizeof b,
                                   &p1) &&
              strcmp(b, "WP1") == 0 && p1 != 0 && p1 != a);
        CHECK(st_sk_parse_point_id("{\"position\":{\"longitude\":2,\"latitude\":1},\"name\":\"WP1\"}", b, sizeof b,
                                   &p1b) &&
              p1b == p1); /* a repeat, members in another order */
        CHECK(st_sk_parse_point_id("{\"name\":\"WP1\",\"position\":{\"latitude\":1,\"longitude\":3}}", b, sizeof b,
                                   &p2) &&
              strcmp(b, "WP1") == 0 && p2 != 0 && p2 != p1);
        /* the same position unnamed: not the named point */
        CHECK(st_sk_parse_point_id("{\"position\":{\"latitude\":1,\"longitude\":2}}", b, sizeof b, &z) && z != p1);
        /* an href is part of it too; a non-text href is ignored */
        CHECK(st_sk_parse_point_id("{\"href\":\"/resources/waypoints/aa\",\"name\":\"WP1\",\"position\":{\"latitude\":1,"
                                   "\"longitude\":2}}",
                                   b, sizeof b, &h1) &&
              strcmp(b, "WP1") == 0 && h1 != 0 && h1 != p1);
        CHECK(st_sk_parse_point_id("{\"href\":\"/resources/waypoints/bb\",\"name\":\"WP1\",\"position\":{\"latitude\":1,"
                                   "\"longitude\":2}}",
                                   b, sizeof b, &h2) &&
              h2 != 0 && h2 != h1);
        CHECK(st_sk_parse_point_id("{\"name\":\"WP1\",\"href\":\"/resources/waypoints/aa\",\"position\":{\"latitude\":1,"
                                   "\"longitude\":2}}",
                                   b, sizeof b, &h1b) &&
              h1b == h1);
        CHECK(st_sk_parse_point_id("{\"href\":null,\"name\":\"WP1\",\"position\":{\"latitude\":1,\"longitude\":2}}", b,
                                   sizeof b, &hn) &&
              hn == p1);
        /* a numeric href is no resource link: ignored */
        CHECK(st_sk_parse_point_id("{\"name\":\"WP1\",\"href\":12}", b, sizeof b, &z) && z == a);
        CHECK(st_sk_parse_point_id("{\"href\": 12,\"name\":\"WP1\",\"position\":{\"latitude\":1,\"longitude\":2}}", b,
                                   sizeof b, &z) &&
              z == p1);
        CHECK(st_sk_parse_point_id("{\"href\": \"/resources/waypoints/aa\",\"name\":\"WP1\","
                                   "\"position\":{\"latitude\":1,\"longitude\":2}}",
                                   b, sizeof b, &z) &&
              z == h1); /* a string after white space still counts */
        /* an href alone identifies the destination */
        CHECK(st_sk_parse_point_id("{\"href\":\"/resources/waypoints/aa\"}", b, sizeof b, &z) && b[0] == '\0' && z != 0);
    }
    CHECK(st_sk_parse_point_id("{\"type\":\"Location\",\"position\":{\"latitude\":52.1,\"longitude\":4.2}}", b, sizeof b,
                               &a) &&
          b[0] == '\0' && a != 0);
    CHECK(st_sk_parse_point_id("{\"position\":{\"longitude\":4.2,\"latitude\":52.1},\"type\":\"Location\"}", b, sizeof b,
                               &a2) &&
          a2 == a); /* the same point again */
    CHECK(st_sk_parse_point_id("{\"type\":\"Location\",\"position\":{\"latitude\":52.2,\"longitude\":4.2}}", b, sizeof b,
                               &a2) &&
          a2 != 0 && a2 != a); /* another unnamed point */
    CHECK(st_sk_parse_point_id("{\"type\":\"Location\"}", b, sizeof b, &z) && z == 0); /* nothing to tell it by */
    {
        /* -0 and 0 are the same place */
        uint32_t p0 = 0, n0 = 0;
        CHECK(st_sk_parse_point_id("{\"position\":{\"latitude\":0,\"longitude\":0}}", b, sizeof b, &p0) && p0 != 0);
        CHECK(st_sk_parse_point_id("{\"position\":{\"latitude\":-0.0,\"longitude\":-0}}", b, sizeof b, &n0) &&
              n0 == p0);
    }
    CHECK(st_sk_parse_point_id("{\"name\":null,\"position\":{\"latitude\":52.1,\"longitude\":4.2}}", b, sizeof b, &z) &&
          z == a);
    z = 5;
    CHECK(!st_sk_parse_point_id("[1]", b, sizeof b, &z) && z == 0);
    CHECK(st_sk_parse_point_id("{}", b, sizeof b, NULL));

    /* newness, one name path */
    CHECK(wpc(&w, gc, a) == ST_SK_WP_CURRENT); /* the first: the numbers stay */
    CHECK(w.id[gc] == a);
    CHECK(wpc(&w, gc, a) == ST_SK_WP_CURRENT); /* a repeat */
    CHECK(wpc(&w, gc, a2) == ST_SK_WP_NEW); /* another destination: clear the numbers */
    CHECK(wpc(&w, gc, 0) == ST_SK_WP_CURRENT); /* unknown (cleared name): not remembered */
    CHECK(w.id[gc] == a2);
    CHECK(wpc(&w, gc, a) == ST_SK_WP_NEW);
    CHECK(wpc(NULL, gc, a) == ST_SK_WP_CURRENT);
    CHECK(wpc(&w, ST_SK_N_SUBS, a) == ST_SK_WP_CURRENT);
}

/* Several name paths in one course family. */
static void test_wp_new_across_paths(void)
{
    const size_t x = sub_index("navigation.courseRhumbline.nextPoint.ID");
    const size_t y = sub_index("navigation.courseRhumbline.nextPoint.name");
    const size_t gc = sub_index("navigation.courseGreatCircle.nextPoint.name");
    const uint32_t A = 0x1111, B = 0x2222, A_obj = 0x3333, B_obj = 0x4444; /* *_obj: hashed differently */
    static st_sk_wp_t w;
    memset(&w, 0, sizeof w);

    /* X established A; Y's first word names B: new (the held numbers are A's) */
    CHECK(wpc(&w, x, A) == ST_SK_WP_CURRENT);
    CHECK(wpc(&w, y, B) == ST_SK_WP_NEW);
    /* X catches up with B: Y saw the change already, no second clear */
    CHECK(wpc(&w, x, B) == ST_SK_WP_CURRENT);
    /* both steadily report B */
    for (int i = 0; i < 5; i++) {
        CHECK(wpc(&w, x, B) == ST_SK_WP_CURRENT);
        CHECK(wpc(&w, y, B) == ST_SK_WP_CURRENT);
    }

    /* Y's first word agrees with X: not new */
    memset(&w, 0, sizeof w);
    CHECK(wpc(&w, x, A) == ST_SK_WP_CURRENT);
    CHECK(wpc(&w, y, A) == ST_SK_WP_CURRENT);
    /* a change seen first on Y, then on X: one clear */
    CHECK(wpc(&w, y, B) == ST_SK_WP_NEW);
    CHECK(wpc(&w, x, B) == ST_SK_WP_CURRENT);

    /* the same waypoint hashed differently on two paths: one conservative
     * clear when the second path starts, then steady (no flip-flop): the
     * path that reported the change last is used, the other one ignored */
    memset(&w, 0, sizeof w);
    CHECK(wpc(&w, x, A) == ST_SK_WP_CURRENT);
    CHECK(wpc(&w, y, A_obj) == ST_SK_WP_NEW);
    for (int i = 0; i < 5; i++) {
        CHECK(wpc(&w, x, A) == ST_SK_WP_STALE);
        CHECK(wpc(&w, y, A_obj) == ST_SK_WP_CURRENT);
    }
    /* a change: at most one clear per path */
    CHECK(wpc(&w, x, B) == ST_SK_WP_NEW);
    CHECK(wpc(&w, y, B_obj) == ST_SK_WP_NEW);
    CHECK(wpc(&w, x, B) == ST_SK_WP_STALE);
    CHECK(wpc(&w, y, B_obj) == ST_SK_WP_CURRENT);

    /* a cleared name (0) on one path does not make the other's next word new */
    memset(&w, 0, sizeof w);
    CHECK(wpc(&w, x, A) == ST_SK_WP_CURRENT);
    CHECK(wpc(&w, y, 0) == ST_SK_WP_CURRENT);
    CHECK(w.id[y] == 0);
    CHECK(wpc(&w, x, A) == ST_SK_WP_CURRENT);

    /* another family's name path is not a peer */
    memset(&w, 0, sizeof w);
    CHECK(wpc(&w, x, A) == ST_SK_WP_CURRENT);
    CHECK(wpc(&w, gc, B) == ST_SK_WP_CURRENT);

    /* A -> B -> A on one path while the other stays at A: the peer's A is
     * from before the change to B, so the return to A clears B's numbers */
    memset(&w, 0, sizeof w);
    CHECK(wpc(&w, x, A) == ST_SK_WP_CURRENT);
    CHECK(wpc(&w, y, A) == ST_SK_WP_CURRENT);
    CHECK(wpc(&w, x, B) == ST_SK_WP_NEW);   /* clears A's numbers */
    CHECK(wpc(&w, y, A) == ST_SK_WP_STALE); /* Y lags: no clear, and its name is not used */
    CHECK(w.id_gen[y] != w.gen[ST_SK_COURSE_RHUMBLINE - 1]); /* and it stays old */
    CHECK(wpc(&w, x, A) == ST_SK_WP_NEW);     /* B's numbers are held: clear */
    CHECK(wpc(&w, y, A) == ST_SK_WP_CURRENT); /* A is the destination again: Y joins */
    CHECK(wpc(&w, x, A) == ST_SK_WP_CURRENT);
    CHECK(wpc(&w, y, A) == ST_SK_WP_CURRENT);

    /* the same, the other path catching up in between */
    memset(&w, 0, sizeof w);
    CHECK(wpc(&w, x, A) == ST_SK_WP_CURRENT);
    CHECK(wpc(&w, y, A) == ST_SK_WP_CURRENT);
    CHECK(wpc(&w, x, B) == ST_SK_WP_NEW);
    CHECK(wpc(&w, y, B) == ST_SK_WP_CURRENT); /* caught up: no second clear */
    CHECK(wpc(&w, x, A) == ST_SK_WP_NEW);
    CHECK(wpc(&w, y, A) == ST_SK_WP_CURRENT); /* caught up again */

    /* a peer catching up to an id it reported two transitions ago is new */
    memset(&w, 0, sizeof w);
    CHECK(wpc(&w, x, A) == ST_SK_WP_CURRENT);
    CHECK(wpc(&w, y, A) == ST_SK_WP_CURRENT);
    CHECK(wpc(&w, x, B) == ST_SK_WP_NEW);
    CHECK(wpc(&w, x, A) == ST_SK_WP_NEW); /* X: A, current transition */
    CHECK(wpc(&w, y, B) == ST_SK_WP_NEW); /* Y: B, which X left: new */
    CHECK(wpc(&w, x, B) == ST_SK_WP_CURRENT); /* X agrees now with Y's current B */

    /* Y's first word, after X already changed: counts only X's current id */
    memset(&w, 0, sizeof w);
    CHECK(wpc(&w, x, A) == ST_SK_WP_CURRENT);
    CHECK(wpc(&w, x, B) == ST_SK_WP_NEW);
    CHECK(wpc(&w, y, B) == ST_SK_WP_CURRENT);
    memset(&w, 0, sizeof w);
    CHECK(wpc(&w, x, A) == ST_SK_WP_CURRENT);
    CHECK(wpc(&w, x, B) == ST_SK_WP_NEW);
    CHECK(wpc(&w, y, A) == ST_SK_WP_NEW); /* A is the old leg */

    /* not a name path */
    memset(&w, 0, sizeof w);
    CHECK(wpc(&w, sub_index("navigation.courseRhumbline.crossTrackError"), A) == ST_SK_WP_CURRENT);
    CHECK(wpc(&w, sub_index("navigation.headingTrue"), A) == ST_SK_WP_CURRENT);
}

/* A name path that lags behind a change on its peer. */
static void test_wp_lagging_path(void)
{
    const size_t x = sub_index("navigation.courseRhumbline.nextPoint.ID");
    const size_t y = sub_index("navigation.courseRhumbline.nextPoint.name");
    const uint32_t A = 0x1111, B = 0x2222;
    static st_sk_wp_t w;

    /* X=A,Y=A; X->B: Y's repeats of A are stale while X keeps reporting */
    memset(&w, 0, sizeof w);
    CHECK(st_sk_wp_classify(&w, x, A, NULL, 0, WP_HOLD_MS) == ST_SK_WP_CURRENT);
    CHECK(st_sk_wp_classify(&w, y, A, NULL, 0, WP_HOLD_MS) == ST_SK_WP_CURRENT);
    CHECK(st_sk_wp_classify(&w, x, B, NULL, 1000, WP_HOLD_MS) == ST_SK_WP_NEW);
    CHECK(st_sk_wp_classify(&w, y, A, NULL, 1100, WP_HOLD_MS) == ST_SK_WP_STALE);
    CHECK(st_sk_wp_classify(&w, x, B, NULL, 2000, WP_HOLD_MS) == ST_SK_WP_CURRENT);
    /* a cleared name on the lagging path does not clear B's either */
    CHECK(st_sk_wp_classify(&w, y, 0, NULL, 2100, WP_HOLD_MS) == ST_SK_WP_STALE);
    CHECK(w.id[y] == A);
    CHECK(st_sk_wp_classify(&w, y, A, NULL, 2000 + WP_HOLD_MS, WP_HOLD_MS) == ST_SK_WP_STALE); /* exactly hold */
    /* Y catches up to B: accepted, no second clear */
    CHECK(st_sk_wp_classify(&w, y, B, NULL, 7100, WP_HOLD_MS) == ST_SK_WP_CURRENT);
    CHECK(st_sk_wp_classify(&w, y, B, NULL, 7200, WP_HOLD_MS) == ST_SK_WP_CURRENT);
    CHECK(st_sk_wp_classify(&w, y, 0, NULL, 7300, WP_HOLD_MS) == ST_SK_WP_CURRENT); /* a real clear */

    /* X->B, then X goes silent while Y keeps saying A: after hold_ms Y is all
     * that is left, and A is another destination than B */
    memset(&w, 0, sizeof w);
    CHECK(st_sk_wp_classify(&w, x, A, NULL, 0, WP_HOLD_MS) == ST_SK_WP_CURRENT);
    CHECK(st_sk_wp_classify(&w, y, A, NULL, 0, WP_HOLD_MS) == ST_SK_WP_CURRENT);
    CHECK(st_sk_wp_classify(&w, x, B, NULL, 1000, WP_HOLD_MS) == ST_SK_WP_NEW);
    CHECK(st_sk_wp_classify(&w, y, A, NULL, 1000 + WP_HOLD_MS, WP_HOLD_MS) == ST_SK_WP_STALE);
    CHECK(st_sk_wp_classify(&w, y, A, NULL, 1001 + WP_HOLD_MS, WP_HOLD_MS) == ST_SK_WP_NEW);
    CHECK(st_sk_wp_classify(&w, y, A, NULL, 1002 + WP_HOLD_MS, WP_HOLD_MS) == ST_SK_WP_CURRENT);
    /* X comes back with B: B is not the current destination any more */
    CHECK(st_sk_wp_classify(&w, x, B, NULL, 1003 + WP_HOLD_MS, WP_HOLD_MS) == ST_SK_WP_STALE);
}

/* Course numbers of the previous leg after a change of destination. */
static void test_wp_course_fresh(void)
{
    const size_t x = sub_index("navigation.courseRhumbline.nextPoint.ID");
    const size_t gc = sub_index("navigation.courseGreatCircle.nextPoint.name");
    const st_sk_course_t rl = ST_SK_COURSE_RHUMBLINE;
    static st_sk_wp_t w;
    memset(&w, 0, sizeof w);

    /* no change yet: anything goes */
    CHECK(st_sk_wp_course_fresh(&w, rl, "2026-06-01T10:00:00.000Z", 0, WP_HOLD_MS));
    CHECK(st_sk_wp_course_fresh(NULL, rl, "2026-06-01T10:00:00.000Z", 0, WP_HOLD_MS));
    /* the first destination is no change */
    CHECK(st_sk_wp_classify(&w, x, 0x1111, "2026-06-01T10:00:05.000Z", 0, WP_HOLD_MS) == ST_SK_WP_CURRENT);
    CHECK(st_sk_wp_course_fresh(&w, rl, "2026-06-01T10:00:00.000Z", 0, WP_HOLD_MS));
    /* a change at 10:00:10 */
    CHECK(st_sk_wp_classify(&w, x, 0x2222, "2026-06-01T10:00:10.000Z", 1000, WP_HOLD_MS) == ST_SK_WP_NEW);
    CHECK(!st_sk_wp_course_fresh(&w, rl, "2026-06-01T10:00:09.999Z", 1100, WP_HOLD_MS)); /* the old leg */
    CHECK(!st_sk_wp_course_fresh(&w, rl, "2026-06-01T12:00:09.999+02:00", 1100, WP_HOLD_MS)); /* any offset */
    CHECK(st_sk_wp_course_fresh(&w, rl, "2026-06-01T10:00:10.000Z", 1100, WP_HOLD_MS)); /* the same update */
    CHECK(st_sk_wp_course_fresh(&w, rl, "2026-06-01T10:00:11.000Z", 1100, WP_HOLD_MS));
    CHECK(st_sk_wp_course_fresh(&w, rl, NULL, 1100, WP_HOLD_MS));       /* no timestamp: not judged */
    CHECK(st_sk_wp_course_fresh(&w, rl, "yesterday", 1100, WP_HOLD_MS)); /* unreadable: not judged */
    /* other families are not affected */
    CHECK(st_sk_wp_course_fresh(&w, ST_SK_COURSE_GREAT_CIRCLE, "2026-06-01T10:00:09.000Z", 1100, WP_HOLD_MS));
    CHECK(st_sk_wp_course_fresh(&w, ST_SK_COURSE_NONE, "2026-06-01T10:00:09.000Z", 1100, WP_HOLD_MS));
    /* only for hold_ms after the change arrived (exactly that still counts) */
    CHECK(!st_sk_wp_course_fresh(&w, rl, "2026-06-01T10:00:09.000Z", 1000 + WP_HOLD_MS, WP_HOLD_MS));
    CHECK(st_sk_wp_course_fresh(&w, rl, "2026-06-01T10:00:09.000Z", 1001 + WP_HOLD_MS, WP_HOLD_MS));
    /* a repeat or a catching-up peer is no new change */
    CHECK(st_sk_wp_classify(&w, x, 0x2222, "2026-06-01T10:00:20.000Z", 2000, WP_HOLD_MS) == ST_SK_WP_CURRENT);
    CHECK(!st_sk_wp_course_fresh(&w, rl, "2026-06-01T10:00:09.000Z", 2000, WP_HOLD_MS));
    CHECK(st_sk_wp_course_fresh(&w, rl, "2026-06-01T10:00:15.000Z", 2000, WP_HOLD_MS));
    /* a change without a readable timestamp: nothing to compare with */
    CHECK(st_sk_wp_classify(&w, x, 0x3333, NULL, 3000, WP_HOLD_MS) == ST_SK_WP_NEW);
    CHECK(st_sk_wp_course_fresh(&w, rl, "2026-06-01T09:00:00.000Z", 3000, WP_HOLD_MS));
    /* a change in another family */
    CHECK(st_sk_wp_classify(&w, gc, 0x1111, "2026-06-01T10:00:00.000Z", 3000, WP_HOLD_MS) == ST_SK_WP_CURRENT);
    CHECK(st_sk_wp_classify(&w, gc, 0x2222, "2026-06-01T10:00:30.000Z", 3000, WP_HOLD_MS) == ST_SK_WP_NEW);
    CHECK(!st_sk_wp_course_fresh(&w, ST_SK_COURSE_GREAT_CIRCLE, "2026-06-01T10:00:29.000Z", 3000, WP_HOLD_MS));
    CHECK(st_sk_wp_course_fresh(&w, rl, "2026-06-01T10:00:29.000Z", 3000, WP_HOLD_MS));
}

/* A course number of the old leg never comes with the new name, also after
 * the hold: it must be newer than every number used before the change. */
static void test_wp_number_fresh(void)
{
    const size_t x = sub_index("navigation.courseRhumbline.nextPoint.ID");
    const st_sk_course_t rl = ST_SK_COURSE_RHUMBLINE;
    const int64_t after = 1001 + WP_HOLD_MS;
    static st_sk_wp_t w;
    memset(&w, 0, sizeof w);
    CHECK(st_sk_wp_number_fresh(&w, rl, "2026-06-01T10:00:00.000Z", 0, WP_HOLD_MS)); /* no change yet */
    CHECK(st_sk_wp_classify(&w, x, 0xAAAA, "2026-06-01T10:00:05.000Z", 0, WP_HOLD_MS) == ST_SK_WP_CURRENT);
    st_sk_wp_number_used(&w, rl, "2026-06-01T10:00:08.000Z");
    st_sk_wp_number_used(&w, rl, "2026-06-01T10:00:06.000Z"); /* older: the newest stays */
    st_sk_wp_number_used(&w, rl, "yesterday");                /* unreadable: ignored */
    st_sk_wp_number_used(&w, rl, NULL);
    st_sk_wp_number_used(NULL, rl, "2026-06-01T10:00:09.000Z");
    st_sk_wp_number_used(&w, ST_SK_COURSE_NONE, "2026-06-01T10:00:09.000Z");
    CHECK(st_sk_wp_classify(&w, x, 0xBBBB, "2026-06-01T10:00:10.000Z", 1000, WP_HOLD_MS) == ST_SK_WP_NEW);
    /* within the hold: as st_sk_wp_course_fresh */
    CHECK(!st_sk_wp_number_fresh(&w, rl, "2026-06-01T10:00:09.000Z", 1100, WP_HOLD_MS));
    CHECK(st_sk_wp_number_fresh(&w, rl, "2026-06-01T10:00:10.000Z", 1100, WP_HOLD_MS));
    /* after it: a late number of the old leg is still refused... */
    CHECK(st_sk_wp_course_fresh(&w, rl, "2026-06-01T10:00:07.000Z", after, WP_HOLD_MS));
    CHECK(!st_sk_wp_number_fresh(&w, rl, "2026-06-01T10:00:07.000Z", after, WP_HOLD_MS));
    CHECK(!st_sk_wp_number_fresh(&w, rl, "2026-06-01T10:00:08.000Z", after, WP_HOLD_MS));
    /* ...one newer than all of them is taken (another clock than the change's) */
    CHECK(st_sk_wp_number_fresh(&w, rl, "2026-06-01T10:00:08.001Z", after, WP_HOLD_MS));
    CHECK(st_sk_wp_number_fresh(&w, rl, NULL, after, WP_HOLD_MS));
    CHECK(st_sk_wp_number_fresh(&w, ST_SK_COURSE_GREAT_CIRCLE, "2026-06-01T10:00:07.000Z", after, WP_HOLD_MS));
    /* the rule ends ST_SK_WP_NAME_MAX_AGE_MS after the change */
    CHECK(!st_sk_wp_number_fresh(&w, rl, "2026-06-01T10:00:07.000Z", 1000 + ST_SK_WP_NAME_MAX_AGE_MS, WP_HOLD_MS));
    CHECK(st_sk_wp_number_fresh(&w, rl, "2026-06-01T10:00:07.000Z", 1001 + ST_SK_WP_NAME_MAX_AGE_MS, WP_HOLD_MS));

    /* A number of the new leg listed before its destination in the same
     * update (same timestamp): its peers that follow the destination are
     * taken in the hold; after it only newer ones. */
    memset(&w, 0, sizeof w);
    CHECK(st_sk_wp_classify(&w, x, 0xAAAA, "2026-06-01T10:00:00.000Z", 0, WP_HOLD_MS) == ST_SK_WP_CURRENT);
    st_sk_wp_number_used(&w, rl, "2026-06-01T10:00:10.000Z");
    CHECK(st_sk_wp_classify(&w, x, 0xBBBB, "2026-06-01T10:00:10.000Z", 1000, WP_HOLD_MS) == ST_SK_WP_NEW);
    CHECK(st_sk_wp_number_fresh(&w, rl, "2026-06-01T10:00:10.000Z", 1000, WP_HOLD_MS));
    CHECK(!st_sk_wp_number_fresh(&w, rl, "2026-06-01T10:00:10.000Z", after, WP_HOLD_MS));
    CHECK(st_sk_wp_number_fresh(&w, rl, "2026-06-01T10:00:11.000Z", after, WP_HOLD_MS));

    /* A change without a readable timestamp: only the old numbers to compare with. */
    memset(&w, 0, sizeof w);
    CHECK(st_sk_wp_classify(&w, x, 0xAAAA, NULL, 0, WP_HOLD_MS) == ST_SK_WP_CURRENT);
    st_sk_wp_number_used(&w, rl, "2026-06-01T10:00:08.000Z");
    CHECK(st_sk_wp_classify(&w, x, 0xBBBB, NULL, 1000, WP_HOLD_MS) == ST_SK_WP_NEW);
    CHECK(!st_sk_wp_number_fresh(&w, rl, "2026-06-01T10:00:08.000Z", 1000, WP_HOLD_MS));
    CHECK(st_sk_wp_number_fresh(&w, rl, "2026-06-01T10:00:09.000Z", 1000, WP_HOLD_MS));

    /* No number before the change: nothing to compare with after the hold. */
    memset(&w, 0, sizeof w);
    CHECK(st_sk_wp_classify(&w, x, 0xAAAA, "2026-06-01T10:00:00.000Z", 0, WP_HOLD_MS) == ST_SK_WP_CURRENT);
    CHECK(st_sk_wp_classify(&w, x, 0xBBBB, "2026-06-01T10:00:10.000Z", 1000, WP_HOLD_MS) == ST_SK_WP_NEW);
    CHECK(st_sk_wp_number_fresh(&w, rl, "2026-06-01T10:00:01.000Z", after, WP_HOLD_MS));
}

/* A late copy of an earlier destination (A, B, then an A older than B's
 * update) changes nothing; a real return to A does. */
static void test_wp_late_copy(void)
{
    const size_t x = sub_index("navigation.courseRhumbline.nextPoint.ID");
    const st_sk_course_t rl = ST_SK_COURSE_RHUMBLINE;
    static st_sk_wp_t w;
    memset(&w, 0, sizeof w);
    /* the cached snapshot (old timestamp) is taken */
    CHECK(st_sk_wp_classify(&w, x, 0xAAAA, "2026-06-01T09:00:00.000Z", 0, WP_HOLD_MS) == ST_SK_WP_CURRENT);
    CHECK(st_sk_wp_classify(&w, x, 0xBBBB, "2026-06-01T10:00:10.000Z", 1000, WP_HOLD_MS) == ST_SK_WP_NEW);
    /* a delayed A: stale, B and its transition stay */
    CHECK(st_sk_wp_classify(&w, x, 0xAAAA, "2026-06-01T10:00:05.000Z", 1100, WP_HOLD_MS) == ST_SK_WP_STALE);
    CHECK(w.id[x] == 0xBBBB);
    CHECK(!st_sk_wp_course_fresh(&w, rl, "2026-06-01T10:00:09.000Z", 1200, WP_HOLD_MS));
    CHECK(st_sk_wp_classify(&w, x, 0xBBBB, "2026-06-01T10:00:11.000Z", 1200, WP_HOLD_MS) == ST_SK_WP_CURRENT);
    /* no or an unreadable timestamp: not judged */
    CHECK(st_sk_wp_classify(&w, x, 0xAAAA, NULL, 1300, WP_HOLD_MS) == ST_SK_WP_NEW);
    CHECK(st_sk_wp_classify(&w, x, 0xBBBB, "yesterday", 1400, WP_HOLD_MS) == ST_SK_WP_NEW);
    /* a return to A: same timestamp as the change, or newer */
    CHECK(st_sk_wp_classify(&w, x, 0xCCCC, "2026-06-01T10:00:20.000Z", 1500, WP_HOLD_MS) == ST_SK_WP_NEW);
    CHECK(st_sk_wp_classify(&w, x, 0xAAAA, "2026-06-01T10:00:20.000Z", 1600, WP_HOLD_MS) == ST_SK_WP_NEW);
    CHECK(st_sk_wp_classify(&w, x, 0xBBBB, "2026-06-01T10:00:30.000Z", 1700, WP_HOLD_MS) == ST_SK_WP_NEW);
    CHECK(w.id[x] == 0xBBBB);
    /* once hold_ms have passed since the change, timestamps are not compared */
    CHECK(st_sk_wp_classify(&w, x, 0xAAAA, "2026-06-01T10:00:00.000Z", 1701 + WP_HOLD_MS, WP_HOLD_MS) ==
          ST_SK_WP_NEW);
}

/* A null (id 0) older than the family's last change is a delayed one of the
 * previous leg: STALE, so the new waypoint's name stays. At or after the
 * change it clears the name (CURRENT). The identity is kept either way. */
static void test_wp_late_null(void)
{
    const size_t x = sub_index("navigation.courseRhumbline.nextPoint.ID");
    static st_sk_wp_t w;
    memset(&w, 0, sizeof w);
    CHECK(st_sk_wp_classify(&w, x, 0xAAAA, "2026-06-01T10:00:00.000Z", 0, WP_HOLD_MS) == ST_SK_WP_CURRENT);
    CHECK(st_sk_wp_classify(&w, x, 0xBBBB, "2026-06-01T10:00:10.000Z", 1000, WP_HOLD_MS) == ST_SK_WP_NEW);
    const uint32_t gen = w.gen[ST_SK_COURSE_RHUMBLINE - 1];
    const int64_t trans_ts = w.trans_ts[ST_SK_COURSE_RHUMBLINE - 1];
    /* older than B's update: stale */
    CHECK(st_sk_wp_classify(&w, x, 0, "2026-06-01T10:00:09.999Z", 1100, WP_HOLD_MS) == ST_SK_WP_STALE);
    CHECK(w.id[x] == 0xBBBB && w.gen[ST_SK_COURSE_RHUMBLINE - 1] == gen &&
          w.trans_ts[ST_SK_COURSE_RHUMBLINE - 1] == trans_ts);
    /* the same timestamp as the change, or newer: a real clear */
    CHECK(st_sk_wp_classify(&w, x, 0, "2026-06-01T10:00:10.000Z", 1200, WP_HOLD_MS) == ST_SK_WP_CURRENT);
    CHECK(st_sk_wp_classify(&w, x, 0, "2026-06-01T10:00:11.000Z", 1300, WP_HOLD_MS) == ST_SK_WP_CURRENT);
    CHECK(w.id[x] == 0xBBBB && w.gen[ST_SK_COURSE_RHUMBLINE - 1] == gen);
    /* no readable timestamp: not judged */
    CHECK(st_sk_wp_classify(&w, x, 0, NULL, 1400, WP_HOLD_MS) == ST_SK_WP_CURRENT);
    CHECK(st_sk_wp_classify(&w, x, 0, "yesterday", 1400, WP_HOLD_MS) == ST_SK_WP_CURRENT);
    /* once hold_ms have passed since the change, timestamps are not compared */
    CHECK(st_sk_wp_classify(&w, x, 0, "2026-06-01T10:00:00.000Z", 1000 + WP_HOLD_MS, WP_HOLD_MS) ==
          ST_SK_WP_STALE);
    CHECK(st_sk_wp_classify(&w, x, 0, "2026-06-01T10:00:00.000Z", 1001 + WP_HOLD_MS, WP_HOLD_MS) ==
          ST_SK_WP_CURRENT);
    CHECK(w.id[x] == 0xBBBB && w.gen[ST_SK_COURSE_RHUMBLINE - 1] == gen);
    /* the next change still clears */
    CHECK(st_sk_wp_classify(&w, x, 0xCCCC, "2026-06-01T10:00:30.000Z", 7000, WP_HOLD_MS) == ST_SK_WP_NEW);
}

/* Out of memory while reading an unnamed point's position: the update is
 * refused, never taken as a point without a position (identity 0). */
static void test_point_no_mem(void)
{
    /* a latitude token of 35 bytes (heap), the position object under 128 (stack) */
    static const char *const pt = "{\"type\":\"Location\",\"position\":{\"latitude\":52.50000000000000000000000000000000,"
                                  "\"longitude\":4.9}}";
    static const char *const big = "{\"position\":{\"latitude\":52.5,\"longitude\":4.9,\"pad\":\""
                                   "0123456789012345678901234567890123456789012345678901234567890123456789012345678901234567"
                                   "890123456789\"}}"; /* the position object itself on the heap */
    char b[ST_SK_WP_NAME_MAX + 1];
    uint32_t id = 0, id2 = 0;
    double la = 0, lo = 0;
    CHECK(st_sk_parse_point_id(pt, b, sizeof b, &id) && id != 0 && b[0] == '\0');
    CHECK(st_sk_parse_point_id(big, b, sizeof b, &id2) && id2 != 0);
    g_malloc_fails = true;
    id = 7;
    CHECK(!st_sk_parse_point_id(pt, b, sizeof b, &id) && id == 0);
    id2 = 7;
    CHECK(!st_sk_parse_point_id(big, b, sizeof b, &id2) && id2 == 0);
    CHECK(!st_sk_parse_position("{\"latitude\":52.50000000000000000000000000000000,\"longitude\":4.9}", &la, &lo));
    /* a short position needs no heap */
    CHECK(st_sk_parse_point_id("{\"position\":{\"latitude\":52.5,\"longitude\":4.9}}", b, sizeof b, &id) && id != 0);
    g_malloc_fails = false;
}

/* The last name per course family, for restoring it when a family is used
 * again. */
static void test_wp_names(void)
{
    static st_sk_wp_t w;
    int64_t rx = -1;
    const char *name;
    memset(&w, 0, sizeof w);
    CHECK(st_sk_wp_name_get(&w, ST_SK_COURSE_CALC, 0, &rx) == NULL); /* zeroed: none */
    st_sk_wp_name_put(&w, ST_SK_COURSE_CALC, "WP1", 1000);
    st_sk_wp_name_put(&w, ST_SK_COURSE_RHUMBLINE, "R7", 2000);
    /* each family its own */
    name = st_sk_wp_name_get(&w, ST_SK_COURSE_CALC, 3000, &rx);
    CHECK(name && strcmp(name, "WP1") == 0 && rx == 1000); /* when it was received */
    name = st_sk_wp_name_get(&w, ST_SK_COURSE_RHUMBLINE, 3000, NULL);
    CHECK(name && strcmp(name, "R7") == 0);
    CHECK(st_sk_wp_name_get(&w, ST_SK_COURSE_GREAT_CIRCLE, 3000, NULL) == NULL);
    /* held for ST_SK_WP_NAME_MAX_AGE_MS from receipt, that age included */
    rx = -1;
    CHECK(st_sk_wp_name_get(&w, ST_SK_COURSE_CALC, 1000 + ST_SK_WP_NAME_MAX_AGE_MS, &rx) && rx == 1000);
    CHECK(st_sk_wp_name_get(&w, ST_SK_COURSE_CALC, 1001 + ST_SK_WP_NAME_MAX_AGE_MS, NULL) == NULL);
    CHECK(st_sk_wp_name_get(&w, ST_SK_COURSE_CALC, 999, NULL) == NULL); /* before it */
    /* a newer name restarts the hold; NULL or "" clears */
    st_sk_wp_name_put(&w, ST_SK_COURSE_CALC, "WP2", 5000);
    name = st_sk_wp_name_get(&w, ST_SK_COURSE_CALC, 6000, &rx);
    CHECK(name && strcmp(name, "WP2") == 0 && rx == 5000);
    st_sk_wp_name_put(&w, ST_SK_COURSE_CALC, "", 7000);
    CHECK(st_sk_wp_name_get(&w, ST_SK_COURSE_CALC, 7000, NULL) == NULL);
    st_sk_wp_name_put(&w, ST_SK_COURSE_RHUMBLINE, NULL, 7000);
    CHECK(st_sk_wp_name_get(&w, ST_SK_COURSE_RHUMBLINE, 7000, NULL) == NULL);
    /* a longer text keeps its end, whole characters only */
    st_sk_wp_name_put(&w, ST_SK_COURSE_CALC, "0123456789abcdefWXYZ", 8000);
    name = st_sk_wp_name_get(&w, ST_SK_COURSE_CALC, 8000, NULL);
    CHECK(name && strcmp(name, "456789abcdefWXYZ") == 0);
    st_sk_wp_name_put(&w, ST_SK_COURSE_CALC, "0123\xC3\xA4" "56789abcdefWXYZ", 8000);
    name = st_sk_wp_name_get(&w, ST_SK_COURSE_CALC, 8000, NULL);
    CHECK(name && strcmp(name, "56789abcdefWXYZ") == 0);
    /* bad arguments */
    st_sk_wp_name_put(NULL, ST_SK_COURSE_CALC, "X", 0);
    st_sk_wp_name_put(&w, ST_SK_COURSE_NONE, "X", 0);
    st_sk_wp_name_put(&w, (st_sk_course_t)(ST_SK_N_COURSE + 1), "X", 0);
    CHECK(st_sk_wp_name_get(NULL, ST_SK_COURSE_CALC, 8000, NULL) == NULL);
    CHECK(st_sk_wp_name_get(&w, ST_SK_COURSE_NONE, 8000, NULL) == NULL);
}

static void test_course_pick(void)
{
    st_sk_course_sel_t c;
    bool sw = false;
    const uint32_t hold = 5000;
    memset(&c, 0, sizeof c);

    /* first family: used, a switch from none */
    CHECK(st_sk_course_pick(&c, ST_SK_COURSE_CALC, true, 1000, hold, &sw) && sw);
    CHECK(st_sk_course_pick(&c, ST_SK_COURSE_CALC, true, 1500, hold, &sw) && !sw);
    /* a preferred family takes over at once */
    CHECK(st_sk_course_pick(&c, ST_SK_COURSE_RHUMBLINE, true, 2000, hold, &sw) && sw);
    /* the others are held back while it is live (hold itself still counts) */
    CHECK(!st_sk_course_pick(&c, ST_SK_COURSE_CALC, true, 2100, hold, &sw) && !sw);
    CHECK(!st_sk_course_pick(&c, ST_SK_COURSE_GREAT_CIRCLE, true, 7000, hold, &sw) && !sw);
    CHECK(st_sk_course_pick(&c, ST_SK_COURSE_RHUMBLINE, true, 7000, hold, &sw) && !sw);
    /* rhumbline goes quiet: great circle after the hold, and calc stays behind it */
    CHECK(!st_sk_course_pick(&c, ST_SK_COURSE_GREAT_CIRCLE, true, 12000, hold, &sw));
    CHECK(st_sk_course_pick(&c, ST_SK_COURSE_GREAT_CIRCLE, true, 12001, hold, &sw) && sw);
    CHECK(!st_sk_course_pick(&c, ST_SK_COURSE_CALC, true, 12002, hold, &sw));
    CHECK(st_sk_course_pick(&c, ST_SK_COURSE_GREAT_CIRCLE, true, 13000, hold, &sw) && !sw);
    CHECK(st_sk_course_pick(&c, ST_SK_COURSE_CALC, true, 18001, hold, &sw) && sw);
    /* not a family */
    CHECK(!st_sk_course_pick(&c, ST_SK_COURSE_NONE, true, 20000, hold, &sw) && !sw);
    CHECK(!st_sk_course_pick(&c, (st_sk_course_t)(ST_SK_N_COURSE + 1), true, 20000, hold, &sw));
    CHECK(!st_sk_course_pick(NULL, ST_SK_COURSE_CALC, true, 20000, hold, &sw));
    CHECK(st_sk_course_pick(&c, ST_SK_COURSE_CALC, true, 20000, hold, NULL));

    /* A null (no data) clears its field only in the family in use; it never
     * makes a family live nor holds another back. */
    memset(&c, 0, sizeof c);
    CHECK(!st_sk_course_pick(&c, ST_SK_COURSE_CALC, false, 1000, hold, &sw) && !sw); /* none in use yet */
    CHECK(st_sk_course_pick(&c, ST_SK_COURSE_CALC, true, 1000, hold, &sw) && sw);
    CHECK(st_sk_course_pick(&c, ST_SK_COURSE_CALC, false, 1100, hold, &sw) && !sw);  /* clears in calc */
    CHECK(!st_sk_course_pick(&c, ST_SK_COURSE_RHUMBLINE, false, 1200, hold, &sw) && !sw);
    CHECK(!c.seen[ST_SK_COURSE_RHUMBLINE - 1]);
    CHECK(st_sk_course_pick(&c, ST_SK_COURSE_CALC, true, 1300, hold, &sw) && !sw);   /* calc stays */
    /* a preferred family with data still takes over at once */
    CHECK(st_sk_course_pick(&c, ST_SK_COURSE_RHUMBLINE, true, 1400, hold, &sw) && sw);
    CHECK(!st_sk_course_pick(&c, ST_SK_COURSE_CALC, false, 1500, hold, &sw));        /* a calc null is no longer in use */
    CHECK(st_sk_course_pick(&c, ST_SK_COURSE_RHUMBLINE, false, 1600, hold, &sw) && !sw);
    CHECK(c.seen_ms[ST_SK_COURSE_RHUMBLINE - 1] == 1400); /* nulls keep nothing alive */
    CHECK(st_sk_course_pick(&c, ST_SK_COURSE_CALC, true, 1400 + hold + 1, hold, &sw) && sw);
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

/* Variation and the magnetic fallback (docs/architecture.md, "Magnetic
 * fallback"): a 99 that the bridge sends is never read back as the bus
 * variation, because st_link drops the echo of our own bytes (see
 * test_st_link). What is left is the pick rule: the bus value only counts
 * when no Signal K value is known. */
static void test_variation_loop(void)
{
    double v = 0;
    int64_t ms = 0;
    CHECK(st_sk_pick_variation(1000, 0.05, 900, 0.5, 950, &v, &ms) && v == 0.05 && ms == 900);
    CHECK(st_sk_pick_variation(1000, 0.05, ST_SK_NEVER, 0.5, 950, &v, &ms) && v == 0.5 && ms == 950);
    CHECK(!st_sk_pick_variation(1000, 0.05, ST_SK_NEVER, 0.5, ST_SK_NEVER, &v, &ms));
}

static void test_parse_ap_keys(void)
{
    static const struct {
        bool (*fn)(const char *, int *);
        const char *json;
        int key;
    } ok[] = {
        {st_sk_parse_ap_state_key, "\"auto\"", ST_AP_KEY_AUTO},
        {st_sk_parse_ap_state_key, " \"standby\" ", ST_AP_KEY_STANDBY},
        {st_sk_parse_ap_state_key, "\"wind\"", ST_AP_KEY_WIND},
        {st_sk_parse_ap_state_key, "\"route\"", ST_AP_KEY_TRACK},
        {st_sk_parse_ap_adjust_key, "-10", ST_AP_KEY_MINUS_10},
        {st_sk_parse_ap_adjust_key, "-1", ST_AP_KEY_MINUS_1},
        {st_sk_parse_ap_adjust_key, "1", ST_AP_KEY_PLUS_1},
        {st_sk_parse_ap_adjust_key, " 10 ", ST_AP_KEY_PLUS_10},
        {st_sk_parse_ap_adjust_key, "1.0", ST_AP_KEY_PLUS_1},
        {st_sk_parse_ap_adjust_key, "1e1", ST_AP_KEY_PLUS_10},
        {st_sk_parse_ap_tack_key, "\"port\"", ST_AP_KEY_TACK_PORT},
        {st_sk_parse_ap_tack_key, "\"starboard\"", ST_AP_KEY_TACK_STARBOARD},
    };
    for (size_t i = 0; i < sizeof ok / sizeof ok[0]; i++) {
        int key = -7;
        CHECK(ok[i].fn(ok[i].json, &key));
        CHECK_EQ_INT(key, ok[i].key);
        CHECK(st_codec_ap_key_valid(key));
    }
    static const char *const bad_state[] = {"\"Auto\"", "\"AUTO\"", "\"track\"", "\"auto \"", "\" auto\"",
                                            "\"au\\u0074o\"", "\"autopilot\"", "\"aut\"", "\"\"", "auto",
                                            "\"auto\"x", "\"auto\" \"standby\"", "null", "1", "true",
                                            "[\"auto\"]", "{\"value\":\"auto\"}", "\"auto", "", " ",
                                            "\"port\"", "\"off\""};
    static const char *const bad_adjust[] = {"0", "2", "-2", "5", "-5", "100", "1.5", "-0.5", "9.99", "11",
                                             "\"1\"", "\"+1\"", "+1", "1.", "01", "10.", "null", "true", "[1]", "", "1 1",
                                             "NaN", "0x1", "1e999"};
    static const char *const bad_tack[] = {"\"Port\"", "\"stbd\"", "\"left\"", "\"auto\"", "-1", "null",
                                           "\"port\"\"", "port", ""};
    for (size_t i = 0; i < sizeof bad_state / sizeof bad_state[0]; i++) {
        int key = -7;
        CHECK(!st_sk_parse_ap_state_key(bad_state[i], &key));
        CHECK_EQ_INT(key, -7);
    }
    for (size_t i = 0; i < sizeof bad_adjust / sizeof bad_adjust[0]; i++) {
        int key = -7;
        CHECK(!st_sk_parse_ap_adjust_key(bad_adjust[i], &key));
        CHECK_EQ_INT(key, -7);
    }
    for (size_t i = 0; i < sizeof bad_tack / sizeof bad_tack[0]; i++) {
        int key = -7;
        CHECK(!st_sk_parse_ap_tack_key(bad_tack[i], &key));
        CHECK_EQ_INT(key, -7);
    }
    int key = -7;
    CHECK(!st_sk_parse_ap_state_key(NULL, &key));
    CHECK(!st_sk_parse_ap_adjust_key(NULL, &key));
    CHECK(!st_sk_parse_ap_tack_key(NULL, &key));
    CHECK(!st_sk_parse_ap_state_key("\"auto\"", NULL));
    CHECK(!st_sk_parse_ap_adjust_key("1", NULL));
    CHECK(!st_sk_parse_ap_tack_key("\"port\"", NULL));
    CHECK_EQ_INT(key, -7);
}

static double deg(double d)
{
    return d * 3.14159265358979323846 / 180.0;
}

/* A status received at t (rx_ms = t) and processed at once. */
static st_sk_ap_verdict_t ap_status(st_sk_ap_check_t *c, int64_t t, st_sk_ap_status_t st)
{
    st.rx_ms = t;
    return st_sk_ap_check_status(c, t, &st);
}

static void test_ap_check(void)
{
    st_sk_ap_check_t c;
    const st_sk_ap_status_t standby = {.have_state = true, .state = ST_AP_STANDBY, .have_target = true,
                                       .target_rad = deg(90)};
    const st_sk_ap_status_t auto90 = {.have_state = true, .state = ST_AP_AUTO, .have_target = true,
                                      .target_rad = deg(90)};
    st_sk_ap_status_t st;

    /* Auto: an old status first (still standby) is not a failure; the next one confirms, once */
    CHECK_EQ_INT(st_sk_ap_check_start(&c, ST_AP_KEY_AUTO, 1000, &standby), ST_SK_AP_WAIT);
    CHECK_EQ_INT(ap_status(&c, 1200, standby), ST_SK_AP_WAIT);
    CHECK_EQ_INT(st_sk_ap_check_tick(&c, 2000), ST_SK_AP_WAIT);
    CHECK_EQ_INT(ap_status(&c, 2100, auto90), ST_SK_AP_CONFIRMED);
    CHECK_EQ_INT(ap_status(&c, 2200, auto90), ST_SK_AP_IDLE);
    CHECK_EQ_INT(st_sk_ap_check_tick(&c, 99999), ST_SK_AP_IDLE);

    /* Standby, Wind, Track -> their modes; no status before is fine */
    static const struct {
        int key;
        int32_t state;
    } modes[] = {{ST_AP_KEY_STANDBY, ST_AP_STANDBY}, {ST_AP_KEY_WIND, ST_AP_WIND}, {ST_AP_KEY_TRACK, ST_AP_ROUTE}};
    for (size_t i = 0; i < sizeof modes / sizeof modes[0]; i++) {
        CHECK_EQ_INT(st_sk_ap_check_start(&c, modes[i].key, 0, NULL), ST_SK_AP_WAIT);
        st = (st_sk_ap_status_t){.have_state = true, .state = modes[i].state};
        CHECK_EQ_INT(ap_status(&c, 500, st), ST_SK_AP_CONFIRMED);
    }

    /* statuses that never match: NOT_TAKEN at the timeout, once */
    CHECK_EQ_INT(st_sk_ap_check_start(&c, ST_AP_KEY_AUTO, 1000, &standby), ST_SK_AP_WAIT);
    CHECK_EQ_INT(ap_status(&c, 1500, standby), ST_SK_AP_WAIT);
    const int64_t to = ST_SK_AP_CONFIRM_MS + ST_SK_AP_GRACE_MS; /* when the timeout is decided */
    CHECK_EQ_INT(st_sk_ap_check_tick(&c, 1000 + to - 1), ST_SK_AP_WAIT);
    CHECK_EQ_INT(st_sk_ap_check_tick(&c, 1000 + to), ST_SK_AP_NOT_TAKEN);
    CHECK_EQ_INT(st_sk_ap_check_tick(&c, 1000 + to + 1), ST_SK_AP_IDLE);
    /* a matching status that arrived at or after the deadline does not confirm */
    CHECK_EQ_INT(st_sk_ap_check_start(&c, ST_AP_KEY_AUTO, 1000, &standby), ST_SK_AP_WAIT);
    CHECK_EQ_INT(ap_status(&c, 1000 + ST_SK_AP_CONFIRM_MS, auto90), ST_SK_AP_WAIT);
    st = auto90;
    st.rx_ms = 1000 + ST_SK_AP_CONFIRM_MS;
    CHECK_EQ_INT(st_sk_ap_check_status(&c, 1000 + to, &st), ST_SK_AP_NO_STATUS);
    /* one that arrived just in time but is processed in the grace still counts */
    CHECK_EQ_INT(st_sk_ap_check_start(&c, ST_AP_KEY_AUTO, 1000, &standby), ST_SK_AP_WAIT);
    st.rx_ms = 1000 + ST_SK_AP_CONFIRM_MS - 20;
    CHECK_EQ_INT(st_sk_ap_check_status(&c, 1000 + ST_SK_AP_CONFIRM_MS + 1, &st), ST_SK_AP_CONFIRMED);
    /* and even when processed after the grace, if the housekeeping did not decide first */
    CHECK_EQ_INT(st_sk_ap_check_start(&c, ST_AP_KEY_AUTO, 1000, &standby), ST_SK_AP_WAIT);
    CHECK_EQ_INT(st_sk_ap_check_status(&c, 1000 + to + 50, &st), ST_SK_AP_CONFIRMED);
    /* no status at all: NO_STATUS (no pilot on the bus?) */
    CHECK_EQ_INT(st_sk_ap_check_start(&c, ST_AP_KEY_STANDBY, 0, NULL), ST_SK_AP_WAIT);
    CHECK_EQ_INT(st_sk_ap_check_tick(&c, to), ST_SK_AP_NO_STATUS);
    /* a status without a mode does not match a mode key */
    CHECK_EQ_INT(st_sk_ap_check_start(&c, ST_AP_KEY_AUTO, 0, NULL), ST_SK_AP_WAIT);
    st = (st_sk_ap_status_t){.have_target = true, .target_rad = deg(10)};
    CHECK_EQ_INT(ap_status(&c, 100, st), ST_SK_AP_WAIT);

    /* +10 in auto at 90: target 100 confirms; 90 (not yet) waits; 110 (twice!) does not match */
    CHECK_EQ_INT(st_sk_ap_check_start(&c, ST_AP_KEY_PLUS_10, 0, &auto90), ST_SK_AP_WAIT);
    CHECK_EQ_INT(ap_status(&c, 100, auto90), ST_SK_AP_WAIT);
    st = auto90;
    st.target_rad = deg(110);
    CHECK_EQ_INT(ap_status(&c, 200, st), ST_SK_AP_WAIT);
    st.target_rad = deg(100);
    CHECK_EQ_INT(ap_status(&c, 300, st), ST_SK_AP_CONFIRMED);
    /* -1 across north: 0.5 -> 359.5; the 84's half-degree steps are within the tolerance */
    st = auto90;
    st.target_rad = deg(0.5);
    CHECK_EQ_INT(st_sk_ap_check_start(&c, ST_AP_KEY_MINUS_1, 0, &st), ST_SK_AP_WAIT);
    st.target_rad = deg(359.5);
    CHECK_EQ_INT(ap_status(&c, 100, st), ST_SK_AP_CONFIRMED);
    /* +1 across north: 359.5 -> 0.5 */
    st.target_rad = deg(359.5);
    CHECK_EQ_INT(st_sk_ap_check_start(&c, ST_AP_KEY_PLUS_1, 0, &st), ST_SK_AP_WAIT);
    st.target_rad = deg(0.5);
    CHECK_EQ_INT(ap_status(&c, 100, st), ST_SK_AP_CONFIRMED);
    /* the target moved, but the pilot dropped to standby: no match */
    CHECK_EQ_INT(st_sk_ap_check_start(&c, ST_AP_KEY_PLUS_1, 0, &auto90), ST_SK_AP_WAIT);
    st = standby;
    st.target_rad = deg(91);
    CHECK_EQ_INT(ap_status(&c, 100, st), ST_SK_AP_WAIT);

    /* cannot be checked: tack; adjust outside auto, without a target or without a status */
    CHECK_EQ_INT(st_sk_ap_check_start(&c, ST_AP_KEY_TACK_PORT, 0, &auto90), ST_SK_AP_UNCHECKED);
    CHECK_EQ_INT(st_sk_ap_check_tick(&c, 99999), ST_SK_AP_IDLE);
    CHECK_EQ_INT(st_sk_ap_check_start(&c, ST_AP_KEY_TACK_STARBOARD, 0, &auto90), ST_SK_AP_UNCHECKED);
    CHECK_EQ_INT(st_sk_ap_check_start(&c, ST_AP_KEY_PLUS_1, 0, &standby), ST_SK_AP_UNCHECKED);
    st = (st_sk_ap_status_t){.have_state = true, .state = ST_AP_WIND, .have_target = true, .target_rad = deg(40)};
    CHECK_EQ_INT(st_sk_ap_check_start(&c, ST_AP_KEY_MINUS_10, 0, &st), ST_SK_AP_UNCHECKED);
    st = (st_sk_ap_status_t){.have_state = true, .state = ST_AP_AUTO};
    CHECK_EQ_INT(st_sk_ap_check_start(&c, ST_AP_KEY_MINUS_10, 0, &st), ST_SK_AP_UNCHECKED);
    CHECK_EQ_INT(st_sk_ap_check_start(&c, ST_AP_KEY_MINUS_10, 0, NULL), ST_SK_AP_UNCHECKED);
    CHECK_EQ_INT(ap_status(&c, 100, auto90), ST_SK_AP_IDLE);

    /* a new key replaces a running check */
    CHECK_EQ_INT(st_sk_ap_check_start(&c, ST_AP_KEY_AUTO, 0, &standby), ST_SK_AP_WAIT);
    CHECK_EQ_INT(st_sk_ap_check_start(&c, ST_AP_KEY_STANDBY, 100, &standby), ST_SK_AP_WAIT);
    CHECK_EQ_INT(ap_status(&c, 200, auto90), ST_SK_AP_WAIT);
    CHECK_EQ_INT(ap_status(&c, 300, standby), ST_SK_AP_CONFIRMED);

    /* The start of the next key's check (st_sk_ap_baseline_ok) */
    st_sk_ap_check_t none = {0};
    CHECK(st_sk_ap_baseline_ok(&none, NULL, ST_SK_NEVER)); /* no key before */
    CHECK(st_sk_ap_baseline_ok(&none, &auto90, ST_SK_NEVER));
    /* +10 from 90, then a second +10 before the status shows the first: the
     * baseline is doubtful, so the second is unchecked, never "confirmed" by
     * the first one's 100 */
    st = auto90;
    st.rx_ms = 900;
    CHECK_EQ_INT(st_sk_ap_check_start(&c, ST_AP_KEY_PLUS_10, 1000, &st), ST_SK_AP_WAIT);
    CHECK(!st_sk_ap_baseline_ok(&c, &st, ST_SK_NEVER));
    CHECK(!st_sk_ap_baseline_ok(&c, NULL, ST_SK_NEVER));
    /* time alone is not enough: still no newer status after 3 s */
    CHECK(!st_sk_ap_baseline_ok(&c, &st, ST_SK_NEVER));
    CHECK_EQ_INT(st_sk_ap_check_tick(&c, 1000 + ST_SK_AP_CONFIRM_MS + ST_SK_AP_GRACE_MS), ST_SK_AP_NO_STATUS);
    CHECK(!st_sk_ap_baseline_ok(&c, &st, ST_SK_NEVER));
    /* a status received 3 s or more after that key: a good start */
    st.rx_ms = 1000 + ST_SK_AP_CONFIRM_MS - 1;
    CHECK(!st_sk_ap_baseline_ok(&c, &st, ST_SK_NEVER));
    st.rx_ms = 1000 + ST_SK_AP_CONFIRM_MS;
    CHECK(st_sk_ap_baseline_ok(&c, &st, ST_SK_NEVER));
    /* confirmed first: the status that showed it is a good start */
    CHECK_EQ_INT(st_sk_ap_check_start(&c, ST_AP_KEY_PLUS_10, 1000, &auto90), ST_SK_AP_WAIT);
    st = auto90;
    st.target_rad = deg(100);
    CHECK_EQ_INT(ap_status(&c, 1300, st), ST_SK_AP_CONFIRMED);
    st.rx_ms = 1300;
    CHECK(st_sk_ap_baseline_ok(&c, &st, ST_SK_NEVER));
    /* an older status than the confirming one does not show it yet */
    st_sk_ap_status_t old90 = auto90;
    old90.rx_ms = 900;
    CHECK(!st_sk_ap_baseline_ok(&c, &old90, ST_SK_NEVER));
    CHECK(!st_sk_ap_baseline_ok(&c, NULL, ST_SK_NEVER));
    CHECK_EQ_INT(st_sk_ap_check_start(&c, ST_AP_KEY_PLUS_10, 1400, &st), ST_SK_AP_WAIT);
    CHECK(!c.confirmed); /* a new check starts unconfirmed */
    st.target_rad = deg(110);
    CHECK_EQ_INT(ap_status(&c, 1600, st), ST_SK_AP_CONFIRMED);
    /* a key that collided may have been taken: a start only 3 s after it */
    st.rx_ms = 1600;
    CHECK(st_sk_ap_baseline_ok(&c, &st, ST_SK_NEVER));
    CHECK(!st_sk_ap_baseline_ok(&c, &st, 1500));
    CHECK(!st_sk_ap_baseline_ok(&c, NULL, 1500));
    st.rx_ms = 1500 + ST_SK_AP_CONFIRM_MS - 1;
    CHECK(!st_sk_ap_baseline_ok(&c, &st, 1500));
    st.rx_ms = 1500 + ST_SK_AP_CONFIRM_MS;
    CHECK(st_sk_ap_baseline_ok(&c, &st, 1500));
    CHECK(st_sk_ap_baseline_ok(&none, &st, 1500));

    /* The baseline is the newest status from before the key went out */
    st_sk_ap_hist_t hist = {0};
    st_sk_ap_status_t empty = {0};
    CHECK(st_sk_ap_hist_base(&hist, 1000) == NULL);
    for (int i = 0; i < ST_SK_AP_HIST + 2; i++) { /* the oldest go */
        st_sk_ap_status_t h = auto90;
        h.rx_ms = 100 * (i + 1);
        st_sk_ap_hist_push(&hist, &h);
    }
    CHECK_EQ_INT(hist.n, ST_SK_AP_HIST);
    CHECK_EQ_INT((int)hist.s[0].rx_ms, 300);
    CHECK_EQ_INT((int)st_sk_ap_hist_base(&hist, 750)->rx_ms, 700);
    CHECK_EQ_INT((int)st_sk_ap_hist_base(&hist, 700)->rx_ms, 700);
    CHECK(st_sk_ap_hist_base(&hist, 250) == NULL);
    empty.rx_ms = 1100;
    st_sk_ap_hist_push(&hist, &empty);
    CHECK_EQ_INT((int)st_sk_ap_hist_base(&hist, 2000)->rx_ms, 1000); /* an empty one is none */

    /* Replay: two replies that came in before the outcome callback still
     * have the pre-send status as baseline, and are judged in order */
    hist = (st_sk_ap_hist_t){0};
    st = auto90;
    st.rx_ms = 900;
    st_sk_ap_hist_push(&hist, &st); /* before the send */
    st.target_rad = deg(100);
    st.rx_ms = 1010;
    st_sk_ap_hist_push(&hist, &st);
    st.rx_ms = 1020;
    st_sk_ap_hist_push(&hist, &st);
    const st_sk_ap_status_t *base = st_sk_ap_hist_base(&hist, 1000);
    CHECK(base && base->rx_ms == 900);
    CHECK_EQ_INT(st_sk_ap_check_start(&c, ST_AP_KEY_PLUS_10, 1000, base), ST_SK_AP_WAIT);
    int64_t fed = 900;
    CHECK_EQ_INT(st_sk_ap_check_replay(&c, &hist, INT64_MAX, &fed), ST_SK_AP_CONFIRMED);
    CHECK_EQ_INT((int)fed, 1020);
    CHECK_EQ_INT(st_sk_ap_check_replay(&c, &hist, INT64_MAX, &fed), ST_SK_AP_IDLE); /* nothing new */
    /* a bound: the statuses after the next key's send are left for it */
    CHECK_EQ_INT(st_sk_ap_check_start(&c, ST_AP_KEY_PLUS_10, 500, &auto90), ST_SK_AP_WAIT);
    fed = ST_SK_NEVER;
    CHECK_EQ_INT(st_sk_ap_check_replay(&c, &hist, 1000, &fed), ST_SK_AP_WAIT); /* only the 90 one */
    CHECK_EQ_INT((int)fed, 900);
    /* judged at its arrival: a late replay of a non-matching then a matching
     * one still confirms, not "not taken" because the callback is late */
    hist = (st_sk_ap_hist_t){0};
    st = auto90;
    st.rx_ms = 1500;
    st_sk_ap_hist_push(&hist, &st);
    st.target_rad = deg(100);
    st.rx_ms = 1600;
    st_sk_ap_hist_push(&hist, &st);
    CHECK_EQ_INT(st_sk_ap_check_start(&c, ST_AP_KEY_PLUS_10, 1000, &auto90), ST_SK_AP_WAIT);
    fed = ST_SK_NEVER;
    CHECK_EQ_INT(st_sk_ap_check_replay(&c, &hist, INT64_MAX, &fed), ST_SK_AP_CONFIRMED);

    /* A status that started before the key went out (it waited in the
     * receive buffer) is no reply: ignored, also for "seen" */
    CHECK_EQ_INT(st_sk_ap_check_start(&c, ST_AP_KEY_AUTO, 5000, &standby), ST_SK_AP_WAIT);
    st = auto90;
    st.rx_ms = 4990;
    CHECK_EQ_INT(st_sk_ap_check_status(&c, 5010, &st), ST_SK_AP_WAIT);
    st.rx_ms = 5000; /* the same moment: not after it either */
    CHECK_EQ_INT(st_sk_ap_check_status(&c, 5010, &st), ST_SK_AP_WAIT);
    CHECK_EQ_INT(st_sk_ap_check_tick(&c, 5000 + ST_SK_AP_CONFIRM_MS + ST_SK_AP_GRACE_MS), ST_SK_AP_NO_STATUS); /* none counted */
    CHECK_EQ_INT(st_sk_ap_check_start(&c, ST_AP_KEY_AUTO, 5000, &standby), ST_SK_AP_WAIT);
    st.rx_ms = 5001;
    CHECK_EQ_INT(st_sk_ap_check_status(&c, 5010, &st), ST_SK_AP_CONFIRMED);

    /* another device's key during a check: unchecked, the status can show either */
    CHECK_EQ_INT(st_sk_ap_check_start(&c, ST_AP_KEY_PLUS_10, 6000, &auto90), ST_SK_AP_WAIT);
    CHECK_EQ_INT(st_sk_ap_check_abandon(&c, 5990), ST_SK_AP_WAIT); /* before it: no matter */
    CHECK_EQ_INT(st_sk_ap_check_abandon(&c, 6100), ST_SK_AP_UNCHECKED);
    CHECK_EQ_INT(st_sk_ap_check_abandon(&c, 6200), ST_SK_AP_IDLE);
    st = auto90;
    st.target_rad = deg(100);
    st.rx_ms = 6300;
    CHECK_EQ_INT(st_sk_ap_check_status(&c, 6300, &st), ST_SK_AP_IDLE); /* no late "confirmed" */
    CHECK(!c.confirmed);

    CHECK(strcmp(st_sk_ap_verdict_name(ST_SK_AP_CONFIRMED), "confirmed") == 0);
    CHECK(strcmp(st_sk_ap_verdict_name(ST_SK_AP_NOT_TAKEN), "not_taken") == 0);
    CHECK(strcmp(st_sk_ap_verdict_name((st_sk_ap_verdict_t)99), "?") == 0);
}

static void test_parse_lamp_level(void)
{
    static const struct {
        const char *json;
        int level;
    } ok[] = {{"0", 0}, {"1", 1}, {"2", 2}, {"3", 3}, {" 3 ", 3}, {"2.0", 2}, {"2e0", 2}, {"-0", 0}, {"0.0", 0}};
    for (size_t i = 0; i < sizeof ok / sizeof ok[0]; i++) {
        int lvl = -7;
        CHECK(st_sk_parse_lamp_level(ok[i].json, &lvl));
        CHECK_EQ_INT(lvl, ok[i].level);
    }
    static const char *const bad[] = {"4", "-1", "3.0001", "2.5", "0.5", "-0.5", "1e1", "99999999999", "null",
                                      "\"2\"", "true", "false", "[2]", "{\"value\":2}", "", " ", "2x", "2 3",
                                      "NaN", "0x2", "1e999"};
    for (size_t i = 0; i < sizeof bad / sizeof bad[0]; i++) {
        int lvl = -7;
        CHECK(!st_sk_parse_lamp_level(bad[i], &lvl));
        CHECK_EQ_INT(lvl, -7); /* untouched */
    }
    int lvl = -7;
    CHECK(!st_sk_parse_lamp_level(NULL, &lvl));
    CHECK(!st_sk_parse_lamp_level("1", NULL));
    CHECK_EQ_INT(lvl, -7);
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
    /* the JSON number grammar only: what strtod alone would take is refused */
    static const char *const not_json[] = {"1.", "01", "-01", "+1", ".5", "-.5", "1e", "1e+", "1.e1", "0x10",
                                           "--1", "1-", "1e1.5", "00"};
    for (size_t i = 0; i < sizeof not_json / sizeof not_json[0]; i++) {
        CHECK_EQ_INT(st_sk_parse_value(not_json[i], &v), ST_SK_VAL_BAD);
    }
    static const char *const json_ok[] = {"0", "-0", "0.5", "-0.5", "1.0", "1e0", "1E+2", "1e-2", "10", "-10.25e1"};
    for (size_t i = 0; i < sizeof json_ok / sizeof json_ok[0]; i++) {
        CHECK_EQ_INT(st_sk_parse_value(json_ok[i], &v), ST_SK_VAL_NUMBER);
    }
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

/* A changed variation or course filter empties the age states of the paths
 * it feeds, and only those: four sources heard on the variation path within
 * its 10 min limit would otherwise keep the newly selected one out. */
static void test_age_drop(void)
{
    const int var = src_slot("variation");
    const int course = src_slot("course");
    size_t n = 0;
    const st_sk_sub_t *s = st_sk_subs(&n);
    static st_sk_age_t ages[ST_SK_N_AGE];
    int64_t newest = ST_SK_NEVER;
    const uint32_t lim = ST_SK_VARIATION_MAX_AGE_MS;
    /* Fill every state with four sources. */
    for (size_t i = 0; i < ST_SK_N_AGE; i++) {
        for (int k = 0; k < ST_SK_AGE_SOURCES; k++) {
            char name[16];
            snprintf(name, sizeof name, "o%d", k);
            CHECK(st_sk_age_fresh(&ages[i], &newest, name, iso_at(100), 1000 + k, lim));
        }
    }
    size_t vi = ST_SK_N_AGE;
    for (size_t i = 0; i < n; i++) {
        if (st_sk_sub_src_index(&s[i]) == var) {
            vi = st_sk_age_index(&s[i]);
        }
    }
    CHECK(vi < ST_SK_N_AGE);
    /* Full: a new source is refused well inside the limit. */
    CHECK(!st_sk_age_fresh(&ages[vi], &newest, "new", iso_at(160), 61000, lim));

    /* Nothing to drop: nothing changes. */
    static st_sk_age_t before[ST_SK_N_AGE];
    memcpy(before, ages, sizeof ages);
    st_sk_age_drop(ages, ST_SK_SRC_DROP_NONE);
    CHECK(memcmp(before, ages, sizeof ages) == 0);
    st_sk_age_drop(NULL, ST_SK_SRC_DROP_VARIATION | ST_SK_SRC_DROP_COURSE); /* no crash */

    /* VARIATION: only the variation path's state. */
    st_sk_age_drop(ages, ST_SK_SRC_DROP_VARIATION);
    for (size_t i = 0; i < ST_SK_N_AGE; i++) {
        const bool empty = !ages[i].e[0].used && !ages[i].e[1].used && !ages[i].e[2].used && !ages[i].e[3].used;
        CHECK_EQ_INT(empty, i == vi);
        if (i != vi) {
            CHECK(memcmp(&before[i], &ages[i], sizeof ages[i]) == 0);
        }
    }
    CHECK(st_sk_age_fresh(&ages[vi], &newest, "new", iso_at(160), 61000, lim)); /* at once */

    /* COURSE: the three family states (the course rows), and nothing else. */
    memcpy(ages, before, sizeof ages);
    st_sk_age_drop(ages, ST_SK_SRC_DROP_COURSE);
    for (size_t i = 0; i < n; i++) {
        const size_t a = st_sk_age_index(&s[i]);
        const bool empty = !ages[a].e[0].used && !ages[a].e[1].used && !ages[a].e[2].used && !ages[a].e[3].used;
        CHECK_EQ_INT(empty, st_sk_sub_src_index(&s[i]) == course);
        CHECK_EQ_INT(st_sk_sub_src_index(&s[i]) == course, s[i].course != ST_SK_COURSE_NONE);
    }

    /* Both at once. */
    memcpy(ages, before, sizeof ages);
    st_sk_age_drop(ages, ST_SK_SRC_DROP_VARIATION | ST_SK_SRC_DROP_COURSE);
    for (size_t i = 0; i < n; i++) {
        const size_t a = st_sk_age_index(&s[i]);
        const int f = st_sk_sub_src_index(&s[i]);
        CHECK_EQ_INT(!ages[a].e[0].used, f == var || f == course);
    }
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
    /* then position, date/time, destination name and the arrival notifications */
    CHECK_EQ_INT(st_sk_out_index(ST_SK_PATH_POSITION), ST_SK_N_QPATHS);
    CHECK_EQ_INT(st_sk_out_index(ST_SK_PATH_DATETIME), ST_SK_N_QPATHS + 1);
    CHECK_EQ_INT(st_sk_out_index(ST_SK_PATH_DEST_NAME), ST_SK_N_QPATHS + 2);
    CHECK_EQ_INT(st_sk_out_index(st_sk_arrival_path(ST_SK_ARR_CIRCLE)), ST_SK_N_QPATHS + 3);
    CHECK_EQ_INT(st_sk_out_index(st_sk_arrival_path(ST_SK_ARR_PERP)), ST_SK_N_QPATHS + 4);
    CHECK_EQ_INT(st_sk_out_index(ST_SK_PATH_WP_POSITION), ST_SK_N_QPATHS + 5);
    CHECK(strcmp(ST_SK_PATH_WP_POSITION, "navigation.courseRhumbline.nextPoint.position") == 0);
    /* then the alarm paths, in st_sk_alarm_t order */
    for (int a = 0; a < ST_SK_AL_N; a++) {
        CHECK(st_sk_out_path(ST_SK_N_QPATHS + 6 + (size_t)a) == st_sk_alarm_path((st_sk_alarm_t)a));
        CHECK_EQ_INT(st_sk_out_index(st_sk_alarm_path((st_sk_alarm_t)a)), ST_SK_N_QPATHS + 6 + a);
    }
    CHECK(strcmp(st_sk_out_path(ST_SK_N_OUT - 1), "notifications.mob") == 0);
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

/* A1 records through the codec, then joined. */
static size_t a1(st_sk_name_t *s, unsigned x, const char *key, const char *part, int64_t now_ms, char *buf,
                 size_t size)
{
    uint8_t b[16] = {0xA1, 0x0D, 0x49, 0x49};
    st_decoded_t d;
    b[1] = (uint8_t)((x << 4) | 0x0D);
    for (size_t i = 0; i < 4 && key[i]; i++) b[4 + i] = (uint8_t)key[i];
    for (size_t i = 0; i < 8 && part[i]; i++) b[8 + i] = (uint8_t)part[i];
    if (st_codec_decode(b, 16, &d) != ST_DEC_OK || d.n != 3) {
        buf[0] = '\0';
        return 0;
    }
    return st_sk_name_record(s, d.v[1].code, d.v[0].text, d.v[2].text, now_ms, buf, size);
}

static void test_dest_name(void)
{
    st_sk_name_t s;
    char b[ST_SK_JSON_NAME_MAX];

    CHECK(strcmp(ST_SK_PATH_DEST_NAME, "navigation.courseRhumbline.nextPoint.name") == 0);
    CHECK_EQ_INT(ST_SK_NAME_JOIN_MS, 2000);
    CHECK_EQ_INT(ST_SK_JSON_NAME_MAX, 35);

    /* a single record is the name */
    memset(&s, 0, sizeof s);
    CHECK_EQ_INT(a1(&s, 0, "WP12", "HOMEWP12", 0, b, sizeof b), 10);
    CHECK(strcmp(b, "\"HOMEWP12\"") == 0);

    /* two records within the window, same key: joined */
    CHECK_EQ_INT(a1(&s, 1, "NCE1", "NORTH EN", 1000, b, sizeof b), 0);
    CHECK_EQ_INT(b[0], 0);
    CHECK_EQ_INT(a1(&s, 3, "NCE1", "TRANCE1", 1500, b, sizeof b), 17);
    CHECK(strcmp(b, "\"NORTH ENTRANCE1\"") == 0);
    /* the held record was used up: a second last record alone gives nothing */
    CHECK_EQ_INT(a1(&s, 3, "NCE1", "TRANCE1", 1600, b, sizeof b), 0);

    /* exactly 2000 ms apart still joins, 2001 does not */
    a1(&s, 1, "NCE1", "NORTH EN", 10000, b, sizeof b);
    CHECK_EQ_INT(a1(&s, 3, "NCE1", "TRANCE1", 12000, b, sizeof b), 17);
    a1(&s, 1, "NCE1", "NORTH EN", 20000, b, sizeof b);
    CHECK_EQ_INT(a1(&s, 3, "NCE1", "TRANCE1", 22001, b, sizeof b), 0);
    CHECK_EQ_INT(b[0], 0);
    /* a clock that went back does not join either */
    a1(&s, 1, "NCE1", "NORTH EN", 30000, b, sizeof b);
    CHECK_EQ_INT(a1(&s, 3, "NCE1", "TRANCE1", 29999, b, sizeof b), 0);

    /* records of different waypoints are never combined */
    a1(&s, 1, "NCE1", "NORTH EN", 40000, b, sizeof b);
    CHECK_EQ_INT(a1(&s, 3, "NCE2", "TRANCE2", 40100, b, sizeof b), 0);
    /* nor is a first record joined after a single record came in between */
    a1(&s, 1, "NCE1", "NORTH EN", 50000, b, sizeof b);
    CHECK_EQ_INT(a1(&s, 0, "WP12", "WP12", 50100, b, sizeof b), 6);
    CHECK_EQ_INT(a1(&s, 3, "NCE1", "TRANCE1", 50200, b, sizeof b), 0);
    /* a newer first record replaces the held one */
    a1(&s, 1, "NCE1", "NORTH EN", 60000, b, sizeof b);
    a1(&s, 1, "UTH1", "SOUTH EN", 60100, b, sizeof b);
    CHECK_EQ_INT(a1(&s, 3, "NCE1", "TRANCE1", 60200, b, sizeof b), 0);
    a1(&s, 1, "NCE1", "NORTH EN", 61000, b, sizeof b);
    a1(&s, 1, "UTH1", "SOUTH EN", 61100, b, sizeof b);
    CHECK_EQ_INT(a1(&s, 3, "UTH1", "TRANCE1", 61200, b, sizeof b), 17);
    CHECK(strcmp(b, "\"SOUTH ENTRANCE1\"") == 0);

    /* escaped; 16 characters that all need escaping just fit */
    memset(&s, 0, sizeof s);
    CHECK(st_sk_name_record(&s, ST_DEST_FIRST, "\"\"\"\"\"\"\"\"", "\\\\\\\\", 0, b, sizeof b) == 0);
    CHECK_EQ_INT(st_sk_name_record(&s, ST_DEST_LAST, "\\\\\\\\\\\\\\\\", "\\\\\\\\", 1, b, sizeof b), 34);
    CHECK(strcmp(b, "\"\\\"\\\"\\\"\\\"\\\"\\\"\\\"\\\"\\\\\\\\\\\\\\\\\\\\\\\\\\\\\\\\\"") == 0);
    /* and one byte less does not */
    st_sk_name_record(&s, ST_DEST_FIRST, "\"\"\"\"\"\"\"\"", "K", 0, b, sizeof b);
    memset(b, 'x', sizeof b);
    CHECK_EQ_INT(st_sk_name_record(&s, ST_DEST_LAST, "\\\\\\\\\\\\\\\\", "K", 1, b, sizeof b - 1), 0);
    CHECK_EQ_INT(b[0], 0);

    /* text that is not printable ASCII, too long, or an unknown record: nothing, held record dropped */
    st_sk_name_record(&s, ST_DEST_FIRST, "AB", "K", 0, b, sizeof b);
    CHECK_EQ_INT(st_sk_name_record(&s, ST_DEST_LAST, "C\x01", "K", 1, b, sizeof b), 0);
    CHECK_EQ_INT(st_sk_name_record(&s, ST_DEST_SINGLE, "A\x7F", "K", 1, b, sizeof b), 0);
    CHECK_EQ_INT(st_sk_name_record(&s, ST_DEST_SINGLE, "123456789", "K", 1, b, sizeof b), 0);
    st_sk_name_record(&s, ST_DEST_FIRST, "AB", "K", 0, b, sizeof b);
    CHECK_EQ_INT(st_sk_name_record(&s, 2, "CD", "K", 1, b, sizeof b), 0);
    CHECK_EQ_INT(st_sk_name_record(&s, ST_DEST_LAST, "CD", "K", 2, b, sizeof b), 0);
    st_sk_name_record(&s, ST_DEST_FIRST, "AB", "K", 0, b, sizeof b);
    CHECK_EQ_INT(st_sk_name_record(&s, ST_DEST_LAST, "CD", NULL, 1, b, sizeof b), 0);
    CHECK_EQ_INT(st_sk_name_record(&s, ST_DEST_LAST, "CD", "K", 2, b, sizeof b), 0);
    CHECK_EQ_INT(st_sk_name_record(NULL, ST_DEST_SINGLE, "CD", "K", 2, b, sizeof b), 0);
    CHECK_EQ_INT(st_sk_name_record(&s, ST_DEST_SINGLE, "CD", "K", 2, NULL, 0), 0);
}

static void notes_are(const st_sk_note_t *n, st_sk_note_t circle, st_sk_note_t perp, int line)
{
    if (n[ST_SK_ARR_CIRCLE] != circle || n[ST_SK_ARR_PERP] != perp) {
        printf("%s:%d: notes %d %d, wanted %d %d\n", __FILE__, line, (int)n[0], (int)n[1], (int)circle, (int)perp);
        g_failures++;
    }
}
#define NOTES(c, p) notes_are(n, ST_SK_NOTE_##c, ST_SK_NOTE_##p, __LINE__)

/* An A2 through the codec into the state. */
static void a2(st_sk_arrival_t *a, unsigned x, const char *id, int64_t now_ms, st_sk_note_t *n)
{
    uint8_t b[7] = {0xA2, 0x04, 0x00};
    st_decoded_t d;
    b[1] = (uint8_t)((x << 4) | 0x04);
    for (size_t i = 0; i < 4 && id[i]; i++) b[3 + i] = (uint8_t)id[i];
    CHECK_EQ_INT(st_codec_decode(b, 7, &d), ST_DEC_OK);
    CHECK_EQ_INT(d.n, 1);
    st_sk_arrival_update(a, (d.flags & ST_DF_ARRIVAL_CIRCLE) != 0, (d.flags & ST_DF_PERPENDICULAR_PASSED) != 0,
                         d.v[0].text, now_ms, n);
}

static void test_arrival_notes(void)
{
    st_sk_arrival_t a;
    st_sk_note_t n[ST_SK_ARR_N];
    char b[ST_SK_JSON_ARRIVAL_MAX];

    CHECK(strcmp(ST_SK_PATH_ARRIVAL_CIRCLE, "notifications.navigation.course.arrivalCircleEntered") == 0);
    CHECK(strcmp(ST_SK_PATH_PERPENDICULAR, "notifications.navigation.course.perpendicularPassed") == 0);
    CHECK(strcmp(st_sk_arrival_path(ST_SK_ARR_CIRCLE), ST_SK_PATH_ARRIVAL_CIRCLE) == 0);
    CHECK(strcmp(st_sk_arrival_path(ST_SK_ARR_PERP), ST_SK_PATH_PERPENDICULAR) == 0);
    CHECK(st_sk_arrival_path(ST_SK_ARR_N) == NULL);
    CHECK_EQ_INT(ST_SK_ARRIVAL_HOLD_MS, 10000);

    /* the first A2 publishes both: clears for clear bits (left over from before a restart) */
    memset(&a, 0, sizeof a);
    CHECK(!st_sk_arrival_restate(&a, n));
    NOTES(NONE, NONE);
    a2(&a, 0, "WP12", 0, n);
    NOTES(CLEAR, CLEAR);
    /* repeats with nothing set publish nothing */
    a2(&a, 0, "WP12", 1000, n);
    NOTES(NONE, NONE);
    /* circle entered: raised once, not again while it stays set */
    a2(&a, 4, "WP12", 2000, n);
    NOTES(RAISE, NONE);
    a2(&a, 4, "WP12", 3000, n);
    NOTES(NONE, NONE);
    /* then the perpendicular too, in the datagram that notices a reconnect:
     * on_rx() restates first (only the raised circle), then applies the A2
     * (only the new perpendicular), so each raise is published once */
    CHECK(st_sk_arrival_restate(&a, n));
    NOTES(RAISE, NONE);
    a2(&a, 6, "WP12", 4000, n);
    NOTES(NONE, RAISE);
    /* restate after a reconnect: both raised ones */
    CHECK(st_sk_arrival_restate(&a, n));
    NOTES(RAISE, RAISE);
    /* the bits drop: cleared, once */
    a2(&a, 2, "WP12", 5000, n);
    NOTES(CLEAR, NONE);
    a2(&a, 0, "WP12", 6000, n);
    NOTES(NONE, CLEAR);
    a2(&a, 0, "WP12", 7000, n);
    NOTES(NONE, NONE);
    CHECK(!st_sk_arrival_restate(&a, n));
    /* still set but for another waypoint: raised again */
    a2(&a, 4, "WP12", 8000, n);
    NOTES(RAISE, NONE);
    a2(&a, 4, "WP13", 9000, n);
    NOTES(RAISE, NONE);
    CHECK(strcmp(a.id, "WP13") == 0);
    /* another waypoint with the bit clear: nothing to raise */
    a2(&a, 0, "WP14", 9500, n);
    NOTES(CLEAR, NONE);

    /* A2 stops: after exactly the hold nothing yet, 1 ms later the raised ones are cleared */
    memset(&a, 0, sizeof a);
    a2(&a, 6, "WP12", 1000, n);
    NOTES(RAISE, RAISE);
    CHECK(!st_sk_arrival_expire(&a, 11000, n));
    NOTES(NONE, NONE);
    CHECK(st_sk_arrival_expire(&a, 11001, n));
    NOTES(CLEAR, CLEAR);
    CHECK(!st_sk_arrival_expire(&a, 20000, n)); /* once */
    CHECK(!st_sk_arrival_restate(&a, n));
    /* the next A2 counts as the first: both published */
    a2(&a, 4, "WP12", 30000, n);
    NOTES(RAISE, CLEAR);
    /* nothing raised when the hold runs out: nothing to publish */
    a2(&a, 0, "WP12", 40000, n);
    NOTES(CLEAR, NONE);
    CHECK(!st_sk_arrival_expire(&a, 60000, n));
    a2(&a, 0, "WP12", 61000, n);
    NOTES(CLEAR, CLEAR);
    /* empty state: never expires */
    memset(&a, 0, sizeof a);
    CHECK(!st_sk_arrival_expire(&a, 1000000, n));

    /* A2 turned off: the raised ones are cleared at once, nothing is left to restate or expire */
    memset(&a, 0, sizeof a);
    a2(&a, 6, "WP12", 1000, n);
    NOTES(RAISE, RAISE);
    CHECK(st_sk_arrival_stop(&a, n));
    NOTES(CLEAR, CLEAR);
    CHECK(!a.seen);
    CHECK(!st_sk_arrival_restate(&a, n));
    NOTES(NONE, NONE);
    CHECK(!st_sk_arrival_expire(&a, 1000000, n));
    CHECK(!st_sk_arrival_stop(&a, n)); /* once */
    NOTES(NONE, NONE);
    /* turned on again: the next A2 counts as the first */
    a2(&a, 4, "WP12", 2000, n);
    NOTES(RAISE, CLEAR);
    /* only the raised one is cleared */
    CHECK(st_sk_arrival_stop(&a, n));
    NOTES(CLEAR, NONE);
    /* nothing raised: nothing to publish */
    a2(&a, 0, "WP12", 3000, n);
    NOTES(CLEAR, CLEAR);
    CHECK(!st_sk_arrival_stop(&a, n));
    NOTES(NONE, NONE);
    memset(&a, 0, sizeof a);
    CHECK(!st_sk_arrival_stop(&a, n));
    CHECK(!st_sk_arrival_stop(NULL, n));
    NOTES(NONE, NONE);
    CHECK(!st_sk_arrival_stop(&a, NULL));

    /* a bad id changes nothing */
    memset(&a, 0, sizeof a);
    st_sk_arrival_update(&a, true, false, "W\x01", 0, n);
    NOTES(NONE, NONE);
    CHECK(!a.seen);
    st_sk_arrival_update(&a, true, false, NULL, 0, n);
    NOTES(NONE, NONE);
    st_sk_arrival_update(NULL, true, false, "WP", 0, n);
    NOTES(NONE, NONE);
    st_sk_arrival_update(&a, true, false, "WP", 0, NULL);
    CHECK(!st_sk_arrival_expire(NULL, 0, n));
    CHECK(!st_sk_arrival_restate(NULL, n));

    /* the values */
    CHECK(st_sk_format_arrival(ST_SK_ARR_CIRCLE, ST_SK_NOTE_RAISE, "WP12", b, sizeof b) > 0);
    CHECK(strcmp(b, "{\"state\":\"alert\",\"method\":[\"visual\",\"sound\"],\"message\":\"Arrival circle entered: WP12\"}") == 0);
    CHECK(st_sk_format_arrival(ST_SK_ARR_PERP, ST_SK_NOTE_RAISE, "", b, sizeof b) > 0);
    CHECK(strcmp(b, "{\"state\":\"alert\",\"method\":[\"visual\",\"sound\"],\"message\":\"Perpendicular passed\"}") == 0);
    CHECK_EQ_INT(st_sk_format_arrival(ST_SK_ARR_PERP, ST_SK_NOTE_RAISE, "A\"\\B", b, sizeof b), strlen(b));
    CHECK(strcmp(b, "{\"state\":\"alert\",\"method\":[\"visual\",\"sound\"],\"message\":\"Perpendicular passed: A\\\"\\\\B\"}") == 0);
    CHECK(st_sk_format_arrival(ST_SK_ARR_CIRCLE, ST_SK_NOTE_CLEAR, "WP12", b, sizeof b) > 0);
    CHECK(strcmp(b, "{\"state\":\"normal\",\"method\":[],\"message\":\"\"}") == 0);
    /* the longest one fits */
    CHECK(st_sk_format_arrival(ST_SK_ARR_CIRCLE, ST_SK_NOTE_RAISE, "\"\"\"\"\"\"\"\"", b, sizeof b) > 0);
    /* nothing for NONE, an unknown notification, a bad or too long id, a small buffer */
    memset(b, 'x', sizeof b);
    CHECK_EQ_INT(st_sk_format_arrival(ST_SK_ARR_CIRCLE, ST_SK_NOTE_NONE, "WP12", b, sizeof b), 0);
    CHECK_EQ_INT(b[0], 0);
    CHECK_EQ_INT(st_sk_format_arrival(ST_SK_ARR_N, ST_SK_NOTE_RAISE, "WP12", b, sizeof b), 0);
    CHECK_EQ_INT(st_sk_format_arrival(ST_SK_ARR_CIRCLE, ST_SK_NOTE_RAISE, "W\x7F", b, sizeof b), 0);
    CHECK_EQ_INT(st_sk_format_arrival(ST_SK_ARR_CIRCLE, ST_SK_NOTE_RAISE, "123456789", b, sizeof b), 0);
    CHECK_EQ_INT(st_sk_format_arrival(ST_SK_ARR_CIRCLE, ST_SK_NOTE_RAISE, NULL, b, sizeof b), 0);
    {
        const size_t len = st_sk_format_arrival(ST_SK_ARR_CIRCLE, ST_SK_NOTE_RAISE, "WP12", b, sizeof b);
        CHECK(len > 0);
        CHECK_EQ_INT(st_sk_format_arrival(ST_SK_ARR_CIRCLE, ST_SK_NOTE_RAISE, "WP12", b, len + 1), len);
        memset(b, 'x', sizeof b);
        CHECK_EQ_INT(st_sk_format_arrival(ST_SK_ARR_CIRCLE, ST_SK_NOTE_RAISE, "WP12", b, len), 0);
        CHECK_EQ_INT(b[0], 0);
        CHECK(b[len] == 'x'); /* nothing past the end */
    }
    CHECK_EQ_INT(st_sk_format_arrival(ST_SK_ARR_CIRCLE, ST_SK_NOTE_CLEAR, "", b, 10), 0);
    CHECK_EQ_INT(st_sk_format_arrival(ST_SK_ARR_CIRCLE, ST_SK_NOTE_CLEAR, "", NULL, 0), 0);
}

/* out holds a raise for each alarm in raise, a clear for each in clear, and
 * nothing else (masks of ST_SK_ALARM_BIT()). */
static void expect_alarm_notes(const st_sk_note_t n[ST_SK_AL_N], uint32_t raise, uint32_t clear, int line)
{
    for (int i = 0; i < ST_SK_AL_N; i++) {
        const st_sk_note_t want = (raise & ST_SK_ALARM_BIT(i))   ? ST_SK_NOTE_RAISE
                                  : (clear & ST_SK_ALARM_BIT(i)) ? ST_SK_NOTE_CLEAR
                                                                 : ST_SK_NOTE_NONE;
        if (n[i] != want) {
            fprintf(stderr, "  line %d: alarm %d: note %d, want %d\n", line, i, (int)n[i], (int)want);
        }
        CHECK_EQ_INT(n[i], want);
    }
}
#define ALARMS(raise, clear) expect_alarm_notes(n, (raise), (clear), __LINE__)

/* st_sk_alarms_update(), and every publish it asks for accepted (as
 * publish_alarms() reports them): so a raise is posted and its clear is
 * published. */
static void update_ok(st_sk_alarms_t *a, st_sk_alg_t group, uint32_t set, int64_t now_ms,
                      st_sk_note_t out[ST_SK_AL_N])
{
    st_sk_alarms_update(a, group, set, now_ms, out);
    for (int i = 0; i < ST_SK_AL_N; i++) {
        st_sk_alarms_sent(a, (st_sk_alarm_t)i, out[i], true);
    }
}
#define AB(a) ST_SK_ALARM_BIT(ST_SK_AL_##a)

static void test_alarm_paths(void)
{
    static const struct {
        st_sk_alarm_t a;
        const char *path;
        const char *raise;
    } want[] = {
        {ST_SK_AL_SHALLOW, "notifications.instrument.ShallowDepth",
         "{\"state\":\"alarm\",\"method\":[\"visual\",\"sound\"],\"message\":\"Shallow water\"}"},
        {ST_SK_AL_DEEP, "notifications.instrument.DeepDepth",
         "{\"state\":\"alarm\",\"method\":[\"visual\",\"sound\"],\"message\":\"Deep water\"}"},
        {ST_SK_AL_ANCHOR, "notifications.instrument.Anchor",
         "{\"state\":\"alarm\",\"method\":[\"visual\",\"sound\"],\"message\":\"Anchor alarm (depth)\"}"},
        {ST_SK_AL_AWA_LOW, "notifications.instrument.AWALow",
         "{\"state\":\"alarm\",\"method\":[\"visual\",\"sound\"],\"message\":\"Apparent wind angle low\"}"},
        {ST_SK_AL_AWA_HIGH, "notifications.instrument.AWAHigh",
         "{\"state\":\"alarm\",\"method\":[\"visual\",\"sound\"],\"message\":\"Apparent wind angle high\"}"},
        {ST_SK_AL_AWS_LOW, "notifications.instrument.AWSLow",
         "{\"state\":\"alarm\",\"method\":[\"visual\",\"sound\"],\"message\":\"Apparent wind speed low\"}"},
        {ST_SK_AL_AWS_HIGH, "notifications.instrument.AWSHigh",
         "{\"state\":\"alarm\",\"method\":[\"visual\",\"sound\"],\"message\":\"Apparent wind speed high\"}"},
        {ST_SK_AL_TWA_LOW, "notifications.instrument.TWALow",
         "{\"state\":\"alarm\",\"method\":[\"visual\",\"sound\"],\"message\":\"True wind angle low\"}"},
        {ST_SK_AL_TWA_HIGH, "notifications.instrument.TWAHigh",
         "{\"state\":\"alarm\",\"method\":[\"visual\",\"sound\"],\"message\":\"True wind angle high\"}"},
        {ST_SK_AL_TWS_LOW, "notifications.instrument.TWSLow",
         "{\"state\":\"alarm\",\"method\":[\"visual\",\"sound\"],\"message\":\"True wind speed low\"}"},
        {ST_SK_AL_TWS_HIGH, "notifications.instrument.TWSHigh",
         "{\"state\":\"alarm\",\"method\":[\"visual\",\"sound\"],\"message\":\"True wind speed high\"}"},
        {ST_SK_AL_OFF_COURSE, "notifications.steering.autopilot.heading",
         "{\"state\":\"alarm\",\"method\":[\"visual\",\"sound\"],\"message\":\"Off course\"}"},
        {ST_SK_AL_WIND_SHIFT, "notifications.steering.autopilot.wind",
         "{\"state\":\"alarm\",\"method\":[\"visual\",\"sound\"],\"message\":\"Wind shift\"}"},
        {ST_SK_AL_AUTO_RELEASE, "notifications.autopilot.PilotAutoRelease",
         "{\"state\":\"alarm\",\"method\":[\"visual\",\"sound\"],\"message\":\"Course computer failure: auto release "
         "error\"}"},
        {ST_SK_AL_DRIVE_STOPPED, "notifications.autopilot.PilotDriveStopped",
         "{\"state\":\"alarm\",\"method\":[\"visual\",\"sound\"],\"message\":\"Course computer failure: drive "
         "stopped\"}"},
        {ST_SK_AL_TURN_PORT, "notifications.autopilot.PilotWayPointAdvancePort",
         "{\"state\":\"alert\",\"method\":[\"visual\",\"sound\"],\"message\":\"Autopilot: press TRACK to confirm the "
         "turn to port\"}"},
        {ST_SK_AL_TURN_STBD, "notifications.autopilot.PilotWayPointAdvanceStbd",
         "{\"state\":\"alert\",\"method\":[\"visual\",\"sound\"],\"message\":\"Autopilot: press TRACK to confirm the "
         "turn to starboard\"}"},
        {ST_SK_AL_MOB, "notifications.mob",
         "{\"state\":\"emergency\",\"method\":[\"visual\",\"sound\"],\"message\":\"Man overboard\"}"},
    };
    static const char clear[] = "{\"state\":\"normal\",\"method\":[],\"message\":\"\"}";
    char b[ST_SK_JSON_ALARM_MAX];
    CHECK_EQ_INT(sizeof want / sizeof want[0], ST_SK_AL_N);
    for (size_t i = 0; i < sizeof want / sizeof want[0]; i++) {
        const st_sk_alarm_t a = want[i].a;
        CHECK_EQ_INT(a, (st_sk_alarm_t)i);
        CHECK(strcmp(st_sk_alarm_path(a), want[i].path) == 0);
        CHECK(strlen(want[i].path) < 96); /* ESPOS_SK_PATH_MAX */
        for (size_t j = 0; j < i; j++) {
            CHECK(strcmp(want[i].path, want[j].path) != 0);
        }
        CHECK_EQ_INT(st_sk_format_alarm(a, ST_SK_NOTE_RAISE, false, b, sizeof b), strlen(want[i].raise));
        CHECK(strcmp(b, want[i].raise) == 0);
        CHECK_EQ_INT(st_sk_format_alarm(a, ST_SK_NOTE_CLEAR, false, b, sizeof b), strlen(clear));
        CHECK(strcmp(b, clear) == 0);
        CHECK_EQ_INT(st_sk_format_alarm(a, ST_SK_NOTE_CLEAR, true, b, sizeof b), strlen(clear));
        CHECK_EQ_INT(st_sk_format_alarm(a, ST_SK_NOTE_NONE, false, b, sizeof b), 0);
        CHECK_EQ_INT(b[0], 0);
        /* silenced: still raised, without sound */
        {
            /* the raise with "method":["visual"]: same state and message */
            char silenced[ST_SK_JSON_ALARM_MAX];
            const char *m = strstr(want[i].raise, "[\"visual\",\"sound\"]");
            CHECK(m != NULL);
            if (m) {
                snprintf(silenced, sizeof silenced, "%.*s[\"visual\"]%s", (int)(m - want[i].raise), want[i].raise,
                         m + strlen("[\"visual\",\"sound\"]"));
                CHECK_EQ_INT(st_sk_format_alarm(a, ST_SK_NOTE_RAISE, true, b, sizeof b), strlen(silenced));
                CHECK(strcmp(b, silenced) == 0);
            }
        }
        /* exact fit, one short */
        const size_t len = strlen(want[i].raise);
        CHECK_EQ_INT(st_sk_format_alarm(a, ST_SK_NOTE_RAISE, false, b, len + 1), len);
        memset(b, 'x', sizeof b);
        CHECK_EQ_INT(st_sk_format_alarm(a, ST_SK_NOTE_RAISE, false, b, len), 0);
        CHECK_EQ_INT(b[0], 0);
        CHECK(b[len] == 'x');
    }
    CHECK(st_sk_alarm_path(ST_SK_AL_N) == NULL);
    CHECK(st_sk_alarm_path((st_sk_alarm_t)-1) == NULL);
    CHECK_EQ_INT(st_sk_format_alarm(ST_SK_AL_N, ST_SK_NOTE_RAISE, false, b, sizeof b), 0);
    CHECK_EQ_INT(st_sk_format_alarm(ST_SK_AL_MOB, ST_SK_NOTE_RAISE, false, NULL, 0), 0);
    CHECK_EQ_INT(st_sk_format_alarm(ST_SK_AL_MOB, ST_SK_NOTE_RAISE, false, b, 0), 0);
}

static void test_alarm_bits(void)
{
    /* 00 */
    CHECK_EQ_INT(st_sk_depth_alarm_bits(0), 0);
    CHECK_EQ_INT(st_sk_depth_alarm_bits(ST_DF_SHALLOW_ALARM), AB(SHALLOW));
    CHECK_EQ_INT(st_sk_depth_alarm_bits(ST_DF_DEEP_ALARM), AB(DEEP));
    CHECK_EQ_INT(st_sk_depth_alarm_bits(ST_DF_ANCHOR_ALARM), AB(ANCHOR));
    CHECK_EQ_INT(st_sk_depth_alarm_bits(0xFFFFFFFFu), AB(SHALLOW) | AB(DEEP) | AB(ANCHOR));
    /* 84 */
    CHECK_EQ_INT(st_sk_pilot_alarm_bits(0), 0);
    CHECK_EQ_INT(st_sk_pilot_alarm_bits(ST_DF_OFF_COURSE), AB(OFF_COURSE));
    CHECK_EQ_INT(st_sk_pilot_alarm_bits(ST_DF_WIND_SHIFT), AB(WIND_SHIFT));
    CHECK_EQ_INT(st_sk_pilot_alarm_bits(0xFFFFFFFFu), AB(OFF_COURSE) | AB(WIND_SHIFT));
    /* 66: Knauf's X (apparent) and Y (true) bits */
    CHECK_EQ_INT(st_sk_wind_alarm_bits(0x00), 0);
    CHECK_EQ_INT(st_sk_wind_alarm_bits(0x80), AB(AWA_LOW));
    CHECK_EQ_INT(st_sk_wind_alarm_bits(0x40), AB(AWA_HIGH));
    CHECK_EQ_INT(st_sk_wind_alarm_bits(0x20), AB(AWS_LOW));
    CHECK_EQ_INT(st_sk_wind_alarm_bits(0x10), AB(AWS_HIGH));
    CHECK_EQ_INT(st_sk_wind_alarm_bits(0x08), AB(TWA_LOW));
    CHECK_EQ_INT(st_sk_wind_alarm_bits(0x04), AB(TWA_HIGH));
    CHECK_EQ_INT(st_sk_wind_alarm_bits(0x02), AB(TWS_LOW));
    CHECK_EQ_INT(st_sk_wind_alarm_bits(0x01), AB(TWS_HIGH));
    CHECK_EQ_INT(st_sk_wind_alarm_bits(0x81), AB(AWA_LOW) | AB(TWS_HIGH));
    CHECK_EQ_INT(st_sk_wind_alarm_bits(0xFF), AB(AWA_LOW) | AB(AWA_HIGH) | AB(AWS_LOW) | AB(AWS_HIGH) |
                                                  AB(TWA_LOW) | AB(TWA_HIGH) | AB(TWS_LOW) | AB(TWS_HIGH));
    CHECK_EQ_INT(st_sk_wind_alarm_bits(0x100), 0); /* only XY */
    /* 83: Knauf's XX 1 and 8; the other bits are not alarms */
    CHECK_EQ_INT(st_sk_course_alarm_bits(0x00), 0);
    CHECK_EQ_INT(st_sk_course_alarm_bits(ST_PF_AUTO_RELEASE), AB(AUTO_RELEASE));
    CHECK_EQ_INT(st_sk_course_alarm_bits(ST_PF_DRIVE_STOPPED), AB(DRIVE_STOPPED));
    CHECK_EQ_INT(st_sk_course_alarm_bits(0x09), AB(AUTO_RELEASE) | AB(DRIVE_STOPPED));
    CHECK_EQ_INT(st_sk_course_alarm_bits(0xF6), 0);
    CHECK_EQ_INT(st_sk_course_alarm_bits(0xFF), AB(AUTO_RELEASE) | AB(DRIVE_STOPPED));
    CHECK_EQ_INT(st_sk_course_alarm_bits(0x06), 0); /* a turn confirmation is no failure */
    /* 83: the turn confirmations (bus capture: 06 port, 02 starboard) */
    CHECK_EQ_INT(st_sk_track_alarm_bits(0x00), 0);
    CHECK_EQ_INT(st_sk_track_alarm_bits(0x06), AB(TURN_PORT));
    CHECK_EQ_INT(st_sk_track_alarm_bits(0x02), AB(TURN_STBD));
    CHECK_EQ_INT(st_sk_track_alarm_bits(0x04), 0); /* the side alone confirms nothing */
    CHECK_EQ_INT(st_sk_track_alarm_bits(0x09), 0);
    CHECK_EQ_INT(st_sk_track_alarm_bits(0xFF), AB(TURN_PORT));
}

static void test_alarm_notes(void)
{
    st_sk_alarms_t a;
    st_sk_note_t n[ST_SK_AL_N];
    const uint32_t depth = AB(SHALLOW) | AB(DEEP) | AB(ANCHOR);
    const uint32_t wind = st_sk_wind_alarm_bits(0xFF);
    const uint32_t pilot = AB(OFF_COURSE) | AB(WIND_SHIFT);
    CHECK_EQ_INT(ST_SK_DEPTH_ALARM_HOLD_MS, 10000);
    CHECK_EQ_INT(ST_SK_WIND_ALARM_HOLD_MS, 30000);
    CHECK_EQ_INT(ST_SK_PILOT_ALARM_HOLD_MS, 10000);

    /* 00: the first one clears nothing: this run raised none, and one left in
     * Signal K (from before a restart) may be another source's */
    memset(&a, 0, sizeof a);
    CHECK(!st_sk_alarms_restate(&a, n));
    ALARMS(0, 0);
    update_ok(&a, ST_SK_ALG_DEPTH, 0, 0, n);
    ALARMS(0, 0);
    /* the repeats publish nothing */
    update_ok(&a, ST_SK_ALG_DEPTH, 0, 1000, n);
    ALARMS(0, 0);
    /* shallow: raised once, not again while it repeats */
    update_ok(&a, ST_SK_ALG_DEPTH, AB(SHALLOW), 2000, n);
    ALARMS(AB(SHALLOW), 0);
    update_ok(&a, ST_SK_ALG_DEPTH, AB(SHALLOW), 3000, n);
    ALARMS(0, 0);
    /* anchor too; shallow stays */
    update_ok(&a, ST_SK_ALG_DEPTH, AB(SHALLOW) | AB(ANCHOR), 4000, n);
    ALARMS(AB(ANCHOR), 0);
    /* bits of other groups are ignored */
    update_ok(&a, ST_SK_ALG_DEPTH, AB(SHALLOW) | AB(ANCHOR) | AB(MOB) | wind, 4500, n);
    ALARMS(0, 0);
    CHECK(!a.raised[ST_SK_AL_MOB]);
    /* restate after a reconnect */
    CHECK(st_sk_alarms_restate(&a, n));
    ALARMS(AB(SHALLOW) | AB(ANCHOR), 0);
    /* shallow drops: cleared once */
    update_ok(&a, ST_SK_ALG_DEPTH, AB(ANCHOR), 5000, n);
    ALARMS(0, AB(SHALLOW));
    update_ok(&a, ST_SK_ALG_DEPTH, AB(ANCHOR), 6000, n);
    ALARMS(0, 0);
    /* 00 stops: after exactly the hold nothing, 1 ms later the raised one is cleared, once */
    CHECK(!st_sk_alarms_expire(&a, 16000, n));
    ALARMS(0, 0);
    CHECK(st_sk_alarms_expire(&a, 16001, n));
    ALARMS(0, AB(ANCHOR));
    CHECK(!st_sk_alarms_expire(&a, 30000, n));
    CHECK(!st_sk_alarms_restate(&a, n));
    /* the next 00 after the hold: only what is on */
    update_ok(&a, ST_SK_ALG_DEPTH, AB(DEEP), 40000, n);
    ALARMS(AB(DEEP), 0);
    /* nothing raised when the hold runs out: nothing to publish */
    update_ok(&a, ST_SK_ALG_DEPTH, 0, 41000, n);
    ALARMS(0, AB(DEEP));
    CHECK(!st_sk_alarms_expire(&a, 60000, n));
    /* empty state never expires */
    memset(&a, 0, sizeof a);
    CHECK(!st_sk_alarms_expire(&a, 1000000, n));

    /* 66: the end (00) is sent once, then nothing: cleared at once; 30 s hold */
    memset(&a, 0, sizeof a);
    update_ok(&a, ST_SK_ALG_WIND, st_sk_wind_alarm_bits(0x01), 0, n);
    ALARMS(AB(TWS_HIGH), 0);
    update_ok(&a, ST_SK_ALG_WIND, st_sk_wind_alarm_bits(0x01), 1000, n);
    ALARMS(0, 0);
    update_ok(&a, ST_SK_ALG_WIND, st_sk_wind_alarm_bits(0x41), 2000, n);
    ALARMS(AB(AWA_HIGH), 0);
    update_ok(&a, ST_SK_ALG_WIND, st_sk_wind_alarm_bits(0x00), 3000, n);
    ALARMS(0, AB(AWA_HIGH) | AB(TWS_HIGH));
    /* a missed end: cleared after 30 s without 66, the other groups untouched */
    update_ok(&a, ST_SK_ALG_WIND, st_sk_wind_alarm_bits(0x80), 10000, n);
    ALARMS(AB(AWA_LOW), 0);
    update_ok(&a, ST_SK_ALG_DEPTH, AB(SHALLOW), 10000, n);
    ALARMS(AB(SHALLOW), 0);
    update_ok(&a, ST_SK_ALG_DEPTH, AB(SHALLOW), 39000, n); /* 00 keeps coming */
    CHECK(!st_sk_alarms_expire(&a, 40000, n));
    CHECK(st_sk_alarms_expire(&a, 40001, n));
    ALARMS(0, AB(AWA_LOW));
    CHECK(a.raised[ST_SK_AL_SHALLOW]);
    /* both groups at once */
    update_ok(&a, ST_SK_ALG_WIND, st_sk_wind_alarm_bits(0x02), 41000, n);
    ALARMS(AB(TWS_LOW), 0);
    CHECK(st_sk_alarms_expire(&a, 80000, n));
    ALARMS(0, AB(SHALLOW) | AB(TWS_LOW));

    /* 84: off course and wind shift, 10 s hold; the first one never clears an
     * autopilot provider's alarm on the same path */
    memset(&a, 0, sizeof a);
    update_ok(&a, ST_SK_ALG_PILOT, 0, 0, n);
    ALARMS(0, 0);
    update_ok(&a, ST_SK_ALG_PILOT, AB(OFF_COURSE), 0, n);
    ALARMS(AB(OFF_COURSE), 0);
    update_ok(&a, ST_SK_ALG_PILOT, pilot, 500, n);
    ALARMS(AB(WIND_SHIFT), 0);
    update_ok(&a, ST_SK_ALG_PILOT, AB(WIND_SHIFT), 1000, n);
    ALARMS(0, AB(OFF_COURSE));
    CHECK(st_sk_alarms_expire(&a, 11001, n));
    ALARMS(0, AB(WIND_SHIFT));

    /* 83: course computer failures, cleared by XX 0 or after 30 s without 83;
     * the other groups are untouched */
    CHECK_EQ_INT(ST_SK_COURSE_ALARM_HOLD_MS, 30000);
    memset(&a, 0, sizeof a);
    update_ok(&a, ST_SK_ALG_COURSE, st_sk_course_alarm_bits(0x00), 0, n); /* after power-up */
    ALARMS(0, 0);
    update_ok(&a, ST_SK_ALG_DEPTH, AB(SHALLOW), 0, n);
    ALARMS(AB(SHALLOW), 0);
    update_ok(&a, ST_SK_ALG_COURSE, st_sk_course_alarm_bits(ST_PF_AUTO_RELEASE), 1000, n);
    ALARMS(AB(AUTO_RELEASE), 0);
    update_ok(&a, ST_SK_ALG_COURSE, st_sk_course_alarm_bits(ST_PF_AUTO_RELEASE), 2000, n); /* repeats */
    ALARMS(0, 0);
    update_ok(&a, ST_SK_ALG_COURSE, st_sk_course_alarm_bits(ST_PF_DRIVE_STOPPED), 3000, n);
    ALARMS(AB(DRIVE_STOPPED), AB(AUTO_RELEASE));
    update_ok(&a, ST_SK_ALG_COURSE, st_sk_course_alarm_bits(0x00), 4000, n); /* cleared */
    ALARMS(0, AB(DRIVE_STOPPED));
    CHECK(a.raised[ST_SK_AL_SHALLOW]);
    update_ok(&a, ST_SK_ALG_DEPTH, AB(SHALLOW), 4000, n);
    update_ok(&a, ST_SK_ALG_COURSE, st_sk_course_alarm_bits(ST_PF_DRIVE_STOPPED), 5000, n);
    ALARMS(AB(DRIVE_STOPPED), 0);
    update_ok(&a, ST_SK_ALG_DEPTH, AB(SHALLOW), 13000, n);
    update_ok(&a, ST_SK_ALG_DEPTH, AB(SHALLOW), 25000, n);
    CHECK(!st_sk_alarms_expire(&a, 35000, n)); /* 30 s since the last 83: still held */
    ALARMS(0, 0);
    update_ok(&a, ST_SK_ALG_DEPTH, AB(SHALLOW), 35000, n);
    CHECK(st_sk_alarms_expire(&a, 35001, n)); /* the course computer went quiet */
    ALARMS(0, AB(DRIVE_STOPPED));
    CHECK(a.raised[ST_SK_AL_SHALLOW]);
    /* a 68 acknowledgement has no code for these: it does not silence them */
    update_ok(&a, ST_SK_ALG_COURSE, st_sk_course_alarm_bits(ST_PF_AUTO_RELEASE), 36000, n);
    ALARMS(AB(AUTO_RELEASE), 0);
    for (int32_t c = ST_ACK_SHALLOW + 1; c <= ST_ACK_AWA_LOW; c++) {
        CHECK(!st_sk_alarms_ack(&a, c, n));
    }
    CHECK(!a.silenced[ST_SK_AL_AUTO_RELEASE]);
    /* turned off: cleared at once, the other groups untouched */
    CHECK(st_sk_alarms_stop(&a, ST_SK_ALG_COURSE, n));
    ALARMS(0, AB(AUTO_RELEASE));
    CHECK(a.raised[ST_SK_AL_SHALLOW]);

    /* 83 turn confirmations: their own group with a 5 s hold, since the
     * autopilot stops sending 83 once the turn is confirmed (bus capture);
     * the side can change; the failures are untouched */
    CHECK_EQ_INT(ST_SK_TRACK_ALARM_HOLD_MS, 5000);
    memset(&a, 0, sizeof a);
    update_ok(&a, ST_SK_ALG_COURSE, st_sk_course_alarm_bits(0x07), 0, n);
    ALARMS(AB(AUTO_RELEASE), 0);
    update_ok(&a, ST_SK_ALG_TRACK, st_sk_track_alarm_bits(0x07), 0, n);
    ALARMS(AB(TURN_PORT), 0);
    update_ok(&a, ST_SK_ALG_TRACK, st_sk_track_alarm_bits(0x06), 1000, n);
    ALARMS(0, 0);
    update_ok(&a, ST_SK_ALG_TRACK, st_sk_track_alarm_bits(0x02), 2000, n);
    ALARMS(AB(TURN_STBD), AB(TURN_PORT));
    update_ok(&a, ST_SK_ALG_COURSE, st_sk_course_alarm_bits(0x01), 6000, n); /* keeps the failure group alive */
    CHECK(!st_sk_alarms_expire(&a, 7000, n));
    CHECK(st_sk_alarms_expire(&a, 7001, n)); /* 5 s without a TRACK update */
    ALARMS(0, AB(TURN_STBD));
    CHECK(a.raised[ST_SK_AL_AUTO_RELEASE]);
    update_ok(&a, ST_SK_ALG_TRACK, st_sk_track_alarm_bits(0x00), 8000, n); /* 83 00 */
    ALARMS(0, 0);
    update_ok(&a, ST_SK_ALG_TRACK, st_sk_track_alarm_bits(0x06), 9000, n);
    ALARMS(AB(TURN_PORT), 0);
    CHECK(st_sk_alarms_stop(&a, ST_SK_ALG_TRACK, n)); /* track_confirm turned off */
    ALARMS(0, AB(TURN_PORT));
    CHECK(a.raised[ST_SK_AL_AUTO_RELEASE]);

    /* bad arguments */
    update_ok(&a, ST_SK_ALG_N, depth, 0, n);
    ALARMS(0, 0);
    update_ok(&a, (st_sk_alg_t)-1, depth, 0, n);
    ALARMS(0, 0);
    st_sk_alarms_update(NULL, ST_SK_ALG_DEPTH, depth, 0, n);
    ALARMS(0, 0);
    st_sk_alarms_update(&a, ST_SK_ALG_DEPTH, depth, 0, NULL);
    CHECK(!st_sk_alarms_expire(NULL, 0, n));
    CHECK(!st_sk_alarms_expire(&a, 0, NULL));
    CHECK(!st_sk_alarms_restate(NULL, n));
    ALARMS(0, 0);
    CHECK(!st_sk_alarms_restate(&a, NULL));
    CHECK(!st_sk_alarms_ack(NULL, ST_ACK_SHALLOW, n));
    CHECK(!st_sk_alarms_ack(&a, ST_ACK_SHALLOW, NULL));
}

static void test_alarm_mob(void)
{
    st_sk_alarms_t a;
    st_sk_note_t n[ST_SK_AL_N];

    /* after a start a 36 clears nothing: this run did not raise it */
    memset(&a, 0, sizeof a);
    st_sk_alarms_update(&a, ST_SK_ALG_MOB, 0, 0, n);
    ALARMS(0, 0);
    /* 6E raises once, repeats publish nothing */
    st_sk_alarms_update(&a, ST_SK_ALG_MOB, AB(MOB), 1000, n);
    ALARMS(AB(MOB), 0);
    st_sk_alarms_update(&a, ST_SK_ALG_MOB, AB(MOB), 2000, n);
    ALARMS(0, 0);
    /* never times out, however long nothing arrives */
    CHECK(!st_sk_alarms_expire(&a, 2000 + 24LL * 3600 * 1000, n));
    ALARMS(0, 0);
    CHECK(a.raised[ST_SK_AL_MOB]);
    /* restated after a reconnect */
    CHECK(st_sk_alarms_restate(&a, n));
    ALARMS(AB(MOB), 0);
    /* 68 does not touch it (no alarm code for it) */
    for (int32_t c = 0; c < 16; c++) {
        CHECK(!st_sk_alarms_ack(&a, c, n));
    }
    CHECK(!a.silenced[ST_SK_AL_MOB]);
    /* 36 ends it, once: its clear is held (test_mob_clear), not in out */
    st_sk_alarms_update(&a, ST_SK_ALG_MOB, 0, 3000, n);
    ALARMS(0, 0);
    CHECK(!a.raised[ST_SK_AL_MOB]);
    CHECK_EQ_INT(a.mob_clear, ST_SK_MOBC_HOLD);
    /* the raise was never reported accepted here: the owner is unknown, so it waits for a value */
    CHECK(!st_sk_alarms_mob_step(&a, 3000 + ST_SK_MOB_HOLD_MS, true));
    CHECK_EQ_INT(a.mob_clear, ST_SK_MOBC_WAIT);
    st_sk_alarms_update(&a, ST_SK_ALG_MOB, 0, 4000, n);
    ALARMS(0, 0);
    CHECK(!st_sk_alarms_restate(&a, n));
    /* a second man overboard is raised again */
    st_sk_alarms_update(&a, ST_SK_ALG_MOB, AB(MOB), 5000, n);
    ALARMS(AB(MOB), 0);
}

static void test_alarm_ack(void)
{
    st_sk_alarms_t a;
    st_sk_note_t n[ST_SK_AL_N];
    char b[ST_SK_JSON_ALARM_MAX];
    static const struct {
        int32_t code;
        st_sk_alarm_t alarm;
    } map[] = {
        {ST_ACK_SHALLOW, ST_SK_AL_SHALLOW},   {ST_ACK_DEEP, ST_SK_AL_DEEP},         {ST_ACK_ANCHOR, ST_SK_AL_ANCHOR},
        {ST_ACK_TWS_HIGH, ST_SK_AL_TWS_HIGH}, {ST_ACK_TWS_LOW, ST_SK_AL_TWS_LOW},   {ST_ACK_TWA_HIGH, ST_SK_AL_TWA_HIGH},
        {ST_ACK_TWA_LOW, ST_SK_AL_TWA_LOW},   {ST_ACK_AWS_HIGH, ST_SK_AL_AWS_HIGH}, {ST_ACK_AWS_LOW, ST_SK_AL_AWS_LOW},
        {ST_ACK_AWA_HIGH, ST_SK_AL_AWA_HIGH}, {ST_ACK_AWA_LOW, ST_SK_AL_AWA_LOW},
    };
    /* each code silences its own alarm only, and only while it is raised */
    for (size_t k = 0; k < sizeof map / sizeof map[0]; k++) {
        const st_sk_alg_t g = map[k].alarm <= ST_SK_AL_ANCHOR ? ST_SK_ALG_DEPTH : ST_SK_ALG_WIND;
        memset(&a, 0, sizeof a);
        CHECK(!st_sk_alarms_ack(&a, map[k].code, n)); /* nothing raised */
        ALARMS(0, 0);
        update_ok(&a, ST_SK_ALG_DEPTH, AB(SHALLOW) | AB(DEEP) | AB(ANCHOR), 0, n);
        update_ok(&a, ST_SK_ALG_WIND, st_sk_wind_alarm_bits(0xFF), 0, n);
        CHECK(st_sk_alarms_ack(&a, map[k].code, n));
        ALARMS(ST_SK_ALARM_BIT(map[k].alarm), 0); /* republished, still raised */
        CHECK(a.raised[map[k].alarm] && a.silenced[map[k].alarm]);
        for (int i = 0; i < ST_SK_AL_N; i++) {
            CHECK_EQ_INT(a.silenced[i], i == (int)map[k].alarm);
        }
        CHECK(!st_sk_alarms_ack(&a, map[k].code, n)); /* once */
        ALARMS(0, 0);
        /* repeats of the datagram keep it raised and silenced */
        update_ok(&a, g, g == ST_SK_ALG_DEPTH ? AB(SHALLOW) | AB(DEEP) | AB(ANCHOR) : st_sk_wind_alarm_bits(0xFF),
                            100, n);
        ALARMS(0, 0);
        CHECK(a.silenced[map[k].alarm]);
    }
    /* the silenced state is restated; a new raise sounds again */
    memset(&a, 0, sizeof a);
    update_ok(&a, ST_SK_ALG_DEPTH, AB(SHALLOW), 0, n);
    CHECK(st_sk_alarms_ack(&a, ST_ACK_SHALLOW, n));
    CHECK(st_sk_format_alarm(ST_SK_AL_SHALLOW, n[ST_SK_AL_SHALLOW], a.silenced[ST_SK_AL_SHALLOW], b, sizeof b) > 0);
    CHECK(strcmp(b, "{\"state\":\"alarm\",\"method\":[\"visual\"],\"message\":\"Shallow water\"}") == 0);
    CHECK(st_sk_alarms_restate(&a, n));
    ALARMS(AB(SHALLOW), 0);
    CHECK(a.silenced[ST_SK_AL_SHALLOW]);
    update_ok(&a, ST_SK_ALG_DEPTH, 0, 1000, n);
    ALARMS(0, AB(SHALLOW));
    CHECK(!a.silenced[ST_SK_AL_SHALLOW]);
    update_ok(&a, ST_SK_ALG_DEPTH, AB(SHALLOW), 2000, n);
    ALARMS(AB(SHALLOW), 0);
    CHECK(!a.silenced[ST_SK_AL_SHALLOW]);
    /* a timeout clears the silence too */
    CHECK(st_sk_alarms_ack(&a, ST_ACK_SHALLOW, n));
    CHECK(st_sk_alarms_expire(&a, 20000, n));
    ALARMS(0, AB(SHALLOW));
    CHECK(!a.silenced[ST_SK_AL_SHALLOW]);
    /* unknown codes */
    update_ok(&a, ST_SK_ALG_DEPTH, AB(SHALLOW), 30000, n);
    static const int32_t bad[] = {0, 12, 15, -1, 0x7FFFFFFF};
    for (size_t i = 0; i < sizeof bad / sizeof bad[0]; i++) {
        CHECK(!st_sk_alarms_ack(&a, bad[i], n));
        ALARMS(0, 0);
    }
    /* 84 alarms have no acknowledgement code: they are never silenced */
    update_ok(&a, ST_SK_ALG_PILOT, AB(OFF_COURSE) | AB(WIND_SHIFT), 30000, n);
    for (int32_t c = 0; c < 16; c++) {
        (void)st_sk_alarms_ack(&a, c, n);
    }
    CHECK(!a.silenced[ST_SK_AL_OFF_COURSE] && !a.silenced[ST_SK_AL_WIND_SHIFT]);
}

/* A datagram's mode turned off: its group's raised alarms are cleared once, the
 * group is emptied (no restate, no expire, the next datagram is the first),
 * the other groups are untouched. */
static void test_alarm_stop(void)
{
    st_sk_alarms_t a;
    st_sk_note_t n[ST_SK_AL_N];
    /* which datagram's mode gates which group */
    CHECK_EQ_INT(st_sk_alarm_group_of(0x00), ST_SK_ALG_DEPTH);
    CHECK_EQ_INT(st_sk_alarm_group_of(0x66), ST_SK_ALG_WIND);
    CHECK_EQ_INT(st_sk_alarm_group_of(0x84), ST_SK_ALG_PILOT);
    CHECK_EQ_INT(st_sk_alarm_group_of(0x83), ST_SK_ALG_COURSE);
    CHECK_EQ_INT(st_sk_alarm_group_of(0x6E), ST_SK_ALG_MOB);
    CHECK_EQ_INT(st_sk_alarm_group_of(0x9E), -1);
    CHECK(ST_SK_ALG_TRACK != ST_SK_ALG_COURSE); /* 83's second group, gated in st_sk.c */
    CHECK_EQ_INT(st_sk_alarm_group_of(0x68), -1); /* only silences */
    CHECK_EQ_INT(st_sk_alarm_group_of(0x36), -1); /* only clears man overboard */
    CHECK_EQ_INT(st_sk_alarm_group_of(0xA2), -1);
    CHECK_EQ_INT(st_sk_alarm_group_of(0x20), -1);

    /* nothing raised: nothing to clear */
    memset(&a, 0, sizeof a);
    CHECK(!st_sk_alarms_stop(&a, ST_SK_ALG_DEPTH, n));
    ALARMS(0, 0);

    /* depth and wind raised, shallow silenced; depth turned off */
    update_ok(&a, ST_SK_ALG_DEPTH, AB(SHALLOW) | AB(ANCHOR), 0, n);
    update_ok(&a, ST_SK_ALG_WIND, AB(AWS_HIGH), 0, n);
    CHECK(st_sk_alarms_ack(&a, ST_ACK_SHALLOW, n));
    CHECK(st_sk_alarms_stop(&a, ST_SK_ALG_DEPTH, n));
    ALARMS(0, AB(SHALLOW) | AB(ANCHOR));
    CHECK(!a.silenced[ST_SK_AL_SHALLOW] && !a.seen[ST_SK_ALG_DEPTH]);
    CHECK(!st_sk_alarms_stop(&a, ST_SK_ALG_DEPTH, n)); /* once */
    ALARMS(0, 0);
    /* the restate after a reconnect has wind only */
    CHECK(st_sk_alarms_restate(&a, n));
    ALARMS(AB(AWS_HIGH), 0);
    /* nothing of depth expires later; wind still does */
    CHECK(st_sk_alarms_expire(&a, ST_SK_WIND_ALARM_HOLD_MS + 1, n));
    ALARMS(0, AB(AWS_HIGH));
    /* turned on again: the next 00 raises what is on, clears nothing */
    update_ok(&a, ST_SK_ALG_DEPTH, AB(DEEP), 40000, n);
    ALARMS(AB(DEEP), 0);

    /* man overboard: never times out, but turning 6E off clears it */
    memset(&a, 0, sizeof a);
    update_ok(&a, ST_SK_ALG_MOB, AB(MOB), 0, n);
    ALARMS(AB(MOB), 0);
    CHECK(!st_sk_alarms_stop(&a, ST_SK_ALG_PILOT, n)); /* another group: untouched */
    CHECK(a.raised[ST_SK_AL_MOB]);
    CHECK(!st_sk_alarms_stop(&a, ST_SK_ALG_MOB, n)); /* its clear is held (test_mob_clear) */
    ALARMS(0, 0);
    CHECK(!a.raised[ST_SK_AL_MOB]);
    CHECK_EQ_INT(a.mob_clear, ST_SK_MOBC_HOLD);
    CHECK(!st_sk_alarms_restate(&a, n));

    /* bad arguments */
    CHECK(!st_sk_alarms_stop(NULL, ST_SK_ALG_DEPTH, n));
    ALARMS(0, 0);
    CHECK(!st_sk_alarms_stop(&a, ST_SK_ALG_N, n));
    CHECK(!st_sk_alarms_stop(&a, (st_sk_alg_t)-1, n));
    CHECK(!st_sk_alarms_stop(&a, ST_SK_ALG_DEPTH, NULL));
}

/* The value of a notifications.mob update. */
static void test_mob_parse(void)
{
    CHECK_EQ_INT(st_sk_parse_mob("null"), ST_SK_MOB_SK_CLEARED);
    CHECK_EQ_INT(st_sk_parse_mob("{\"state\":\"normal\",\"method\":[],\"message\":\"\"}"), ST_SK_MOB_SK_CLEARED);
    CHECK_EQ_INT(st_sk_parse_mob("{\"state\" : \"nominal\" }"), ST_SK_MOB_SK_CLEARED);
    CHECK_EQ_INT(st_sk_parse_mob("{\"state\":\"emergency\",\"method\":[\"visual\"],\"message\":\"Man overboard\"}"),
                 ST_SK_MOB_SK_RAISED);
    CHECK_EQ_INT(st_sk_parse_mob("{\"state\":\"normal \"}"), ST_SK_MOB_SK_RAISED); /* as written */
    CHECK_EQ_INT(st_sk_parse_mob("{\"state\":\"Normal\"}"), ST_SK_MOB_SK_RAISED);
    CHECK_EQ_INT(st_sk_parse_mob("{\"state\":\"xxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxnormal\"}"), ST_SK_MOB_SK_RAISED);
    CHECK_EQ_INT(st_sk_parse_mob("{}"), ST_SK_MOB_SK_BAD);
    CHECK_EQ_INT(st_sk_parse_mob("{\"state\":1}"), ST_SK_MOB_SK_BAD);
    CHECK_EQ_INT(st_sk_parse_mob("{\"state\":\"normal\",\"state\":\"alarm\"}"), ST_SK_MOB_SK_BAD);
    CHECK_EQ_INT(st_sk_parse_mob("{\"state\":\"normal\",\"x\":[}"), ST_SK_MOB_SK_BAD);
    CHECK_EQ_INT(st_sk_parse_mob(""), ST_SK_MOB_SK_BAD);
    CHECK_EQ_INT(st_sk_parse_mob(NULL), ST_SK_MOB_SK_BAD);
}

/* Our man overboard's clear: held, sent live only while the path is ours,
 * after a reconnect only once the first value shows it. */
static void test_mob_clear(void)
{
    st_sk_alarms_t a;
    st_sk_note_t n[ST_SK_AL_N];
    uint32_t gen = 1;
    CHECK_EQ_INT(ST_SK_MOB_HOLD_MS, 2000);
    CHECK_EQ_INT(ST_SK_MOB_PENDING_MS, 10000);
/* a man overboard raised at t, accepted, our echo seen on the connection */
#define MOB_RAISED(t)                                                   \
    do {                                                                \
        st_sk_alarms_update(&a, ST_SK_ALG_MOB, AB(MOB), (t), n);        \
        st_sk_alarms_sent(&a, ST_SK_AL_MOB, ST_SK_NOTE_RAISE, true);    \
        st_sk_alarms_mob_seen(&a, true, ST_SK_MOB_SK_RAISED, gen);      \
    } while (0)

    memset(&a, 0, sizeof a);
    st_sk_alarms_mob_connection(&a, gen, 0);
    CHECK(!st_sk_alarms_mob_step(&a, 0, true));

    /* the 36: nothing at once, held, then sent; a rejected send is asked again */
    st_sk_alarms_update(&a, ST_SK_ALG_MOB, AB(MOB), 0, n);
    ALARMS(AB(MOB), 0);
    st_sk_alarms_sent(&a, ST_SK_AL_MOB, ST_SK_NOTE_RAISE, true);
    CHECK_EQ_INT(a.mob_owner, ST_SK_MOB_OWNER_OURS); /* accepted: ours */
    st_sk_alarms_update(&a, ST_SK_ALG_MOB, 0, 1000, n);
    ALARMS(0, 0);
    CHECK(!a.raised[ST_SK_AL_MOB] && !st_sk_alarms_restate(&a, n));
    CHECK_EQ_INT(a.mob_clear, ST_SK_MOBC_HOLD);
    CHECK(!st_sk_alarms_mob_step(&a, 1000 + ST_SK_MOB_HOLD_MS - 1, true));
    CHECK(st_sk_alarms_mob_step(&a, 1000 + ST_SK_MOB_HOLD_MS, true));
    st_sk_alarms_mob_sent(&a, false);
    /* a rejected clear: asked again at most every ST_SK_ALARM_RETRY_MS (the step runs on every datagram) */
    for (int64_t t = 3000; t < 3000 + ST_SK_ALARM_RETRY_MS; t += 50) {
        CHECK(!st_sk_alarms_mob_step(&a, t, true));
    }
    CHECK(st_sk_alarms_mob_step(&a, 4000, true));
    st_sk_alarms_mob_sent(&a, true);
    CHECK_EQ_INT(a.mob_clear, ST_SK_MOBC_NONE);
    CHECK(!st_sk_alarms_mob_step(&a, 5000, true));

    /* another source writes during the hold: dropped */
    MOB_RAISED(6000);
    st_sk_alarms_update(&a, ST_SK_ALG_MOB, 0, 7000, n);
    st_sk_alarms_mob_seen(&a, false, ST_SK_MOB_SK_RAISED, gen);
    CHECK(!st_sk_alarms_mob_step(&a, 7100, true));
    CHECK_EQ_INT(a.mob_clear, ST_SK_MOBC_NONE);
    /* a 36 after another source wrote: dropped at once */
    MOB_RAISED(8000);
    st_sk_alarms_mob_seen(&a, false, ST_SK_MOB_SK_CLEARED, gen); /* a clear in Signal K */
    CHECK(a.raised[ST_SK_AL_MOB]); /* the bus decides: restated on the next connection */
    {
        st_sk_alarms_t next = a;
        st_sk_alarms_mob_connection(&next, gen + 1, 8000);
        CHECK(st_sk_alarms_restate(&next, n));
        ALARMS(AB(MOB), 0);
    }
    st_sk_alarms_update(&a, ST_SK_ALG_MOB, AB(MOB), 8500, n); /* a repeat: nothing */
    ALARMS(0, 0);
    st_sk_alarms_update(&a, ST_SK_ALG_MOB, 0, 9000, n);
    CHECK_EQ_INT(a.mob_clear, ST_SK_MOBC_NONE);
    /* our echo after theirs: ours again */
    MOB_RAISED(10000);
    st_sk_alarms_mob_seen(&a, false, ST_SK_MOB_SK_RAISED, gen);
    st_sk_alarms_mob_seen(&a, true, ST_SK_MOB_SK_RAISED, gen);
    st_sk_alarms_update(&a, ST_SK_ALG_MOB, 0, 11000, n);
    CHECK_EQ_INT(a.mob_clear, ST_SK_MOBC_HOLD);
    /* our own clear seen during the hold (already clear there): dropped */
    st_sk_alarms_mob_seen(&a, true, ST_SK_MOB_SK_CLEARED, gen);
    CHECK(!st_sk_alarms_mob_step(&a, 11000 + ST_SK_MOB_HOLD_MS, true));
    CHECK_EQ_INT(a.mob_clear, ST_SK_MOBC_NONE);
    /* a bad value of ours changes nothing */
    MOB_RAISED(12000);
    st_sk_alarms_mob_seen(&a, true, ST_SK_MOB_SK_BAD, gen);
    CHECK_EQ_INT(a.mob_owner, ST_SK_MOB_OWNER_OURS);
    /* a new raise during the hold ends the held clear */
    st_sk_alarms_update(&a, ST_SK_ALG_MOB, 0, 13000, n);
    CHECK_EQ_INT(a.mob_clear, ST_SK_MOBC_HOLD);
    st_sk_alarms_update(&a, ST_SK_ALG_MOB, AB(MOB), 13500, n);
    ALARMS(AB(MOB), 0);
    CHECK_EQ_INT(a.mob_clear, ST_SK_MOBC_NONE);
    st_sk_alarms_sent(&a, ST_SK_AL_MOB, ST_SK_NOTE_RAISE, true);
    /* ... also one that comes after the hold's deadline but before the clear
     * was stepped: on_rx() applies the datagram before it steps the clear */
    st_sk_alarms_update(&a, ST_SK_ALG_MOB, 0, 14000, n);
    st_sk_alarms_update(&a, ST_SK_ALG_MOB, AB(MOB), 14000 + ST_SK_MOB_HOLD_MS + 500, n);
    ALARMS(AB(MOB), 0);
    CHECK(!st_sk_alarms_mob_step(&a, 14000 + ST_SK_MOB_HOLD_MS + 500, true));
    CHECK_EQ_INT(a.mob_clear, ST_SK_MOBC_NONE);
    st_sk_alarms_sent(&a, ST_SK_AL_MOB, ST_SK_NOTE_RAISE, true);

    /* offline when the hold ends: waits however long; on the next connection
     * the owner of the old one is void, the first value decides */
    st_sk_alarms_update(&a, ST_SK_ALG_MOB, 0, 20000, n);
    CHECK(!st_sk_alarms_mob_step(&a, 30000, false));
    CHECK(!st_sk_alarms_mob_step(&a, 1000000, false));
    CHECK_EQ_INT(a.mob_clear, ST_SK_MOBC_WAIT);
    st_sk_alarms_mob_connection(&a, ++gen, 2000000);
    CHECK(!st_sk_alarms_mob_step(&a, 2000000, true)); /* our raise was seen on the old one */
    CHECK_EQ_INT(a.mob_clear, ST_SK_MOBC_WAIT);
    st_sk_alarms_mob_seen(&a, true, ST_SK_MOB_SK_RAISED, gen);
    CHECK(st_sk_alarms_mob_step(&a, 2001000, true));
    st_sk_alarms_mob_sent(&a, true);
    /* ... another source's value: dropped */
    MOB_RAISED(2100000);
    st_sk_alarms_update(&a, ST_SK_ALG_MOB, 0, 2101000, n);
    CHECK(!st_sk_alarms_mob_step(&a, 2104000, false));
    st_sk_alarms_mob_connection(&a, ++gen, 2105000);
    st_sk_alarms_mob_seen(&a, false, ST_SK_MOB_SK_RAISED, gen);
    CHECK(!st_sk_alarms_mob_step(&a, 2105000, true));
    CHECK_EQ_INT(a.mob_clear, ST_SK_MOBC_NONE);
    /* ... our own clear: dropped (it landed) */
    MOB_RAISED(2200000);
    st_sk_alarms_update(&a, ST_SK_ALG_MOB, 0, 2201000, n);
    CHECK(!st_sk_alarms_mob_step(&a, 2204000, false));
    st_sk_alarms_mob_connection(&a, ++gen, 2205000);
    st_sk_alarms_mob_seen(&a, true, ST_SK_MOB_SK_CLEARED, gen);
    CHECK(!st_sk_alarms_mob_step(&a, 2205000, true));
    CHECK_EQ_INT(a.mob_clear, ST_SK_MOBC_NONE);
    /* ... no value: dropped ST_SK_MOB_PENDING_MS after the reconnect */
    MOB_RAISED(2300000);
    st_sk_alarms_update(&a, ST_SK_ALG_MOB, 0, 2301000, n);
    CHECK(!st_sk_alarms_mob_step(&a, 2304000, false));
    st_sk_alarms_mob_connection(&a, ++gen, 2305000);
    CHECK(!st_sk_alarms_mob_step(&a, 2305000 + ST_SK_MOB_PENDING_MS, true));
    CHECK_EQ_INT(a.mob_clear, ST_SK_MOBC_WAIT);
    CHECK(!st_sk_alarms_mob_step(&a, 2305001 + ST_SK_MOB_PENDING_MS, true));
    CHECK_EQ_INT(a.mob_clear, ST_SK_MOBC_NONE);
    /* ... offline again while waiting: the window restarts once up */
    MOB_RAISED(2400000);
    st_sk_alarms_update(&a, ST_SK_ALG_MOB, 0, 2401000, n);
    CHECK(!st_sk_alarms_mob_step(&a, 2404000, false));
    st_sk_alarms_mob_connection(&a, ++gen, 2405000);
    CHECK(!st_sk_alarms_mob_step(&a, 2406000, false));
    CHECK(!st_sk_alarms_mob_step(&a, 9000000, true)); /* starts the window */
    CHECK_EQ_INT(a.mob_clear, ST_SK_MOBC_WAIT);
    CHECK(!st_sk_alarms_mob_step(&a, 9000001 + ST_SK_MOB_PENDING_MS, true));
    CHECK_EQ_INT(a.mob_clear, ST_SK_MOBC_NONE);

    /* generations: the first value of a new connection can arrive before the
     * housekeeping sees the reconnect; it counts once it does */
    MOB_RAISED(9100000);
    st_sk_alarms_update(&a, ST_SK_ALG_MOB, 0, 9101000, n);
    CHECK(!st_sk_alarms_mob_step(&a, 9104000, false));
    st_sk_alarms_mob_seen(&a, true, ST_SK_MOB_SK_RAISED, gen + 1); /* the new connection's value */
    CHECK(!st_sk_alarms_mob_step(&a, 9104500, true)); /* not yet: housekeeping is on the old one */
    st_sk_alarms_mob_connection(&a, ++gen, 9105000);
    CHECK(st_sk_alarms_mob_step(&a, 9105000, true)); /* it survives the reset */
    st_sk_alarms_mob_sent(&a, true);
    /* ... a value of an older connection does not count on the new one */
    MOB_RAISED(9200000);
    st_sk_alarms_update(&a, ST_SK_ALG_MOB, 0, 9201000, n);
    CHECK(!st_sk_alarms_mob_step(&a, 9204000, false));
    st_sk_alarms_mob_connection(&a, ++gen, 9205000);
    st_sk_alarms_mob_seen(&a, true, ST_SK_MOB_SK_RAISED, gen - 1); /* late, of the old one */
    CHECK(!st_sk_alarms_mob_step(&a, 9205000, true));
    CHECK_EQ_INT(a.mob_clear, ST_SK_MOBC_WAIT);
    st_sk_alarms_mob_connection(&a, gen, 9206000); /* the same one again: nothing changes */
    CHECK_EQ_INT(a.mob_clear, ST_SK_MOBC_WAIT);
    st_sk_alarms_mob_seen(&a, true, ST_SK_MOB_SK_RAISED, gen);
    CHECK(st_sk_alarms_mob_step(&a, 9207000, true));
    /* ... a send about to go when a reconnect comes (no event needed: the
     * housekeeping polls the count): never with the old owner */
    st_sk_alarms_mob_sent(&a, false);
    CHECK_EQ_INT(a.mob_clear, ST_SK_MOBC_SEND);
    st_sk_alarms_mob_connection(&a, ++gen, 9208000);
    CHECK_EQ_INT(a.mob_clear, ST_SK_MOBC_WAIT);
    CHECK(!st_sk_alarms_mob_step(&a, 9208000, true));
    st_sk_alarms_mob_seen(&a, true, ST_SK_MOB_SK_RAISED, gen);
    CHECK(st_sk_alarms_mob_step(&a, 9209000, true));
    st_sk_alarms_mob_sent(&a, true);
    /* ... a SEND whose owner is stale without a connection call (offline):
     * not sent */
    MOB_RAISED(9300000);
    st_sk_alarms_update(&a, ST_SK_ALG_MOB, 0, 9301000, n);
    CHECK(st_sk_alarms_mob_step(&a, 9304000, true));
    st_sk_alarms_mob_sent(&a, false);
    CHECK(!st_sk_alarms_mob_step(&a, 9305000, false));
    CHECK_EQ_INT(a.mob_clear, ST_SK_MOBC_SEND);
    st_sk_alarms_mob_connection(&a, ++gen, 9306000);
    CHECK(!st_sk_alarms_mob_step(&a, 9306000, true));
    st_sk_alarms_mob_seen(&a, false, ST_SK_MOB_SK_RAISED, gen);
    CHECK(!st_sk_alarms_mob_step(&a, 9307000, true));
    CHECK_EQ_INT(a.mob_clear, ST_SK_MOBC_NONE);

    /* a reconnect during the hold keeps its deadline, and needs the new
     * connection's value too */
    MOB_RAISED(9400000);
    st_sk_alarms_update(&a, ST_SK_ALG_MOB, 0, 9401000, n);
    st_sk_alarms_mob_connection(&a, ++gen, 9401500);
    CHECK_EQ_INT(a.mob_clear, ST_SK_MOBC_HOLD);
    st_sk_alarms_mob_seen(&a, true, ST_SK_MOB_SK_RAISED, gen);
    CHECK(!st_sk_alarms_mob_step(&a, 9401000 + ST_SK_MOB_HOLD_MS - 1, true)); /* the hold runs on */
    CHECK(st_sk_alarms_mob_step(&a, 9401000 + ST_SK_MOB_HOLD_MS, true));
    st_sk_alarms_mob_sent(&a, true);
    /* ... the hold ends, the new connection shows nothing yet: waits */
    MOB_RAISED(9500000);
    st_sk_alarms_update(&a, ST_SK_ALG_MOB, 0, 9501000, n);
    st_sk_alarms_mob_connection(&a, ++gen, 9501500);
    CHECK(!st_sk_alarms_mob_step(&a, 9501000 + ST_SK_MOB_HOLD_MS, true));
    CHECK_EQ_INT(a.mob_clear, ST_SK_MOBC_WAIT);
    st_sk_alarms_mob_seen(&a, true, ST_SK_MOB_SK_RAISED, gen);
    CHECK(st_sk_alarms_mob_step(&a, 9504000, true));
    st_sk_alarms_mob_sent(&a, true);

    /* a hold that ends with the owner unknown (our raise never accepted) */
    memset(&a, 0, sizeof a);
    st_sk_alarms_mob_connection(&a, gen, 0);
    st_sk_alarms_update(&a, ST_SK_ALG_MOB, AB(MOB), 0, n);
    st_sk_alarms_update(&a, ST_SK_ALG_MOB, 0, 1000, n);
    CHECK(!st_sk_alarms_mob_step(&a, 1000 + ST_SK_MOB_HOLD_MS, true));
    CHECK_EQ_INT(a.mob_clear, ST_SK_MOBC_WAIT);
    st_sk_alarms_mob_seen(&a, true, ST_SK_MOB_SK_RAISED, gen);
    CHECK(st_sk_alarms_mob_step(&a, 4000, true));

    /* turning 6E off: held the same way, from the next step */
    memset(&a, 0, sizeof a);
    st_sk_alarms_mob_connection(&a, gen, 0);
    MOB_RAISED(0);
    CHECK(!st_sk_alarms_stop(&a, ST_SK_ALG_MOB, n));
    ALARMS(0, 0);
    CHECK(!st_sk_alarms_mob_step(&a, 50000, true));
    CHECK(!st_sk_alarms_mob_step(&a, 50000 + ST_SK_MOB_HOLD_MS - 1, true));
    CHECK(st_sk_alarms_mob_step(&a, 50000 + ST_SK_MOB_HOLD_MS, true));
    /* ... and not when another source wrote last */
    memset(&a, 0, sizeof a);
    st_sk_alarms_mob_connection(&a, gen, 0);
    MOB_RAISED(0);
    st_sk_alarms_mob_seen(&a, false, ST_SK_MOB_SK_RAISED, gen);
    CHECK(!st_sk_alarms_stop(&a, ST_SK_ALG_MOB, n));
    CHECK_EQ_INT(a.mob_clear, ST_SK_MOBC_NONE);
#undef MOB_RAISED

    CHECK(!st_sk_alarms_mob_step(NULL, 0, true));
    st_sk_alarms_mob_sent(NULL, true);
    st_sk_alarms_mob_seen(NULL, true, ST_SK_MOB_SK_RAISED, gen);
    st_sk_alarms_mob_connection(NULL, 1, 0);
}

/* A publish espos_sk rejects is retried, at most every ST_SK_ALARM_RETRY_MS,
 * until accepted or the state changes; a clear only for a raise of ours that
 * was accepted. */
static void test_alarm_retry(void)
{
    uint32_t gen = 1;
    st_sk_alarms_t a;
    st_sk_note_t n[ST_SK_AL_N];
    CHECK_EQ_INT(ST_SK_ALARM_RETRY_MS, 1000);
    memset(&a, 0, sizeof a);
    st_sk_alarms_mob_connection(&a, gen, 0);
    CHECK(!st_sk_alarms_retry(&a, 0, n));
    ALARMS(0, 0);
    /* a raise rejected: retried at most once a second, however often the
     * housekeeping runs (on every datagram), until accepted */
    st_sk_alarms_update(&a, ST_SK_ALG_DEPTH, AB(SHALLOW), 0, n);
    ALARMS(AB(SHALLOW), 0);
    st_sk_alarms_sent(&a, ST_SK_AL_SHALLOW, ST_SK_NOTE_RAISE, false);
    st_sk_alarms_update(&a, ST_SK_ALG_DEPTH, AB(SHALLOW), 100, n);
    ALARMS(0, 0); /* the repeats publish nothing */
    for (int64_t t = 0; t < ST_SK_ALARM_RETRY_MS; t += 50) {
        CHECK(!st_sk_alarms_retry(&a, t, n)); /* found at 0: the first retry at 1000 */
        ALARMS(0, 0);
    }
    CHECK(st_sk_alarms_retry(&a, 1000, n));
    ALARMS(AB(SHALLOW), 0);
    st_sk_alarms_sent(&a, ST_SK_AL_SHALLOW, ST_SK_NOTE_RAISE, false);
    CHECK(!st_sk_alarms_retry(&a, 1001, n));
    ALARMS(0, 0);
    CHECK(!st_sk_alarms_retry(&a, 1999, n));
    CHECK(st_sk_alarms_retry(&a, 2000, n));
    ALARMS(AB(SHALLOW), 0);
    st_sk_alarms_sent(&a, ST_SK_AL_SHALLOW, ST_SK_NOTE_RAISE, true);
    CHECK(a.posted[ST_SK_AL_SHALLOW]);
    CHECK(!st_sk_alarms_retry(&a, 3000, n));
    ALARMS(0, 0);
    CHECK(!a.retry_armed);
    st_sk_alarms_update(&a, ST_SK_ALG_DEPTH, 0, 3500, n);
    ALARMS(0, AB(SHALLOW)); /* accepted: its clear is published */
    st_sk_alarms_sent(&a, ST_SK_AL_SHALLOW, ST_SK_NOTE_CLEAR, true);
    CHECK(!a.posted[ST_SK_AL_SHALLOW]);

    /* a raise never accepted, then the alarm ends: no clear (nothing of ours
     * is there, and the path may hold another source's alarm), no retry */
    st_sk_alarms_update(&a, ST_SK_ALG_WIND, AB(AWS_HIGH), 4000, n);
    ALARMS(AB(AWS_HIGH), 0);
    st_sk_alarms_sent(&a, ST_SK_AL_AWS_HIGH, ST_SK_NOTE_RAISE, false);
    st_sk_alarms_update(&a, ST_SK_ALG_WIND, 0, 4500, n);
    ALARMS(0, 0);
    CHECK(!a.unsent[ST_SK_AL_AWS_HIGH]);
    CHECK(!st_sk_alarms_retry(&a, 10000, n));
    ALARMS(0, 0);
    /* ... nor when its hold runs out */
    st_sk_alarms_update(&a, ST_SK_ALG_WIND, AB(AWS_LOW), 5000, n);
    st_sk_alarms_sent(&a, ST_SK_AL_AWS_LOW, ST_SK_NOTE_RAISE, false);
    CHECK(!st_sk_alarms_expire(&a, 5001 + ST_SK_WIND_ALARM_HOLD_MS, n));
    ALARMS(0, 0);
    CHECK(!a.unsent[ST_SK_AL_AWS_LOW] && !a.raised[ST_SK_AL_AWS_LOW]);
    /* ... nor when its datagram is turned off */
    st_sk_alarms_update(&a, ST_SK_ALG_PILOT, AB(WIND_SHIFT), 40000, n);
    st_sk_alarms_sent(&a, ST_SK_AL_WIND_SHIFT, ST_SK_NOTE_RAISE, false);
    CHECK(!st_sk_alarms_stop(&a, ST_SK_ALG_PILOT, n));
    ALARMS(0, 0);
    CHECK(!st_sk_alarms_retry(&a, 50000, n));

    /* a rejected clear of an accepted raise: retried the same way */
    st_sk_alarms_update(&a, ST_SK_ALG_PILOT, AB(OFF_COURSE), 60000, n);
    st_sk_alarms_sent(&a, ST_SK_AL_OFF_COURSE, ST_SK_NOTE_RAISE, true);
    st_sk_alarms_update(&a, ST_SK_ALG_PILOT, 0, 61000, n);
    ALARMS(0, AB(OFF_COURSE));
    st_sk_alarms_sent(&a, ST_SK_AL_OFF_COURSE, ST_SK_NOTE_CLEAR, false);
    CHECK(!st_sk_alarms_retry(&a, 61000, n));
    CHECK(st_sk_alarms_retry(&a, 62000, n));
    ALARMS(0, AB(OFF_COURSE));
    st_sk_alarms_sent(&a, ST_SK_AL_OFF_COURSE, ST_SK_NOTE_CLEAR, true);
    CHECK(!a.posted[ST_SK_AL_OFF_COURSE]);
    CHECK(!st_sk_alarms_retry(&a, 63000, n));
    /* a new transition is never held back by the retry period */
    st_sk_alarms_update(&a, ST_SK_ALG_PILOT, AB(OFF_COURSE), 64000, n);
    st_sk_alarms_sent(&a, ST_SK_AL_OFF_COURSE, ST_SK_NOTE_RAISE, true);
    st_sk_alarms_update(&a, ST_SK_ALG_PILOT, 0, 65000, n);
    st_sk_alarms_sent(&a, ST_SK_AL_OFF_COURSE, ST_SK_NOTE_CLEAR, false);
    CHECK(!st_sk_alarms_retry(&a, 65000, n));
    st_sk_alarms_update(&a, ST_SK_ALG_PILOT, AB(OFF_COURSE), 65001, n);
    ALARMS(AB(OFF_COURSE), 0);
    st_sk_alarms_sent(&a, ST_SK_AL_OFF_COURSE, ST_SK_NOTE_RAISE, true);
    CHECK(!st_sk_alarms_retry(&a, 66000, n));
    ALARMS(0, 0);

    /* the man overboard raise: retried until accepted, then the path is ours */
    st_sk_alarms_update(&a, ST_SK_ALG_MOB, AB(MOB), 70000, n);
    st_sk_alarms_sent(&a, ST_SK_AL_MOB, ST_SK_NOTE_RAISE, false);
    CHECK_EQ_INT(a.mob_owner, ST_SK_MOB_OWNER_UNKNOWN);
    CHECK(!st_sk_alarms_retry(&a, 70000, n));
    CHECK(st_sk_alarms_retry(&a, 71000, n));
    ALARMS(AB(MOB), 0);
    st_sk_alarms_sent(&a, ST_SK_AL_MOB, ST_SK_NOTE_RAISE, true);
    CHECK_EQ_INT(a.mob_owner, ST_SK_MOB_OWNER_OURS);
    /* ... not while another source's man overboard is there */
    st_sk_alarms_update(&a, ST_SK_ALG_MOB, 0, 72000, n);
    st_sk_alarms_update(&a, ST_SK_ALG_MOB, AB(MOB), 73000, n);
    st_sk_alarms_sent(&a, ST_SK_AL_MOB, ST_SK_NOTE_RAISE, false);
    st_sk_alarms_mob_seen(&a, false, ST_SK_MOB_SK_RAISED, gen);
    CHECK(!st_sk_alarms_retry(&a, 73000, n));
    CHECK(!st_sk_alarms_retry(&a, 80000, n));
    ALARMS(0, 0);
    CHECK(a.unsent[ST_SK_AL_MOB]); /* kept pending, not published */
    /* ... nor an unreadable value of theirs */
    st_sk_alarms_mob_seen(&a, false, ST_SK_MOB_SK_BAD, gen);
    CHECK(!st_sk_alarms_retry(&a, 81000, n));
    CHECK(!st_sk_alarms_retry(&a, 82000, n));
    ALARMS(0, 0);
    CHECK(a.unsent[ST_SK_AL_MOB]);
    /* ... but once that source clears its man overboard, ours (still on the
     * bus) is retried, without being rejected again */
    st_sk_alarms_mob_seen(&a, false, ST_SK_MOB_SK_CLEARED, gen);
    CHECK(!st_sk_alarms_retry(&a, 83000, n)); /* due a period after it is found */
    CHECK(st_sk_alarms_retry(&a, 84000, n));
    ALARMS(AB(MOB), 0);
    st_sk_alarms_sent(&a, ST_SK_AL_MOB, ST_SK_NOTE_RAISE, true);
    CHECK_EQ_INT(a.mob_owner, ST_SK_MOB_OWNER_OURS);
    CHECK(!st_sk_alarms_retry(&a, 84500, n)); /* nothing left: the period ends */
    /* ... a clear seen on an older connection does not count either way */
    st_sk_alarms_sent(&a, ST_SK_AL_MOB, ST_SK_NOTE_RAISE, false);
    st_sk_alarms_mob_seen(&a, false, ST_SK_MOB_SK_RAISED, gen);
    st_sk_alarms_mob_connection(&a, ++gen, 85000); /* owner unknown on the new one: retried */
    CHECK(!st_sk_alarms_retry(&a, 85000, n));
    CHECK(st_sk_alarms_retry(&a, 86000, n));
    ALARMS(AB(MOB), 0);
    st_sk_alarms_sent(&a, ST_SK_AL_MOB, ST_SK_NOTE_RAISE, true);
    CHECK(!st_sk_alarms_retry(&a, 86500, n));
    /* a pending raise behind another source's man overboard is dropped when ours ends */
    st_sk_alarms_sent(&a, ST_SK_AL_MOB, ST_SK_NOTE_RAISE, false);
    st_sk_alarms_mob_seen(&a, false, ST_SK_MOB_SK_RAISED, gen);
    CHECK(!st_sk_alarms_retry(&a, 87000, n));
    CHECK(a.unsent[ST_SK_AL_MOB]);
    st_sk_alarms_update(&a, ST_SK_ALG_MOB, 0, 88000, n); /* the 36 */
    CHECK(!a.unsent[ST_SK_AL_MOB]);
    CHECK_EQ_INT(a.mob_clear, ST_SK_MOBC_NONE); /* not ours to clear */
    st_sk_alarms_mob_seen(&a, false, ST_SK_MOB_SK_CLEARED, gen);
    CHECK(!st_sk_alarms_retry(&a, 89000, n));
    ALARMS(0, 0);
    /* ... nor its clear (held instead) */
    st_sk_alarms_update(&a, ST_SK_ALG_MOB, AB(MOB), 89500, n);
    st_sk_alarms_sent(&a, ST_SK_AL_MOB, ST_SK_NOTE_RAISE, false);
    st_sk_alarms_update(&a, ST_SK_ALG_MOB, 0, 90000, n);
    CHECK(!st_sk_alarms_retry(&a, 90000, n));
    CHECK(!st_sk_alarms_retry(&a, 99000, n));
    ALARMS(0, 0);

    CHECK(!st_sk_alarms_retry(NULL, 0, n));
    CHECK(!st_sk_alarms_retry(&a, 0, NULL));
    st_sk_alarms_sent(NULL, ST_SK_AL_MOB, ST_SK_NOTE_RAISE, true);
    st_sk_alarms_sent(&a, ST_SK_AL_N, ST_SK_NOTE_RAISE, false);
    st_sk_alarms_sent(&a, ST_SK_AL_MOB, ST_SK_NOTE_NONE, false);
}

/* Each new connection (also the first) asks once for the restate of the
 * raised notifications, polled from the connection counter in every build. */
static void test_alarm_reconnected(void)
{
    st_sk_alarms_t a;
    memset(&a, 0, sizeof a);
    CHECK(!st_sk_alarms_reconnected(&a)); /* never connected */
    st_sk_alarms_mob_connection(&a, 1, 0);
    CHECK(st_sk_alarms_reconnected(&a)); /* the first connection too */
    CHECK(!st_sk_alarms_reconnected(&a)); /* once */
    st_sk_alarms_mob_connection(&a, 1, 1000); /* the same one, polled again */
    CHECK(!st_sk_alarms_reconnected(&a));
    st_sk_alarms_mob_connection(&a, 2, 2000);
    st_sk_alarms_mob_connection(&a, 3, 2001); /* two between restates: one restate */
    CHECK(st_sk_alarms_reconnected(&a));
    CHECK(!st_sk_alarms_reconnected(&a));
    CHECK(!st_sk_alarms_reconnected(NULL));
}

/* The reconnect restate does not publish our man overboard over another
 * source's active one the new connection already showed: kept pending, sent
 * once that source clears it. */
static void test_alarm_restate_mob(void)
{
    uint32_t gen = 1;
    st_sk_alarms_t a;
    st_sk_note_t n[ST_SK_AL_N];
    memset(&a, 0, sizeof a);
    st_sk_alarms_mob_connection(&a, gen, 0);
    /* our raise rejected (made while offline), a depth alarm accepted */
    st_sk_alarms_update(&a, ST_SK_ALG_MOB, AB(MOB), 0, n);
    st_sk_alarms_sent(&a, ST_SK_AL_MOB, ST_SK_NOTE_RAISE, false);
    update_ok(&a, ST_SK_ALG_DEPTH, AB(SHALLOW), 0, n);
    /* the new connection's first value: another source's man overboard */
    st_sk_alarms_mob_seen(&a, false, ST_SK_MOB_SK_RAISED, gen + 1);
    st_sk_alarms_mob_connection(&a, ++gen, 1000);
    CHECK(st_sk_alarms_reconnected(&a));
    CHECK(st_sk_alarms_restate(&a, n));
    ALARMS(AB(SHALLOW), 0); /* not ours over theirs */
    CHECK(a.raised[ST_SK_AL_MOB] && a.unsent[ST_SK_AL_MOB]);
    CHECK(!st_sk_alarms_retry(&a, 1000, n));
    CHECK(!st_sk_alarms_retry(&a, 3000, n));
    ALARMS(0, 0);
    /* an unreadable value of theirs: the same */
    st_sk_alarms_mob_seen(&a, false, ST_SK_MOB_SK_BAD, gen);
    CHECK(st_sk_alarms_restate(&a, n));
    ALARMS(AB(SHALLOW), 0);
    /* they clear it: ours is retried, and restated again */
    st_sk_alarms_mob_seen(&a, false, ST_SK_MOB_SK_CLEARED, gen);
    CHECK(st_sk_alarms_restate(&a, n));
    ALARMS(AB(SHALLOW) | AB(MOB), 0);
    CHECK(!st_sk_alarms_retry(&a, 4000, n));
    CHECK(st_sk_alarms_retry(&a, 5000, n));
    ALARMS(AB(MOB), 0);
    st_sk_alarms_sent(&a, ST_SK_AL_MOB, ST_SK_NOTE_RAISE, true);
    CHECK_EQ_INT(a.mob_owner, ST_SK_MOB_OWNER_OURS);
    /* the owner unknown (no value yet on a new connection): restated */
    st_sk_alarms_mob_connection(&a, ++gen, 6000);
    CHECK(st_sk_alarms_restate(&a, n));
    ALARMS(AB(SHALLOW) | AB(MOB), 0);
    /* an accepted raise, then another source's active one on the new connection:
     * not restated over it, but pending */
    st_sk_alarms_sent(&a, ST_SK_AL_MOB, ST_SK_NOTE_RAISE, true);
    st_sk_alarms_mob_seen(&a, false, ST_SK_MOB_SK_RAISED, gen + 1);
    st_sk_alarms_mob_connection(&a, ++gen, 7000);
    CHECK(st_sk_alarms_restate(&a, n));
    ALARMS(AB(SHALLOW), 0);
    CHECK(a.unsent[ST_SK_AL_MOB]);

    /* on_rx() order on the datagram that notices a reconnect: the connection,
     * then the datagram's 36, then the restate and retry: nothing of the
     * ended man overboard is published, its clear is held */
    memset(&a, 0, sizeof a);
    gen = 1;
    st_sk_alarms_mob_connection(&a, gen, 0);
    update_ok(&a, ST_SK_ALG_MOB, AB(MOB), 0, n);
    st_sk_alarms_mob_seen(&a, true, ST_SK_MOB_SK_RAISED, gen);
    st_sk_alarms_sent(&a, ST_SK_AL_MOB, ST_SK_NOTE_RAISE, false); /* a restate rejected */
    st_sk_alarms_mob_connection(&a, ++gen, 10000);
    st_sk_alarms_update(&a, ST_SK_ALG_MOB, 0, 10000, n); /* the 36 */
    ALARMS(0, 0);
    CHECK(st_sk_alarms_reconnected(&a));
    CHECK(!st_sk_alarms_restate(&a, n));
    ALARMS(0, 0);
    CHECK(!st_sk_alarms_retry(&a, 10000, n));
    CHECK(!st_sk_alarms_retry(&a, 20000, n));
    ALARMS(0, 0);
    CHECK_EQ_INT(a.mob_clear, ST_SK_MOBC_HOLD);
    /* without a 36 the raise is restated at once */
    st_sk_alarms_update(&a, ST_SK_ALG_MOB, AB(MOB), 30000, n);
    st_sk_alarms_mob_connection(&a, ++gen, 31000);
    CHECK(st_sk_alarms_reconnected(&a));
    CHECK(st_sk_alarms_restate(&a, n));
    ALARMS(AB(MOB), 0);
}

/* on_rx() on the datagram that notices a reconnect: housekeeping_begin()
 * notes the connection, the datagram raises a new alarm (published), then
 * housekeeping_end() restates: the new one is not published twice, the ones
 * raised before are restated. */
static void test_alarm_restate_once(void)
{
    uint32_t gen = 1;
    st_sk_alarms_t a;
    st_sk_note_t n[ST_SK_AL_N];
    memset(&a, 0, sizeof a);
    st_sk_alarms_mob_connection(&a, gen, 0);
    CHECK(st_sk_alarms_reconnected(&a));
    update_ok(&a, ST_SK_ALG_WIND, AB(AWS_HIGH), 0, n); /* raised on connection 1 */
    ALARMS(AB(AWS_HIGH), 0);
    /* connection 2, noticed on a 00 that raises shallow */
    st_sk_alarms_mob_connection(&a, ++gen, 1000);
    update_ok(&a, ST_SK_ALG_DEPTH, AB(SHALLOW), 1000, n);
    ALARMS(AB(SHALLOW), 0);
    CHECK(st_sk_alarms_reconnected(&a));
    CHECK(st_sk_alarms_restate(&a, n));
    ALARMS(AB(AWS_HIGH), 0); /* not shallow again */
    /* the same for a new 6E */
    st_sk_alarms_mob_connection(&a, ++gen, 2000);
    update_ok(&a, ST_SK_ALG_MOB, AB(MOB), 2000, n);
    ALARMS(AB(MOB), 0);
    CHECK(st_sk_alarms_reconnected(&a));
    CHECK(st_sk_alarms_restate(&a, n));
    ALARMS(AB(AWS_HIGH) | AB(SHALLOW), 0);
    /* a raise the datagram made but espos_sk rejected is still restated */
    st_sk_alarms_mob_connection(&a, ++gen, 3000);
    st_sk_alarms_update(&a, ST_SK_ALG_DEPTH, AB(SHALLOW) | AB(DEEP), 3000, n);
    ALARMS(AB(DEEP), 0);
    st_sk_alarms_sent(&a, ST_SK_AL_DEEP, ST_SK_NOTE_RAISE, false);
    CHECK(st_sk_alarms_reconnected(&a));
    CHECK(st_sk_alarms_restate(&a, n));
    ALARMS(AB(AWS_HIGH) | AB(SHALLOW) | AB(DEEP) | AB(MOB), 0);
    /* an acknowledgement (68) republished in that datagram: not again */
    st_sk_alarms_mob_connection(&a, ++gen, 4000);
    CHECK(st_sk_alarms_ack(&a, ST_ACK_AWS_HIGH, n));
    st_sk_alarms_sent(&a, ST_SK_AL_AWS_HIGH, ST_SK_NOTE_RAISE, true);
    CHECK(st_sk_alarms_reconnected(&a));
    CHECK(st_sk_alarms_restate(&a, n));
    ALARMS(AB(SHALLOW) | AB(DEEP) | AB(MOB), 0);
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
    CHECK_EQ_INT(n, 35);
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
            /* A2 is off by default: its notifications share the course provider's paths.
             * The firmware's fallback for an unreadable setting is the same. */
            const bool off = tab[i].cmd == 0xA2 || tab[i].cmd == 0x9E; /* course provider paths */
            CHECK(line_has(m, off ? "\"default\": \"off\"" : "\"default\": \"auto\""));
            CHECK_EQ_INT(st_sk_default_mode(tab[i].cmd), off ? ST_MODE_OFF : ST_MODE_AUTO);
            CHECK(line_has(m, st_sk_default_mode(tab[i].cmd) == ST_MODE_OFF ? "\"default\": \"off\""
                                                                            : "\"default\": \"auto\""));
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
    /* Source filters and the general keys. */
    for (int f = 0; f < ST_SK_N_SRC; f++) {
        char key[24];
        snprintf(key, sizeof key, "src_%s", st_sk_src_name_at(f));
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

    /* Sending 30 from Signal K: its own switch, off by default, in 30's group. */
    /* 83's turn confirmations: their own switch, off by default, in 83's group. */
    k = find_key_line("track_confirm");
    CHECK(k && line_has(k, "\"type\": \"bool\"") && line_has(k, "\"default\": false") &&
          line_has(k, "\"group\": \"83 course_computer\""));

    k = find_key_line("lamp_put");
    CHECK(k && line_has(k, "\"type\": \"bool\"") && line_has(k, "\"default\": false") &&
          line_has(k, "\"group\": \"30 lamp\""));

    /* Autopilot keys from Signal K: their own switch, off by default, in 84's group. */
    k = find_key_line("ap_put");
    CHECK(k && line_has(k, "\"type\": \"bool\"") && line_has(k, "\"default\": false") &&
          line_has(k, "\"group\": \"84 autopilot_status\""));

    /* Receive only (#45): off by default, first in General. */
    k = find_key_line("rx_only");
    CHECK(k && line_has(k, "\"type\": \"bool\"") && line_has(k, "\"default\": false") &&
          line_has(k, "\"group\": \"General\""));

    /* Key count: 5 general (with rx_only) + 2 substitutes + 3 switches (lamp, turn confirmations, autopilot keys) + 35 modes + 21 periods + 15 sources. */
    int keys = 0;
    for (const char *p = s_json; (p = strstr(p, "{\"name\": \"")) != NULL; p++) {
        keys++;
    }
    CHECK_EQ_INT(keys, 5 + 2 + 3 + 35 + 21 + 15);
    free(s_json);
}

int main(void)
{
    RUN(test_path_table);
    RUN(test_src_filters);
    RUN(test_src_drop_on_change);
    RUN(test_subs);
    RUN(test_parse_text);
    RUN(test_parse_point_name);
    RUN(test_course_pick);
    RUN(test_wp_identity);
    RUN(test_wp_new_across_paths);
    RUN(test_wp_lagging_path);
    RUN(test_wp_course_fresh);
    RUN(test_wp_late_copy);
    RUN(test_wp_late_null);
    RUN(test_wp_names);
    RUN(test_point_no_mem);
    RUN(test_wp_number_fresh);
    RUN(test_parse_position);
    RUN(test_parse_datetime);
    RUN(test_variation_loop);
    RUN(test_parse_lamp_level);
    RUN(test_parse_ap_keys);
    RUN(test_ap_check);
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
    RUN(test_age_drop);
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
    RUN(test_dest_name);
    RUN(test_arrival_notes);
    RUN(test_alarm_paths);
    RUN(test_alarm_bits);
    RUN(test_alarm_notes);
    RUN(test_alarm_mob);
    RUN(test_alarm_ack);
    RUN(test_alarm_stop);
    RUN(test_mob_parse);
    RUN(test_mob_clear);
    RUN(test_alarm_retry);
    RUN(test_alarm_reconnected);
    RUN(test_alarm_restate_mob);
    RUN(test_alarm_restate_once);
    RUN(test_descriptor_matches_codec);
    return test_report();
}
