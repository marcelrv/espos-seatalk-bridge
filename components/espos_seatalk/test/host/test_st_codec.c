/*
 * SPDX-FileCopyrightText: 2026 Marcel Verpaalen
 * SPDX-License-Identifier: Apache-2.0
 */
/* Host unit tests for the SeaTalk 1 codec. */
#include <math.h>
#include <stdbool.h>
#include <stdint.h>
#include <string.h>

#include "st_codec.h"
#include "test_util.h"

#define ST_PI 3.14159265358979323846
#define FT 0.3048
#define KN (1852.0 / 3600.0)
#define NM 1852.0
#define MPH 0.44704
#define DEG (ST_PI / 180.0)
#define KELVIN 273.15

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

#define ARRAY_LEN(a) (sizeof(a) / sizeof((a)[0]))

/* ---- value source ---------------------------------------------------- */

typedef struct {
    bool has[ST_Q_COUNT];
    double v[ST_Q_COUNT];
} vals_t;

static bool get_fn(st_quantity_t q, double *value, void *arg)
{
    const vals_t *s = (const vals_t *)arg;
    if ((int)q <= 0 || (int)q >= (int)ST_Q_COUNT || !s->has[q]) return false;
    *value = s->v[q];
    return true;
}

static void set(vals_t *s, st_quantity_t q, double v)
{
    s->has[q] = true;
    s->v[q] = v;
}

static uint8_t enc1(uint8_t cmd, st_quantity_t q, double v, uint8_t *out)
{
    vals_t s;
    memset(&s, 0, sizeof s);
    set(&s, q, v);
    return st_codec_encode(cmd, get_fn, &s, out);
}

static st_dec_status_t dec(const uint8_t *b, size_t len, st_decoded_t *d)
{
    return st_codec_decode(b, (uint8_t)len, d);
}

/* Encode with one quantity, compare against the literal bytes, return nothing. */
#define EXPECT_BYTES(cmd, q, val, lit)                                           \
    do {                                                                         \
        uint8_t eo_[18];                                                          \
        uint8_t en_ = enc1((cmd), (q), (val), eo_);                                \
        CHECK_EQ_INT(en_, sizeof(lit));                                           \
        if (en_ == sizeof(lit)) CHECK_EQ_MEM(eo_, lit, sizeof(lit));               \
    } while (0)

/* ---- 1. static boat vectors ------------------------------------------ */

static void test_static_boat_vectors(void)
{
    st_decoded_t d;
    vals_t s;

    /* depth: 12.3/0.3048*10 = 403.54 -> 404 = 0x0194 */
    static const uint8_t depth[] = {0x00, 0x02, 0x00, 0x94, 0x01};
    /* stw: 5.67 kn * 10 = 56.7 -> 57 = 0x0039 */
    static const uint8_t stw[] = {0x20, 0x01, 0x39, 0x00};
    /* awa: 45 deg * 2 = 90 = 0x005A, big endian */
    static const uint8_t awa[] = {0x10, 0x01, 0x00, 0x5A};
    /* aws: 12.3 kn -> tenths 123 -> b2 = 12 = 0x0C, b3 = 3 */
    static const uint8_t aws[] = {0x11, 0x01, 0x0C, 0x03};
    /* water 18.5 C: 27: 18.5*10 + 100 = 285 = 0x011D */
    static const uint8_t wt27[] = {0x27, 0x01, 0x1D, 0x01};
    /* 23: XX = round(18.5) = 19 = 0x13; YY = 18.5*9/5+32 = 65.3 -> 65 = 0x41 */
    static const uint8_t wt23[] = {0x23, 0x01, 0x13, 0x41};
    /* trip 12.34 nm *100 = 1234 = 0x04D2 */
    static const uint8_t trip[] = {0x21, 0x02, 0xD2, 0x04, 0x00};
    /* total 1234.5 nm *10 = 12345 = 0x3039 */
    static const uint8_t total[] = {0x22, 0x02, 0x39, 0x30, 0x00};
    /* log: total 12345 = 0x003039 (Z=0, b1 = 0x04), trip 1234 = 0x0004D2, b6 = 0 */
    static const uint8_t log25[] = {0x25, 0x04, 0x39, 0x30, 0xD2, 0x04, 0x00};
    /* sog 6.2 kn * 10 = 62 = 0x3E */
    static const uint8_t sog[] = {0x52, 0x01, 0x3E, 0x00};
    /* cog 123: u = 1, rem = 33, vw = 16 = 0x10, odd -> u = 1|8 = 9 */
    static const uint8_t cog[] = {0x53, 0x90, 0x10};
    /* heading 234: u = 2, rem = 54, vw = 27 = 0x1B, even */
    static const uint8_t h53[] = {0x53, 0x20, 0x1B};
    static const uint8_t h89[] = {0x89, 0x22, 0x1B, 0x00, 0x20};
    /* 9C: b1 = (2<<4)|1 = 0x21; no rudder -> 0 */
    static const uint8_t h9c[] = {0x9C, 0x21, 0x1B, 0x00};

    EXPECT_BYTES(0x00, ST_Q_DEPTH_BELOW_TRANSDUCER, 12.3, depth);
    EXPECT_BYTES(0x20, ST_Q_SPEED_THROUGH_WATER, 5.67 * KN, stw);
    EXPECT_BYTES(0x10, ST_Q_WIND_ANGLE_APPARENT, 45 * DEG, awa);
    EXPECT_BYTES(0x11, ST_Q_WIND_SPEED_APPARENT, 12.3 * KN, aws);
    EXPECT_BYTES(0x27, ST_Q_WATER_TEMPERATURE, 18.5 + KELVIN, wt27);
    EXPECT_BYTES(0x23, ST_Q_WATER_TEMPERATURE, 18.5 + KELVIN, wt23);
    EXPECT_BYTES(0x21, ST_Q_TRIP_LOG, 12.34 * NM, trip);
    EXPECT_BYTES(0x22, ST_Q_TOTAL_LOG, 1234.5 * NM, total);
    EXPECT_BYTES(0x52, ST_Q_SPEED_OVER_GROUND, 6.2 * KN, sog);
    EXPECT_BYTES(0x53, ST_Q_COURSE_OVER_GROUND_MAGNETIC, 123 * DEG, cog);
    EXPECT_BYTES(0x53, ST_Q_COURSE_OVER_GROUND_MAGNETIC, 234 * DEG, h53);
    EXPECT_BYTES(0x89, ST_Q_HEADING_MAGNETIC, 234 * DEG, h89);
    EXPECT_BYTES(0x9C, ST_Q_HEADING_MAGNETIC, 234 * DEG, h9c);

    memset(&s, 0, sizeof s);
    set(&s, ST_Q_TOTAL_LOG, 1234.5 * NM);
    set(&s, ST_Q_TRIP_LOG, 12.34 * NM);
    {
        uint8_t o[18];
        uint8_t n = st_codec_encode(0x25, get_fn, &s, o);
        CHECK_EQ_INT(n, sizeof log25);
        if (n == sizeof log25) CHECK_EQ_MEM(o, log25, sizeof log25);
    }

    /* decode back, within half an LSB */
    CHECK_EQ_INT(dec(depth, sizeof depth, &d), ST_DEC_OK);
    CHECK_EQ_INT(d.n, 1);
    CHECK_EQ_INT(d.v[0].q, ST_Q_DEPTH_BELOW_TRANSDUCER);
    CHECK_NEAR(d.v[0].value, 12.3, 0.05 * FT + 1e-9);

    CHECK_EQ_INT(dec(stw, sizeof stw, &d), ST_DEC_OK);
    CHECK_NEAR(d.v[0].value, 5.67 * KN, 0.05 * KN + 1e-9);

    CHECK_EQ_INT(dec(awa, sizeof awa, &d), ST_DEC_OK);
    CHECK_NEAR(d.v[0].value, 45 * DEG, 0.25 * DEG + 1e-9);

    CHECK_EQ_INT(dec(aws, sizeof aws, &d), ST_DEC_OK);
    CHECK_NEAR(d.v[0].value, 12.3 * KN, 0.05 * KN + 1e-9);

    CHECK_EQ_INT(dec(wt27, sizeof wt27, &d), ST_DEC_OK);
    CHECK_NEAR(d.v[0].value, 18.5 + KELVIN, 0.05 + 1e-9);
    CHECK_EQ_INT(dec(wt23, sizeof wt23, &d), ST_DEC_OK);
    CHECK_NEAR(d.v[0].value, 18.5 + KELVIN, 0.5 + 1e-9);

    CHECK_EQ_INT(dec(trip, sizeof trip, &d), ST_DEC_OK);
    CHECK_NEAR(d.v[0].value, 12.34 * NM, 0.005 * NM + 1e-6);
    CHECK_EQ_INT(dec(total, sizeof total, &d), ST_DEC_OK);
    CHECK_NEAR(d.v[0].value, 1234.5 * NM, 0.05 * NM + 1e-6);

    CHECK_EQ_INT(dec(log25, sizeof log25, &d), ST_DEC_OK);
    CHECK_EQ_INT(d.n, 2);
    CHECK_EQ_INT(d.v[0].q, ST_Q_TOTAL_LOG);
    CHECK_EQ_INT(d.v[1].q, ST_Q_TRIP_LOG);
    CHECK_NEAR(d.v[0].value, 1234.5 * NM, 0.05 * NM + 1e-6);
    CHECK_NEAR(d.v[1].value, 12.34 * NM, 0.005 * NM + 1e-6);

    CHECK_EQ_INT(dec(sog, sizeof sog, &d), ST_DEC_OK);
    CHECK_NEAR(d.v[0].value, 6.2 * KN, 0.05 * KN + 1e-9);

    CHECK_EQ_INT(dec(cog, sizeof cog, &d), ST_DEC_OK);
    CHECK_EQ_INT(d.v[0].q, ST_Q_COURSE_OVER_GROUND_MAGNETIC);
    CHECK_NEAR(d.v[0].value, 123 * DEG, 0.5 * DEG);
    CHECK_EQ_INT(dec(h53, sizeof h53, &d), ST_DEC_OK);
    CHECK_NEAR(d.v[0].value, 234 * DEG, 0.5 * DEG);
    CHECK_EQ_INT(dec(h89, sizeof h89, &d), ST_DEC_OK);
    CHECK_NEAR(d.v[0].value, 234 * DEG, 0.5 * DEG);
    CHECK_EQ_INT(dec(h9c, sizeof h9c, &d), ST_DEC_OK);
    CHECK_EQ_INT(d.n, 2);
    CHECK_NEAR(d.v[0].value, 234 * DEG, 0.5 * DEG);
    CHECK_NEAR(d.v[1].value, 0.0, 1e-12);
}

/* ---- 2. odd headings -------------------------------------------------- */

static void check_heading_roundtrip(uint8_t cmd, st_quantity_t q, double deg, double expect_deg)
{
    uint8_t o[18];
    st_decoded_t d;
    uint8_t n = enc1(cmd, q, deg * DEG, o);
    CHECK(n > 0);
    if (n == 0) return;
    CHECK_EQ_INT(dec(o, n, &d), ST_DEC_OK);
    CHECK_EQ_INT(d.v[0].q, q);
    CHECK_NEAR(d.v[0].value, expect_deg * DEG, 1e-9);
}

static void test_odd_headings(void)
{
    uint8_t o[18];
    static const double degs[] = {0, 1, 89, 90, 235, 359};
    size_t i;

    CHECK_EQ_INT(enc1(0x53, ST_Q_COURSE_OVER_GROUND_MAGNETIC, 235 * DEG, o), 3);
    CHECK_EQ_INT(((o[1] >> 4) & 0x8), 0x8);
    CHECK_EQ_INT(enc1(0x89, ST_Q_HEADING_MAGNETIC, 235 * DEG, o), 5);
    CHECK_EQ_INT(((o[1] >> 4) & 0x8), 0x8);
    CHECK_EQ_INT(((o[1] >> 4) & 0x4), 0);
    CHECK_EQ_INT(enc1(0x9C, ST_Q_HEADING_MAGNETIC, 235 * DEG, o), 4);
    CHECK_EQ_INT(((o[1] >> 4) & 0x4), 0x4);
    CHECK_EQ_INT(((o[1] >> 4) & 0x8), 0);

    check_heading_roundtrip(0x53, ST_Q_COURSE_OVER_GROUND_MAGNETIC, 235, 235);
    check_heading_roundtrip(0x89, ST_Q_HEADING_MAGNETIC, 235, 235);
    check_heading_roundtrip(0x9C, ST_Q_HEADING_MAGNETIC, 235, 235);

    for (i = 0; i < ARRAY_LEN(degs); i++) {
        check_heading_roundtrip(0x53, ST_Q_COURSE_OVER_GROUND_MAGNETIC, degs[i], degs[i]);
        check_heading_roundtrip(0x89, ST_Q_HEADING_MAGNETIC, degs[i], degs[i]);
        check_heading_roundtrip(0x9C, ST_Q_HEADING_MAGNETIC, degs[i], degs[i]);
    }
    /* 359.6 rounds to 360 -> 0 */
    check_heading_roundtrip(0x53, ST_Q_COURSE_OVER_GROUND_MAGNETIC, 359.6, 0);
    check_heading_roundtrip(0x89, ST_Q_HEADING_MAGNETIC, 359.6, 0);
    check_heading_roundtrip(0x9C, ST_Q_HEADING_MAGNETIC, 359.6, 0);
    /* negative radians are normalised */
    check_heading_roundtrip(0x53, ST_Q_COURSE_OVER_GROUND_MAGNETIC, -90, 270);
}

/* ---- 3. Knauf decode cases ------------------------------------------- */

static void test_knauf_decode(void)
{
    st_decoded_t d;
    /* 9C, U = 0xC: 0*90 + 16*2 + 2 = 34, turning right */
    static const uint8_t c9c[] = {0x9C, 0xC1, 0x10, 0x00};
    /* 9C, U = 0x8: 32 + 1 = 33, turning right */
    static const uint8_t c9c8[] = {0x9C, 0x81, 0x10, 0x00};
    /* 9C, U = 0x4: 32 + 1 = 33, not turning */
    static const uint8_t c9c4[] = {0x9C, 0x41, 0x10, 0x00};
    /* 53, U&0xC = 0x4: 32 + 0 */
    static const uint8_t c53[] = {0x53, 0x40, 0x10};
    /* 53, U = 0x8: 32 + 1; U = 0xC: 32 + 1 */
    static const uint8_t c538[] = {0x53, 0x80, 0x10};
    static const uint8_t c53c[] = {0x53, 0xC0, 0x10};
    static const uint8_t rud[] = {0x9C, 0x01, 0x00, 0xFE};
    static const uint8_t awa360[] = {0x10, 0x01, 0x01, 0x68};
    static const uint8_t awa540[] = {0x10, 0x01, 0x02, 0x1C};

    CHECK_EQ_INT(dec(c9c, sizeof c9c, &d), ST_DEC_OK);
    CHECK_NEAR(d.v[0].value, 34 * DEG, 1e-9);
    CHECK(d.flags & ST_DF_TURNING_RIGHT);
    CHECK_EQ_INT(dec(c9c8, sizeof c9c8, &d), ST_DEC_OK);
    CHECK_NEAR(d.v[0].value, 33 * DEG, 1e-9);
    CHECK(d.flags & ST_DF_TURNING_RIGHT);
    CHECK_EQ_INT(dec(c9c4, sizeof c9c4, &d), ST_DEC_OK);
    CHECK_NEAR(d.v[0].value, 33 * DEG, 1e-9);
    CHECK_EQ_INT(d.flags & ST_DF_TURNING_RIGHT, 0);

    CHECK_EQ_INT(dec(c53, sizeof c53, &d), ST_DEC_OK);
    CHECK_NEAR(d.v[0].value, 32 * DEG, 1e-9);
    CHECK_EQ_INT(dec(c538, sizeof c538, &d), ST_DEC_OK);
    CHECK_NEAR(d.v[0].value, 33 * DEG, 1e-9);
    CHECK_EQ_INT(dec(c53c, sizeof c53c, &d), ST_DEC_OK);
    CHECK_NEAR(d.v[0].value, 33 * DEG, 1e-9);

    CHECK_EQ_INT(dec(rud, sizeof rud, &d), ST_DEC_OK);
    CHECK_EQ_INT(d.v[1].q, ST_Q_RUDDER_ANGLE);
    CHECK_NEAR(d.v[1].value, -2 * DEG, 1e-9);

    CHECK_EQ_INT(dec(awa360, sizeof awa360, &d), ST_DEC_OK);
    CHECK_NEAR(d.v[0].value, ST_PI, 1e-9);
    CHECK_EQ_INT(dec(awa540, sizeof awa540, &d), ST_DEC_OK);
    CHECK_NEAR(d.v[0].value, -90 * DEG, 1e-9);
}

/* ---- 4. flags --------------------------------------------------------- */

static void test_flags(void)
{
    st_decoded_t d;
    static const uint8_t def[] = {0x00, 0x02, 0x04, 0x94, 0x01};
    static const uint8_t anchor[] = {0x00, 0x02, 0xC0, 0x94, 0x01};
    static const uint8_t alarms[] = {0x00, 0x02, 0x03, 0x94, 0x01};
    static const uint8_t ms[] = {0x11, 0x01, 0x8A, 0x05}; /* 10.5 m/s */
    static const uint8_t cur_inval[] = {0x26, 0x04, 0x39, 0x00, 0x39, 0x00, 0x00};
    static const uint8_t cur_mph[] = {0x26, 0x04, 0x64, 0x00, 0x00, 0x00, 0x42}; /* 1.00 mph */
    static const uint8_t cur_kn[] = {0x26, 0x04, 0x64, 0x00, 0x00, 0x00, 0x40};
    static const uint8_t t23def[] = {0x23, 0x41, 0x13, 0x41};
    static const uint8_t t23neg[] = {0x23, 0x01, 0xFB, 0x17}; /* -5 C */
    static const uint8_t lamp3[] = {0x30, 0x70, 0x0C};
    static const uint8_t lamp0[] = {0x30, 0x70, 0x00};
    static const uint8_t lamp2[] = {0x30, 0x00, 0x08};

    CHECK_EQ_INT(dec(def, sizeof def, &d), ST_DEC_OK);
    CHECK_EQ_INT(d.n, 0);
    CHECK(d.flags & ST_DF_SENSOR_DEFECTIVE);

    CHECK_EQ_INT(dec(anchor, sizeof anchor, &d), ST_DEC_OK);
    CHECK(d.flags & ST_DF_ANCHOR_ALARM);
    CHECK(d.flags & ST_DF_DISPLAY_METRIC);
    CHECK_EQ_INT(d.n, 1);
    CHECK_NEAR(d.v[0].value, 404 / 10.0 * FT, 1e-9); /* still feet */

    CHECK_EQ_INT(dec(alarms, sizeof alarms, &d), ST_DEC_OK);
    CHECK(d.flags & ST_DF_DEEP_ALARM);
    CHECK(d.flags & ST_DF_SHALLOW_ALARM);
    CHECK_EQ_INT(d.n, 1);

    CHECK_EQ_INT(dec(ms, sizeof ms, &d), ST_DEC_OK);
    CHECK(d.flags & ST_DF_UNIT_MS);
    CHECK_NEAR(d.v[0].value, 10.5, 1e-9);

    CHECK_EQ_INT(dec(cur_inval, sizeof cur_inval, &d), ST_DEC_OK);
    CHECK_EQ_INT(d.n, 0);
    CHECK(d.flags & ST_DF_INVALID);

    CHECK_EQ_INT(dec(cur_mph, sizeof cur_mph, &d), ST_DEC_OK);
    CHECK_EQ_INT(d.n, 1);
    CHECK(d.flags & ST_DF_UNIT_MPH);
    CHECK_NEAR(d.v[0].value, 1.0 * MPH, 1e-9);
    CHECK_EQ_INT(dec(cur_kn, sizeof cur_kn, &d), ST_DEC_OK);
    CHECK_EQ_INT(d.flags & ST_DF_UNIT_MPH, 0);
    CHECK_NEAR(d.v[0].value, 1.0 * KN, 1e-9);

    CHECK_EQ_INT(dec(t23def, sizeof t23def, &d), ST_DEC_OK);
    CHECK_EQ_INT(d.n, 0);
    CHECK(d.flags & ST_DF_SENSOR_DEFECTIVE);
    CHECK_EQ_INT(dec(t23neg, sizeof t23neg, &d), ST_DEC_OK);
    CHECK_NEAR(d.v[0].value, -5 + KELVIN, 1e-9);

    CHECK_EQ_INT(dec(lamp3, sizeof lamp3, &d), ST_DEC_OK);
    CHECK_EQ_INT(d.v[0].q, ST_Q_LAMP_LEVEL);
    CHECK_NEAR(d.v[0].value, 3, 0);
    CHECK_EQ_INT(dec(lamp0, sizeof lamp0, &d), ST_DEC_OK);
    CHECK_NEAR(d.v[0].value, 0, 0);
    CHECK_EQ_INT(dec(lamp2, sizeof lamp2, &d), ST_DEC_OK);
    CHECK_NEAR(d.v[0].value, 2, 0);
}

/* ---- 5. clamping ------------------------------------------------------ */

static void test_clamping(void)
{
    uint8_t o[18];
    vals_t s;

    CHECK_EQ_INT(enc1(0x00, ST_Q_DEPTH_BELOW_TRANSDUCER, -5.0, o), 5);
    CHECK_EQ_INT(o[3], 0);
    CHECK_EQ_INT(o[4], 0);
    CHECK_EQ_INT(enc1(0x00, ST_Q_DEPTH_BELOW_TRANSDUCER, 1e9, o), 5);
    CHECK_EQ_INT(o[3], 0xFF);
    CHECK_EQ_INT(o[4], 0xFF);

    CHECK_EQ_INT(enc1(0x20, ST_Q_SPEED_THROUGH_WATER, 7000 * KN, o), 4);
    CHECK_EQ_INT(o[2], 0xFF);
    CHECK_EQ_INT(o[3], 0xFF);

    CHECK_EQ_INT(enc1(0x11, ST_Q_WIND_SPEED_APPARENT, 200 * KN, o), 4);
    CHECK_EQ_INT(o[2], 0x7F);
    CHECK_EQ_INT(o[3], 9);

    CHECK_EQ_INT(enc1(0x10, ST_Q_WIND_ANGLE_APPARENT, -10 * DEG, o), 4);
    CHECK_EQ_INT(o[2], 0x02);
    CHECK_EQ_INT(o[3], 0xBC);

    memset(&s, 0, sizeof s);
    set(&s, ST_Q_HEADING_MAGNETIC, 10 * DEG);
    set(&s, ST_Q_RUDDER_ANGLE, 200 * DEG);
    CHECK_EQ_INT(st_codec_encode(0x9C, get_fn, &s, o), 4);
    CHECK_EQ_INT(o[3], 127);
    set(&s, ST_Q_RUDDER_ANGLE, -200 * DEG);
    CHECK_EQ_INT(st_codec_encode(0x9C, get_fn, &s, o), 4);
    CHECK_EQ_INT(o[3], 0x81); /* -127 */

    CHECK_EQ_INT(enc1(0x21, ST_Q_TRIP_LOG, 1e12, o), 5);
    CHECK_EQ_INT(o[2], 0xFF);
    CHECK_EQ_INT(o[3], 0xFF);
    CHECK_EQ_INT(o[4], 0x0F);
    CHECK_EQ_INT(enc1(0x27, ST_Q_WATER_TEMPERATURE, 0.0, o), 4); /* -273 C -> 0 */
    CHECK_EQ_INT(o[2], 0);
    CHECK_EQ_INT(o[3], 0);
    CHECK_EQ_INT(enc1(0x52, ST_Q_SPEED_OVER_GROUND, -1.0, o), 4);
    CHECK_EQ_INT(o[2], 0);
    CHECK_EQ_INT(o[3], 0);
}

/* ---- 6. missing values ------------------------------------------------ */

static void test_missing(void)
{
    uint8_t o[18];
    vals_t s;
    size_t i;
    uint8_t n;
    const st_dgram_info_t *t = st_codec_table(&n);

    memset(&s, 0, sizeof s);
    for (i = 0; i < n; i++) CHECK_EQ_INT(st_codec_encode(t[i].cmd, get_fn, &s, o), 0);

    /* Non-finite values (Signal K null, broken source) are missing too: the
     * slot stays silent instead of sending 0 (spec 5.2 rule 7). */
    {
        const double bad[] = {NAN, INFINITY, -INFINITY};
        for (size_t k = 0; k < ARRAY_LEN(bad); k++) {
            for (i = 0; i < n; i++) {
                vals_t all;
                memset(&all, 0, sizeof all);
                for (int q = 1; q < (int)ST_Q_COUNT; q++) set(&all, (st_quantity_t)q, bad[k]);
                CHECK_EQ_INT(st_codec_encode(t[i].cmd, get_fn, &all, o), 0);
            }
        }
    }

    set(&s, ST_Q_TOTAL_LOG, 1000.0);
    CHECK_EQ_INT(st_codec_encode(0x25, get_fn, &s, o), 0);
    memset(&s, 0, sizeof s);
    set(&s, ST_Q_TRIP_LOG, 1000.0);
    CHECK_EQ_INT(st_codec_encode(0x25, get_fn, &s, o), 0);

    memset(&s, 0, sizeof s);
    set(&s, ST_Q_HEADING_MAGNETIC, 90 * DEG);
    memset(o, 0xAA, sizeof o);
    CHECK_EQ_INT(st_codec_encode(0x9C, get_fn, &s, o), 4);
    CHECK_EQ_INT(o[3], 0);
    CHECK_EQ_INT(o[18 - 1], 0xAA); /* nothing written past the datagram */
    CHECK_EQ_INT(o[4], 0xAA);

    /* rudder only: heading is required */
    memset(&s, 0, sizeof s);
    set(&s, ST_Q_RUDDER_ANGLE, 0.1);
    CHECK_EQ_INT(st_codec_encode(0x9C, get_fn, &s, o), 0);
    CHECK_EQ_INT(st_codec_encode(0x30, get_fn, &s, o), 0);
}

/* ---- 7. table --------------------------------------------------------- */

static bool all_get(st_quantity_t q, double *v, void *arg)
{
    (void)arg;
    switch (q) {
    case ST_Q_DEPTH_BELOW_TRANSDUCER: *v = 5.0; return true;
    case ST_Q_WIND_ANGLE_APPARENT: *v = 0.5; return true;
    case ST_Q_WIND_SPEED_APPARENT: *v = 6.0; return true;
    case ST_Q_SPEED_THROUGH_WATER: *v = 3.0; return true;
    case ST_Q_TRIP_LOG: *v = 5000.0; return true;
    case ST_Q_TOTAL_LOG: *v = 50000.0; return true;
    case ST_Q_WATER_TEMPERATURE: *v = 290.0; return true;
    case ST_Q_SPEED_OVER_GROUND: *v = 3.0; return true;
    case ST_Q_COURSE_OVER_GROUND_MAGNETIC: *v = 1.0; return true;
    case ST_Q_HEADING_MAGNETIC: *v = 2.0; return true;
    case ST_Q_RUDDER_ANGLE: *v = 0.1; return true;
    default: return false;
    }
}

static void test_table(void)
{
    uint8_t n = 0, i;
    const st_dgram_info_t *t = st_codec_table(&n);
    double rate = 0.0;
    st_decoded_t d;
    uint8_t b[8] = {0x87, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00};

    CHECK_EQ_INT(n, 20);
    for (i = 0; i < n; i++) {
        uint8_t o[18];
        uint8_t len;
        CHECK(st_codec_info(t[i].cmd) == &t[i]);
        CHECK(t[i].name != NULL && t[i].name[0] != 0);
        CHECK(t[i].can_decode);
        len = st_codec_encode(t[i].cmd, all_get, NULL, o);
        if (t[i].can_encode) {
            CHECK_EQ_INT(len, t[i].len);
            CHECK_EQ_INT(o[0], t[i].cmd);
            CHECK_EQ_INT((o[1] & 0x0F) + 3, t[i].len);
            /* and it decodes with the table length */
            CHECK_EQ_INT(st_codec_decode(o, len, &d), ST_DEC_OK);
            /* one byte off either way is a length error */
            CHECK_EQ_INT(st_codec_decode(o, (uint8_t)(len + 1), &d), ST_DEC_BAD_LENGTH);
            CHECK_EQ_INT(st_codec_decode(o, (uint8_t)(len - 1), &d), ST_DEC_BAD_LENGTH);
        } else {
            CHECK_EQ_INT(len, 0);
        }
        if (t[i].default_period_ms > 0) rate += 1000.0 / (double)t[i].default_period_ms;
    }
    CHECK_NEAR(rate, 9.4, 1e-9);

    CHECK(st_codec_info(0x30) != NULL);
    CHECK(!st_codec_info(0x30)->can_encode);
    CHECK(st_codec_info(0x87) == NULL);
    CHECK_EQ_INT(st_codec_decode(b, 7, &d), ST_DEC_UNKNOWN);
    CHECK_EQ_INT(st_codec_encode(0x87, all_get, NULL, b), 0);

    /* 84 and 95: decode only, nothing sent, the four quantities in order. */
    {
        static const uint8_t cmds[] = {0x84, 0x95};
        static const char *const names[] = {"autopilot_status", "autopilot_setting"};
        int c;
        for (c = 0; c < 2; c++) {
            const st_dgram_info_t *a = st_codec_info(cmds[c]);
            CHECK(a != NULL);
            if (!a) continue;
            CHECK_EQ_INT(a->len, 9);
            CHECK(strcmp(a->name, names[c]) == 0);
            CHECK(a->can_decode);
            CHECK(!a->can_encode);
            CHECK_EQ_INT(a->default_period_ms, 0);
            CHECK_EQ_INT(a->q[0], ST_Q_HEADING_MAGNETIC);
            CHECK_EQ_INT(a->q[1], ST_Q_AUTOPILOT_TARGET_HEADING_MAGNETIC);
            CHECK_EQ_INT(a->q[2], ST_Q_RUDDER_ANGLE);
            CHECK_EQ_INT(a->q[3], ST_Q_AUTOPILOT_STATE);
            CHECK_EQ_INT(a->q[4], ST_Q_NONE);
            CHECK_EQ_INT(st_codec_encode(cmds[c], all_get, NULL, b), 0);
        }
    }
    CHECK_EQ_INT(ST_Q_AUTOPILOT_TARGET_HEADING_MAGNETIC, 13);
    CHECK_EQ_INT(ST_Q_AUTOPILOT_STATE, 14);
    CHECK_EQ_INT(ST_Q_MAGNETIC_VARIATION, 15);
    CHECK_EQ_INT(ST_Q_CROSS_TRACK_ERROR, 16);
    CHECK_EQ_INT(ST_Q_WAYPOINT_BEARING_TRUE, 17);
    CHECK_EQ_INT(ST_Q_WAYPOINT_BEARING_MAGNETIC, 18);
    CHECK_EQ_INT(ST_Q_WAYPOINT_DISTANCE, 19);
    CHECK_EQ_INT(ST_Q_WAYPOINT_NAME, 20);
    CHECK_EQ_INT(ST_Q_COUNT, 21);
    CHECK_EQ_INT(ST_AP_STANDBY, 0);
    CHECK_EQ_INT(ST_AP_AUTO, 1);
    CHECK_EQ_INT(ST_AP_WIND, 2);
    CHECK_EQ_INT(ST_AP_ROUTE, 3);

    CHECK(strcmp(st_quantity_name(ST_Q_NONE), "none") == 0);
    CHECK(strcmp(st_quantity_name(ST_Q_DEPTH_BELOW_TRANSDUCER), "depth_below_transducer") == 0);
    CHECK(strcmp(st_quantity_name(ST_Q_LAMP_LEVEL), "lamp_level") == 0);
    CHECK(strcmp(st_quantity_name(ST_Q_AUTOPILOT_TARGET_HEADING_MAGNETIC), "autopilot_target_heading_magnetic") == 0);
    CHECK(strcmp(st_quantity_name(ST_Q_AUTOPILOT_STATE), "autopilot_state") == 0);
    CHECK(strcmp(st_quantity_name(ST_Q_MAGNETIC_VARIATION), "magnetic_variation") == 0);
    CHECK(strcmp(st_quantity_name(ST_Q_CROSS_TRACK_ERROR), "cross_track_error") == 0);
    CHECK(strcmp(st_quantity_name(ST_Q_WAYPOINT_BEARING_TRUE), "waypoint_bearing_true") == 0);
    CHECK(strcmp(st_quantity_name(ST_Q_WAYPOINT_BEARING_MAGNETIC), "waypoint_bearing_magnetic") == 0);
    CHECK(strcmp(st_quantity_name(ST_Q_WAYPOINT_DISTANCE), "waypoint_distance") == 0);
    CHECK(strcmp(st_quantity_name(ST_Q_WAYPOINT_NAME), "waypoint_name") == 0);
    CHECK(strcmp(st_quantity_name(ST_Q_COUNT), "?") == 0);
    CHECK(strcmp(st_quantity_name((st_quantity_t)99), "?") == 0);
}

/* A sample datagram for a type that cannot be encoded. */
static uint8_t sample_dgram(uint8_t cmd, uint8_t *o)
{
    static const uint8_t lamp[] = {0x30, 0x00, 0x0C};
    static const uint8_t var[] = {0x99, 0x00, 0x01};
    static const uint8_t wpn[] = {0x85, 0x56, 0x10, 0x8A, 0x01, 0x20, 0x77, 0x00, 0x88}; /* F = 7 */
    static const uint8_t wpname[] = {0x82, 0xA5, 0x40, 0xBF, 0x92, 0x6D, 0x24, 0xDB};
    static const uint8_t ap[] = {0x00, 0x36, 0x10, 0x20, 0x02, 0x00, 0x03, 0x00, 0x00};
    if (cmd == 0x30) {
        memcpy(o, lamp, sizeof lamp);
        return sizeof lamp;
    }
    if (cmd == 0x99) {
        memcpy(o, var, sizeof var);
        return sizeof var;
    }
    if (cmd == 0x85) {
        memcpy(o, wpn, sizeof wpn);
        return sizeof wpn;
    }
    if (cmd == 0x82) {
        memcpy(o, wpname, sizeof wpname);
        return sizeof wpname;
    }
    if (cmd == 0x84 || cmd == 0x95) {
        memcpy(o, ap, sizeof ap);
        o[0] = cmd;
        return sizeof ap;
    }
    return 0; /* a new decode-only type needs a sample here */
}

/* Every type's result lists only the quantities of its table row, in a kind
 * that suits the quantity (a code for the autopilot state, else a number),
 * and leaves nothing behind from an earlier use of the struct. */
static void test_result_shape(void)
{
    uint8_t n = 0, i, k, m;
    const st_dgram_info_t *t = st_codec_table(&n);
    CHECK(n <= ST_CODEC_MAX_TYPES);
    for (i = 0; i < n; i++) {
        uint8_t o[18];
        uint8_t len;
        st_decoded_t d;
        len = t[i].can_encode ? st_codec_encode(t[i].cmd, all_get, NULL, o) : sample_dgram(t[i].cmd, o);
        CHECK(len > 0);
        memset(&d, 0xFF, sizeof d);
        CHECK_EQ_INT(st_codec_decode(o, len, &d), ST_DEC_OK);
        CHECK(d.n >= 1 && d.n <= ST_DEC_MAX_VALUES);
        CHECK_EQ_INT(d.flags & 0xFFFF0000u, 0);
        for (k = 0; k < d.n; k++) {
            bool listed = false;
            CHECK_EQ_INT(d.v[k].kind, d.v[k].q == ST_Q_AUTOPILOT_STATE ? ST_V_CODE
                                                                  : d.v[k].q == ST_Q_WAYPOINT_NAME ? ST_V_TEXT : ST_V_NUMBER);
            for (m = 0; m < ST_DGRAM_MAX_Q; m++) listed = listed || t[i].q[m] == d.v[k].q;
            CHECK(listed);
        }
        if (t[i].cmd == 0x84 || t[i].cmd == 0x95) {
            CHECK_EQ_INT(d.n, 4);
            for (k = 0; k < 4; k++) CHECK_EQ_INT(d.v[k].q, t[i].q[k]);
        }
        if (t[i].cmd == 0x85) CHECK_EQ_INT(d.n, 3);
        if (t[i].cmd == 0x82) CHECK_EQ_INT(d.n, 1);
        for (; k < ST_DEC_MAX_VALUES; k++) {
            CHECK_EQ_INT(d.v[k].q, ST_Q_NONE);
            CHECK_EQ_INT(d.v[k].kind, ST_V_NUMBER);
            CHECK(d.v[k].value == 0.0);
        }
    }
    CHECK_EQ_INT(ST_V_NUMBER, 0);
}

/* ---- 7b. autopilot status 84 and 95 ---------------------------------- */

/* 84 U6 VW XY 0Z 0M RR SS TT / 95 U6 VW XY 0Z 00 RR 00 0T, with the
 * unused bytes set to values that must not matter. */
static void mk_ap(uint8_t cmd, unsigned u, unsigned vw, unsigned xy, unsigned z, unsigned m, unsigned rr, uint8_t *b)
{
    b[0] = cmd;
    b[1] = (uint8_t)((u << 4) | 0x6);
    b[2] = (uint8_t)vw;
    b[3] = (uint8_t)xy;
    b[4] = (uint8_t)(0xA0 | z); /* high nibble ignored */
    b[5] = (uint8_t)m;
    b[6] = (uint8_t)rr;
    b[7] = 0x5A;
    b[8] = 0xA5;
}

/* Decode and check the four values against hand-calculated numbers. */
static void expect_ap(const uint8_t *b, double hdg_deg, double tgt_deg, double rud_deg, int state, uint32_t flags,
                      int line)
{
    st_decoded_t d;
    st_dec_status_t r = dec(b, 9, &d);
    if (r != ST_DEC_OK || d.n != 4 || d.v[0].q != ST_Q_HEADING_MAGNETIC ||
        d.v[1].q != ST_Q_AUTOPILOT_TARGET_HEADING_MAGNETIC || d.v[2].q != ST_Q_RUDDER_ANGLE ||
        d.v[3].q != ST_Q_AUTOPILOT_STATE || d.v[0].kind != ST_V_NUMBER || d.v[1].kind != ST_V_NUMBER ||
        d.v[2].kind != ST_V_NUMBER || d.v[3].kind != ST_V_CODE || fabs(d.v[0].value - hdg_deg * DEG) > 1e-9 ||
        fabs(d.v[1].value - tgt_deg * DEG) > 1e-9 || fabs(d.v[2].value - rud_deg * DEG) > 1e-9 ||
        d.v[3].code != state || d.flags != flags) {
        printf("%s:%d: autopilot vector %02X %02X %02X %02X %02X %02X %02X failed (status %d, n %d)\n"
               "    expected hdg %g tgt %g rud %g state %d flags %X\n",
               __FILE__, line, b[0], b[1], b[2], b[3], b[4], b[5], b[6], (int)r, d.n, hdg_deg, tgt_deg, rud_deg,
               state, (unsigned)flags);
        if (r == ST_DEC_OK && d.n == 4)
            printf("    actual   hdg %g tgt %g rud %g state %d flags %X\n", d.v[0].value / DEG, d.v[1].value / DEG,
                   d.v[2].value / DEG, (int)d.v[3].code, (unsigned)d.flags);
        g_failures++;
    }
}

#define EXPECT_AP(b, h, t, r, s, f) expect_ap((b), (h), (t), (r), (s), (f), __LINE__)

static void test_autopilot(void)
{
    static const uint8_t cmds[] = {0x84, 0x95};
    uint8_t b[9];
    st_decoded_t d;
    unsigned c, u, vw, v, z;

    for (c = 0; c < 2; c++) {
        const uint8_t cmd = cmds[c];
        const unsigned M = cmd == 0x84 ? 1 : 0; /* alarm byte only in 84 */

        /* Whole example: heading 34 (U=C: 0*90 + 16*2 + 2), turning right;
         * target V=9 (quadrant 2) 180 + 0x21/2 = 196.5; rudder +5; auto. */
        mk_ap(cmd, 0xC, 0x90 | 0x10, 0x21, 0x2, 0, 5, b);
        EXPECT_AP(b, 34, 196.5, 5, ST_AP_AUTO, ST_DF_TURNING_RIGHT);

        /* every state */
        mk_ap(cmd, 0, 0, 0, 0x0, 0, 0, b); EXPECT_AP(b, 0, 0, 0, ST_AP_STANDBY, 0);
        mk_ap(cmd, 0, 0, 0, 0x1, 0, 0, b); EXPECT_AP(b, 0, 0, 0, ST_AP_STANDBY, 0);
        mk_ap(cmd, 0, 0, 0, 0x2, 0, 0, b); EXPECT_AP(b, 0, 0, 0, ST_AP_AUTO, 0);
        mk_ap(cmd, 0, 0, 0, 0x3, 0, 0, b); EXPECT_AP(b, 0, 0, 0, ST_AP_AUTO, 0);
        mk_ap(cmd, 0, 0, 0, 0x4, 0, 0, b); EXPECT_AP(b, 0, 0, 0, ST_AP_WIND, 0);
        mk_ap(cmd, 0, 0, 0, 0x6, 0, 0, b); EXPECT_AP(b, 0, 0, 0, ST_AP_WIND, 0);
        mk_ap(cmd, 0, 0, 0, 0x8, 0, 0, b); EXPECT_AP(b, 0, 0, 0, ST_AP_ROUTE, 0);
        mk_ap(cmd, 0, 0, 0, 0xA, 0, 0, b); EXPECT_AP(b, 0, 0, 0, ST_AP_ROUTE, 0);
        /* priority: route beats wind beats auto beats standby */
        mk_ap(cmd, 0, 0, 0, 0xC, 0, 0, b); EXPECT_AP(b, 0, 0, 0, ST_AP_ROUTE, 0);
        mk_ap(cmd, 0, 0, 0, 0xE, 0, 0, b); EXPECT_AP(b, 0, 0, 0, ST_AP_ROUTE, 0);
        mk_ap(cmd, 0, 0, 0, 0xF, 0, 0, b); EXPECT_AP(b, 0, 0, 0, ST_AP_ROUTE, 0);
        /* the high nibble of byte 4 never counts */
        for (z = 0; z < 16; z++) {
            st_decoded_t lo, hi;
            mk_ap(cmd, 0, 0, 0, z, 0, 0, b);
            CHECK_EQ_INT(dec(b, 9, &lo), ST_DEC_OK);
            b[4] = (uint8_t)(0xF0 | z);
            CHECK_EQ_INT(dec(b, 9, &hi), ST_DEC_OK);
            CHECK_EQ_INT(lo.v[3].code, hi.v[3].code);
            b[4] = (uint8_t)z;
            CHECK_EQ_INT(dec(b, 9, &hi), ST_DEC_OK);
            CHECK_EQ_INT(lo.v[3].code, hi.v[3].code);
        }

        /* alarm flags: 84 only, M & 4 off course, M & 8 wind shift */
        mk_ap(cmd, 0, 0, 0, 0, 0x04, 0, b); EXPECT_AP(b, 0, 0, 0, ST_AP_STANDBY, M ? ST_DF_OFF_COURSE : 0);
        mk_ap(cmd, 0, 0, 0, 0, 0x08, 0, b); EXPECT_AP(b, 0, 0, 0, ST_AP_STANDBY, M ? ST_DF_WIND_SHIFT : 0);
        mk_ap(cmd, 0, 0, 0, 0, 0x0C, 0, b);
        EXPECT_AP(b, 0, 0, 0, ST_AP_STANDBY, M ? (ST_DF_OFF_COURSE | ST_DF_WIND_SHIFT) : 0);
        mk_ap(cmd, 0, 0, 0, 0, 0x03, 0, b); EXPECT_AP(b, 0, 0, 0, ST_AP_STANDBY, 0);
        mk_ap(cmd, 0, 0, 0, 0, 0xF3, 0, b); EXPECT_AP(b, 0, 0, 0, ST_AP_STANDBY, 0);
        mk_ap(cmd, 0, 0, 0, 0, 0xFC, 0, b);
        EXPECT_AP(b, 0, 0, 0, ST_AP_STANDBY, M ? (ST_DF_OFF_COURSE | ST_DF_WIND_SHIFT) : 0);
        CHECK_EQ_INT(ST_DF_OFF_COURSE, 0x0200);
        CHECK_EQ_INT(ST_DF_WIND_SHIFT, 0x0400);

        /* headings: all four quadrants, no odd degree. VW = 0x10 -> 32. */
        mk_ap(cmd, 0x0, 0x10, 0, 0, 0, 0, b); EXPECT_AP(b, 32, 0, 0, ST_AP_STANDBY, 0);
        mk_ap(cmd, 0x1, 0x10, 0, 0, 0, 0, b); EXPECT_AP(b, 122, 0, 0, ST_AP_STANDBY, 0);
        mk_ap(cmd, 0x2, 0x10, 0, 0, 0, 0, b); EXPECT_AP(b, 212, 0, 0, ST_AP_STANDBY, 0);
        mk_ap(cmd, 0x3, 0x10, 0, 0, 0, 0, b); EXPECT_AP(b, 302, 0, 0, ST_AP_STANDBY, 0);
        /* odd degree per quadrant: U & 0xC = 4 -> +1, 8 -> +1 (turning right), 0xC -> +2 */
        mk_ap(cmd, 0x4, 0x10, 0, 0, 0, 0, b); EXPECT_AP(b, 33, 0, 0, ST_AP_STANDBY, 0);
        mk_ap(cmd, 0x8, 0x10, 0, 0, 0, 0, b); EXPECT_AP(b, 33, 0, 0, ST_AP_STANDBY, ST_DF_TURNING_RIGHT);
        mk_ap(cmd, 0xC, 0x10, 0, 0, 0, 0, b); EXPECT_AP(b, 34, 0, 0, ST_AP_STANDBY, ST_DF_TURNING_RIGHT);
        mk_ap(cmd, 0x5, 0x10, 0, 0, 0, 0, b); EXPECT_AP(b, 123, 0, 0, ST_AP_STANDBY, 0);
        mk_ap(cmd, 0x9, 0x10, 0, 0, 0, 0, b); EXPECT_AP(b, 123, 0, 0, ST_AP_STANDBY, ST_DF_TURNING_RIGHT);
        mk_ap(cmd, 0xD, 0x10, 0, 0, 0, 0, b); EXPECT_AP(b, 124, 0, 0, ST_AP_STANDBY, ST_DF_TURNING_RIGHT);
        mk_ap(cmd, 0x6, 0x10, 0, 0, 0, 0, b); EXPECT_AP(b, 213, 0, 0, ST_AP_STANDBY, 0);
        mk_ap(cmd, 0xA, 0x10, 0, 0, 0, 0, b); EXPECT_AP(b, 213, 0, 0, ST_AP_STANDBY, ST_DF_TURNING_RIGHT);
        mk_ap(cmd, 0xE, 0x10, 0, 0, 0, 0, b); EXPECT_AP(b, 214, 0, 0, ST_AP_STANDBY, ST_DF_TURNING_RIGHT);
        mk_ap(cmd, 0x7, 0x10, 0, 0, 0, 0, b); EXPECT_AP(b, 303, 0, 0, ST_AP_STANDBY, 0);
        mk_ap(cmd, 0xB, 0x10, 0, 0, 0, 0, b); EXPECT_AP(b, 303, 0, 0, ST_AP_STANDBY, ST_DF_TURNING_RIGHT);
        mk_ap(cmd, 0xF, 0x10, 0, 0, 0, 0, b); EXPECT_AP(b, 304, 0, 0, ST_AP_STANDBY, ST_DF_TURNING_RIGHT);
        /* the largest sum wraps: 270 + 126 = 396 -> 36 */
        mk_ap(cmd, 0x3, 0x3F, 0, 0, 0, 0, b); EXPECT_AP(b, 36, 0, 0, ST_AP_STANDBY, 0);
        mk_ap(cmd, 0xF, 0x3F, 0, 0, 0, 0, b); EXPECT_AP(b, 38, 0, 0, ST_AP_STANDBY, ST_DF_TURNING_RIGHT);

        /* target: V = high nibble of byte 2, XY half degrees */
        mk_ap(cmd, 0, 0x00, 0x00, 0, 0, 0, b); EXPECT_AP(b, 0, 0, 0, ST_AP_STANDBY, 0);
        mk_ap(cmd, 0, 0x00, 0x01, 0, 0, 0, b); EXPECT_AP(b, 0, 0.5, 0, ST_AP_STANDBY, 0);
        mk_ap(cmd, 0, 0x00, 0x02, 0, 0, 0, b); EXPECT_AP(b, 0, 1, 0, ST_AP_STANDBY, 0);
        mk_ap(cmd, 0, 0x00, 0xB3, 0, 0, 0, b); EXPECT_AP(b, 0, 89.5, 0, ST_AP_STANDBY, 0);
        mk_ap(cmd, 0, 0x40, 0x00, 0, 0, 0, b); EXPECT_AP(b, 0, 90, 0, ST_AP_STANDBY, 0);
        mk_ap(cmd, 0, 0x80, 0x00, 0, 0, 0, b); EXPECT_AP(b, 0, 180, 0, ST_AP_STANDBY, 0);
        mk_ap(cmd, 0, 0xC0, 0x00, 0, 0, 0, b); EXPECT_AP(b, 0, 270, 0, ST_AP_STANDBY, 0);
        mk_ap(cmd, 0, 0xC0, 0xB3, 0, 0, 0, b); EXPECT_AP(b, 0, 359.5, 0, ST_AP_STANDBY, 0);
        mk_ap(cmd, 0, 0x40, 0x2D, 0, 0, 0, b); EXPECT_AP(b, 0, 112.5, 0, ST_AP_STANDBY, 0);
        mk_ap(cmd, 0, 0x80, 0xB4, 0, 0, 0, b); EXPECT_AP(b, 0, 270, 0, ST_AP_STANDBY, 0);
        /* only V & 0xC counts for the target: each quadrant over its four V
         * values (bits 4-5 of byte 2 are heading: 32 degrees per step) */
        for (v = 0; v < 16; v++) {
            const double quad[4] = {0, 90, 180, 270};
            mk_ap(cmd, 0, v << 4, 0x0A, 0, 0, 0, b); /* XY = 10 -> 5 deg */
            EXPECT_AP(b, 32.0 * (v % 4), quad[v / 4] + 5.0, 0, ST_AP_STANDBY, 0);
        }
        /* not wrapped: 270 + 255/2 */
        /* a target of 360 or more is left out, the rest stays */
        for (unsigned xy = 180; xy < 256; xy++) {
            st_decoded_t d;
            mk_ap(cmd, 0, 0xC0, xy, 2, 0, 5, b);
            CHECK_EQ_INT(st_codec_decode(b, 9, &d), ST_DEC_OK);
            CHECK_EQ_INT(d.n, 3);
            CHECK_EQ_INT(d.v[0].q, ST_Q_HEADING_MAGNETIC);
            CHECK_EQ_INT(d.v[1].q, ST_Q_RUDDER_ANGLE);
            CHECK_EQ_INT(d.v[2].q, ST_Q_AUTOPILOT_STATE);
            CHECK_EQ_INT(d.v[2].code, ST_AP_AUTO);
        }

        /* rudder: signed degrees */
        mk_ap(cmd, 0, 0, 0, 0, 0, 0x00, b); EXPECT_AP(b, 0, 0, 0, ST_AP_STANDBY, 0);
        mk_ap(cmd, 0, 0, 0, 0, 0, 0x01, b); EXPECT_AP(b, 0, 0, 1, ST_AP_STANDBY, 0);
        mk_ap(cmd, 0, 0, 0, 0, 0, 0x14, b); EXPECT_AP(b, 0, 0, 20, ST_AP_STANDBY, 0);
        mk_ap(cmd, 0, 0, 0, 0, 0, 0x7F, b); EXPECT_AP(b, 0, 0, 127, ST_AP_STANDBY, 0);
        mk_ap(cmd, 0, 0, 0, 0, 0, 0xFF, b); EXPECT_AP(b, 0, 0, -1, ST_AP_STANDBY, 0);
        mk_ap(cmd, 0, 0, 0, 0, 0, 0xEC, b); EXPECT_AP(b, 0, 0, -20, ST_AP_STANDBY, 0);
        mk_ap(cmd, 0, 0, 0, 0, 0, 0x80, b); EXPECT_AP(b, 0, 0, -128, ST_AP_STANDBY, 0);

        /* the target's quadrant bits (6-7 of byte 2) do not disturb the
         * heading (U and bits 0-5), nor U the target */
        for (v = 0; v < 16; v++) {
            for (u = 0; u < 16; u++) {
                st_decoded_t a, ref;
                mk_ap(cmd, u, 0x15, 0x2D, 0, 0, 0, b);
                CHECK_EQ_INT(dec(b, 9, &ref), ST_DEC_OK);
                mk_ap(cmd, u, ((v & 0xC) << 4) | 0x15, 0x2D, 0, 0, 0, b);
                CHECK_EQ_INT(dec(b, 9, &a), ST_DEC_OK);
                CHECK(a.v[0].value == ref.v[0].value); /* same U and low 6 bits: same heading */
                mk_ap(cmd, 0, ((v & 0xC) << 4) | 0x15, 0x2D, 0, 0, 0, b);
                CHECK_EQ_INT(dec(b, 9, &ref), ST_DEC_OK);
                CHECK(a.v[1].value == ref.v[1].value); /* same V and XY: same target */
            }
        }

        /* the bytes that carry nothing here do not matter */
        mk_ap(cmd, 0x3, 0x55, 0x66, 0x2, 0, 0x03, b);
        CHECK_EQ_INT(dec(b, 9, &d), ST_DEC_OK);
        b[7] = 0x00; b[8] = 0xFF;
        CHECK_EQ_INT(dec(b, 9, &d), ST_DEC_OK);
        EXPECT_AP(b, 270 + 42 + 0, 90 + 51, 3, ST_AP_AUTO, 0);

        /* wrong length: 8 and 10 bytes, and 0 / 1 */
        mk_ap(cmd, 0, 0, 0, 0, 0, 0, b);
        CHECK_EQ_INT(dec(b, 8, &d), ST_DEC_BAD_LENGTH);
        CHECK_EQ_INT(d.n, 0);
        {
            uint8_t long_b[10];
            memcpy(long_b, b, 9);
            long_b[9] = 0;
            CHECK_EQ_INT(dec(long_b, 10, &d), ST_DEC_BAD_LENGTH);
            CHECK_EQ_INT(d.n, 0);
        }
        CHECK_EQ_INT(dec(b, 1, &d), ST_DEC_BAD_LENGTH);
        CHECK_EQ_INT(dec(b, 9, &d), ST_DEC_OK);
    }

    /* 95 has no alarm byte: byte 5 is not read */
    mk_ap(0x95, 0, 0, 0, 0, 0xFF, 0, b);
    EXPECT_AP(b, 0, 0, 0, ST_AP_STANDBY, 0);

    /* heading is exactly 9C's for every U and VW (84 and 95, 4096 inputs) */
    for (c = 0; c < 2; c++) {
        for (u = 0; u < 16; u++) {
            for (vw = 0; vw < 256; vw++) {
                st_decoded_t a, n9;
                const uint8_t b9[4] = {0x9C, (uint8_t)((u << 4) | 1), (uint8_t)vw, 0x07};
                mk_ap(cmds[c], u, vw, 0x00, 0, 0, 0x07, b);
                CHECK_EQ_INT(dec(b9, 4, &n9), ST_DEC_OK);
                CHECK_EQ_INT(dec(b, 9, &a), ST_DEC_OK);
                CHECK(a.v[0].value == n9.v[0].value);
                CHECK(a.v[2].value == n9.v[1].value); /* rudder too */
                CHECK_EQ_INT(a.flags & ST_DF_TURNING_RIGHT, n9.flags & ST_DF_TURNING_RIGHT);
            }
        }
    }
}

/* ---- 7b. variation (99) ------------------------------------------------ */

static void test_variation(void)
{
    static const struct {
        uint8_t xx;
        double deg; /* east positive */
    } c[] = {{0x00, 0}, {0x01, -1}, {0xFF, 1}, {0x7F, -127}, {0x80, 128}, {0x0A, -10}, {0xF6, 10}};
    const st_dgram_info_t *info = st_codec_info(0x99);
    size_t i;
    st_decoded_t d;
    uint8_t b[4];

    CHECK(info != NULL);
    if (info) {
        CHECK_EQ_INT(info->len, 3);
        CHECK(info->can_decode && !info->can_encode);
        CHECK_EQ_INT(info->default_period_ms, 0);
        CHECK_EQ_INT(info->q[0], ST_Q_MAGNETIC_VARIATION);
        CHECK_EQ_INT(info->q[1], ST_Q_NONE);
        CHECK(strcmp(info->name, "variation") == 0);
    }
    for (i = 0; i < ARRAY_LEN(c); i++) {
        b[0] = 0x99; b[1] = 0x00; b[2] = c[i].xx;
        CHECK_EQ_INT(dec(b, 3, &d), ST_DEC_OK);
        CHECK_EQ_INT(d.n, 1);
        CHECK_EQ_INT(d.flags, 0);
        CHECK_EQ_INT(d.v[0].q, ST_Q_MAGNETIC_VARIATION);
        CHECK_EQ_INT(d.v[0].kind, ST_V_NUMBER);
        CHECK_NEAR(d.v[0].value, c[i].deg * DEG, 1e-12);
    }
    /* 0 is +0.0, not -0.0 */
    b[0] = 0x99; b[1] = 0x00; b[2] = 0x00;
    CHECK_EQ_INT(dec(b, 3, &d), ST_DEC_OK);
    CHECK(d.v[0].value == 0.0 && !signbit(d.v[0].value));
    /* the attribute nibble (high nibble of byte 1) is ignored */
    for (i = 0; i < 16; i++) {
        b[1] = (uint8_t)(i << 4); b[2] = 0x01;
        CHECK_EQ_INT(dec(b, 3, &d), ST_DEC_OK);
        CHECK_NEAR(d.v[0].value, -1 * DEG, 1e-12);
    }
    /* wrong lengths */
    memset(b, 0, sizeof b);
    b[0] = 0x99;
    CHECK_EQ_INT(dec(b, 2, &d), ST_DEC_BAD_LENGTH);
    CHECK_EQ_INT(dec(b, 4, &d), ST_DEC_BAD_LENGTH);
    CHECK_EQ_INT(dec(b, 1, &d), ST_DEC_BAD_LENGTH);
    CHECK_EQ_INT(st_codec_encode(0x99, all_get, NULL, b), 0);
}

/* ---- 7c. navigation to waypoint (85) ----------------------------------- */

/* 85 X6 XX VU ZW ZZ YF 00 yf, built from the fields. byte 7 is junk that must
 * not matter; yf is the complement of YF. */
static void mk85(unsigned xte, unsigned bearing_half, unsigned u_hi, unsigned dist, unsigned y, unsigned f, uint8_t *b)
{
    /* xte: 12 bits; bearing_half: 0..255 half degrees within the quadrant,
     * u_hi: U (quadrant | 8 for true); dist: 12 bits */
    b[0] = 0x85;
    b[1] = (uint8_t)(((xte & 0xF) << 4) | 0x6);
    b[2] = (uint8_t)(xte >> 4);
    b[3] = (uint8_t)(((bearing_half & 0xF) << 4) | (u_hi & 0xF));
    b[4] = (uint8_t)(((dist & 0xF) << 4) | (bearing_half >> 4));
    b[5] = (uint8_t)(dist >> 4);
    b[6] = (uint8_t)(((y & 0xF) << 4) | (f & 0xF));
    b[7] = 0x5A;
    b[8] = (uint8_t)(0xFF - b[6]);
}

static const st_value_t *find_q(const st_decoded_t *d, st_quantity_t q)
{
    uint8_t i;
    for (i = 0; i < d->n; i++) {
        if (d->v[i].q == q) return &d->v[i];
    }
    return NULL;
}

static void test_waypoint_nav(void)
{
    const st_dgram_info_t *info = st_codec_info(0x85);
    st_decoded_t d;
    uint8_t b[9];
    unsigned f, y, i;

    CHECK(info != NULL);
    if (info) {
        CHECK_EQ_INT(info->len, 9);
        CHECK(info->can_decode && !info->can_encode);
        CHECK_EQ_INT(info->default_period_ms, 0);
        CHECK_EQ_INT(info->q[0], ST_Q_CROSS_TRACK_ERROR);
        CHECK_EQ_INT(info->q[1], ST_Q_WAYPOINT_BEARING_TRUE);
        CHECK_EQ_INT(info->q[2], ST_Q_WAYPOINT_BEARING_MAGNETIC);
        CHECK_EQ_INT(info->q[3], ST_Q_WAYPOINT_DISTANCE);
        CHECK_EQ_INT(info->q[4], ST_Q_NONE);
        CHECK(strcmp(info->name, "waypoint_nav") == 0);
    }

    /* The issue's example: 2.61 nm cross-track is X6 XX = 56 10 (0x105 = 261), F = 1.
     * 2.61 nm = 4833.72 m, steer left (Y & 4 clear). */
    {
        static const uint8_t ex[] = {0x85, 0x56, 0x10, 0x00, 0x00, 0x00, 0x01, 0x00, 0xFE};
        CHECK_EQ_INT(dec(ex, 9, &d), ST_DEC_OK);
        CHECK_EQ_INT(d.n, 1);
        CHECK_EQ_INT(d.flags, 0);
        CHECK_EQ_INT(d.v[0].q, ST_Q_CROSS_TRACK_ERROR);
        CHECK_EQ_INT(d.v[0].kind, ST_V_NUMBER);
        CHECK_NEAR(d.v[0].value, 4833.72, 1e-9);
    }
    /* Distance 0x201 = 513: Y & 1 -> 5.13 nm = 9500.76 m, else 51.3 nm = 95007.6 m. */
    {
        static const uint8_t near_[] = {0x85, 0x06, 0x00, 0x00, 0x10, 0x20, 0x14, 0x00, 0xEB};
        static const uint8_t far_[] = {0x85, 0x06, 0x00, 0x00, 0x10, 0x20, 0x04, 0x00, 0xFB};
        CHECK_EQ_INT(dec(near_, 9, &d), ST_DEC_OK);
        CHECK_EQ_INT(d.n, 1);
        CHECK_EQ_INT(d.v[0].q, ST_Q_WAYPOINT_DISTANCE);
        CHECK_NEAR(d.v[0].value, 9500.76, 1e-9);
        CHECK_EQ_INT(dec(far_, 9, &d), ST_DEC_OK);
        CHECK_EQ_INT(d.n, 1);
        CHECK_NEAR(d.v[0].value, 95007.6, 1e-9);
    }
    /* Everything at once: XTE 0x105 steer right (Y = 4), true bearing 270 + 0x15/2 = 280.5,
     * distance 0x201 with Y & 1 clear; F = 7. */
    mk85(0x105, 0x15, 0x8 | 3, 0x201, 4, 7, b);
    CHECK_EQ_INT(dec(b, 9, &d), ST_DEC_OK);
    CHECK_EQ_INT(d.n, 3);
    CHECK_EQ_INT(d.flags, 0);
    CHECK_EQ_INT(d.v[0].q, ST_Q_CROSS_TRACK_ERROR);
    CHECK_NEAR(d.v[0].value, -4833.72, 1e-9);
    CHECK_EQ_INT(d.v[1].q, ST_Q_WAYPOINT_BEARING_TRUE);
    CHECK_NEAR(d.v[1].value, 280.5 * DEG, 1e-12);
    CHECK_EQ_INT(d.v[2].q, ST_Q_WAYPOINT_DISTANCE);
    CHECK_NEAR(d.v[2].value, 95007.6, 1e-9);
    for (i = 0; i < 3; i++) CHECK_EQ_INT(d.v[i].kind, ST_V_NUMBER);

    /* Every F: only the flagged fields, in the order XTE, bearing, distance.
     * The data is the same each time (XTE 1.00 nm, bearing 45.0 true, distance 2.0 nm). */
    for (f = 0; f < 16; f++) {
        uint8_t j = 0;
        mk85(100, 90, 0x8 | 0, 20, 0, f, b); /* 90 half degrees = 45 deg */
        CHECK_EQ_INT(dec(b, 9, &d), ST_DEC_OK);
        CHECK_EQ_INT(d.n, (f & 1) + ((f >> 1) & 1) + ((f >> 2) & 1));
        if (f & 1) {
            CHECK(j < d.n && d.v[j].q == ST_Q_CROSS_TRACK_ERROR);
            CHECK_NEAR(d.v[j].value, 1852.0, 1e-9);
            j++;
        }
        if (f & 2) {
            CHECK(j < d.n && d.v[j].q == ST_Q_WAYPOINT_BEARING_TRUE);
            CHECK_NEAR(d.v[j].value, 45.0 * DEG, 1e-12);
            j++;
        }
        if (f & 4) {
            CHECK(j < d.n && d.v[j].q == ST_Q_WAYPOINT_DISTANCE);
            CHECK_NEAR(d.v[j].value, 3704.0, 1e-9);
            j++;
        }
        CHECK_EQ_INT(j, d.n);
        CHECK(!find_q(&d, ST_Q_WAYPOINT_BEARING_MAGNETIC));
        CHECK_EQ_INT(d.flags, 0); /* F & 8 is not a flag of ours */
    }

    /* Bearing in all four quadrants, true (U & 8) and magnetic, with half degrees. */
    {
        static const struct {
            unsigned quad, half; /* half degrees within the quadrant */
            double deg;
        } c[] = {{0, 0, 0.0}, {0, 1, 0.5}, {0, 0x4F, 39.5}, {1, 0x02, 91.0}, {1, 0xB4, 180.0},
                 {2, 0x85, 246.5}, {3, 0x00, 270.0}, {3, 0xB3, 359.5}, {2, 0xFF, 180.0 + 127.5}};
        for (i = 0; i < ARRAY_LEN(c); i++) {
            unsigned tm;
            for (tm = 0; tm < 2; tm++) {
                const st_value_t *v;
                mk85(0, c[i].half, (tm ? 8u : 0u) | c[i].quad, 0, 0, 2, b);
                CHECK_EQ_INT(dec(b, 9, &d), ST_DEC_OK);
                CHECK_EQ_INT(d.n, 1);
                v = find_q(&d, tm ? ST_Q_WAYPOINT_BEARING_TRUE : ST_Q_WAYPOINT_BEARING_MAGNETIC);
                CHECK(v != NULL);
                if (v) CHECK_NEAR(v->value, c[i].deg * DEG, 1e-12);
                CHECK(!find_q(&d, tm ? ST_Q_WAYPOINT_BEARING_MAGNETIC : ST_Q_WAYPOINT_BEARING_TRUE));
            }
        }
        /* U bits 2 (4) are ignored: only U & 3 and U & 8 count */
        mk85(0, 0x02, 0x4 | 1, 0, 0, 2, b);
        CHECK_EQ_INT(dec(b, 9, &d), ST_DEC_OK);
        CHECK_EQ_INT(d.n, 1);
        CHECK_EQ_INT(d.v[0].q, ST_Q_WAYPOINT_BEARING_MAGNETIC);
        CHECK_NEAR(d.v[0].value, 91.0 * DEG, 1e-12);
        /* 360 or more is not a bearing: 270 + 127.5 = 397.5, 270 + 90 = 360.0 (half = 180 = 0xB4) */
        mk85(0, 0xFF, 3, 0, 0, 2, b);
        CHECK_EQ_INT(dec(b, 9, &d), ST_DEC_OK);
        CHECK_EQ_INT(d.n, 0);
        CHECK_EQ_INT(d.flags, 0);
        mk85(0, 0xB4, 0x8 | 3, 0, 0, 2, b);
        CHECK_EQ_INT(dec(b, 9, &d), ST_DEC_OK);
        CHECK_EQ_INT(d.n, 0);
        mk85(0, 0xB3, 0x8 | 3, 0, 0, 2 | 4, b); /* 359.5 stays, the others still come */
        CHECK_EQ_INT(dec(b, 9, &d), ST_DEC_OK);
        CHECK_EQ_INT(d.n, 2);
        mk85(0, 0xFF, 3, 7, 1, 2 | 4, b); /* bearing left out, distance 0.07 nm stays */
        CHECK_EQ_INT(dec(b, 9, &d), ST_DEC_OK);
        CHECK_EQ_INT(d.n, 1);
        CHECK_EQ_INT(d.v[0].q, ST_Q_WAYPOINT_DISTANCE);
        CHECK_NEAR(d.v[0].value, 0.07 * NM, 1e-9);
    }

    /* Cross-track sign: Y & 4 = steer right = negative, whatever the other Y bits are. */
    for (y = 0; y < 16; y++) {
        mk85(0x123, 0, 0, 0, y, 1, b); /* 291 = 2.91 nm = 5389.32 m */
        CHECK_EQ_INT(dec(b, 9, &d), ST_DEC_OK);
        CHECK_EQ_INT(d.n, 1);
        CHECK_NEAR(d.v[0].value, (y & 4) ? -5389.32 : 5389.32, 1e-9);
        /* zero is +0.0 for every Y */
        mk85(0, 0, 0, 0, y, 1, b);
        CHECK_EQ_INT(dec(b, 9, &d), ST_DEC_OK);
        CHECK_EQ_INT(d.n, 1);
        CHECK(d.v[0].value == 0.0 && !signbit(d.v[0].value));
    }
    /* Distance scale: only Y & 1 selects /100, whatever the other Y bits are. */
    for (y = 0; y < 16; y++) {
        mk85(0, 0, 0, 0x201, y, 4, b);
        CHECK_EQ_INT(dec(b, 9, &d), ST_DEC_OK);
        CHECK_EQ_INT(d.n, 1);
        CHECK_NEAR(d.v[0].value, (y & 1) ? 9500.76 : 95007.6, 1e-9);
    }
    /* Largest values: XTE 0xFFF = 40.95 nm, distance 0xFFF = 40.95 nm (/100) or 409.5 nm (/10) */
    mk85(0xFFF, 0, 0, 0xFFF, 0x4 | 1, 1 | 4, b);
    CHECK_EQ_INT(dec(b, 9, &d), ST_DEC_OK);
    CHECK_EQ_INT(d.n, 2);
    CHECK_NEAR(d.v[0].value, -40.95 * NM, 1e-9);
    CHECK_NEAR(d.v[1].value, 40.95 * NM, 1e-9);
    mk85(0xFFF, 0, 0, 0xFFF, 0, 1 | 4, b);
    CHECK_EQ_INT(dec(b, 9, &d), ST_DEC_OK);
    CHECK_NEAR(d.v[0].value, 40.95 * NM, 1e-9);
    CHECK_NEAR(d.v[1].value, 409.5 * NM, 1e-9);
    /* smallest nonzero: 0.01 nm and 0.1 nm */
    mk85(1, 0, 0, 1, 0, 1 | 4, b);
    CHECK_EQ_INT(dec(b, 9, &d), ST_DEC_OK);
    CHECK_NEAR(d.v[0].value, 0.01 * NM, 1e-9);
    CHECK_NEAR(d.v[1].value, 0.1 * NM, 1e-9);
    /* distance 0 is a value (F says it is present) */
    mk85(0, 0, 0, 0, 0, 4, b);
    CHECK_EQ_INT(dec(b, 9, &d), ST_DEC_OK);
    CHECK_EQ_INT(d.n, 1);
    CHECK(d.v[0].value == 0.0 && !signbit(d.v[0].value));

    /* The complement byte: every wrong value is refused, only FF - YF passes, for every YF. */
    for (i = 0; i < 256; i++) {
        mk85(0x105, 0x15, 0x8 | 3, 0x201, i >> 4, i & 0xF, b);
        b[8] = (uint8_t)(0xFF - i); /* the right one for this byte 6 */
        CHECK_EQ_INT(dec(b, 9, &d), ST_DEC_OK);
        CHECK_EQ_INT(d.flags, 0);
        {
            unsigned w;
            for (w = 0; w < 256; w++) {
                if (w == (unsigned)(0xFF - i)) continue;
                b[8] = (uint8_t)w;
                memset(&d, 0xFF, sizeof d);
                CHECK_EQ_INT(dec(b, 9, &d), ST_DEC_OK);
                CHECK_EQ_INT(d.n, 0);
                CHECK_EQ_INT(d.flags, ST_DF_INVALID);
            }
        }
    }
    /* byte 7 does not matter */
    mk85(0x105, 0x15, 0x8 | 3, 0x201, 4, 7, b);
    for (i = 0; i < 256; i++) {
        st_decoded_t e;
        b[7] = (uint8_t)i;
        CHECK_EQ_INT(dec(b, 9, &e), ST_DEC_OK);
        CHECK_EQ_INT(e.n, 3);
        CHECK_EQ_INT(e.flags, 0);
    }
    for (i = 0; i < 16; i++) { /* the low nibble of byte 1 is the length and is ignored */
        b[7] = 0;
        b[1] = (uint8_t)((b[1] & 0xF0) | i);
        CHECK_EQ_INT(dec(b, 9, &d), ST_DEC_OK);
        CHECK_EQ_INT(d.n, 3);
        CHECK_NEAR(d.v[0].value, -4833.72, 1e-9);
    }

    /* wrong lengths */
    mk85(0, 0, 0, 0, 0, 0, b);
    CHECK_EQ_INT(dec(b, 8, &d), ST_DEC_BAD_LENGTH);
    CHECK_EQ_INT(dec(b, 10, &d), ST_DEC_BAD_LENGTH);
    CHECK_EQ_INT(dec(b, 1, &d), ST_DEC_BAD_LENGTH);
    CHECK_EQ_INT(dec(b, 3, &d), ST_DEC_BAD_LENGTH);
    CHECK_EQ_INT(st_codec_encode(0x85, all_get, NULL, b), 0);
}

/* ---- 7d. waypoint name (82) ---------------------------------------------- */

/* Test-side encoder, written from the character rules and not from the
 * decoder: each character is a 6-bit value (c - 0x30) and the three bytes pack
 * them low bits first. */
static void mk82(const char *c4, uint8_t *b)
{
    unsigned v1 = (unsigned)c4[0] - 0x30, v2 = (unsigned)c4[1] - 0x30;
    unsigned v3 = (unsigned)c4[2] - 0x30, v4 = (unsigned)c4[3] - 0x30;
    b[0] = 0x82;
    b[1] = 0x05;
    b[2] = (uint8_t)(v1 | ((v2 & 3) << 6));
    b[3] = (uint8_t)(0xFF - b[2]);
    b[4] = (uint8_t)((v2 >> 2) | ((v3 & 0xF) << 4));
    b[5] = (uint8_t)(0xFF - b[4]);
    b[6] = (uint8_t)((v3 >> 4) | (v4 << 2));
    b[7] = (uint8_t)(0xFF - b[6]);
}

/* What the text of c4 must be: leading '0's removed, at least one left. */
static void expect_name(const char *c4, char *out)
{
    size_t k = 0;
    while (k < 3 && c4[k] == '0') k++;
    strcpy(out, c4 + k);
}

static void check_name(const uint8_t *b, const char *want, int line)
{
    st_decoded_t d;
    st_dec_status_t r = dec(b, 8, &d);
    if (r != ST_DEC_OK || d.n != 1 || d.flags != 0 || d.v[0].q != ST_Q_WAYPOINT_NAME || d.v[0].kind != ST_V_TEXT ||
        strcmp(d.v[0].text, want) != 0) {
        printf("%s:%d: waypoint name check failed, wanted \"%s\"\n", __FILE__, line, want);
        g_failures++;
    }
}

static void test_waypoint_name(void)
{
    const st_dgram_info_t *info = st_codec_info(0x82);
    st_decoded_t d;
    uint8_t b[8];
    char c4[5], want[5];
    unsigned i, p, k;

    CHECK(info != NULL);
    if (info) {
        CHECK_EQ_INT(info->len, 8);
        CHECK(info->can_decode && !info->can_encode);
        CHECK_EQ_INT(info->default_period_ms, 0);
        CHECK_EQ_INT(info->q[0], ST_Q_WAYPOINT_NAME);
        CHECK_EQ_INT(info->q[1], ST_Q_NONE);
        CHECK(strcmp(info->name, "waypoint_name") == 0);
    }

    /* The man overboard waypoint from the issue: "0999" -> "999". */
    {
        static const uint8_t mob[] = {0x82, 0xA5, 0x40, 0xBF, 0x92, 0x6D, 0x24, 0xDB};
        static const uint8_t mob5[] = {0x82, 0x05, 0x40, 0xBF, 0x92, 0x6D, 0x24, 0xDB};
        check_name(mob, "999", __LINE__);
        check_name(mob5, "999", __LINE__);
    }
    /* Hand-calculated: "WP01": W = 0x57 -> v1 = 0x27, P = 0x50 -> v2 = 0x20, '0' -> 0, '1' -> 1.
     * XX = 0x27 | (0 << 6) = 0x27, YY = (0x20 >> 2) | 0 = 0x08, ZZ = 0 | (1 << 2) = 0x04. */
    {
        static const uint8_t wp01[] = {0x82, 0x05, 0x27, 0xD8, 0x08, 0xF7, 0x04, 0xFB};
        check_name(wp01, "WP01", __LINE__);
        mk82("WP01", b);
        CHECK_EQ_MEM(b, wp01, 8);
    }
    /* leading zeros, at least one character stays; inner and trailing zeros stay */
    mk82("0000", b); check_name(b, "0", __LINE__);
    mk82("0001", b); check_name(b, "1", __LINE__);
    mk82("0012", b); check_name(b, "12", __LINE__);
    mk82("0123", b); check_name(b, "123", __LINE__);
    mk82("1000", b); check_name(b, "1000", __LINE__);
    mk82("WP10", b); check_name(b, "WP10", __LINE__);
    mk82("A000", b); check_name(b, "A000", __LINE__);
    mk82("0A00", b); check_name(b, "A00", __LINE__);
    mk82("00A0", b); check_name(b, "A0", __LINE__);
    mk82("0100", b); check_name(b, "100", __LINE__);
    /* the first and last character values */
    mk82("0ooo", b); check_name(b, "ooo", __LINE__);
    mk82("oooo", b); check_name(b, "oooo", __LINE__);

    /* each character position over all 64 values, the others fixed to a few
     * different backgrounds, round trips */
    {
        static const char *const bg[] = {"A1b2", "0000", "oooo", "Z9[_"};
        unsigned g;
        for (g = 0; g < ARRAY_LEN(bg); g++) {
            for (p = 0; p < 4; p++) {
                for (k = 0; k < 64; k++) {
                    memcpy(c4, bg[g], 5);
                    c4[p] = (char)(0x30 + k);
                    mk82(c4, b);
                    expect_name(c4, want);
                    check_name(b, want, __LINE__);
                }
            }
        }
    }
    /* every character in every position at once with itself, a diagonal of mixed values */
    for (i = 0; i < 64; i++) {
        for (p = 0; p < 4; p++) c4[p] = (char)(0x30 + ((i + p * 17) & 63));
        c4[4] = 0;
        mk82(c4, b);
        expect_name(c4, want);
        check_name(b, want, __LINE__);
    }

    /* the attribute (high nibble of byte 1) and the whole low nibble of byte 1 do not matter */
    for (i = 0; i < 256; i++) {
        mk82("AB12", b);
        b[1] = (uint8_t)i;
        check_name(b, "AB12", __LINE__);
    }

    /* each complement wrong, one at a time, every wrong value */
    mk82("AB12", b);
    for (p = 0; p < 3; p++) {
        const unsigned idx = 3 + p * 2;
        const uint8_t good = b[idx];
        for (i = 0; i < 256; i++) {
            if (i == good) continue;
            b[idx] = (uint8_t)i;
            memset(&d, 0xFF, sizeof d);
            CHECK_EQ_INT(dec(b, 8, &d), ST_DEC_OK);
            CHECK_EQ_INT(d.n, 0);
            CHECK_EQ_INT(d.flags, ST_DF_INVALID);
        }
        b[idx] = good;
        check_name(b, "AB12", __LINE__);
    }
    /* two wrong at once, and the complement of the wrong byte */
    mk82("AB12", b);
    b[3] ^= 1; b[7] ^= 1;
    CHECK_EQ_INT(dec(b, 8, &d), ST_DEC_OK);
    CHECK_EQ_INT(d.n, 0);
    CHECK_EQ_INT(d.flags, ST_DF_INVALID);
    /* a complement of 00 / FF paired with a byte that is not its complement */
    mk82("AB12", b);
    b[2] = 0x00; b[3] = 0x00;
    CHECK_EQ_INT(dec(b, 8, &d), ST_DEC_OK);
    CHECK_EQ_INT(d.n, 0);

    /* wrong lengths */
    mk82("AB12", b);
    CHECK_EQ_INT(dec(b, 7, &d), ST_DEC_BAD_LENGTH);
    CHECK_EQ_INT(dec(b, 9, &d), ST_DEC_BAD_LENGTH);
    CHECK_EQ_INT(dec(b, 1, &d), ST_DEC_BAD_LENGTH);
    CHECK_EQ_INT(dec(b, 6, &d), ST_DEC_BAD_LENGTH);
    CHECK_EQ_INT(st_codec_encode(0x82, all_get, NULL, b), 0);

    /* the text is always terminated, with nothing after it */
    mk82("0001", b);
    memset(&d, 0xFF, sizeof d);
    CHECK_EQ_INT(dec(b, 8, &d), ST_DEC_OK);
    CHECK(d.v[0].text[0] == '1' && d.v[0].text[1] == '\0');
}

/* ---- 8. round trip sweeps --------------------------------------------- */

typedef struct {
    uint8_t cmd;
    st_quantity_t q;
    double lo, hi;
    double half_lsb; /* SI units */
    bool angular;    /* compare modulo 2pi */
} sweep_t;

static double angdiff(double a, double b)
{
    double d = fmod(a - b, 2 * ST_PI);
    if (d > ST_PI) d -= 2 * ST_PI;
    if (d < -ST_PI) d += 2 * ST_PI;
    return fabs(d);
}

static void test_roundtrip_sweep(void)
{
    static const sweep_t cases[] = {
        {0x00, ST_Q_DEPTH_BELOW_TRANSDUCER, 0, 1900, 0.05 * FT, false},
        {0x10, ST_Q_WIND_ANGLE_APPARENT, -3.1, 3.1, 0.25 * DEG, true},
        {0x11, ST_Q_WIND_SPEED_APPARENT, 0, 60, 0.05 * KN, false},
        {0x20, ST_Q_SPEED_THROUGH_WATER, 0, 100, 0.05 * KN, false},
        {0x21, ST_Q_TRIP_LOG, 0, 10000 * NM, 0.005 * NM, false},
        {0x22, ST_Q_TOTAL_LOG, 0, 6500 * NM, 0.05 * NM, false},
        {0x23, ST_Q_WATER_TEMPERATURE, -20 + KELVIN, 40 + KELVIN, 0.5, false},
        {0x25, ST_Q_TOTAL_LOG, 0, 100000 * NM, 0.05 * NM, false},
        {0x25, ST_Q_TRIP_LOG, 0, 10000 * NM, 0.005 * NM, false},
        {0x26, ST_Q_SPEED_THROUGH_WATER, 0, 50, 0.005 * KN, false},
        {0x27, ST_Q_WATER_TEMPERATURE, -5 + KELVIN, 50 + KELVIN, 0.05, false},
        {0x52, ST_Q_SPEED_OVER_GROUND, 0, 100, 0.05 * KN, false},
        {0x53, ST_Q_COURSE_OVER_GROUND_MAGNETIC, 0, 2 * ST_PI, 0.5 * DEG, true},
        {0x89, ST_Q_HEADING_MAGNETIC, 0, 2 * ST_PI, 0.5 * DEG, true},
        {0x9C, ST_Q_HEADING_MAGNETIC, 0, 2 * ST_PI, 0.5 * DEG, true},
        {0x9C, ST_Q_RUDDER_ANGLE, -120 * DEG, 120 * DEG, 0.5 * DEG, false},
    };
    size_t c;
    int k;

    for (c = 0; c < ARRAY_LEN(cases); c++) {
        const sweep_t *w = &cases[c];
        int bad = 0;
        for (k = 0; k <= 1000; k++) {
            double x = w->lo + (w->hi - w->lo) * (double)k / 1000.0;
            vals_t s;
            uint8_t o[18];
            uint8_t n;
            st_decoded_t d;
            int i, found = -1;
            double err;

            /* defaults for the companions of two-value datagrams */
            memset(&s, 0, sizeof s);
            set(&s, ST_Q_TOTAL_LOG, 100.0 * NM);
            set(&s, ST_Q_TRIP_LOG, 10.0 * NM);
            set(&s, ST_Q_HEADING_MAGNETIC, 1.0);
            set(&s, ST_Q_RUDDER_ANGLE, 0.0);
            set(&s, w->q, x);

            n = st_codec_encode(w->cmd, get_fn, &s, o);
            if (n == 0 || st_codec_decode(o, n, &d) != ST_DEC_OK) { bad++; continue; }
            for (i = 0; i < d.n; i++) if (d.v[i].q == w->q) found = i;
            if (found < 0) { bad++; continue; }
            err = w->angular ? angdiff(d.v[found].value, x) : fabs(d.v[found].value - x);
            if (err > w->half_lsb + 1e-9 * (1.0 + fabs(x))) {
                if (bad < 3)
                    printf("  sweep cmd %02X q %d x=%.9g got %.9g\n", w->cmd, (int)w->q, x,
                           d.v[found].value);
                bad++;
            }
        }
        CHECK_EQ_INT(bad, 0);
    }
}

int main(void)
{
    RUN(test_static_boat_vectors);
    RUN(test_odd_headings);
    RUN(test_knauf_decode);
    RUN(test_flags);
    RUN(test_clamping);
    RUN(test_missing);
    RUN(test_table);
    RUN(test_result_shape);
    RUN(test_autopilot);
    RUN(test_variation);
    RUN(test_waypoint_nav);
    RUN(test_waypoint_name);
    RUN(test_roundtrip_sweep);
    return test_report();
}
