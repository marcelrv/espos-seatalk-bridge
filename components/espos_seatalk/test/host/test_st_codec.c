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
#include "st_link.h"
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
    {
        /* 22 tops out at 6553.5 nm: beyond it nothing is sent (25 carries it) */
        static const uint8_t top[] = {0x22, 0x02, 0xFF, 0xFF, 0x00};
        uint8_t o22[18];
        EXPECT_BYTES(0x22, ST_Q_TOTAL_LOG, 6553.5 * NM, top);
        CHECK_EQ_INT(enc1(0x22, ST_Q_TOTAL_LOG, 6553.6 * NM, o22), 0);
        CHECK_EQ_INT(enc1(0x22, ST_Q_TOTAL_LOG, 100000.0 * NM, o22), 0);
    }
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
    case ST_Q_LATITUDE: *v = 52.5; return true;
    case ST_Q_LONGITUDE: *v = 4.9; return true;
    case ST_Q_TIME:
    case ST_Q_DATE: *v = 1796231115.0; return true; /* 2026-12-02 17:05:15 UTC, unix seconds */
    case ST_Q_MAGNETIC_VARIATION: *v = 0.05; return true;
    case ST_Q_CROSS_TRACK_ERROR: *v = -0.5 * 1852.0; return true;
    case ST_Q_WAYPOINT_BEARING_MAGNETIC: *v = 1.5; return true;
    case ST_Q_WAYPOINT_DISTANCE: *v = 5.13 * 1852.0; return true;
    default: return false;
    }
}

static bool all_text(st_quantity_t q, const char **t, void *arg)
{
    (void)arg;
    if (q != ST_Q_WAYPOINT_NAME) return false;
    *t = "WP01";
    return true;
}

static void test_table(void)
{
    uint8_t n = 0, i;
    const st_dgram_info_t *t = st_codec_table(&n);
    double rate = 0.0;
    st_decoded_t d;
    uint8_t b[8] = {0x87, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00};

    CHECK_EQ_INT(n, 35);
    for (i = 0; i < n; i++) {
        uint8_t o[18];
        uint8_t len;
        CHECK(st_codec_info(t[i].cmd) == &t[i]);
        if (t[i].len == 0) CHECK(!t[i].can_encode); /* a variable length is decode only */
        CHECK(t[i].name != NULL && t[i].name[0] != 0);
        CHECK(t[i].can_decode);
        len = st_codec_encode_ex(t[i].cmd, all_get, all_text, NULL, o);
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
        /* every type the bridge can send is sent by default (a user switches one off) */
        CHECK(!t[i].can_encode || t[i].default_period_ms > 0);
    }
    CHECK_NEAR(rate, 16.1, 1e-9); /* every sendable type, worst case */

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
    CHECK_EQ_INT(ST_Q_LATITUDE, 21);
    CHECK_EQ_INT(ST_Q_LONGITUDE, 22);
    CHECK_EQ_INT(ST_Q_LATITUDE_RAW, 23);
    CHECK_EQ_INT(ST_Q_LONGITUDE_RAW, 24);
    CHECK_EQ_INT(ST_Q_TIME, 25);
    CHECK_EQ_INT(ST_Q_DATE, 26);
    CHECK_EQ_INT(ST_Q_SATELLITES, 27);
    CHECK_EQ_INT(ST_Q_HDOP_RAW, 28);
    CHECK_EQ_INT(ST_Q_GNSS_QUALITY, 29);
    CHECK_EQ_INT(ST_Q_DEST_NAME_PART, 30);
    CHECK_EQ_INT(ST_Q_DEST_NAME_RECORD, 31);
    CHECK_EQ_INT(ST_Q_DEST_NAME_KEY, 32);
    CHECK_EQ_INT(ST_Q_ARRIVAL_WAYPOINT, 33);
    CHECK_EQ_INT(ST_Q_WIND_ALARM, 34);
    CHECK_EQ_INT(ST_Q_ALARM_ACK, 35);
    CHECK_EQ_INT(ST_Q_WAYPOINT_DEF_ID, 36);
    CHECK_EQ_INT(ST_Q_WAYPOINT_DEF_LATITUDE, 37);
    CHECK_EQ_INT(ST_Q_WAYPOINT_DEF_LONGITUDE, 38);
    CHECK_EQ_INT(ST_Q_PILOT_FAILURE, 39);
    CHECK_EQ_INT(ST_Q_COUNT, 40);
    CHECK_EQ_INT(ST_DEST_SINGLE, 0);
    CHECK_EQ_INT(ST_DEST_FIRST, 1);
    CHECK_EQ_INT(ST_DEST_LAST, 3);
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
    CHECK(strcmp(st_quantity_name(ST_Q_LATITUDE), "latitude") == 0);
    CHECK(strcmp(st_quantity_name(ST_Q_LONGITUDE), "longitude") == 0);
    CHECK(strcmp(st_quantity_name(ST_Q_LATITUDE_RAW), "latitude_raw") == 0);
    CHECK(strcmp(st_quantity_name(ST_Q_LONGITUDE_RAW), "longitude_raw") == 0);
    CHECK(strcmp(st_quantity_name(ST_Q_TIME), "time") == 0);
    CHECK(strcmp(st_quantity_name(ST_Q_DATE), "date") == 0);
    CHECK(strcmp(st_quantity_name(ST_Q_SATELLITES), "satellites") == 0);
    CHECK(strcmp(st_quantity_name(ST_Q_HDOP_RAW), "hdop_raw") == 0);
    CHECK(strcmp(st_quantity_name(ST_Q_GNSS_QUALITY), "gnss_quality") == 0);
    CHECK(strcmp(st_quantity_name(ST_Q_DEST_NAME_PART), "dest_name_part") == 0);
    CHECK(strcmp(st_quantity_name(ST_Q_DEST_NAME_RECORD), "dest_name_record") == 0);
    CHECK(strcmp(st_quantity_name(ST_Q_DEST_NAME_KEY), "dest_name_key") == 0);
    CHECK(strcmp(st_quantity_name(ST_Q_ARRIVAL_WAYPOINT), "arrival_waypoint") == 0);
    CHECK(strcmp(st_quantity_name(ST_Q_WIND_ALARM), "wind_alarm") == 0);
    CHECK(strcmp(st_quantity_name(ST_Q_ALARM_ACK), "alarm_ack") == 0);
    CHECK(strcmp(st_quantity_name(ST_Q_WAYPOINT_DEF_ID), "waypoint_def_id") == 0);
    CHECK(strcmp(st_quantity_name(ST_Q_WAYPOINT_DEF_LATITUDE), "waypoint_def_latitude") == 0);
    CHECK(strcmp(st_quantity_name(ST_Q_WAYPOINT_DEF_LONGITUDE), "waypoint_def_longitude") == 0);
    CHECK(strcmp(st_quantity_name(ST_Q_PILOT_FAILURE), "pilot_failure") == 0);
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
    /* 52.508333 N, 4.886667 E; 12:34:56; 2 Dec 2026; 7 satellites; A5 57 with all three parts */
    static const uint8_t lat[] = {0x50, 0x02, 0x34, 0xEA, 0x0B};
    static const uint8_t lon[] = {0x51, 0x02, 0x04, 0xC8, 0x94};
    static const uint8_t tim[] = {0x54, 0x81, 0x8B, 0x0C};
    static const uint8_t dat[] = {0x56, 0xC1, 0x02, 0x1A};
    static const uint8_t gps[] = {0x57, 0x70, 0x94};
    static const uint8_t raw[] = {0x58, 0x25, 0x34, 0x77, 0x24, 0x04, 0xCF, 0xD0};
    static const uint8_t fix[] = {0xA5, 0x57, 0x72, 0x97, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00};
    static const uint8_t ap[] = {0x00, 0x36, 0x10, 0x20, 0x02, 0x00, 0x03, 0x00, 0x00};
    static const uint8_t dest[] = {0xA1, 0x0D, 0x49, 0x49, 'P', '1', '2', '3', 'W', 'A', 'Y', 'P', 'T', '1', '2', '3'};
    static const uint8_t arr[] = {0xA2, 0x64, 0x00, 'P', '1', '2', '3'};
    static const uint8_t mob[] = {0x6E, 0x07, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00};
    static const uint8_t mob_cancel[] = {0x36, 0x00, 0x01};
    static const uint8_t wind_alarm[] = {0x66, 0x00, 0x81};
    static const uint8_t ack[] = {0x68, 0x41, 0x15, 0x00};
    static const uint8_t ccf[] = {0x83, 0x07, 0x01, 0x00, 0x00, 0x00, 0x00, 0x00, 0x80, 0x00};
    static const uint8_t wpdef[] = {0x9E, 0xFC, 0x49, 0x49, 0x03, 0x34, 0xEA, 0x0B, 0x04, 0xC8, 0x94, 'W', 'P', '1', '2'};
    if (cmd == 0x83) {
        memcpy(o, ccf, sizeof ccf);
        return sizeof ccf;
    }
    if (cmd == 0x9E) {
        memcpy(o, wpdef, sizeof wpdef);
        return sizeof wpdef;
    }
    if (cmd == 0x6E) {
        memcpy(o, mob, sizeof mob);
        return sizeof mob;
    }
    if (cmd == 0x36) {
        memcpy(o, mob_cancel, sizeof mob_cancel);
        return sizeof mob_cancel;
    }
    if (cmd == 0x66) {
        memcpy(o, wind_alarm, sizeof wind_alarm);
        return sizeof wind_alarm;
    }
    if (cmd == 0x68) {
        memcpy(o, ack, sizeof ack);
        return sizeof ack;
    }
    if (cmd == 0xA1) {
        memcpy(o, dest, sizeof dest);
        return sizeof dest;
    }
    if (cmd == 0xA2) {
        memcpy(o, arr, sizeof arr);
        return sizeof arr;
    }
    if (cmd == 0x30) {
        memcpy(o, lamp, sizeof lamp);
        return sizeof lamp;
    }
    if (cmd == 0x99) {
        memcpy(o, var, sizeof var);
        return sizeof var;
    }
    if (cmd == 0x50) {
        memcpy(o, lat, sizeof lat);
        return sizeof lat;
    }
    if (cmd == 0x51) {
        memcpy(o, lon, sizeof lon);
        return sizeof lon;
    }
    if (cmd == 0x54) {
        memcpy(o, tim, sizeof tim);
        return sizeof tim;
    }
    if (cmd == 0x56) {
        memcpy(o, dat, sizeof dat);
        return sizeof dat;
    }
    if (cmd == 0x57) {
        memcpy(o, gps, sizeof gps);
        return sizeof gps;
    }
    if (cmd == 0x58) {
        memcpy(o, raw, sizeof raw);
        return sizeof raw;
    }
    if (cmd == 0xA5) {
        memcpy(o, fix, sizeof fix);
        return sizeof fix;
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
        len = t[i].can_encode ? st_codec_encode_ex(t[i].cmd, all_get, all_text, NULL, o) : sample_dgram(t[i].cmd, o);
        CHECK(len > 0);
        memset(&d, 0xFF, sizeof d);
        CHECK_EQ_INT(st_codec_decode(o, len, &d), ST_DEC_OK);
        if (t[i].cmd == 0x6E || t[i].cmd == 0x36) { /* a flag only */
            CHECK_EQ_INT(d.n, 0);
            CHECK_EQ_INT(d.flags, t[i].cmd == 0x6E ? ST_DF_MOB : ST_DF_MOB_CANCEL);
        } else {
            CHECK(d.n >= 1 && d.n <= ST_DEC_MAX_VALUES);
        }
        CHECK_EQ_INT(d.flags & 0xFFFF0000u, 0);
        for (k = 0; k < d.n; k++) {
            bool listed = false;
            CHECK_EQ_INT(d.v[k].kind, d.v[k].q == ST_Q_AUTOPILOT_STATE   ? ST_V_CODE
                                      : d.v[k].q == ST_Q_WIND_ALARM      ? ST_V_CODE
                                      : d.v[k].q == ST_Q_ALARM_ACK       ? ST_V_CODE
                                      : d.v[k].q == ST_Q_PILOT_FAILURE   ? ST_V_CODE
                                      : d.v[k].q == ST_Q_WAYPOINT_DEF_ID ? ST_V_TEXT
                                      : d.v[k].q == ST_Q_DEST_NAME_RECORD ? ST_V_CODE
                                      : d.v[k].q == ST_Q_WAYPOINT_NAME   ? ST_V_TEXT
                                      : d.v[k].q == ST_Q_DEST_NAME_PART  ? ST_V_TEXT
                                      : d.v[k].q == ST_Q_DEST_NAME_KEY   ? ST_V_TEXT
                                      : d.v[k].q == ST_Q_ARRIVAL_WAYPOINT ? ST_V_TEXT
                                      : d.v[k].q == ST_Q_TIME          ? ST_V_TIME
                                      : d.v[k].q == ST_Q_DATE          ? ST_V_DATE : ST_V_NUMBER);
            for (m = 0; m < ST_DGRAM_MAX_Q; m++) listed = listed || t[i].q[m] == d.v[k].q;
            CHECK(listed);
        }
        if (t[i].cmd == 0x84 || t[i].cmd == 0x95) {
            CHECK_EQ_INT(d.n, 4);
            for (k = 0; k < 4; k++) CHECK_EQ_INT(d.v[k].q, t[i].q[k]);
        }
        if (t[i].cmd == 0x85) CHECK_EQ_INT(d.n, 3);
        if (t[i].cmd == 0x82) CHECK_EQ_INT(d.n, 1);
        if (t[i].cmd == 0x58 || t[i].cmd == 0x57) CHECK_EQ_INT(d.n, 2);
        if (t[i].cmd == 0xA5) CHECK_EQ_INT(d.n, 3);
        if (t[i].cmd == 0xA1) {
            CHECK_EQ_INT(d.n, 3);
            for (k = 0; k < 3; k++) CHECK_EQ_INT(d.v[k].q, t[i].q[k]);
        }
        if (t[i].cmd == 0xA2 || t[i].cmd == 0x66 || t[i].cmd == 0x68 || t[i].cmd == 0x83) CHECK_EQ_INT(d.n, 1);
        if (t[i].cmd == 0x9E) {
            CHECK_EQ_INT(d.n, 3);
            for (k = 0; k < 3; k++) CHECK_EQ_INT(d.v[k].q, t[i].q[k]);
        }
        if (t[i].cmd == 0x50 || t[i].cmd == 0x51 || t[i].cmd == 0x54 || t[i].cmd == 0x56) CHECK_EQ_INT(d.n, 1);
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
        d.v[2].kind != ST_V_NUMBER || d.v[3].kind != ST_V_CODE || !(fabs(d.v[0].value - hdg_deg * DEG) <= 1e-9) ||
        !(fabs(d.v[1].value - tgt_deg * DEG) <= 1e-9) || !(fabs(d.v[2].value - rud_deg * DEG) <= 1e-9) ||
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
        CHECK(info->can_decode && info->can_encode);
        CHECK_EQ_INT(info->default_period_ms, 5000);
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

/* ---- 7b2. autopilot status checked against SignalK's parser ------------ */

/* SignalK's parser (nmea0183-signalk src/hooks/seatalk/0x84.ts and
 * compass-heading.ts, Apache-2.0), written out in C as a reference model.
 * Degrees, not radians; the mode is the string SignalK publishes. SignalK
 * neither wraps the heading at 360 nor drops a target of 360 or more, and it
 * does not decode 95: the same model is applied to 95 because Knauf gives it
 * the same fields. */
typedef struct {
    double hdg, tgt, rud;
    const char *mode;
} sk84_t;

static sk84_t sk84_ref(const uint8_t *b)
{
    const int U = b[1] >> 4, VW = b[2], V = b[2] >> 4, XY = b[3], Z = b[4] & 0x0F, RR = b[6];
    sk84_t r;
    r.hdg = (U & 0x3) * 90 + (VW & 0x3F) * 2 + (((U >> 2) & 1) + ((U >> 3) & 1));
    r.tgt = ((V & 0xC) >> 2) * 90 + XY / 2.0;
    r.rud = RR > 127 ? RR - 256 : RR;
    r.mode = (Z & 0x2) == 0 ? "standby" : "auto";
    if ((Z & 0x4) == 4) r.mode = "wind";
    if ((Z & 0x8) == 8) r.mode = "route";
    return r;
}

static int sk_mode_code(const char *m)
{
    static const char *const names[] = {"standby", "auto", "wind", "route"}; /* ST_AP_* order */
    int i;
    for (i = 0; i < 4; i++) {
        if (strcmp(m, names[i]) == 0) return i;
    }
    return -1;
}

/* Compare one datagram with the reference: the same values, except that our
 * heading wraps into 0..360 and a target of 360 or more is left out. */
static void check_vs_sk(const uint8_t *b, int line)
{
    const sk84_t r = sk84_ref(b);
    st_decoded_t d;
    const st_value_t *h, *t, *rd, *s;
    bool ok = dec(b, 9, &d) == ST_DEC_OK;
    h = find_q(&d, ST_Q_HEADING_MAGNETIC);
    t = find_q(&d, ST_Q_AUTOPILOT_TARGET_HEADING_MAGNETIC);
    rd = find_q(&d, ST_Q_RUDDER_ANGLE);
    s = find_q(&d, ST_Q_AUTOPILOT_STATE);
    ok = ok && h && rd && s && s->kind == ST_V_CODE;
    ok = ok && fabs(h->value - fmod(r.hdg, 360.0) * DEG) < 1e-12;
    ok = ok && fabs(rd->value - r.rud * DEG) < 1e-12;
    ok = ok && s->code == sk_mode_code(r.mode);
    ok = ok && (r.tgt < 360.0 ? (t && fabs(t->value - r.tgt * DEG) < 1e-12) : t == NULL);
    if (!ok) {
        printf("%s:%d: %02X %02X %02X %02X %02X %02X %02X %02X %02X differs from SignalK's parser\n", __FILE__, line,
               b[0], b[1], b[2], b[3], b[4], b[5], b[6], b[7], b[8]);
        g_failures++;
    }
}

static void test_autopilot_signalk(void)
{
    static const uint8_t cmds[] = {0x84, 0x95};
    uint8_t b[9];
    st_decoded_t d;
    unsigned c, u, vw, xy, z, rr;

    /* Literal 84: 84 C6 15 2D 02 04 FE 02 08.
     * Heading U = C (quadrant 0, both odd bits): 0 + 0x15 * 2 + 2 = 44, turning right.
     * Target V = 1 (quadrant 0): 0x2D / 2 = 22.5. Z = 2: auto. M = 4: off course.
     * RR = FE: 2 degrees to port (Knauf's own example), so -2. SS = 02, TT = 08 (400G). */
    {
        static const uint8_t ex84[] = {0x84, 0xC6, 0x15, 0x2D, 0x02, 0x04, 0xFE, 0x02, 0x08};
        EXPECT_AP(ex84, 44, 22.5, -2, ST_AP_AUTO, ST_DF_TURNING_RIGHT | ST_DF_OFF_COURSE);
        check_vs_sk(ex84, __LINE__);
    }
    /* Literal 95: 95 56 8A 5A 08 00 0A 00 05.
     * Heading U = 5 (quadrant 1, one odd bit): 90 + 0x0A * 2 + 1 = 111, turning left.
     * Target V = 8 (quadrant 2): 180 + 0x5A / 2 = 225. Z = 8: route. RR = 0A: 10 to starboard. */
    {
        static const uint8_t ex95[] = {0x95, 0x56, 0x8A, 0x5A, 0x08, 0x00, 0x0A, 0x00, 0x05};
        EXPECT_AP(ex95, 111, 225, 10, ST_AP_ROUTE, 0);
        check_vs_sk(ex95, __LINE__);
    }
    /* Literal 84 in wind mode with the wind shift alarm: 84 06 00 00 06 08 00 00 00. */
    {
        static const uint8_t wind[] = {0x84, 0x06, 0x00, 0x00, 0x06, 0x08, 0x00, 0x00, 0x00};
        EXPECT_AP(wind, 0, 0, 0, ST_AP_WIND, ST_DF_WIND_SHIFT);
        check_vs_sk(wind, __LINE__);
    }

    /* Sweeps against the reference, 84 and 95 alike: every U, VW and XY
     * (heading and target), then every Z and RR (mode and rudder). */
    for (c = 0; c < 2; c++) {
        for (u = 0; u < 16; u++) {
            for (vw = 0; vw < 256; vw++) {
                for (xy = 0; xy < 256; xy++) {
                    mk_ap(cmds[c], u, vw, xy, 2, 0, 0, b);
                    check_vs_sk(b, __LINE__);
                }
            }
        }
        for (z = 0; z < 16; z++) {
            for (rr = 0; rr < 256; rr++) {
                mk_ap(cmds[c], 0x5, 0x8A, 0x5A, z, 0, rr, b);
                check_vs_sk(b, __LINE__);
            }
        }
    }

    /* Rudder sign: positive = starboard, as Signal K's steering.rudderAngle. */
    mk_ap(0x84, 0, 0, 0, 2, 0, 0x01, b);
    CHECK_EQ_INT(dec(b, 9, &d), ST_DEC_OK);
    CHECK(find_q(&d, ST_Q_RUDDER_ANGLE) && find_q(&d, ST_Q_RUDDER_ANGLE)->value > 0.0);
    mk_ap(0x84, 0, 0, 0, 2, 0, 0xFF, b);
    CHECK_EQ_INT(dec(b, 9, &d), ST_DEC_OK);
    CHECK(find_q(&d, ST_Q_RUDDER_ANGLE) && find_q(&d, ST_Q_RUDDER_ANGLE)->value < 0.0);

    /* Invalid input: no buffer, no output, zero length, every wrong length. */
    mk_ap(0x84, 0, 0, 0, 0, 0, 0, b);
    CHECK_EQ_INT(st_codec_decode(NULL, 9, &d), ST_DEC_UNKNOWN);
    CHECK_EQ_INT(st_codec_decode(b, 9, NULL), ST_DEC_UNKNOWN);
    CHECK_EQ_INT(st_codec_decode(b, 0, &d), ST_DEC_UNKNOWN);
    for (c = 0; c < 2; c++) {
        uint8_t big[18] = {0};
        unsigned len;
        mk_ap(cmds[c], 0, 0, 0, 0, 0, 0, big);
        for (len = 1; len <= sizeof big; len++) {
            memset(&d, 0xFF, sizeof d);
            CHECK_EQ_INT(st_codec_decode(big, (uint8_t)len, &d), len == 9 ? ST_DEC_OK : ST_DEC_BAD_LENGTH);
            if (len != 9) CHECK_EQ_INT(d.n, 0);
        }
    }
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
        CHECK(info->can_decode && info->can_encode);
        CHECK_EQ_INT(info->default_period_ms, 1000);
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
        CHECK(info->can_decode && info->can_encode);
        CHECK_EQ_INT(info->default_period_ms, 5000);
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
    CHECK_EQ_INT(st_codec_encode(0x82, all_get, NULL, b), 0); /* no text source: never sent */

    /* the text is always terminated, with nothing after it */
    mk82("0001", b);
    memset(&d, 0xFF, sizeof d);
    CHECK_EQ_INT(dec(b, 8, &d), ST_DEC_OK);
    CHECK(d.v[0].text[0] == '1' && d.v[0].text[1] == '\0');
}

/* ---- 7e. GPS: position (50, 51, 58), time (54), date (56), fix (57, A5) --- */

/* One number of quantity q, nothing else, no flags; the sign of zero counts. */
static void expect_num(const uint8_t *b, size_t len, st_quantity_t q, double want, int line)
{
    st_decoded_t d;
    st_dec_status_t r = dec(b, len, &d);
    if (r != ST_DEC_OK || d.n != 1 || d.flags != 0 || d.v[0].q != q || d.v[0].kind != ST_V_NUMBER ||
        !(fabs(d.v[0].value - want) <= 1e-9) || signbit(d.v[0].value) != signbit(want)) {
        printf("%s:%d: number check failed for %02X, wanted %.9f (got n=%u flags=0x%X value %.9f)\n", __FILE__, line,
               b[0], want, (unsigned)d.n, (unsigned)d.flags, d.n ? d.v[0].value : 0.0);
        g_failures++;
    }
}

/* Status ok, no values, only ST_DF_INVALID. */
static void expect_invalid(const uint8_t *b, size_t len, int line)
{
    st_decoded_t d;
    memset(&d, 0xFF, sizeof d);
    if (dec(b, len, &d) != ST_DEC_OK || d.n != 0 || d.flags != ST_DF_INVALID) {
        printf("%s:%d: %02X was not rejected (n=%u flags=0x%X)\n", __FILE__, line, b[0], (unsigned)d.n,
               (unsigned)d.flags);
        g_failures++;
    }
}

#define EXPECT_NUM(b, q, want) expect_num((b), sizeof(b), (q), (want), __LINE__)
#define EXPECT_INVALID(b) expect_invalid((b), sizeof(b), __LINE__)

/* ---- 7f. destination (A1) and arrival (A2) --------------------------- */

/* A1 XD 49 49 GG HH II JJ C1..C8 with key and part given as text (shorter
 * ones padded with 0). */
static void mkA1(unsigned x, const char *key, const char *part, uint8_t *b)
{
    size_t i;
    memset(b, 0, 16);
    b[0] = 0xA1;
    b[1] = (uint8_t)((x << 4) | 0x0D);
    b[2] = 0x49;
    b[3] = 0x49;
    for (i = 0; i < 4 && key[i]; i++) b[4 + i] = (uint8_t)key[i];
    for (i = 0; i < 8 && part[i]; i++) b[8 + i] = (uint8_t)part[i];
}

static void check_a1(const uint8_t *b, const char *part, int record, const char *key, int line)
{
    st_decoded_t d;
    memset(&d, 0xFF, sizeof d);
    if (dec(b, 16, &d) != ST_DEC_OK || d.n != 3 || d.flags != 0 || d.v[0].q != ST_Q_DEST_NAME_PART ||
        d.v[0].kind != ST_V_TEXT || strcmp(d.v[0].text, part) != 0 || d.v[1].q != ST_Q_DEST_NAME_RECORD ||
        d.v[1].kind != ST_V_CODE || d.v[1].code != record || d.v[2].q != ST_Q_DEST_NAME_KEY ||
        d.v[2].kind != ST_V_TEXT || strcmp(d.v[2].text, key) != 0) {
        printf("%s:%d: A1 check failed, wanted \"%s\" record %d key \"%s\"\n", __FILE__, line, part, record, key);
        g_failures++;
    }
}

static void test_destination(void)
{
    const st_dgram_info_t *info = st_codec_info(0xA1);
    st_decoded_t d;
    uint8_t b[17];

    CHECK(info != NULL);
    if (info) {
        CHECK_EQ_INT(info->len, 16);
        CHECK(info->can_decode && !info->can_encode);
        CHECK_EQ_INT(info->default_period_ms, 0);
        CHECK_EQ_INT(info->q[0], ST_Q_DEST_NAME_PART);
        CHECK_EQ_INT(info->q[1], ST_Q_DEST_NAME_RECORD);
        CHECK_EQ_INT(info->q[2], ST_Q_DEST_NAME_KEY);
        CHECK_EQ_INT(info->q[3], ST_Q_NONE);
        CHECK(strcmp(info->name, "destination") == 0);
    }

    /* Bytes as on the bus (attribute 0D: 13 more bytes, 16 in all). */
    {
        static const uint8_t single[] = {0xA1, 0x0D, 0x49, 0x49, 0x57, 0x50, 0x31, 0x32,
                                         0x48, 0x4F, 0x4D, 0x45, 0x57, 0x50, 0x31, 0x32}; /* "HOMEWP12", key "WP12" */
        static const uint8_t short_[] = {0xA1, 0x0D, 0x49, 0x49, 0x30, 0x30, 0x30, 0x37,
                                         0x30, 0x30, 0x30, 0x37, 0x00, 0x00, 0x00, 0x00}; /* "0007" */
        static const uint8_t first[] = {0xA1, 0x1D, 0x49, 0x49, 0x4E, 0x43, 0x45, 0x31,
                                        0x4E, 0x4F, 0x52, 0x54, 0x48, 0x20, 0x45, 0x4E}; /* "NORTH EN", key "NCE1" */
        static const uint8_t last[] = {0xA1, 0x3D, 0x49, 0x49, 0x4E, 0x43, 0x45, 0x31,
                                       0x54, 0x52, 0x41, 0x4E, 0x43, 0x45, 0x31, 0x00}; /* "TRANCE1" */
        check_a1(single, "HOMEWP12", ST_DEST_SINGLE, "WP12", __LINE__);
        check_a1(short_, "0007", ST_DEST_SINGLE, "0007", __LINE__); /* no zeros stripped */
        check_a1(first, "NORTH EN", ST_DEST_FIRST, "NCE1", __LINE__);
        check_a1(last, "TRANCE1", ST_DEST_LAST, "NCE1", __LINE__);
        /* wrong lengths */
        CHECK_EQ_INT(dec(single, 15, &d), ST_DEC_BAD_LENGTH);
        memcpy(b, single, 16);
        b[16] = 0;
        CHECK_EQ_INT(dec(b, 17, &d), ST_DEC_BAD_LENGTH);
        CHECK_EQ_INT(dec(b, 8, &d), ST_DEC_BAD_LENGTH);
        CHECK_EQ_INT(dec(b, 1, &d), ST_DEC_BAD_LENGTH);
    }
    /* bytes 2 and 3 and the attribute's low nibble are not checked; the
     * characters and quotes or backslashes pass as they are */
    mkA1(0, "AB\"\\", "x\"y\\ ~", b);
    b[2] = 0x00;
    b[3] = 0xFF;
    check_a1(b, "x\"y\\ ~", ST_DEST_SINGLE, "AB\"\\", __LINE__);
    /* a short key, or none */
    mkA1(0, "A", "A", b);
    check_a1(b, "A", ST_DEST_SINGLE, "A", __LINE__);
    mkA1(3, "", "Z", b);
    check_a1(b, "Z", ST_DEST_LAST, "", __LINE__);

    /* invalid: an empty part, a control or 8-bit character, a character after
     * a 0, record types other than 0, 1, 3 */
    mkA1(0, "WP12", "", b);
    expect_invalid(b, 16, __LINE__);
    mkA1(0, "WP12", "WP12", b);
    b[9] = 0x0A;
    expect_invalid(b, 16, __LINE__);
    mkA1(0, "WP12", "WP12", b);
    b[15] = 0x7F;
    expect_invalid(b, 16, __LINE__);
    mkA1(0, "WP12", "WP12", b);
    b[10] = 0xC4;
    expect_invalid(b, 16, __LINE__);
    mkA1(0, "WP12", "WP12", b);
    b[13] = 'X'; /* "WP12", 0, 'X' */
    expect_invalid(b, 16, __LINE__);
    mkA1(0, "WP12", "WP12", b);
    b[5] = 0x01; /* in the key */
    expect_invalid(b, 16, __LINE__);
    mkA1(0, "W", "WP12", b);
    b[6] = 'X'; /* key "W", 0, 'X' */
    expect_invalid(b, 16, __LINE__);
    for (unsigned x = 0; x < 16; x++) {
        mkA1(x, "WP12", "WP12", b);
        if (x == 0 || x == 1 || x == 3) {
            check_a1(b, "WP12", (int)x, "WP12", __LINE__);
        } else {
            expect_invalid(b, 16, __LINE__);
        }
    }
    CHECK_EQ_INT(st_codec_encode(0xA1, all_get, NULL, b), 0);
}

static void check_a2(const uint8_t *b, uint32_t flags, const char *id, int line)
{
    st_decoded_t d;
    memset(&d, 0xFF, sizeof d);
    if (dec(b, 7, &d) != ST_DEC_OK || d.n != 1 || d.flags != flags || d.v[0].q != ST_Q_ARRIVAL_WAYPOINT ||
        d.v[0].kind != ST_V_TEXT || strcmp(d.v[0].text, id) != 0) {
        printf("%s:%d: A2 check failed, wanted flags 0x%X id \"%s\"\n", __FILE__, line, (unsigned)flags, id);
        g_failures++;
    }
}

static void test_arrival(void)
{
    const st_dgram_info_t *info = st_codec_info(0xA2);
    st_decoded_t d;
    uint8_t b[8] = {0xA2, 0x04, 0x00, 'W', 'P', '1', '2', 0};

    CHECK(info != NULL);
    if (info) {
        CHECK_EQ_INT(info->len, 7);
        CHECK(info->can_decode && !info->can_encode);
        CHECK_EQ_INT(info->default_period_ms, 0);
        CHECK_EQ_INT(info->q[0], ST_Q_ARRIVAL_WAYPOINT);
        CHECK_EQ_INT(info->q[1], ST_Q_NONE);
        CHECK(strcmp(info->name, "arrival") == 0);
    }
    CHECK_EQ_INT(ST_DF_PERPENDICULAR_PASSED, 0x0800);
    CHECK_EQ_INT(ST_DF_ARRIVAL_CIRCLE, 0x1000);

    /* X: bit 2 perpendicular passed, bit 4 arrival circle entered; the others ignored */
    for (unsigned x = 0; x < 16; x++) {
        uint32_t f = 0;
        b[1] = (uint8_t)((x << 4) | 0x04);
        if (x & 2) f |= ST_DF_PERPENDICULAR_PASSED;
        if (x & 4) f |= ST_DF_ARRIVAL_CIRCLE;
        check_a2(b, f, "WP12", __LINE__);
    }
    {
        static const uint8_t circle[] = {0xA2, 0x44, 0x00, 0x30, 0x39, 0x39, 0x39}; /* "0999" */
        static const uint8_t both[] = {0xA2, 0x64, 0x00, 0x57, 0x50, 0x00, 0x00};   /* "WP" */
        static const uint8_t none[] = {0xA2, 0x04, 0x00, 0x00, 0x00, 0x00, 0x00};   /* no id */
        check_a2(circle, ST_DF_ARRIVAL_CIRCLE, "0999", __LINE__);
        check_a2(both, ST_DF_ARRIVAL_CIRCLE | ST_DF_PERPENDICULAR_PASSED, "WP", __LINE__);
        check_a2(none, 0, "", __LINE__);
        /* byte 2 is ignored */
        memcpy(b, circle, 7);
        b[2] = 0x5A;
        check_a2(b, ST_DF_ARRIVAL_CIRCLE, "0999", __LINE__);
        /* wrong lengths */
        CHECK_EQ_INT(dec(circle, 6, &d), ST_DEC_BAD_LENGTH);
        memcpy(b, circle, 7);
        b[7] = 0;
        CHECK_EQ_INT(dec(b, 8, &d), ST_DEC_BAD_LENGTH);
        CHECK_EQ_INT(dec(b, 3, &d), ST_DEC_BAD_LENGTH);
    }
    /* invalid characters: no id and no flags either */
    {
        static const uint8_t ctl[] = {0xA2, 0x64, 0x00, 'W', 0x07, '1', '2'};
        static const uint8_t hi[] = {0xA2, 0x64, 0x00, 'W', 'P', '1', 0x80};
        static const uint8_t gap[] = {0xA2, 0x64, 0x00, 'W', 0x00, '1', '2'};
        EXPECT_INVALID(ctl);
        EXPECT_INVALID(hi);
        EXPECT_INVALID(gap);
    }
    CHECK_EQ_INT(st_codec_encode(0xA2, all_get, NULL, b), 0);
}

/* ---- alarms: 66, 68; man overboard: 6E, 36 ---------------------------- */

static void check_info(uint8_t cmd, uint8_t len, const char *name, st_quantity_t q, int line)
{
    const st_dgram_info_t *info = st_codec_info(cmd);
    if (!info) {
        fprintf(stderr, "  line %d: no table row for %02X\n", line, cmd);
        CHECK(info != NULL);
        return;
    }
    CHECK_EQ_INT(info->len, len);
    CHECK(info->can_decode && !info->can_encode);
    CHECK_EQ_INT(info->default_period_ms, 0);
    CHECK_EQ_INT(info->q[0], q);
    CHECK_EQ_INT(info->q[1], ST_Q_NONE);
    CHECK(strcmp(info->name, name) == 0);
    {
        uint8_t o[18];
        CHECK_EQ_INT(st_codec_encode(cmd, all_get, NULL, o), 0);
    }
}

static void test_mob(void)
{
    st_decoded_t d;
    uint8_t b[12] = {0x6E, 0x07, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00};
    check_info(0x6E, 10, "mob", ST_Q_NONE, __LINE__);
    check_info(0x36, 3, "mob_cancel", ST_Q_NONE, __LINE__);
    CHECK_EQ_INT(ST_DF_MOB, 0x2000);
    CHECK_EQ_INT(ST_DF_MOB_CANCEL, 0x4000);

    /* 6E: the Knauf form, a flag and no values */
    CHECK_EQ_INT(dec(b, 10, &d), ST_DEC_OK);
    CHECK_EQ_INT(d.n, 0);
    CHECK_EQ_INT(d.flags, ST_DF_MOB);
    /* the other bytes are ignored: a man overboard is never dropped for them */
    for (unsigned i = 2; i < 10; i++) {
        memset(&b[2], 0, 8);
        b[i] = 0xA5;
        CHECK_EQ_INT(dec(b, 10, &d), ST_DEC_OK);
        CHECK_EQ_INT(d.flags, ST_DF_MOB);
    }
    b[1] = 0x77; /* a high nibble in the attribute byte, too */
    CHECK_EQ_INT(dec(b, 10, &d), ST_DEC_OK);
    CHECK_EQ_INT(d.flags, ST_DF_MOB);
    /* wrong lengths */
    CHECK_EQ_INT(dec(b, 9, &d), ST_DEC_BAD_LENGTH);
    CHECK_EQ_INT(dec(b, 11, &d), ST_DEC_BAD_LENGTH);
    CHECK_EQ_INT(dec(b, 3, &d), ST_DEC_BAD_LENGTH);

    /* 36 00 01: only that form cancels */
    {
        static const uint8_t cancel[] = {0x36, 0x00, 0x01};
        static const uint8_t bad[][3] = {{0x36, 0x00, 0x00}, {0x36, 0x00, 0x02}, {0x36, 0x00, 0xFF},
                                         {0x36, 0x10, 0x01}, {0x36, 0xF0, 0x01}};
        CHECK_EQ_INT(dec(cancel, 3, &d), ST_DEC_OK);
        CHECK_EQ_INT(d.n, 0);
        CHECK_EQ_INT(d.flags, ST_DF_MOB_CANCEL);
        for (size_t i = 0; i < sizeof bad / sizeof bad[0]; i++) {
            CHECK_EQ_INT(dec(bad[i], 3, &d), ST_DEC_OK);
            CHECK_EQ_INT(d.n, 0);
            CHECK_EQ_INT(d.flags, ST_DF_INVALID); /* no cancel */
        }
        CHECK_EQ_INT(dec(cancel, 2, &d), ST_DEC_BAD_LENGTH);
        memcpy(b, cancel, 3);
        b[3] = 0;
        CHECK_EQ_INT(dec(b, 4, &d), ST_DEC_BAD_LENGTH);
    }
}

/* 83 07 XX 00 00 00 00 00 80 00 00: XX is the code; 10 or 11 bytes. */
static void test_course_computer(void)
{
    st_decoded_t d;
    uint8_t b[13] = {0x83, 0x07, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x80, 0x00, 0x00, 0x00, 0x00};
    check_info(0x83, 0, "course_computer", ST_Q_PILOT_FAILURE, __LINE__);
    CHECK_EQ_INT(ST_PF_AUTO_RELEASE, 0x01);
    CHECK_EQ_INT(ST_PF_DRIVE_STOPPED, 0x08);
    CHECK_EQ_INT(ST_PF_TURN_CONFIRM, 0x02);
    CHECK_EQ_INT(ST_PF_TURN_PORT, 0x04);

    /* Knauf's three values, and every other one passed on as received, in
     * both lengths (attribute 07 = 10 bytes; Knauf prints 11) */
    for (unsigned len = 10; len <= 11; len++) {
        b[1] = (uint8_t)(len - 3);
        for (unsigned xx = 0; xx < 256; xx++) {
            b[2] = (uint8_t)xx;
            memset(&d, 0xFF, sizeof d);
            CHECK_EQ_INT(dec(b, (uint8_t)len, &d), ST_DEC_OK);
            CHECK_EQ_INT(d.n, 1);
            CHECK_EQ_INT(d.flags, 0);
            CHECK_EQ_INT(d.v[0].q, ST_Q_PILOT_FAILURE);
            CHECK_EQ_INT(d.v[0].kind, ST_V_CODE);
            CHECK_EQ_INT(d.v[0].code, (int32_t)xx);
        }
    }
    /* the other bytes are ignored: a failure is never dropped for them */
    b[2] = ST_PF_DRIVE_STOPPED;
    for (unsigned i = 3; i < 10; i++) {
        memset(&b[3], 0, 8);
        b[i] = 0xA5;
        CHECK_EQ_INT(dec(b, 10, &d), ST_DEC_OK);
        CHECK_EQ_INT(d.n, 1);
        CHECK_EQ_INT(d.v[0].code, ST_PF_DRIVE_STOPPED);
    }
    b[1] = 0x57; /* a high nibble in the attribute byte, too */
    CHECK_EQ_INT(dec(b, 10, &d), ST_DEC_OK);
    CHECK_EQ_INT(d.v[0].code, ST_PF_DRIVE_STOPPED);
    /* wrong lengths */
    CHECK_EQ_INT(dec(b, 3, &d), ST_DEC_BAD_LENGTH);
    CHECK_EQ_INT(dec(b, 9, &d), ST_DEC_BAD_LENGTH);
    CHECK_EQ_INT(dec(b, 12, &d), ST_DEC_BAD_LENGTH);
    /* real frames (spirit_ap bus log, track mode waiting for confirmation) */
    {
        static const uint8_t port[] = {0x83, 0x07, 0x06, 0x00, 0x00, 0x00, 0x00, 0x80, 0x00, 0x00};
        static const uint8_t stbd[] = {0x83, 0x07, 0x02, 0x00, 0x00, 0x00, 0x00, 0x80, 0x00, 0x00};
        CHECK_EQ_INT(dec(port, 10, &d), ST_DEC_OK);
        CHECK_EQ_INT(d.v[0].code, 0x06);
        CHECK_EQ_INT(dec(stbd, 10, &d), ST_DEC_OK);
        CHECK_EQ_INT(d.v[0].code, 0x02);
    }
    /* st_link cuts at the attribute: 07 is 10 bytes, 08 is 11 */
    CHECK_EQ_INT(st_datagram_len(0x07), 10);
    CHECK_EQ_INT(st_datagram_len(0x08), 11);
}

static void check_9e(const uint8_t *b, uint8_t len, const char *id, double lat, double lon, int line)
{
    st_decoded_t d;
    memset(&d, 0xFF, sizeof d);
    if (dec(b, len, &d) != ST_DEC_OK || d.n != 3 || d.flags != 0 || d.v[0].q != ST_Q_WAYPOINT_DEF_ID ||
        d.v[0].kind != ST_V_TEXT || strcmp(d.v[0].text, id) != 0 || d.v[1].q != ST_Q_WAYPOINT_DEF_LATITUDE ||
        d.v[1].kind != ST_V_NUMBER || !(fabs(d.v[1].value - lat) <= 1e-9) || d.v[2].q != ST_Q_WAYPOINT_DEF_LONGITUDE ||
        d.v[2].kind != ST_V_NUMBER || !(fabs(d.v[2].value - lon) <= 1e-9)) {
        printf("%s:%d: 9E check failed, wanted id \"%s\" lat %.9f lon %.9f\n", __FILE__, line, id, lat, lon);
        g_failures++;
    }
}

/* 9E FC 49 49 03 XX AA BB YY OO PP GG HH II JJ (Knauf) or 9E FD 00 00 00 ...
 * JJ KK (real devices): position in degrees + 1/100 minutes, the last four
 * characters of the name. */
static void test_waypoint_def(void)
{
    const st_dgram_info_t *info = st_codec_info(0x9E);
    st_decoded_t d;
    /* 52 30.50' N, 4 53.20' E, "WP12" */
    static const uint8_t base[15] = {0x9E, 0xFC, 0x49, 0x49, 0x03, 0x34, 0xEA, 0x0B,
                                     0x04, 0xC8, 0x94, 'W',  'P',  '1',  '2'};
    const double lat0 = 52 + 30.50 / 60, lon0 = 4 + 53.20 / 60;
    uint8_t b[17];

    CHECK(info != NULL);
    if (info) {
        CHECK_EQ_INT(info->len, 0); /* 15 (Knauf) or 16 (real devices) */
        CHECK(info->can_decode && !info->can_encode);
        CHECK_EQ_INT(info->default_period_ms, 0);
        CHECK_EQ_INT(info->q[0], ST_Q_WAYPOINT_DEF_ID);
        CHECK_EQ_INT(info->q[1], ST_Q_WAYPOINT_DEF_LATITUDE);
        CHECK_EQ_INT(info->q[2], ST_Q_WAYPOINT_DEF_LONGITUDE);
        CHECK_EQ_INT(info->q[3], ST_Q_NONE);
        CHECK(strcmp(info->name, "waypoint_def") == 0);
    }
    CHECK_EQ_INT(st_datagram_len(0xFC), 15);
    CHECK_EQ_INT(st_datagram_len(0xFD), 16);
    check_9e(base, 15, "WP12", lat0, lon0, __LINE__);

    /* hemispheres: BB & 0x80 south, PP & 0x80 east (clear: west) */
    memcpy(b, base, 15);
    b[7] |= 0x80;
    b[10] &= 0x7F;
    check_9e(b, 15, "WP12", -lat0, -lon0, __LINE__);
    /* the minutes' high bits are BB & 0x1F: 0x60 is ignored */
    memcpy(b, base, 15);
    b[7] |= 0x60;
    b[10] |= 0x60;
    check_9e(b, 15, "WP12", lat0, lon0, __LINE__);
    /* bytes 2 to 4 and the attribute's high nibble are ignored */
    memcpy(b, base, 15);
    b[1] = 0x0C;
    b[2] = 0x00;
    b[3] = 0xFF;
    b[4] = 0x5A;
    check_9e(b, 15, "WP12", lat0, lon0, __LINE__);
    /* the limits: 0 (no -0), 59.99', 90 S / 180 E */
    {
        static const uint8_t zero[15] = {0x9E, 0xFC, 0x49, 0x49, 0x03, 0, 0, 0x80, 0, 0, 0x00, '0', '9', '9', '9'};
        static const uint8_t max[15] = {0x9E, 0xFC, 0x49, 0x49, 0x03, 89, 0x6F, 0x17, 179, 0x6F, 0x97, 'A', 0, 0, 0};
        static const uint8_t pole[15] = {0x9E, 0xFC, 0x49, 0x49, 0x03, 90, 0, 0x80, 180, 0, 0x80, 0, 0, 0, 0};
        check_9e(zero, 15, "0999", 0.0, 0.0, __LINE__);
        CHECK(dec(zero, 15, &d) == ST_DEC_OK && !signbit(d.v[1].value) && !signbit(d.v[2].value));
        check_9e(max, 15, "A", 89 + 59.99 / 60, 179 + 59.99 / 60, __LINE__);
        check_9e(pole, 15, "", -90.0, 180.0, __LINE__);
    }
    /* Real 16-byte captures, the 16th byte ignored. spirit_ap's bus log
     * (Raymarine plotter, waypoint "0001"): the same log's 50/51 put the boat
     * at 59 06.38' N 18 16.53' E and its 85 says 0.38 nm at 315 T, which fits
     * 59 06.64' N 18 16.01' E with the minutes in 1/100. The OpenCPN wiki's
     * capture from a SeaTalk-to-SeaTalkNG converter: 41 30.22' N 2 24.87' E. */
    {
        static const uint8_t spirit[16] = {0x9E, 0xFD, 0x00, 0x00, 0x00, 0x3B, 0x98, 0x02,
                                           0x12, 0x41, 0x86, 0x30, 0x30, 0x30, 0x31, 0x11};
        static const uint8_t ocpn[16] = {0x9E, 0xFD, 0x00, 0x00, 0x00, 0x29, 0xCE, 0x0B,
                                         0x02, 0xB7, 0x89, 0x30, 0x30, 0x30, 0x31, 0x88};
        check_9e(spirit, 16, "0001", 59 + 6.64 / 60, 18 + 16.01 / 60, __LINE__);
        memcpy(b, spirit, 16);
        b[15] = 0x00;
        check_9e(b, 16, "0001", 59 + 6.64 / 60, 18 + 16.01 / 60, __LINE__);
        check_9e(ocpn, 16, "0001", 41 + 30.22 / 60, 2 + 24.87 / 60, __LINE__);
    }
    /* out of range: no values, ST_DF_INVALID */
    {
        static const struct {
            unsigned at;
            uint8_t v;
        } bad[] = {
            {5, 91},   /* latitude degrees */
            {5, 0xFF},
            {8, 181},  /* longitude degrees */
            {8, 0xFF},
            {6, 0x70}, /* latitude minutes 60.00 (0x1770) */
            {9, 0x70}, /* longitude minutes 60.00 */
        };
        for (size_t i = 0; i < sizeof bad / sizeof bad[0]; i++) {
            memcpy(b, base, 15);
            b[bad[i].at] = bad[i].v;
            if (bad[i].at == 6) b[7] = (uint8_t)((b[7] & 0xE0) | 0x17);
            if (bad[i].at == 9) b[10] = (uint8_t)((b[10] & 0xE0) | 0x17);
            expect_invalid(b, 15, __LINE__);
        }
        memcpy(b, base, 15);
        b[7] = 0x1F; /* 81.xx minutes */
        expect_invalid(b, 15, __LINE__);
        memcpy(b, base, 15);
        b[5] = 90; /* 90 degrees and minutes */
        expect_invalid(b, 15, __LINE__);
        memcpy(b, base, 15);
        b[8] = 180;
        expect_invalid(b, 15, __LINE__);
    }
    /* invalid characters */
    {
        static const uint8_t ctl[] = {0x07, 0x80, 0x7F};
        for (size_t i = 0; i < sizeof ctl; i++) {
            memcpy(b, base, 15);
            b[12] = ctl[i];
            expect_invalid(b, 15, __LINE__);
        }
        memcpy(b, base, 15);
        b[12] = 0x00; /* a 0 followed by a character */
        expect_invalid(b, 15, __LINE__);
    }
    /* wrong lengths */
    memcpy(b, base, 15);
    b[15] = 0;
    b[16] = 0;
    CHECK_EQ_INT(dec(b, 14, &d), ST_DEC_BAD_LENGTH);
    CHECK_EQ_INT(dec(b, 17, &d), ST_DEC_BAD_LENGTH);
    CHECK_EQ_INT(dec(b, 3, &d), ST_DEC_BAD_LENGTH);
    CHECK_EQ_INT(st_codec_encode(0x9E, all_get, NULL, b), 0);
}

static void test_wind_alarm(void)
{
    st_decoded_t d;
    uint8_t b[5] = {0x66, 0x00, 0x00, 0x00, 0x00};
    check_info(0x66, 3, "wind_alarm", ST_Q_WIND_ALARM, __LINE__);
    /* Knauf's bits: X apparent, Y true; 8 angle low, 4 angle high, 2 speed low, 1 speed high */
    CHECK_EQ_INT(ST_WA_AWA_LOW, 0x80);
    CHECK_EQ_INT(ST_WA_AWA_HIGH, 0x40);
    CHECK_EQ_INT(ST_WA_AWS_LOW, 0x20);
    CHECK_EQ_INT(ST_WA_AWS_HIGH, 0x10);
    CHECK_EQ_INT(ST_WA_TWA_LOW, 0x08);
    CHECK_EQ_INT(ST_WA_TWA_HIGH, 0x04);
    CHECK_EQ_INT(ST_WA_TWS_LOW, 0x02);
    CHECK_EQ_INT(ST_WA_TWS_HIGH, 0x01);
    /* every XY, 00 (ended) included, is the code */
    for (unsigned xy = 0; xy < 256; xy++) {
        b[2] = (uint8_t)xy;
        CHECK_EQ_INT(dec(b, 3, &d), ST_DEC_OK);
        CHECK_EQ_INT(d.n, 1);
        CHECK_EQ_INT(d.flags, 0);
        CHECK_EQ_INT(d.v[0].q, ST_Q_WIND_ALARM);
        CHECK_EQ_INT(d.v[0].kind, ST_V_CODE);
        CHECK_EQ_INT(d.v[0].code, (int32_t)xy);
    }
    /* a high nibble in byte 1 is not a known form */
    for (unsigned h = 1; h < 16; h++) {
        b[1] = (uint8_t)(h << 4);
        b[2] = 0x81;
        CHECK_EQ_INT(dec(b, 3, &d), ST_DEC_OK);
        CHECK_EQ_INT(d.n, 0);
        CHECK_EQ_INT(d.flags, ST_DF_INVALID);
    }
    b[1] = 0x00;
    CHECK_EQ_INT(dec(b, 2, &d), ST_DEC_BAD_LENGTH);
    CHECK_EQ_INT(dec(b, 4, &d), ST_DEC_BAD_LENGTH);
}

static void test_alarm_ack(void)
{
    st_decoded_t d;
    uint8_t b[6] = {0x68, 0x11, 0x01, 0x00, 0x00, 0x00};
    check_info(0x68, 4, "alarm_ack", ST_Q_ALARM_ACK, __LINE__);
    CHECK_EQ_INT(ST_ACK_SHALLOW, 1);
    CHECK_EQ_INT(ST_ACK_DEEP, 2);
    CHECK_EQ_INT(ST_ACK_ANCHOR, 3);
    CHECK_EQ_INT(ST_ACK_TWS_HIGH, 4);
    CHECK_EQ_INT(ST_ACK_TWS_LOW, 5);
    CHECK_EQ_INT(ST_ACK_TWA_HIGH, 6);
    CHECK_EQ_INT(ST_ACK_TWA_LOW, 7);
    CHECK_EQ_INT(ST_ACK_AWS_HIGH, 8);
    CHECK_EQ_INT(ST_ACK_AWS_LOW, 9);
    CHECK_EQ_INT(ST_ACK_AWA_HIGH, 10);
    CHECK_EQ_INT(ST_ACK_AWA_LOW, 11);
    /* X = 1..B is the alarm; 0 and C..F are rejected. Bytes 2 and 3 are ignored. */
    for (unsigned x = 0; x < 16; x++) {
        static const uint8_t yy[] = {0x01, 0x03, 0x15, 0xFF};
        for (size_t k = 0; k < sizeof yy; k++) {
            b[1] = (uint8_t)((x << 4) | 0x01);
            b[2] = yy[k];
            b[3] = (uint8_t)k;
            CHECK_EQ_INT(dec(b, 4, &d), ST_DEC_OK);
            if (x >= 1 && x <= 11) {
                CHECK_EQ_INT(d.n, 1);
                CHECK_EQ_INT(d.flags, 0);
                CHECK_EQ_INT(d.v[0].q, ST_Q_ALARM_ACK);
                CHECK_EQ_INT(d.v[0].kind, ST_V_CODE);
                CHECK_EQ_INT(d.v[0].code, (int32_t)x);
            } else {
                CHECK_EQ_INT(d.n, 0);
                CHECK_EQ_INT(d.flags, ST_DF_INVALID);
            }
        }
    }
    /* the ST40 wind instrument's example: true wind high */
    {
        static const uint8_t st40[] = {0x68, 0x41, 0x15, 0x00};
        CHECK_EQ_INT(dec(st40, 4, &d), ST_DEC_OK);
        CHECK_EQ_INT(d.v[0].code, ST_ACK_TWS_HIGH);
        CHECK_EQ_INT(dec(st40, 3, &d), ST_DEC_BAD_LENGTH);
        memcpy(b, st40, 4);
        CHECK_EQ_INT(dec(b, 5, &d), ST_DEC_BAD_LENGTH);
    }
}

static void test_gps_coordinates(void)
{
    st_decoded_t d;
    uint8_t scratch[18];
    unsigned cmd, deg, bit, mi, z;

    /* Table rows */
    {
        static const struct {
            uint8_t cmd, len;
            const char *name;
            st_quantity_t q0, q1;
        } rows[] = {
            {0x50, 5, "latitude", ST_Q_LATITUDE, ST_Q_NONE},
            {0x51, 5, "longitude", ST_Q_LONGITUDE, ST_Q_NONE},
            {0x58, 8, "position_raw", ST_Q_LATITUDE_RAW, ST_Q_LONGITUDE_RAW},
        };
        size_t r;
        for (r = 0; r < ARRAY_LEN(rows); r++) {
            const st_dgram_info_t *info = st_codec_info(rows[r].cmd);
            CHECK(info != NULL);
            if (!info) continue;
            CHECK_EQ_INT(info->len, rows[r].len);
            CHECK(strcmp(info->name, rows[r].name) == 0);
            CHECK(info->can_decode && info->can_encode == (rows[r].cmd != 0x58)); /* 58 is not sent */
            CHECK_EQ_INT(info->default_period_ms, rows[r].cmd == 0x58 ? 0 : 1000);
            CHECK_EQ_INT(info->q[0], rows[r].q0);
            CHECK_EQ_INT(info->q[1], rows[r].q1);
            CHECK_EQ_INT(info->q[2], ST_Q_NONE);
            CHECK_EQ_INT(st_codec_encode(rows[r].cmd, all_get, NULL, scratch) != 0, rows[r].cmd != 0x58);
        }
    }

    /* 50: 52 deg 30.50 min = 52 + 30.5/60 = 52.508333; 3050 = 0x0BEA, little-endian EA 0B;
     * the South bit makes it 0x8BEA = EA 8B. */
    {
        static const uint8_t n1[] = {0x50, 0x02, 0x34, 0xEA, 0x0B};
        static const uint8_t s1[] = {0x50, 0x02, 0x34, 0xEA, 0x8B};
        static const uint8_t hi[] = {0x50, 0xF2, 0x34, 0xEA, 0x0B}; /* attribute nibble ignored */
        static const uint8_t lo[] = {0x50, 0x00, 0x34, 0xEA, 0x0B}; /* length nibble ignored */
        EXPECT_NUM(n1, ST_Q_LATITUDE, 52.0 + 30.5 / 60.0);
        EXPECT_NUM(s1, ST_Q_LATITUDE, -(52.0 + 30.5 / 60.0));
        EXPECT_NUM(hi, ST_Q_LATITUDE, 52.0 + 30.5 / 60.0);
        EXPECT_NUM(lo, ST_Q_LATITUDE, 52.0 + 30.5 / 60.0);
    }
    /* 51: 4 deg 53.20 min = 4.886667; 5320 = 0x14C8 = C8 14; East = bit 15 = C8 94 */
    {
        static const uint8_t e1[] = {0x51, 0x02, 0x04, 0xC8, 0x94};
        static const uint8_t w1[] = {0x51, 0x02, 0x04, 0xC8, 0x14};
        EXPECT_NUM(e1, ST_Q_LONGITUDE, 4.0 + 53.2 / 60.0);
        EXPECT_NUM(w1, ST_Q_LONGITUDE, -(4.0 + 53.2 / 60.0));
    }
    /* Zero is +0 with either sign bit; 59.99 minutes is the largest valid minute value */
    {
        static const uint8_t z0n[] = {0x50, 0x02, 0x00, 0x00, 0x00};
        static const uint8_t z0s[] = {0x50, 0x02, 0x00, 0x00, 0x80};
        static const uint8_t z0e[] = {0x51, 0x02, 0x00, 0x00, 0x80};
        static const uint8_t z0w[] = {0x51, 0x02, 0x00, 0x00, 0x00};
        static const uint8_t m5999[] = {0x50, 0x02, 0x59, 0x6F, 0x17}; /* 89 deg (0x59) 59.99 min: 5999 = 0x176F */
        static const uint8_t m6000[] = {0x50, 0x02, 0x10, 0x70, 0x17}; /* 60.00 minutes: 6000 = 0x1770 */
        static const uint8_t mmax[] = {0x51, 0x02, 0x10, 0xFF, 0xFF};  /* 327.67 minutes, East */
        EXPECT_NUM(z0n, ST_Q_LATITUDE, 0.0);
        EXPECT_NUM(z0s, ST_Q_LATITUDE, 0.0);
        EXPECT_NUM(z0e, ST_Q_LONGITUDE, 0.0);
        EXPECT_NUM(z0w, ST_Q_LONGITUDE, 0.0);
        EXPECT_NUM(m5999, ST_Q_LATITUDE, 89.0 + 59.99 / 60.0);
        EXPECT_INVALID(m6000);
        EXPECT_INVALID(mmax);
    }
    /* 90 and 180 exactly are valid, a hundredth of a minute more is not;
     * 0x5A = 90, 0xB4 = 180, 0xB3 = 179 */
    {
        static const uint8_t n90[] = {0x50, 0x02, 0x5A, 0x00, 0x00};
        static const uint8_t s90[] = {0x50, 0x02, 0x5A, 0x00, 0x80};
        static const uint8_t n90b[] = {0x50, 0x02, 0x5A, 0x01, 0x00};
        static const uint8_t s90b[] = {0x50, 0x02, 0x5A, 0x01, 0x80};
        static const uint8_t n91[] = {0x50, 0x02, 0x5B, 0x00, 0x00};
        static const uint8_t e180[] = {0x51, 0x02, 0xB4, 0x00, 0x80};
        static const uint8_t w180[] = {0x51, 0x02, 0xB4, 0x00, 0x00};
        static const uint8_t e180b[] = {0x51, 0x02, 0xB4, 0x01, 0x80};
        static const uint8_t w180b[] = {0x51, 0x02, 0xB4, 0x01, 0x00};
        static const uint8_t e179[] = {0x51, 0x02, 0xB3, 0x6F, 0x97}; /* 179 deg 59.99 East: 0x176F | 0x8000 */
        static const uint8_t e255[] = {0x51, 0x02, 0xFF, 0x00, 0x80};
        EXPECT_NUM(n90, ST_Q_LATITUDE, 90.0);
        EXPECT_NUM(s90, ST_Q_LATITUDE, -90.0);
        EXPECT_INVALID(n90b);
        EXPECT_INVALID(s90b);
        EXPECT_INVALID(n91);
        EXPECT_NUM(e180, ST_Q_LONGITUDE, 180.0);
        EXPECT_NUM(w180, ST_Q_LONGITUDE, -180.0);
        EXPECT_INVALID(e180b);
        EXPECT_INVALID(w180b);
        EXPECT_NUM(e179, ST_Q_LONGITUDE, 179.0 + 59.99 / 60.0);
        EXPECT_INVALID(e255);
    }
    /* Wrong lengths */
    {
        static const uint8_t b[] = {0x50, 0x02, 0x34, 0xEA, 0x0B, 0x00};
        CHECK_EQ_INT(dec(b, 4, &d), ST_DEC_BAD_LENGTH);
        CHECK_EQ_INT(dec(b, 6, &d), ST_DEC_BAD_LENGTH);
        CHECK_EQ_INT(dec(b, 1, &d), ST_DEC_BAD_LENGTH);
        CHECK_EQ_INT(dec(b, 3, &d), ST_DEC_BAD_LENGTH);
    }
    /* Every degree value with the boundary minutes and both sign bits against
     * the rule written out separately. */
    for (cmd = 0x50; cmd <= 0x51; cmd++) {
        static const unsigned mins[] = {0, 1, 5999, 6000, 6001, 0x7FFF};
        const unsigned max_deg = cmd == 0x50 ? 90 : 180;
        for (deg = 0; deg < 256; deg++) {
            for (mi = 0; mi < ARRAY_LEN(mins); mi++) {
                for (bit = 0; bit < 2; bit++) {
                    uint8_t b[5];
                    const unsigned y = mins[mi] | (bit ? 0x8000u : 0);
                    const bool ok = mins[mi] < 6000 && (deg < max_deg || (deg == max_deg && mins[mi] == 0));
                    const double mag = (double)deg + (double)mins[mi] / 100.0 / 60.0;
                    /* 50: bit = South (negative); 51: bit = East (positive) */
                    const bool neg = cmd == 0x50 ? bit != 0 : bit == 0;
                    b[0] = (uint8_t)cmd;
                    b[1] = 0x02;
                    b[2] = (uint8_t)deg;
                    b[3] = (uint8_t)(y & 0xFF);
                    b[4] = (uint8_t)(y >> 8);
                    if (ok) {
                        expect_num(b, 5, cmd == 0x50 ? ST_Q_LATITUDE : ST_Q_LONGITUDE,
                                   (neg && mag != 0.0) ? -mag : mag, __LINE__);
                    } else {
                        expect_invalid(b, 5, __LINE__);
                    }
                }
            }
        }
    }

    /* 58: 52 deg 30.500 min and 4 deg 53.200 min.
     * 30500 = 0x7724 (XX YY = 77 24); 53200 = 0xCFD0 (QQ RR = CF D0). Z & 1 = South, Z & 2 = East. */
    {
        static const uint8_t base[] = {0x58, 0x05, 0x34, 0x77, 0x24, 0x04, 0xCF, 0xD0};
        const double la = 52.0 + 30.5 / 60.0, lo = 4.0 + 53.2 / 60.0;
        const double want[4][2] = {{la, -lo}, {-la, -lo}, {la, lo}, {-la, lo}};
        uint8_t b[8];
        memcpy(b, base, sizeof b);
        for (z = 0; z < 4; z++) {
            b[1] = (uint8_t)((z << 4) | 0x05);
            CHECK_EQ_INT(dec(b, 8, &d), ST_DEC_OK);
            CHECK_EQ_INT(d.n, 2);
            CHECK_EQ_INT(d.flags, 0);
            CHECK_EQ_INT(d.v[0].q, ST_Q_LATITUDE_RAW);
            CHECK_EQ_INT(d.v[1].q, ST_Q_LONGITUDE_RAW);
            CHECK_EQ_INT(d.v[0].kind, ST_V_NUMBER);
            CHECK_EQ_INT(d.v[1].kind, ST_V_NUMBER);
            CHECK_NEAR(d.v[0].value, want[z][0], 1e-9);
            CHECK_NEAR(d.v[1].value, want[z][1], 1e-9);
        }
        /* the length nibble does not matter, nor do the Z bits above 2: Z = 0xC is North, West */
        b[1] = 0xC0;
        CHECK_EQ_INT(dec(b, 8, &d), ST_DEC_OK);
        CHECK_NEAR(d.v[0].value, la, 1e-9);
        CHECK_NEAR(d.v[1].value, -lo, 1e-9);
        b[1] = 0xEA; /* Z = 0xE: East, North */
        CHECK_EQ_INT(dec(b, 8, &d), ST_DEC_OK);
        CHECK_NEAR(d.v[0].value, la, 1e-9);
        CHECK_NEAR(d.v[1].value, lo, 1e-9);
        /* wrong lengths */
        CHECK_EQ_INT(dec(b, 7, &d), ST_DEC_BAD_LENGTH);
        CHECK_EQ_INT(dec(b, 9, &d), ST_DEC_BAD_LENGTH);
        CHECK_EQ_INT(dec(b, 5, &d), ST_DEC_BAD_LENGTH);
        CHECK_EQ_INT(dec(b, 1, &d), ST_DEC_BAD_LENGTH);
    }
    /* 58 boundaries: 59.999 minutes (59999 = 0xEA5F) is valid, 60.000 (0xEA60) is not;
     * 90 and 180 exactly are valid (0x5A, 0xB4), one thousandth of a minute more is not;
     * zero is +0 whatever the sign */
    {
        static const uint8_t ok59[] = {0x58, 0x25, 0x00, 0xEA, 0x5F, 0x00, 0xEA, 0x5F};
        static const uint8_t bad60a[] = {0x58, 0x25, 0x00, 0xEA, 0x60, 0x00, 0x00, 0x00};
        static const uint8_t bad60o[] = {0x58, 0x25, 0x00, 0x00, 0x00, 0x00, 0xEA, 0x60};
        static const uint8_t max90[] = {0x58, 0x15, 0x5A, 0x00, 0x00, 0xB4, 0x00, 0x00};  /* S, W */
        static const uint8_t max90e[] = {0x58, 0x35, 0x5A, 0x00, 0x00, 0xB4, 0x00, 0x00}; /* S, E */
        static const uint8_t bad90[] = {0x58, 0x05, 0x5A, 0x00, 0x01, 0x00, 0x00, 0x00};
        static const uint8_t bad180[] = {0x58, 0x25, 0x00, 0x00, 0x00, 0xB4, 0x00, 0x01};
        static const uint8_t bad91[] = {0x58, 0x05, 0x5B, 0x00, 0x00, 0x00, 0x00, 0x00};
        static const uint8_t bad181[] = {0x58, 0x25, 0x00, 0x00, 0x00, 0xB5, 0x00, 0x00};
        static const uint8_t huge[] = {0x58, 0x25, 0x00, 0xFF, 0xFF, 0x00, 0x00, 0x00};
        static const uint8_t zero[] = {0x58, 0x15, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00}; /* S, W: both -0 candidates */
        CHECK_EQ_INT(dec(ok59, 8, &d), ST_DEC_OK);
        CHECK_EQ_INT(d.n, 2);
        CHECK_NEAR(d.v[0].value, 59.999 / 60.0, 1e-12);
        CHECK_NEAR(d.v[1].value, 59.999 / 60.0, 1e-12);
        EXPECT_INVALID(bad60a);
        EXPECT_INVALID(bad60o);
        EXPECT_INVALID(bad90);
        EXPECT_INVALID(bad180);
        EXPECT_INVALID(bad91);
        EXPECT_INVALID(bad181);
        EXPECT_INVALID(huge);
        CHECK_EQ_INT(dec(max90, 8, &d), ST_DEC_OK);
        CHECK_NEAR(d.v[0].value, -90.0, 0);
        CHECK_NEAR(d.v[1].value, -180.0, 0);
        CHECK_EQ_INT(dec(max90e, 8, &d), ST_DEC_OK);
        CHECK_NEAR(d.v[0].value, -90.0, 0);
        CHECK_NEAR(d.v[1].value, 180.0, 0);
        CHECK_EQ_INT(dec(zero, 8, &d), ST_DEC_OK);
        CHECK_EQ_INT(d.n, 2);
        CHECK(d.v[0].value == 0.0 && !signbit(d.v[0].value));
        CHECK(d.v[1].value == 0.0 && !signbit(d.v[1].value));
    }
    /* 58 sweep: one invalid half rejects both; degrees and minutes against the rule */
    for (z = 0; z < 4; z++) {
        static const unsigned mins[] = {0, 1, 59999, 60000, 65535};
        unsigned half;
        for (half = 0; half < 2; half++) {
            const unsigned max_deg = half ? 180 : 90;
            for (deg = 0; deg < 256; deg++) {
                for (mi = 0; mi < ARRAY_LEN(mins); mi++) {
                    uint8_t b[8] = {0x58, 0x05, 0x34, 0x77, 0x24, 0x04, 0xCF, 0xD0}; /* valid: 52 30.5, 4 53.2 */
                    const bool ok = mins[mi] < 60000 && (deg < max_deg || (deg == max_deg && mins[mi] == 0));
                    const double mag = (double)deg + (double)mins[mi] / 1000.0 / 60.0;
                    const unsigned o = half ? 5 : 2;
                    b[1] = (uint8_t)((z << 4) | 0x05);
                    b[o] = (uint8_t)deg;
                    b[o + 1] = (uint8_t)(mins[mi] >> 8);
                    b[o + 2] = (uint8_t)(mins[mi] & 0xFF);
                    memset(&d, 0xFF, sizeof d);
                    if (!ok) {
                        expect_invalid(b, 8, __LINE__);
                        continue;
                    }
                    CHECK_EQ_INT(dec(b, 8, &d), ST_DEC_OK);
                    CHECK_EQ_INT(d.n, 2);
                    CHECK_EQ_INT(d.flags, 0);
                    if (d.n == 2) {
                        const bool neg = half ? (z & 2) == 0 : (z & 1) != 0;
                        CHECK_NEAR(d.v[half].value, (neg && mag != 0.0) ? -mag : mag, 1e-9);
                        CHECK(!(d.v[half].value == 0.0 && signbit(d.v[half].value)));
                    }
                }
            }
        }
    }
}

/* 54 T1 RS HH built from the fields: second = ((S << 4) | T) & 0x3F, so T is
 * the low 4 bits of the second and S & 3 its high 2 bits; minute = RS >> 2. */
static void mk54(unsigned h, unsigned m, unsigned s, uint8_t *b)
{
    b[0] = 0x54;
    b[1] = (uint8_t)(((s & 0xF) << 4) | 0x1);
    b[2] = (uint8_t)(((m & 0x3F) << 2) | ((s >> 4) & 3));
    b[3] = (uint8_t)h;
}

static void check_time(const uint8_t *b, unsigned h, unsigned m, unsigned s, int line)
{
    st_decoded_t d;
    if (dec(b, 4, &d) != ST_DEC_OK || d.n != 1 || d.flags != 0 || d.v[0].q != ST_Q_TIME ||
        d.v[0].kind != ST_V_TIME || d.v[0].time.hour != h || d.v[0].time.min != m || d.v[0].time.sec != s) {
        printf("%s:%d: time check failed, wanted %02u:%02u:%02u\n", __FILE__, line, h, m, s);
        g_failures++;
    }
}

static void check_date(const uint8_t *b, unsigned y, unsigned mo, unsigned da, int line)
{
    st_decoded_t d;
    if (dec(b, 4, &d) != ST_DEC_OK || d.n != 1 || d.flags != 0 || d.v[0].q != ST_Q_DATE ||
        d.v[0].kind != ST_V_DATE || d.v[0].date.year != y || d.v[0].date.month != mo || d.v[0].date.day != da) {
        printf("%s:%d: date check failed, wanted %04u-%02u-%02u\n", __FILE__, line, y, mo, da);
        g_failures++;
    }
}

static void test_gps_time_date(void)
{
    st_decoded_t d;
    unsigned h, m, s, mo, da, c;

    {
        const st_dgram_info_t *t = st_codec_info(0x54), *dt = st_codec_info(0x56);
        CHECK(t != NULL && dt != NULL);
        if (t && dt) {
            CHECK_EQ_INT(t->len, 4);
            CHECK_EQ_INT(dt->len, 4);
            CHECK(strcmp(t->name, "gps_time") == 0);
            CHECK(strcmp(dt->name, "gps_date") == 0);
            CHECK(t->can_decode && t->can_encode && dt->can_decode && dt->can_encode);
            CHECK_EQ_INT(t->default_period_ms, 1000);
            CHECK_EQ_INT(dt->default_period_ms, 5000);
            CHECK_EQ_INT(t->q[0], ST_Q_TIME);
            CHECK_EQ_INT(t->q[1], ST_Q_NONE);
            CHECK_EQ_INT(dt->q[0], ST_Q_DATE);
            CHECK_EQ_INT(dt->q[1], ST_Q_NONE);
        }
    }

    /* 12:34:56 -> hour HH = 0x0C; minute 34 << 2 = 0x88; second 56 = 0x38: its low 4 bits 8
     * are T (high nibble of byte 1: 0x81) and its high 2 bits 3 are the low 2 bits of RS: 0x8B. */
    {
        static const uint8_t t1[] = {0x54, 0x81, 0x8B, 0x0C};
        static const uint8_t t0[] = {0x54, 0x01, 0x00, 0x00}; /* 00:00:00 */
        /* 23:59:59: HH = 0x17; minute 59 << 2 = 0xEC; second 59 = 0x3B: T = 0xB, 2 bits = 3 -> RS = 0xEF */
        static const uint8_t tmax[] = {0x54, 0xB1, 0xEF, 0x17};
        static const uint8_t tlen[] = {0x54, 0x8F, 0x8B, 0x0C}; /* low nibble of byte 1 ignored */
        check_time(t1, 12, 34, 56, __LINE__);
        check_time(t0, 0, 0, 0, __LINE__);
        check_time(tmax, 23, 59, 59, __LINE__);
        check_time(tlen, 12, 34, 56, __LINE__);
    }
    /* Out of range: hour 24, minute 60 (0xF0 = 60 << 2), minute 63, second 60 (0x3C: T = 0xC, high 2 bits 3),
     * second 63, hour 0xFF; and 23:34:59 (second 0x3B) is still valid */
    {
        static const uint8_t h24[] = {0x54, 0x01, 0x00, 0x18};
        static const uint8_t m60[] = {0x54, 0x01, 0xF0, 0x0C};
        static const uint8_t m63[] = {0x54, 0x01, 0xFC, 0x0C};
        static const uint8_t s60[] = {0x54, 0xC1, 0x8B, 0x0C};
        static const uint8_t s63[] = {0x54, 0xF1, 0x8B, 0x0C};
        static const uint8_t hff[] = {0x54, 0x01, 0x00, 0xFF};
        static const uint8_t h23s59[] = {0x54, 0xB1, 0x8B, 0x17};
        EXPECT_INVALID(h24);
        EXPECT_INVALID(m60);
        EXPECT_INVALID(m63);
        EXPECT_INVALID(s60);
        EXPECT_INVALID(s63);
        EXPECT_INVALID(hff);
        check_time(h23s59, 23, 34, 59, __LINE__);
    }
    /* All hours, minutes and seconds the layout can hold */
    for (h = 0; h < 256; h++) {
        for (m = 0; m < 64; m++) {
            for (s = 0; s < 64; s++) {
                uint8_t b[4];
                mk54(h, m, s, b);
                if (h <= 23 && m <= 59 && s <= 59) {
                    check_time(b, h, m, s, __LINE__);
                } else {
                    expect_invalid(b, 4, __LINE__);
                }
            }
        }
    }
    {
        static const uint8_t b[] = {0x54, 0x81, 0x8B, 0x0C, 0x00};
        CHECK_EQ_INT(dec(b, 3, &d), ST_DEC_BAD_LENGTH);
        CHECK_EQ_INT(dec(b, 5, &d), ST_DEC_BAD_LENGTH);
        CHECK_EQ_INT(dec(b, 1, &d), ST_DEC_BAD_LENGTH);
    }

    /* 56: 2 December 2026 -> M = 12 = 0xC (byte 1 = 0xC1), day 2, year 26 = 0x1A */
    {
        static const uint8_t d1[] = {0x56, 0xCF, 0x02, 0x1A}; /* low nibble of byte 1 ignored */
        static const uint8_t d2[] = {0x56, 0x11, 0x1F, 0x63}; /* 31 January 2099 (YY = 99 = 0x63) */
        static const uint8_t leap[] = {0x56, 0x21, 0x1D, 0x18};   /* 29 February 2024 */
        static const uint8_t noleap[] = {0x56, 0x21, 0x1D, 0x17}; /* 29 February 2023 */
        static const uint8_t y2000[] = {0x56, 0x21, 0x1D, 0x00};  /* 29 February 2000: leap */
        static const uint8_t y2100[] = {0x56, 0x21, 0x1D, 0x64};  /* 29 February 2100: not leap */
        static const uint8_t y2200[] = {0x56, 0x21, 0x1D, 0xC8};  /* 29 February 2200: not leap */
        static const uint8_t feb28[] = {0x56, 0x21, 0x1C, 0x17};
        static const uint8_t feb30[] = {0x56, 0x21, 0x1E, 0x18};
        check_date(d1, 2026, 12, 2, __LINE__);
        check_date(d2, 2099, 1, 31, __LINE__);
        check_date(leap, 2024, 2, 29, __LINE__);
        EXPECT_INVALID(noleap);
        check_date(y2000, 2000, 2, 29, __LINE__);
        EXPECT_INVALID(y2100);
        EXPECT_INVALID(y2200);
        check_date(feb28, 2023, 2, 28, __LINE__);
        EXPECT_INVALID(feb30);
    }
    /* Every month 0..15 and every day 0..255 in a leap year, a common year, a
     * century that is not a leap year, one that is, and 2200, against a
     * separate calendar. */
    for (c = 0; c < 5; c++) {
        static const unsigned yy[] = {24, 23, 100, 0, 200};
        static const unsigned dim[13] = {0, 31, 28, 31, 30, 31, 30, 31, 31, 30, 31, 30, 31};
        const unsigned year = 2000 + yy[c];
        const bool leap = (year % 400 == 0) || (year % 4 == 0 && year % 100 != 0);
        for (mo = 0; mo < 16; mo++) {
            for (da = 0; da < 256; da++) {
                uint8_t b[4];
                const unsigned max = (mo >= 1 && mo <= 12) ? dim[mo] + ((mo == 2 && leap) ? 1u : 0u) : 0u;
                b[0] = 0x56;
                b[1] = (uint8_t)((mo << 4) | 0x01);
                b[2] = (uint8_t)da;
                b[3] = (uint8_t)yy[c];
                if (da >= 1 && da <= max) {
                    check_date(b, year, mo, da, __LINE__);
                } else {
                    expect_invalid(b, 4, __LINE__);
                }
            }
        }
    }
    {
        static const uint8_t b[] = {0x56, 0xC1, 0x02, 0x1A, 0x00};
        CHECK_EQ_INT(dec(b, 3, &d), ST_DEC_BAD_LENGTH);
        CHECK_EQ_INT(dec(b, 5, &d), ST_DEC_BAD_LENGTH);
        CHECK_EQ_INT(dec(b, 1, &d), ST_DEC_BAD_LENGTH);
    }
}

static void test_gps_fix(void)
{
    st_decoded_t d;
    unsigned qq, hh;

    {
        const st_dgram_info_t *i57 = st_codec_info(0x57), *ia5 = st_codec_info(0xA5);
        CHECK(i57 != NULL && ia5 != NULL);
        if (i57 && ia5) {
            CHECK_EQ_INT(i57->len, 3);
            CHECK_EQ_INT(ia5->len, 0); /* the decoder checks it */
            CHECK(strcmp(i57->name, "gps_info") == 0);
            CHECK(strcmp(ia5->name, "gps_fix") == 0);
            CHECK(i57->can_decode && !i57->can_encode && ia5->can_decode && !ia5->can_encode);
            CHECK_EQ_INT(i57->default_period_ms, 0);
            CHECK_EQ_INT(ia5->default_period_ms, 0);
            CHECK_EQ_INT(i57->q[0], ST_Q_SATELLITES);
            CHECK_EQ_INT(i57->q[1], ST_Q_HDOP_RAW);
            CHECK_EQ_INT(i57->q[2], ST_Q_NONE);
            CHECK_EQ_INT(ia5->q[0], ST_Q_SATELLITES);
            CHECK_EQ_INT(ia5->q[1], ST_Q_GNSS_QUALITY);
            CHECK_EQ_INT(ia5->q[2], ST_Q_HDOP_RAW);
            CHECK_EQ_INT(ia5->q[3], ST_Q_NONE);
        }
    }

    /* 57 S0 DD: 7 satellites, DD = 0x94 = 148 raw */
    {
        static const uint8_t g[] = {0x57, 0x70, 0x94};
        static const uint8_t g0[] = {0x57, 0x00, 0x00};
        static const uint8_t g15[] = {0x57, 0xFF, 0xFF}; /* the low nibble is ignored */
        static const uint8_t g1[] = {0x57, 0x10, 0x94};
        CHECK_EQ_INT(dec(g, 3, &d), ST_DEC_OK);
        CHECK_EQ_INT(d.n, 2);
        CHECK_EQ_INT(d.flags, 0);
        CHECK_EQ_INT(d.v[0].q, ST_Q_SATELLITES);
        CHECK_EQ_INT(d.v[1].q, ST_Q_HDOP_RAW);
        CHECK_EQ_INT(d.v[0].kind, ST_V_NUMBER);
        CHECK_EQ_INT(d.v[1].kind, ST_V_NUMBER);
        CHECK_NEAR(d.v[0].value, 7.0, 0);
        CHECK_NEAR(d.v[1].value, 148.0, 0);
        CHECK_EQ_INT(dec(g0, 3, &d), ST_DEC_OK);
        CHECK_EQ_INT(d.n, 2);
        CHECK_NEAR(d.v[0].value, 0.0, 0);
        CHECK_NEAR(d.v[1].value, 0.0, 0);
        CHECK_EQ_INT(dec(g15, 3, &d), ST_DEC_OK);
        CHECK_NEAR(d.v[0].value, 15.0, 0);
        CHECK_NEAR(d.v[1].value, 255.0, 0);
        CHECK_EQ_INT(dec(g1, 3, &d), ST_DEC_OK);
        CHECK_NEAR(d.v[0].value, 1.0, 0);
        CHECK_NEAR(d.v[1].value, 148.0, 0);
        CHECK_EQ_INT(dec(g, 2, &d), ST_DEC_BAD_LENGTH);
        CHECK_EQ_INT(dec(g, 4, &d), ST_DEC_BAD_LENGTH);
        CHECK_EQ_INT(dec(g, 1, &d), ST_DEC_BAD_LENGTH);
    }

    /* A5 57 QQ HH ?? AA GG ZZ YY DD. QQ = 0x72: satellites bits 0x60 / 16 = 6, quality valid (0x10), quality 2;
     * HH = 0x97: HDOP valid (0x80), HDOP bits 0x14 = 20, satellites valid (0x02), satellites + (HH & 1) = 7. */
    {
        static const uint8_t f[] = {0xA5, 0x57, 0x72, 0x97, 0x11, 0x22, 0x33, 0x44, 0x55, 0x66};
        CHECK_EQ_INT(dec(f, 10, &d), ST_DEC_OK);
        CHECK_EQ_INT(d.n, 3);
        CHECK_EQ_INT(d.flags, 0);
        CHECK_EQ_INT(d.v[0].q, ST_Q_SATELLITES);
        CHECK_EQ_INT(d.v[1].q, ST_Q_GNSS_QUALITY);
        CHECK_EQ_INT(d.v[2].q, ST_Q_HDOP_RAW);
        CHECK_EQ_INT(d.v[0].kind, ST_V_NUMBER);
        CHECK_NEAR(d.v[0].value, 7.0, 0);
        CHECK_NEAR(d.v[1].value, 2.0, 0);
        CHECK_NEAR(d.v[2].value, 20.0, 0);
    }
    /* Each part only with its valid bit, with extremes */
    {
        static const uint8_t none[] = {0xA5, 0x57, 0xEF, 0x7D, 0, 0, 0, 0, 0, 0};  /* no valid bit */
        static const uint8_t sat[] = {0xA5, 0x57, 0xE0, 0x03, 0, 0, 0, 0, 0, 0};   /* 0xE0 / 16 = 14, + 1 = 15 */
        static const uint8_t sat2[] = {0xA5, 0x57, 0x20, 0x02, 0, 0, 0, 0, 0, 0};  /* 2 + 0 */
        static const uint8_t sat0[] = {0xA5, 0x57, 0x0F, 0x02, 0, 0, 0, 0, 0, 0};  /* 0 */
        static const uint8_t qual[] = {0xA5, 0x57, 0x1F, 0x00, 0, 0, 0, 0, 0, 0};  /* 0x0F = 15 */
        static const uint8_t qual0[] = {0xA5, 0x57, 0x10, 0x00, 0, 0, 0, 0, 0, 0}; /* 0 */
        static const uint8_t hdop[] = {0xA5, 0x57, 0x00, 0xFC, 0, 0, 0, 0, 0, 0};  /* 0x7C = 124 */
        static const uint8_t hdop0[] = {0xA5, 0x57, 0x00, 0x83, 0, 0, 0, 0, 0, 0}; /* HDOP 0; satellites 0 + 1 */
        CHECK_EQ_INT(dec(none, 10, &d), ST_DEC_OK);
        CHECK_EQ_INT(d.n, 0);
        CHECK_EQ_INT(d.flags, 0);
        CHECK_EQ_INT(dec(sat, 10, &d), ST_DEC_OK);
        CHECK_EQ_INT(d.n, 1);
        CHECK_EQ_INT(d.v[0].q, ST_Q_SATELLITES);
        CHECK_NEAR(d.v[0].value, 15.0, 0);
        CHECK_EQ_INT(dec(sat2, 10, &d), ST_DEC_OK);
        CHECK_EQ_INT(d.n, 1);
        CHECK_NEAR(d.v[0].value, 2.0, 0);
        CHECK_EQ_INT(dec(sat0, 10, &d), ST_DEC_OK);
        CHECK_EQ_INT(d.n, 1);
        CHECK_NEAR(d.v[0].value, 0.0, 0);
        CHECK_EQ_INT(dec(qual, 10, &d), ST_DEC_OK);
        CHECK_EQ_INT(d.n, 1);
        CHECK_EQ_INT(d.v[0].q, ST_Q_GNSS_QUALITY);
        CHECK_NEAR(d.v[0].value, 15.0, 0);
        CHECK_EQ_INT(dec(qual0, 10, &d), ST_DEC_OK);
        CHECK_EQ_INT(d.n, 1);
        CHECK_NEAR(d.v[0].value, 0.0, 0);
        CHECK_EQ_INT(dec(hdop, 10, &d), ST_DEC_OK);
        CHECK_EQ_INT(d.n, 1);
        CHECK_EQ_INT(d.v[0].q, ST_Q_HDOP_RAW);
        CHECK_NEAR(d.v[0].value, 124.0, 0);
        CHECK_EQ_INT(dec(hdop0, 10, &d), ST_DEC_OK);
        CHECK_EQ_INT(d.n, 2);
        CHECK_EQ_INT(d.v[0].q, ST_Q_SATELLITES);
        CHECK_NEAR(d.v[0].value, 1.0, 0); /* (QQ & 0xE0) / 16 + (HH & 1) */
        CHECK_EQ_INT(d.v[1].q, ST_Q_HDOP_RAW);
        CHECK_NEAR(d.v[1].value, 0.0, 0);
    }
    /* All QQ and HH against the rule written out separately */
    for (qq = 0; qq < 256; qq++) {
        for (hh = 0; hh < 256; hh++) {
            uint8_t f[10] = {0xA5, 0x57, 0, 0, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF};
            unsigned n, k = 0;
            f[2] = (uint8_t)qq;
            f[3] = (uint8_t)hh;
            n = ((hh & 2) ? 1u : 0u) + ((qq & 0x10) ? 1u : 0u) + ((hh & 0x80) ? 1u : 0u);
            CHECK_EQ_INT(dec(f, 10, &d), ST_DEC_OK);
            CHECK_EQ_INT(d.flags, 0);
            CHECK_EQ_INT(d.n, n);
            if (d.n != n) continue;
            if (hh & 2) {
                CHECK_EQ_INT(d.v[k].q, ST_Q_SATELLITES);
                CHECK_NEAR(d.v[k].value, (double)(((qq >> 5) << 1) + (hh & 1)), 0);
                k++;
            }
            if (qq & 0x10) {
                CHECK_EQ_INT(d.v[k].q, ST_Q_GNSS_QUALITY);
                CHECK_NEAR(d.v[k].value, (double)(qq % 16), 0);
                k++;
            }
            if (hh & 0x80) {
                CHECK_EQ_INT(d.v[k].q, ST_Q_HDOP_RAW);
                CHECK_NEAR(d.v[k].value, (double)(hh & 0x7C), 0);
                k++;
            }
        }
    }
    /* Any other form or length is ok with nothing in it: not a bad length. Only
     * the exact form (byte 1 = 0x57 and 10 bytes) is decoded. */
    {
        uint8_t f[16];
        unsigned len, b1;
        memset(f, 0xFF, sizeof f);
        f[0] = 0xA5;
        for (len = 1; len <= 16; len++) {
            for (b1 = 0; b1 < 256; b1++) {
                const bool form = len == 10 && b1 == 0x57;
                f[1] = (uint8_t)b1;
                memset(&d, 0x55, sizeof d);
                CHECK_EQ_INT(dec(f, len, &d), ST_DEC_OK);
                CHECK_EQ_INT(d.flags, 0);
                CHECK_EQ_INT(d.n, form ? 3 : 0);
            }
        }
        /* A one byte datagram is exactly that big: nothing past it is read (checked by the sanitizer) */
        {
            const uint8_t one[1] = {0xA5};
            CHECK_EQ_INT(dec(one, 1, &d), ST_DEC_OK);
            CHECK_EQ_INT(d.n, 0);
        }
        {
            const uint8_t sat[] = {0xA5, 0x57, 0x72, 0x97, 0, 0, 0, 0, 0, 0, 0}; /* 11 bytes */
            CHECK_EQ_INT(dec(sat, 11, &d), ST_DEC_OK);
            CHECK_EQ_INT(d.n, 0);
            CHECK_EQ_INT(dec(sat, 9, &d), ST_DEC_OK);
            CHECK_EQ_INT(d.n, 0);
        }
        CHECK_EQ_INT(st_codec_encode(0xA5, all_get, NULL, f), 0);
        CHECK_EQ_INT(dec(f, 0, &d), ST_DEC_UNKNOWN);
    }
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

/* ---- 9. sending position, date, time and variation (50, 51, 54, 56, 99) --- */

/* Unix seconds of a UTC civil date and time, computed independently of the codec. */
static double unix_of(int y, int mo, int d, int h, int mi, int sec)
{
    static const int dim[12] = {31, 28, 31, 30, 31, 30, 31, 31, 30, 31, 30, 31};
    long long days = 0;
    int i;
    for (i = 1970; i < y; i++) days += 365 + ((i % 4 == 0 && i % 100 != 0) || i % 400 == 0);
    for (i = 1; i < mo; i++) days += dim[i - 1] + (i == 2 && ((y % 4 == 0 && y % 100 != 0) || y % 400 == 0));
    days += d - 1;
    return (double)(((days * 24 + h) * 60 + mi) * 60 + sec);
}

static bool enc_dec_coord(uint8_t cmd, double deg, double *back)
{
    uint8_t o[18];
    st_decoded_t d;
    const st_quantity_t q = cmd == 0x50 ? ST_Q_LATITUDE : ST_Q_LONGITUDE;
    uint8_t n = enc1(cmd, q, deg, o);
    if (n != 5 || st_codec_decode(o, n, &d) != ST_DEC_OK || d.n != 1 || d.v[0].q != q) return false;
    *back = d.v[0].value;
    return true;
}

static void test_send_gps(void)
{
    uint8_t o[18];
    st_decoded_t d;
    vals_t s;
    size_t i;
    int y, mo, da;

    /* Hand-calculated vectors, the same as the decoder tests above. */
    CHECK_EQ_INT(enc1(0x50, ST_Q_LATITUDE, 52.0 + 30.5 / 60.0, o), 5);
    CHECK(memcmp(o, (const uint8_t[]){0x50, 0x02, 0x34, 0xEA, 0x0B}, 5) == 0);
    CHECK_EQ_INT(enc1(0x50, ST_Q_LATITUDE, -(52.0 + 30.5 / 60.0), o), 5);
    CHECK(memcmp(o, (const uint8_t[]){0x50, 0x02, 0x34, 0xEA, 0x8B}, 5) == 0);
    CHECK_EQ_INT(enc1(0x51, ST_Q_LONGITUDE, 4.0 + 53.2 / 60.0, o), 5); /* 4 deg 53.20 min east */
    CHECK(memcmp(o, (const uint8_t[]){0x51, 0x02, 0x04, 0xC8, 0x94}, 5) == 0);
    CHECK_EQ_INT(enc1(0x54, ST_Q_TIME, unix_of(2026, 12, 2, 12, 34, 56), o), 4);
    CHECK(memcmp(o, (const uint8_t[]){0x54, 0x81, 0x8B, 0x0C}, 4) == 0);
    CHECK_EQ_INT(enc1(0x56, ST_Q_DATE, unix_of(2026, 12, 2, 12, 34, 56), o), 4);
    CHECK(memcmp(o, (const uint8_t[]){0x56, 0xC1, 0x02, 0x1A}, 4) == 0);
    CHECK_EQ_INT(enc1(0x99, ST_Q_MAGNETIC_VARIATION, -1 * DEG, o), 3); /* 1 deg west */
    CHECK(memcmp(o, (const uint8_t[]){0x99, 0x00, 0x01}, 3) == 0);

    /* Latitude and longitude round trip, both hemispheres, 0, the edges and
     * values that round to 60.00 minutes. */
    {
        static const double v[] = {0.0, 0.001, -0.001, 1.0, -1.0, 12.345678, -12.345678, 52.508333, -33.865143,
                                   89.999, -89.999, 90.0, -90.0, 59.99999, -59.99999, 0.99999, -0.99999,
                                   10.0 + 59.996 / 60.0, 10.0 + 59.994 / 60.0, 0.0 + 59.9951 / 60.0};
        for (i = 0; i < ARRAY_LEN(v); i++) {
            double b;
            CHECK(enc_dec_coord(0x50, v[i], &b));
            CHECK(fabs(b - v[i]) <= 1.0 / 12000.0 + 1e-9);
            if (fabs(v[i]) >= 0.0001) CHECK((b < 0) == (v[i] < 0));
            CHECK(!(b == 0.0 && signbit(b)));
            CHECK(enc_dec_coord(0x51, v[i] * 2.0, &b));
            CHECK(fabs(b - v[i] * 2.0) <= 1.0 / 12000.0 + 1e-9);
        }
    }
    {
        double b;
        /* exactly 180 east and west keep their side */
        CHECK(enc_dec_coord(0x51, 180.0, &b) && b == 180.0);
        CHECK(enc_dec_coord(0x51, -180.0, &b) && b == -180.0);
        /* 59.996 minutes carries into the degree: 10 deg 59.996 min = 11 deg 00.00 min */
        CHECK_EQ_INT(enc1(0x50, ST_Q_LATITUDE, 10.0 + 59.996 / 60.0, o), 5);
        CHECK_EQ_INT(o[2], 11);
        CHECK_EQ_INT(o[3] | (o[4] << 8), 0);
        /* 89 deg 59.999 min rounds to 90 deg 00.00 min, still valid */
        CHECK_EQ_INT(enc1(0x50, ST_Q_LATITUDE, 89.0 + 59.999 / 60.0, o), 5);
        CHECK_EQ_INT(o[2], 90);
        /* zero is north / east; a value that rounds to zero too (no south zero) */
        CHECK_EQ_INT(enc1(0x50, ST_Q_LATITUDE, -0.00001, o), 5);
        CHECK(o[2] == 0 && o[3] == 0 && o[4] == 0);
        CHECK_EQ_INT(enc1(0x51, ST_Q_LONGITUDE, 0.0, o), 5);
        CHECK(o[2] == 0 && o[3] == 0 && o[4] == 0x80); /* east bit set */
        CHECK_EQ_INT(enc1(0x51, ST_Q_LONGITUDE, -0.0, o), 5);
        CHECK(o[4] == 0x80);
        CHECK(enc_dec_coord(0x51, -0.00001, &b) && b == 0.0 && !signbit(b));
        /* the attribute nibble and length nibble as in the decoder test */
        CHECK_EQ_INT(o[1], 0x02);
    }
    /* Out of range, not finite or missing: nothing is sent. */
    CHECK_EQ_INT(enc1(0x50, ST_Q_LATITUDE, 90.0001, o), 0);
    CHECK_EQ_INT(enc1(0x50, ST_Q_LATITUDE, -90.0001, o), 0);
    CHECK_EQ_INT(enc1(0x51, ST_Q_LONGITUDE, 180.0001, o), 0);
    CHECK_EQ_INT(enc1(0x51, ST_Q_LONGITUDE, -180.0001, o), 0);
    CHECK_EQ_INT(enc1(0x50, ST_Q_LATITUDE, 1e9, o), 0);
    CHECK_EQ_INT(enc1(0x50, ST_Q_LATITUDE, NAN, o), 0);
    CHECK_EQ_INT(enc1(0x51, ST_Q_LONGITUDE, INFINITY, o), 0);
    CHECK_EQ_INT(enc1(0x51, ST_Q_LONGITUDE, -INFINITY, o), 0);
    CHECK_EQ_INT(enc1(0x50, ST_Q_LONGITUDE, 10.0, o), 0); /* wrong quantity: latitude missing */
    memset(&s, 0, sizeof s);
    CHECK_EQ_INT(st_codec_encode(0x50, get_fn, &s, o), 0);
    CHECK_EQ_INT(st_codec_encode(0x54, get_fn, &s, o), 0);
    CHECK_EQ_INT(st_codec_encode(0x56, get_fn, &s, o), 0);
    CHECK_EQ_INT(st_codec_encode(0x99, get_fn, &s, o), 0);

    /* Time of day. */
    {
        static const struct { int h, m, s; } t[] = {{0, 0, 0}, {23, 59, 59}, {12, 34, 56}, {0, 0, 59}, {0, 59, 0},
                                                     {1, 2, 3}, {17, 5, 15}, {23, 0, 31}, {5, 7, 32}};
        for (i = 0; i < ARRAY_LEN(t); i++) {
            const double u = unix_of(2030, 6, 15, t[i].h, t[i].m, t[i].s);
            CHECK_EQ_INT(enc1(0x54, ST_Q_TIME, u, o), 4);
            CHECK_EQ_INT(st_codec_decode(o, 4, &d), ST_DEC_OK);
            CHECK_EQ_INT(d.n, 1);
            CHECK_EQ_INT(d.v[0].q, ST_Q_TIME);
            CHECK_EQ_INT(d.v[0].kind, ST_V_TIME);
            CHECK_EQ_INT(d.v[0].time.hour, t[i].h);
            CHECK_EQ_INT(d.v[0].time.min, t[i].m);
            CHECK_EQ_INT(d.v[0].time.sec, t[i].s);
        }
        /* the fraction is dropped, not rounded up into the next second */
        CHECK_EQ_INT(enc1(0x54, ST_Q_TIME, unix_of(2030, 6, 15, 23, 59, 59) + 0.999, o), 4);
        CHECK_EQ_INT(o[3], 23);
        CHECK_EQ_INT(enc1(0x54, ST_Q_TIME, NAN, o), 0);
        CHECK_EQ_INT(enc1(0x54, ST_Q_TIME, -1.0, o), 0);
        CHECK_EQ_INT(enc1(0x54, ST_Q_TIME, 1e15, o), 0);
        /* every second of a day */
        for (i = 0; i < 86400; i++) {
            const double u = 1796169600.0 + (double)i; /* 2026-12-02 00:00:00 */
            const uint8_t n = enc1(0x54, ST_Q_TIME, u, o);
            if (n != 4 || st_codec_decode(o, n, &d) != ST_DEC_OK ||
                d.v[0].time.hour * 3600u + d.v[0].time.min * 60u + d.v[0].time.sec != i) {
                CHECK(0);
                break;
            }
        }
    }

    /* Date: every day 2000-01-01 .. 2255-12-31 against the independent calendar. */
    {
        static const int dim[12] = {31, 28, 31, 30, 31, 30, 31, 31, 30, 31, 30, 31};
        int bad = 0;
        for (y = 2000; y <= 2255; y++) {
            for (mo = 1; mo <= 12; mo++) {
                const int nd = dim[mo - 1] + (mo == 2 && ((y % 4 == 0 && y % 100 != 0) || y % 400 == 0));
                for (da = 1; da <= nd; da++) {
                    const uint8_t n = enc1(0x56, ST_Q_DATE, unix_of(y, mo, da, 23, 59, 59), o);
                    if (n != 4 || st_codec_decode(o, n, &d) != ST_DEC_OK || d.v[0].kind != ST_V_DATE ||
                        d.v[0].date.year != y || d.v[0].date.month != mo || d.v[0].date.day != da)
                        bad++;
                }
            }
        }
        CHECK_EQ_INT(bad, 0);
    }
    CHECK_EQ_INT(enc1(0x56, ST_Q_DATE, unix_of(2028, 2, 29, 0, 0, 0), o), 4); /* leap day */
    CHECK(memcmp(o, (const uint8_t[]){0x56, 0x21, 29, 28}, 4) == 0);
    CHECK_EQ_INT(enc1(0x56, ST_Q_DATE, unix_of(2000, 1, 1, 0, 0, 0), o), 4);
    CHECK(memcmp(o, (const uint8_t[]){0x56, 0x11, 1, 0}, 4) == 0);
    CHECK_EQ_INT(enc1(0x56, ST_Q_DATE, unix_of(2099, 12, 31, 23, 59, 59), o), 4);
    CHECK(memcmp(o, (const uint8_t[]){0x56, 0xC1, 31, 99}, 4) == 0);
    CHECK_EQ_INT(enc1(0x56, ST_Q_DATE, unix_of(1999, 12, 31, 23, 59, 59), o), 0);
    CHECK_EQ_INT(enc1(0x56, ST_Q_DATE, unix_of(1970, 1, 1, 0, 0, 0), o), 0);
    CHECK_EQ_INT(enc1(0x56, ST_Q_DATE, unix_of(2256, 1, 1, 0, 0, 0), o), 0);
    CHECK_EQ_INT(enc1(0x56, ST_Q_DATE, -86400.0, o), 0);
    CHECK_EQ_INT(enc1(0x56, ST_Q_DATE, NAN, o), 0);
    CHECK_EQ_INT(enc1(0x56, ST_Q_DATE, INFINITY, o), 0);
    /* date and time come from the same unix value, so they agree */
    memset(&s, 0, sizeof s);
    set(&s, ST_Q_TIME, unix_of(2026, 12, 2, 23, 59, 59));
    set(&s, ST_Q_DATE, unix_of(2026, 12, 2, 23, 59, 59));
    CHECK_EQ_INT(st_codec_encode(0x54, get_fn, &s, o), 4);
    CHECK_EQ_INT(o[3], 23);
    CHECK_EQ_INT(st_codec_encode(0x56, get_fn, &s, o), 4);
    CHECK_EQ_INT(o[2], 2);

    /* Variation: east positive in, west positive on the bus. */
    {
        static const struct { double deg; int bus; } v[] = {{3.0, -3}, {-3.0, 3}, {0.0, 0}, {10.4, -10},
                                                           {-10.6, 11}, {0.4, 0}, {-0.4, 0}, {126.9, -127},
                                                           {200.0, -127}, {-200.0, 127}, {-127.0, 127}, {1e300, -127}, {-1e300, 127}};
        for (i = 0; i < ARRAY_LEN(v); i++) {
            CHECK_EQ_INT(enc1(0x99, ST_Q_MAGNETIC_VARIATION, v[i].deg * DEG, o), 3);
            CHECK_EQ_INT(o[0], 0x99);
            CHECK_EQ_INT(o[1], 0x00);
            CHECK_EQ_INT((int8_t)o[2], v[i].bus);
            CHECK_EQ_INT(st_codec_decode(o, 3, &d), ST_DEC_OK);
            CHECK(!(d.v[0].value == 0.0 && signbit(d.v[0].value)));
            if (fabs(v[i].deg) <= 127.0) CHECK_NEAR(d.v[0].value, v[i].deg * DEG, 0.5 * DEG + 1e-12);
        }
        CHECK_EQ_INT(enc1(0x99, ST_Q_MAGNETIC_VARIATION, NAN, o), 0);
        CHECK_EQ_INT(enc1(0x99, ST_Q_MAGNETIC_VARIATION, INFINITY, o), 0);
        CHECK_EQ_INT(enc1(0x99, ST_Q_MAGNETIC_VARIATION, -0.0, o), 3);
        CHECK_EQ_INT(o[2], 0);
    }

    /* Sent by default, like every other type the bridge can send. */
    {
        static const uint8_t cmds[] = {0x50, 0x51, 0x54, 0x56, 0x99};
        for (i = 0; i < ARRAY_LEN(cmds); i++) {
            const st_dgram_info_t *info = st_codec_info(cmds[i]);
            CHECK(info && info->can_encode && info->default_period_ms > 0);
        }
        /* not yet: 57, 58 and A5 */
        CHECK(!st_codec_info(0x57)->can_encode && !st_codec_info(0x58)->can_encode && !st_codec_info(0xA5)->can_encode);
    }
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
        {0x50, ST_Q_LATITUDE, -90, 90, 1.0 / 12000.0, false},
        {0x51, ST_Q_LONGITUDE, -180, 180, 1.0 / 12000.0, false},
        {0x99, ST_Q_MAGNETIC_VARIATION, -100 * DEG, 100 * DEG, 0.5 * DEG, false},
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

/* ---- 9. sending waypoint navigation (85) and name (82) ------------------ */

static uint8_t enc85(const vals_t *s, uint8_t *o)
{
    memset(o, 0xAA, 18);
    return st_codec_encode(0x85, get_fn, (void *)s, o);
}

static void expect85(const vals_t *s, const uint8_t *lit, int line)
{
    uint8_t o[18];
    uint8_t n = enc85(s, o);
    bool tail_ok = true;
    for (int i = 9; i < 18; i++) tail_ok = tail_ok && o[i] == 0xAA;
    if (n != 9 || memcmp(o, lit, 9) != 0 || !tail_ok) {
        printf("%s:%d: 85 bytes differ (len %u):", __FILE__, line, n);
        for (int i = 0; i < 9; i++) printf(" %02X", o[i]);
        printf("\n");
        g_failures++;
    }
}

static void test_send_waypoint_nav(void)
{
    vals_t s;
    uint8_t o[18];
    st_decoded_t d;
    const st_value_t *v;

    /* Knauf: 2.61 nm cross-track is X6 XX = 56 10. Right of the track
     * (Signal K positive): steer left, Y & 4 clear. F = 1 | 8 (>= 0.3 nm). */
    memset(&s, 0, sizeof s);
    set(&s, ST_Q_CROSS_TRACK_ERROR, 2.61 * NM);
    {
        static const uint8_t lit[] = {0x85, 0x56, 0x10, 0x00, 0x00, 0x00, 0x09, 0x00, 0xF6};
        expect85(&s, lit, __LINE__);
        CHECK_EQ_INT(dec(lit, 9, &d), ST_DEC_OK);
        CHECK_EQ_INT(d.n, 1);
        CHECK_EQ_INT(d.flags, 0);
        v = find_q(&d, ST_Q_CROSS_TRACK_ERROR);
        CHECK(v && v->value > 0.0);
        if (v) CHECK_NEAR(v->value, 2.61 * NM, 1e-6);
    }
    /* Left of the track (negative): steer right, Y & 4. Both sides round-trip. */
    set(&s, ST_Q_CROSS_TRACK_ERROR, -2.61 * NM);
    {
        static const uint8_t lit[] = {0x85, 0x56, 0x10, 0x00, 0x00, 0x00, 0x49, 0x00, 0xB6};
        expect85(&s, lit, __LINE__);
        CHECK_EQ_INT(dec(lit, 9, &d), ST_DEC_OK);
        v = find_q(&d, ST_Q_CROSS_TRACK_ERROR);
        CHECK(v && v->value < 0.0);
        if (v) CHECK_NEAR(v->value, -2.61 * NM, 1e-6);
    }
    /* F & 8 from 0.3 nm on, either side; below 0.005 nm no sign (no -0). */
    set(&s, ST_Q_CROSS_TRACK_ERROR, 0.29 * NM);
    CHECK_EQ_INT(enc85(&s, o), 9);
    CHECK_EQ_INT(o[6], 0x01);
    set(&s, ST_Q_CROSS_TRACK_ERROR, -0.30 * NM);
    CHECK_EQ_INT(enc85(&s, o), 9);
    CHECK_EQ_INT(o[6], 0x49);
    set(&s, ST_Q_CROSS_TRACK_ERROR, -0.004 * NM);
    CHECK_EQ_INT(enc85(&s, o), 9);
    CHECK_EQ_INT(o[1], 0x06);
    CHECK_EQ_INT(o[2], 0x00);
    CHECK_EQ_INT(o[6], 0x01);
    CHECK_EQ_INT(dec(o, 9, &d), ST_DEC_OK);
    CHECK(d.n == 1 && d.v[0].value == 0.0 && !signbit(d.v[0].value));
    /* beyond 40.95 nm: clamped, the side kept */
    set(&s, ST_Q_CROSS_TRACK_ERROR, -100.0 * NM);
    CHECK_EQ_INT(enc85(&s, o), 9);
    CHECK_EQ_INT(o[1], 0xF6);
    CHECK_EQ_INT(o[2], 0xFF);
    CHECK_EQ_INT(o[6], 0x49);

    /* Distance, Knauf: 5.13 nm and 51.3 nm are both ZZZ = 0x201, Y & 1 for
     * the 1/100 scale; the decoder's vectors with a cross-track error of 0
     * (F & 1: 85 is never sent without one). */
    memset(&s, 0, sizeof s);
    set(&s, ST_Q_CROSS_TRACK_ERROR, 0.0);
    set(&s, ST_Q_WAYPOINT_DISTANCE, 5.13 * NM);
    {
        static const uint8_t lit[] = {0x85, 0x06, 0x00, 0x00, 0x10, 0x20, 0x15, 0x00, 0xEA};
        expect85(&s, lit, __LINE__);
    }
    set(&s, ST_Q_WAYPOINT_DISTANCE, 51.3 * NM);
    {
        static const uint8_t lit[] = {0x85, 0x06, 0x00, 0x00, 0x10, 0x20, 0x05, 0x00, 0xFA};
        expect85(&s, lit, __LINE__);
    }
    /* scale edges, Knauf: 1/100 below 10 nm, 1/10 from 10 nm up to 409.5 nm,
     * beyond that or negative left out */
    set(&s, ST_Q_WAYPOINT_DISTANCE, 9.99 * NM);
    CHECK_EQ_INT(enc85(&s, o), 9);
    CHECK_EQ_INT(o[6], 0x15);
    CHECK_EQ_INT(((unsigned)o[5] << 4) | (o[4] >> 4), 999);
    set(&s, ST_Q_WAYPOINT_DISTANCE, 10.0 * NM);
    CHECK_EQ_INT(enc85(&s, o), 9);
    CHECK_EQ_INT(o[6], 0x05);
    CHECK_EQ_INT(((unsigned)o[5] << 4) | (o[4] >> 4), 100);
    set(&s, ST_Q_WAYPOINT_DISTANCE, 10.04 * NM);
    CHECK_EQ_INT(enc85(&s, o), 9);
    CHECK_EQ_INT(o[6], 0x05);
    CHECK_EQ_INT(((unsigned)o[5] << 4) | (o[4] >> 4), 100);
    set(&s, ST_Q_WAYPOINT_DISTANCE, 40.95 * NM);
    CHECK_EQ_INT(enc85(&s, o), 9);
    CHECK_EQ_INT(o[6], 0x05);
    CHECK_EQ_INT(((unsigned)o[5] << 4) | (o[4] >> 4), 410);
    set(&s, ST_Q_WAYPOINT_DISTANCE, 409.5 * NM);
    CHECK_EQ_INT(enc85(&s, o), 9);
    CHECK_EQ_INT(((unsigned)o[5] << 4) | (o[4] >> 4), 4095);
    set(&s, ST_Q_WAYPOINT_DISTANCE, 409.6 * NM);
    CHECK_EQ_INT(enc85(&s, o), 9);
    CHECK_EQ_INT(o[6], 0x01); /* does not fit: F & 4 clear */
    /* the range is checked before rounding */
    set(&s, ST_Q_WAYPOINT_DISTANCE, 9.996 * NM);
    CHECK_EQ_INT(enc85(&s, o), 9);
    CHECK_EQ_INT(o[6], 0x15); /* 1/100 nm as 10.00, not 1/10 */
    CHECK_EQ_INT(((unsigned)o[5] << 4) | (o[4] >> 4), 1000);
    set(&s, ST_Q_WAYPOINT_DISTANCE, 409.54 * NM);
    CHECK_EQ_INT(enc85(&s, o), 9);
    CHECK_EQ_INT(o[6], 0x01); /* not sent as 409.5 */
    set(&s, ST_Q_WAYPOINT_DISTANCE, -1.0);
    CHECK_EQ_INT(enc85(&s, o), 9);
    CHECK_EQ_INT(o[6], 0x01);
    set(&s, ST_Q_WAYPOINT_DISTANCE, 0.0);
    CHECK_EQ_INT(enc85(&s, o), 9);
    CHECK_EQ_INT(o[6], 0x15);
    /* without the cross-track error a distance alone (F = 4) is not sent */
    s.has[ST_Q_CROSS_TRACK_ERROR] = false;
    CHECK_EQ_INT(enc85(&s, o), 0);

    /* Bearing 246.5 degrees: quadrant 2, 133 half degrees = 0x85 -> VU = 52,
     * W = 8. Magnetic wins over true; true alone sets U & 8. */
    memset(&s, 0, sizeof s);
    set(&s, ST_Q_CROSS_TRACK_ERROR, 0.0);
    set(&s, ST_Q_WAYPOINT_BEARING_TRUE, 10.0 * DEG);
    set(&s, ST_Q_WAYPOINT_BEARING_MAGNETIC, 246.5 * DEG);
    {
        static const uint8_t lit[] = {0x85, 0x06, 0x00, 0x52, 0x08, 0x00, 0x03, 0x00, 0xFC};
        expect85(&s, lit, __LINE__);
        CHECK_EQ_INT(dec(lit, 9, &d), ST_DEC_OK);
        CHECK(find_q(&d, ST_Q_WAYPOINT_BEARING_MAGNETIC) != NULL && find_q(&d, ST_Q_WAYPOINT_BEARING_TRUE) == NULL);
    }
    memset(&s, 0, sizeof s);
    set(&s, ST_Q_CROSS_TRACK_ERROR, 0.0);
    set(&s, ST_Q_WAYPOINT_BEARING_TRUE, 246.5 * DEG);
    set(&s, ST_Q_WAYPOINT_BEARING_MAGNETIC, NAN); /* not finite: missing */
    {
        static const uint8_t lit[] = {0x85, 0x06, 0x00, 0x5A, 0x08, 0x00, 0x03, 0x00, 0xFC};
        expect85(&s, lit, __LINE__);
        CHECK_EQ_INT(dec(lit, 9, &d), ST_DEC_OK);
        v = find_q(&d, ST_Q_WAYPOINT_BEARING_TRUE);
        CHECK(v != NULL);
        if (v) CHECK_NEAR(v->value, 246.5 * DEG, 1e-9);
    }
    /* 359.9 degrees rounds to 0, -10 degrees is 350 */
    set(&s, ST_Q_WAYPOINT_BEARING_TRUE, 359.9 * DEG);
    CHECK_EQ_INT(enc85(&s, o), 9);
    CHECK_EQ_INT(o[3], 0x08);
    CHECK_EQ_INT(o[4], 0x00);
    set(&s, ST_Q_WAYPOINT_BEARING_TRUE, -10.0 * DEG);
    CHECK_EQ_INT(enc85(&s, o), 9);
    CHECK_EQ_INT(dec(o, 9, &d), ST_DEC_OK);
    v = find_q(&d, ST_Q_WAYPOINT_BEARING_TRUE);
    CHECK(v != NULL);
    if (v) CHECK_NEAR(v->value, 350.0 * DEG, 1e-9);

    /* All three: F = 7 (| 8), and each missing one clears its bit only. */
    memset(&s, 0, sizeof s);
    set(&s, ST_Q_CROSS_TRACK_ERROR, -0.12 * NM);
    set(&s, ST_Q_WAYPOINT_BEARING_MAGNETIC, 90.0 * DEG);
    set(&s, ST_Q_WAYPOINT_DISTANCE, 1.5 * NM);
    {
        /* XTE 12 = 0x00C: X6 = C6, XX = 00; bearing 90: U = 1, 0 half degrees;
         * distance 150 = 0x096: ZW = 60, ZZ = 09; Y = 4 | 1, F = 7 */
        static const uint8_t lit[] = {0x85, 0xC6, 0x00, 0x01, 0x60, 0x09, 0x57, 0x00, 0xA8};
        expect85(&s, lit, __LINE__);
        CHECK_EQ_INT(dec(lit, 9, &d), ST_DEC_OK);
        CHECK_EQ_INT(d.n, 3);
    }
    s.has[ST_Q_WAYPOINT_BEARING_MAGNETIC] = false;
    CHECK_EQ_INT(enc85(&s, o), 9);
    CHECK_EQ_INT(o[6], 0x55);
    CHECK_EQ_INT(o[3], 0x00);
    CHECK_EQ_INT(o[8], 0xAA);
    CHECK_EQ_INT(dec(o, 9, &d), ST_DEC_OK);
    CHECK(d.n == 2 && find_q(&d, ST_Q_WAYPOINT_BEARING_MAGNETIC) == NULL && find_q(&d, ST_Q_WAYPOINT_BEARING_TRUE) == NULL);
    s.has[ST_Q_WAYPOINT_DISTANCE] = false;
    CHECK_EQ_INT(enc85(&s, o), 9);
    CHECK_EQ_INT(o[6], 0x41);
    s.has[ST_Q_CROSS_TRACK_ERROR] = false;
    CHECK_EQ_INT(enc85(&s, o), 0); /* nothing to send */
    set(&s, ST_Q_CROSS_TRACK_ERROR, INFINITY);
    CHECK_EQ_INT(enc85(&s, o), 0);
    /* Knauf: F = 2, 4, 6 (no cross-track error) cause data errors: bearing
     * and distance without a (finite) cross-track error send nothing. */
    {
        int m;
        for (m = 1; m < 4; m++) {
            memset(&s, 0, sizeof s);
            if (m & 1) set(&s, ST_Q_WAYPOINT_BEARING_MAGNETIC, 90.0 * DEG);
            if (m & 2) set(&s, ST_Q_WAYPOINT_DISTANCE, 1.5 * NM);
            CHECK_EQ_INT(enc85(&s, o), 0);
            set(&s, ST_Q_CROSS_TRACK_ERROR, NAN);
            CHECK_EQ_INT(enc85(&s, o), 0);
            set(&s, ST_Q_CROSS_TRACK_ERROR, 0.4 * NM);
            CHECK_EQ_INT(enc85(&s, o), 9);
            CHECK_EQ_INT(o[6] & 0x0F, 0x09 | (m & 1 ? 2 : 0) | (m & 2 ? 4 : 0));
        }
    }

    /* Round trips: every field within half a step, the complement valid. */
    {
        int k, bad = 0;
        for (k = 0; k <= 2000; k++) {
            const double xte = (-40.9 + 81.8 * k / 2000.0) * NM;
            const double brg = 2.0 * ST_PI * k / 2000.0;
            const double dist = 409.0 * NM * k / 2000.0;
            const double step = dist / NM < 10.0 ? 0.01 : 0.1;
            const st_value_t *a, *b, *c;
            memset(&s, 0, sizeof s);
            set(&s, ST_Q_CROSS_TRACK_ERROR, xte);
            set(&s, ST_Q_WAYPOINT_BEARING_TRUE, brg);
            set(&s, ST_Q_WAYPOINT_DISTANCE, dist);
            if (enc85(&s, o) != 9 || dec(o, 9, &d) != ST_DEC_OK || d.flags != 0) { bad++; continue; }
            a = find_q(&d, ST_Q_CROSS_TRACK_ERROR);
            b = find_q(&d, ST_Q_WAYPOINT_BEARING_TRUE);
            c = find_q(&d, ST_Q_WAYPOINT_DISTANCE);
            /* fail closed: a NaN error never passes a <= */
            if (!a || !b || !c || !isfinite(a->value) || !isfinite(b->value) || !isfinite(c->value) ||
                !(fabs(a->value - xte) <= 0.005 * NM + 1e-6) || !(angdiff(b->value, brg) <= 0.25 * DEG + 1e-9) ||
                !(fabs(c->value - dist) <= step / 2 * NM + 1e-6) ||
                (fabs(xte) >= 0.005 * NM && (a->value < 0) != (xte < 0))) {
                if (bad < 3) printf("  85 round trip k=%d\n", k);
                bad++;
            }
        }
        CHECK_EQ_INT(bad, 0);
    }
}

static const char *g_text;

static bool text_fn(st_quantity_t q, const char **t, void *arg)
{
    (void)arg;
    if (q != ST_Q_WAYPOINT_NAME || !g_text) return false;
    *t = g_text;
    return true;
}

static uint8_t enc82(const char *name, uint8_t *o)
{
    vals_t s;
    memset(&s, 0, sizeof s);
    g_text = name;
    memset(o, 0xAA, 18);
    return st_codec_encode_ex(0x82, get_fn, text_fn, &s, o);
}

static void check_name4(const char *in, const char *want, int line)
{
    char out[5];
    const bool ok = st_codec_name4(in, out);
    if (want ? (!ok || strcmp(out, want) != 0) : (ok || out[0] != '\0')) {
        printf("%s:%d: name4(\"%s\") = %s \"%s\", wanted \"%s\"\n", __FILE__, line, in ? in : "(null)", ok ? "ok" : "no",
               out, want ? want : "(none)");
        g_failures++;
    }
}

/* 86: autopilot keys, Z101 remote style 86 11 YY yy with yy = 0xFF - YY
 * (issue #10, Knauf rev. 3.23). The bytes are written out, not computed. */
static void test_ap_keys(void)
{
    static const struct {
        int key;
        uint8_t b[4];
        const char *name;
    } want[] = {
        {ST_AP_KEY_AUTO, {0x86, 0x11, 0x01, 0xFE}, "auto"},
        {ST_AP_KEY_STANDBY, {0x86, 0x11, 0x02, 0xFD}, "standby"},
        {ST_AP_KEY_TRACK, {0x86, 0x11, 0x03, 0xFC}, "track"},
        {ST_AP_KEY_WIND, {0x86, 0x11, 0x23, 0xDC}, "wind"},
        {ST_AP_KEY_MINUS_1, {0x86, 0x11, 0x05, 0xFA}, "-1"},
        {ST_AP_KEY_PLUS_1, {0x86, 0x11, 0x07, 0xF8}, "+1"},
        {ST_AP_KEY_MINUS_10, {0x86, 0x11, 0x06, 0xF9}, "-10"},
        {ST_AP_KEY_PLUS_10, {0x86, 0x11, 0x08, 0xF7}, "+10"},
        {ST_AP_KEY_TACK_PORT, {0x86, 0x11, 0x21, 0xDE}, "tack_port"},
        {ST_AP_KEY_TACK_STARBOARD, {0x86, 0x11, 0x22, 0xDD}, "tack_starboard"},
    };
    uint8_t b[ST_MAX_DATAGRAM];
    int n_valid = 0;
    for (size_t i = 0; i < sizeof want / sizeof want[0]; i++) {
        memset(b, 0xAA, sizeof b);
        CHECK(st_codec_ap_key_valid(want[i].key));
        CHECK_EQ_INT(st_codec_encode_ap_key(want[i].key, b), 4);
        CHECK_EQ_MEM(b, want[i].b, 4);
        CHECK_EQ_INT(b[4], 0xAA); /* nothing past the datagram */
        CHECK_EQ_INT(st_datagram_len(b[1]), 4);
        CHECK_EQ_INT((uint8_t)(b[2] + b[3]), 0xFF);
        CHECK(strcmp(st_codec_ap_key_name(want[i].key), want[i].name) == 0);
        /* and read back */
        uint8_t src = 9, key = 0;
        CHECK(st_codec_parse_ap_key(b, 4, &src, &key));
        CHECK_EQ_INT(src, 1);
        CHECK_EQ_INT(key, want[i].key);
    }
    /* exactly these ten keys: every other code is refused, out untouched */
    for (int k = -300; k <= 300; k++) {
        if (st_codec_ap_key_valid(k)) {
            n_valid++;
            continue;
        }
        memset(b, 0xAA, sizeof b);
        CHECK_EQ_INT(st_codec_encode_ap_key(k, b), 0);
        CHECK_EQ_INT(b[0], 0xAA);
        CHECK(st_codec_ap_key_name(k) == NULL);
    }
    CHECK_EQ_INT(n_valid, (int)(sizeof want / sizeof want[0]));
    CHECK_EQ_INT(st_codec_encode_ap_key(ST_AP_KEY_AUTO, NULL), 0);

    /* received: other sources and codes with a good check byte are taken */
    static const uint8_t head[] = {0x86, 0x21, 0x01, 0xFE};  /* X = 2, a pilot head */
    static const uint8_t longp[] = {0x86, 0x11, 0x63, 0x9C}; /* a code this bridge never sends */
    uint8_t src = 0, key = 0;
    CHECK(st_codec_parse_ap_key(head, 4, &src, &key));
    CHECK_EQ_INT(src, 2);
    CHECK_EQ_INT(key, 1);
    CHECK(st_codec_parse_ap_key(longp, 4, NULL, &key));
    CHECK_EQ_INT(key, 0x63);
    /* refused, outputs untouched: bad check byte (Knauf's 60 DF), length, command */
    static const uint8_t knauf_long[] = {0x86, 0x11, 0x60, 0xDF};
    static const uint8_t bad_chk[] = {0x86, 0x11, 0x07, 0xF7};
    static const uint8_t len5[] = {0x86, 0x12, 0x07, 0xF8, 0x00};
    static const uint8_t other[] = {0x87, 0x11, 0x07, 0xF8};
    const struct {
        const uint8_t *b;
        size_t len;
    } refused[] = {{knauf_long, 4}, {bad_chk, 4}, {len5, 5}, {len5, 4} /* attribute says 5 */,
                   {want[0].b, 3},  {other, 4},   {NULL, 4}};
    for (size_t i = 0; i < sizeof refused / sizeof refused[0]; i++) {
        src = 0xA5; /* neither a source nor a key of any fixture */
        key = 0xA5;
        CHECK(!st_codec_parse_ap_key(refused[i].b, refused[i].len, &src, &key));
        CHECK_EQ_INT(src, 0xA5);
        CHECK_EQ_INT(key, 0xA5);
    }
    /* 86 is not a table type: never decoded into values, never periodic */
    CHECK(st_codec_info(0x86) == NULL);
    st_decoded_t d;
    CHECK_EQ_INT(dec(want[0].b, 4, &d), ST_DEC_UNKNOWN);
}

/* 30: lamp level, a one-off command (st_codec_encode_lamp), Knauf layout
 * 30 X0 0Y with X = 0. */
static void test_send_lamp(void)
{
    static const uint8_t want[4][3] = {
        {0x30, 0x00, 0x00}, /* L0, off */
        {0x30, 0x00, 0x04}, /* L1 */
        {0x30, 0x00, 0x08}, /* L2 */
        {0x30, 0x00, 0x0C}, /* L3 */
    };
    uint8_t b[ST_MAX_DATAGRAM];
    st_decoded_t d;
    for (int lvl = 0; lvl <= ST_CODEC_LAMP_MAX; lvl++) {
        memset(b, 0xAA, sizeof b);
        CHECK_EQ_INT(st_codec_encode_lamp(lvl, b), 3);
        CHECK_EQ_MEM(b, want[lvl], 3);
        CHECK_EQ_INT(b[3], 0xAA); /* nothing written past the datagram */
        /* the length nibble agrees with the table, and the decoder reads it back */
        CHECK_EQ_INT(st_datagram_len(b[1]), 3);
        CHECK_EQ_INT(dec(b, 3, &d), ST_DEC_OK);
        CHECK_EQ_INT(d.n, 1);
        CHECK_EQ_INT(d.v[0].q, ST_Q_LAMP_LEVEL);
        CHECK_NEAR(d.v[0].value, lvl, 0);
    }
    /* levels outside 0..3 are refused and leave out untouched */
    static const int bad[] = {-1, 4, 5, 12, 255, -128, 0x7FFFFFFF, -0x7FFFFFFF - 1};
    for (size_t i = 0; i < sizeof bad / sizeof bad[0]; i++) {
        memset(b, 0xAA, sizeof b);
        CHECK_EQ_INT(st_codec_encode_lamp(bad[i], b), 0);
        CHECK_EQ_INT(b[0], 0xAA);
        CHECK_EQ_INT(b[2], 0xAA);
    }
    CHECK_EQ_INT(st_codec_encode_lamp(1, NULL), 0);
    /* still not a periodic type: the scheduler never sends 30 */
    const st_dgram_info_t *info = st_codec_info(0x30);
    CHECK(info && info->can_decode && !info->can_encode);
    CHECK_EQ_INT(st_codec_encode(0x30, NULL, NULL, b), 0);
}

static void test_send_waypoint_name(void)
{
    uint8_t o[18];
    st_decoded_t d;

    /* The man overboard vector, sent with attribute 0: 82 05 ... with the
     * same payload as 82 A5 40 BF 92 6D 24 DB. "999" is padded to "0999". */
    {
        static const uint8_t mob5[] = {0x82, 0x05, 0x40, 0xBF, 0x92, 0x6D, 0x24, 0xDB};
        CHECK_EQ_INT(enc82("999", o), 8);
        CHECK_EQ_MEM(o, mob5, 8);
        CHECK_EQ_INT(o[8], 0xAA);
        CHECK_EQ_INT(enc82("0999", o), 8);
        CHECK_EQ_MEM(o, mob5, 8);
    }
    /* "WP01" and its lower case */
    {
        static const uint8_t wp01[] = {0x82, 0x05, 0x27, 0xD8, 0x08, 0xF7, 0x04, 0xFB};
        CHECK_EQ_INT(enc82("WP01", o), 8);
        CHECK_EQ_MEM(o, wp01, 8);
        CHECK_EQ_INT(enc82("wp01", o), 8);
        CHECK_EQ_MEM(o, wp01, 8);
    }
    /* Text mapping */
    check_name4("WP01", "WP01", __LINE__);
    check_name4("Route 1 - WP 12", "P_12", __LINE__); /* the last four; space and '-' substituted */
    check_name4("  ab ", "00AB", __LINE__);           /* trimmed, upper case, padded */
    check_name4("Ankerpl\xC3\xA4tz", "L_TZ", __LINE__); /* a UTF-8 character is one substitute */
    check_name4("x{y}", "X_Y_", __LINE__);
    check_name4("a`b", "0A`B", __LINE__);
    check_name4("\xA4Z", "000Z", __LINE__); /* a stray continuation byte is nothing */
    check_name4("@[\\]^_", "\\]^_", __LINE__);
    check_name4("0", "0000", __LINE__);
    check_name4("", NULL, __LINE__);
    check_name4("   ", NULL, __LINE__);
    check_name4(NULL, NULL, __LINE__);
    CHECK(!st_codec_name4("x", NULL));

    /* encode -> decode: what the decoder gives back */
    {
        static const struct {
            const char *in, *back;
        } rt[] = {{"WP10", "WP10"}, {"999", "999"}, {"7", "7"}, {"wp 3", "WP_3"}, {"ROUTE5", "UTE5"}, {"oops", "OOPS"},
                  {"??", "??"}, {"0000", "0"}};
        for (size_t i = 0; i < ARRAY_LEN(rt); i++) {
            CHECK_EQ_INT(enc82(rt[i].in, o), 8);
            CHECK_EQ_INT(dec(o, 8, &d), ST_DEC_OK);
            CHECK(d.flags == 0 && d.n == 1 && d.v[0].kind == ST_V_TEXT);
            if (strcmp(d.v[0].text, rt[i].back) != 0) {
                printf("  82 round trip \"%s\" -> \"%s\", wanted \"%s\"\n", rt[i].in, d.v[0].text, rt[i].back);
                g_failures++;
            }
        }
    }
    /* every encodable character in every position */
    {
        int bad = 0;
        for (unsigned c = 0x30; c <= 0x6F; c++) {
            for (unsigned p = 0; p < 4; p++) {
                char in[5] = "WXYZ";
                in[p] = (char)c;
                if (enc82(in, o) != 8 || dec(o, 8, &d) != ST_DEC_OK || d.n != 1) { bad++; continue; }
                {
                    char want4[5], want[5];
                    for (int k = 0; k < 4; k++) want4[k] = (in[k] >= 'a' && in[k] <= 'z') ? (char)(in[k] - 32) : in[k];
                    want4[4] = '\0';
                    expect_name(want4, want);
                    if (strcmp(d.v[0].text, want) != 0) bad++;
                }
            }
        }
        CHECK_EQ_INT(bad, 0);
    }
    /* no text, no text source, or an empty name: nothing sent */
    CHECK_EQ_INT(enc82(NULL, o), 0);
    CHECK_EQ_INT(enc82("", o), 0);
    CHECK_EQ_INT(enc82(" ", o), 0);
    {
        vals_t s;
        memset(&s, 0, sizeof s);
        CHECK_EQ_INT(st_codec_encode(0x82, get_fn, &s, o), 0);
        CHECK_EQ_INT(st_codec_encode_ex(0x82, get_fn, NULL, &s, o), 0);
    }
    /* ordering: 82 follows 85, nothing else has a lead */
    {
        uint8_t lead = 0, n = 0, i;
        const st_dgram_info_t *t = st_codec_table(&n);
        CHECK(st_codec_lead(0x82, &lead) && lead == 0x85);
        CHECK(st_codec_lead(0x82, NULL));
        for (i = 0; i < n; i++) {
            if (t[i].cmd != 0x82) CHECK(!st_codec_lead(t[i].cmd, &lead));
        }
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
    RUN(test_autopilot_signalk);
    RUN(test_variation);
    RUN(test_waypoint_nav);
    RUN(test_waypoint_name);
    RUN(test_destination);
    RUN(test_arrival);
    RUN(test_mob);
    RUN(test_course_computer);
    RUN(test_waypoint_def);
    RUN(test_wind_alarm);
    RUN(test_alarm_ack);
    RUN(test_gps_coordinates);
    RUN(test_gps_time_date);
    RUN(test_gps_fix);
    RUN(test_send_gps);
    RUN(test_roundtrip_sweep);
    RUN(test_send_waypoint_nav);
    RUN(test_send_waypoint_name);
    RUN(test_send_lamp);
    RUN(test_ap_keys);
    return test_report();
}
