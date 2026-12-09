/*
 * SPDX-FileCopyrightText: 2026 Marcel Verpaalen
 * SPDX-License-Identifier: Apache-2.0
 */
#include "st_status_led_logic.h"
#include "test_util.h"

static st_led_inputs_t in(bool portal, bool wifi, bool sk, bool data, bool fault)
{
    return (st_led_inputs_t){portal, wifi, sk, data, fault};
}

static void test_priority(void)
{
    st_led_inputs_t a = in(true, false, false, false, true);
    st_led_pattern_t p = st_led_pattern(&a);
    CHECK(p.b == 255 && p.r == 0 && p.g == 0 && p.blink); /* portal wins */

    a = in(false, false, true, true, true);
    p = st_led_pattern(&a);
    CHECK(p.r == 255 && p.g == 0 && !p.blink); /* no Wi-Fi: steady red */

    a = in(false, true, false, true, true);
    p = st_led_pattern(&a);
    CHECK(p.r == 255 && p.g == 60 && !p.blink); /* orange */

    a = in(false, true, true, true, true);
    p = st_led_pattern(&a);
    CHECK(p.r == 255 && p.g == 0 && p.blink); /* bus fault: blinking red */

    a = in(false, true, true, false, false);
    p = st_led_pattern(&a);
    CHECK(p.r == 255 && p.g == 98 && !p.blink); /* yellow */

    a = in(false, true, true, true, false);
    p = st_led_pattern(&a);
    CHECK(p.r == 0 && p.g == 255 && p.b == 0 && !p.blink); /* green */
}

static void test_starting(void)
{
    const st_led_pattern_t p = st_led_starting();
    CHECK(p.r == 255 && p.g == 255 && p.b == 255 && !p.blink); /* white, steady */
    /* differs from every state st_led_pattern() can show */
    for (int i = 0; i < 32; i++) {
        st_led_inputs_t a = in(i & 1, i & 2, i & 4, i & 8, i & 16);
        const st_led_pattern_t q = st_led_pattern(&a);
        CHECK(!(q.r == p.r && q.g == p.g && q.b == p.b && q.blink == p.blink));
    }
}

static void test_level(void)
{
    CHECK_EQ_INT(st_led_level(0), 0);
    CHECK_EQ_INT(st_led_level(-5), 0);
    CHECK_EQ_INT(st_led_level(1), 3);
    CHECK_EQ_INT(st_led_level(5), 13);
    CHECK_EQ_INT(st_led_level(100), 255);
    CHECK_EQ_INT(st_led_level(500), 255);
    for (int i = 1; i <= 100; i++) {
        CHECK(st_led_level(i) >= 1);
    }
}

static void test_scale(void)
{
    CHECK_EQ_INT(st_led_scale(255, 255), 255);
    CHECK_EQ_INT(st_led_scale(0, 255), 0);
    CHECK_EQ_INT(st_led_scale(255, 1), 1);
    CHECK_EQ_INT(st_led_scale(60, 13), 3);
}

static void test_bus_activity(void)
{
    st_led_activity_t a = {0};
    const int64_t W = ST_LED_BUS_DATA_WINDOW_MS;
    CHECK_EQ_INT(W, 300000); /* 5 minutes (#73) */

    /* nothing yet: not flowing (yellow), also at t = 0 */
    CHECK(!st_led_bus_activity(&a, 0, 0, false, 0));
    CHECK(!st_led_bus_activity(&a, 0, 0, false, 1000));

    /* only our own sends, confirmed by their echo: flowing (green) */
    CHECK(st_led_bus_activity(&a, 0, 1, false, 2000));
    CHECK(st_led_bus_activity(&a, 0, 1, false, 2000 + W - 1));
    CHECK(!st_led_bus_activity(&a, 0, 1, false, 2000 + W)); /* 5 min without: yellow */
    CHECK(st_led_bus_activity(&a, 0, 2, false, 2000 + W + 10)); /* back at once */

    /* bytes from another device count as before */
    st_led_activity_t b = {0};
    CHECK(st_led_bus_activity(&b, 7, 0, false, 5));
    CHECK(st_led_bus_activity(&b, 7, 0, false, 5 + 30000)); /* a quiet 30 s: still green */
    CHECK(!st_led_bus_activity(&b, 7, 0, false, 5 + W));
    CHECK(st_led_bus_activity(&b, 8, 0, false, 6 + W));

    /* a counter wrap is a change too */
    st_led_activity_t c = {.foreign_bytes = UINT32_MAX, .tx_ok = 0, .last_ms = 0, .seen = true};
    CHECK(st_led_bus_activity(&c, 0, 0, false, W + 1));

    /* counters already non-zero at the first call: activity since start */
    st_led_activity_t d = {0};
    CHECK(st_led_bus_activity(&d, 0, 42, false, 100));

    /* a NO-ECHO pause: not flowing (yellow) at once, even with foreign bytes
     * just received; flowing again when it ends */
    st_led_activity_t e = {0};
    CHECK(st_led_bus_activity(&e, 10, 5, false, 1000));
    CHECK(!st_led_bus_activity(&e, 11, 5, true, 1100));
    CHECK(st_led_bus_activity(&e, 11, 6, false, 6200));
}

int main(void)
{
    RUN(test_priority);
    RUN(test_starting);
    RUN(test_level);
    RUN(test_scale);
    RUN(test_bus_activity);
    return test_report();
}
