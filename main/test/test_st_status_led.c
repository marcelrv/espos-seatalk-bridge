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

int main(void)
{
    RUN(test_priority);
    RUN(test_starting);
    RUN(test_level);
    RUN(test_scale);
    return test_report();
}
