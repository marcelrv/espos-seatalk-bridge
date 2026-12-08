/*
 * SPDX-FileCopyrightText: 2026 Marcel Verpaalen
 * SPDX-License-Identifier: Apache-2.0
 */
#include "st_status_led_logic.h"

st_led_pattern_t st_led_pattern(const st_led_inputs_t *in)
{
    if (in->portal) {
        return (st_led_pattern_t){0, 0, 255, true};
    }
    if (!in->wifi) {
        return (st_led_pattern_t){255, 0, 0, false};
    }
    if (!in->sk) {
        return (st_led_pattern_t){255, 60, 0, false}; /* orange */
    }
    if (in->bus_fault) {
        return (st_led_pattern_t){255, 0, 0, true};
    }
    if (!in->bus_data) {
        return (st_led_pattern_t){255, 98, 0, false}; /* yellow; more green looks greenish on the SuperMini LED */
    }
    return (st_led_pattern_t){0, 255, 0, false};
}

st_led_pattern_t st_led_starting(void)
{
    return (st_led_pattern_t){255, 255, 255, false};
}

uint8_t st_led_level(int percent)
{
    if (percent <= 0) {
        return 0;
    }
    if (percent > 100) {
        percent = 100;
    }
    const int lv = (percent * 255 + 50) / 100;
    return (uint8_t)(lv < 1 ? 1 : lv);
}

uint8_t st_led_scale(uint8_t c, uint8_t level)
{
    return (uint8_t)(((unsigned)c * level + 127u) / 255u);
}
