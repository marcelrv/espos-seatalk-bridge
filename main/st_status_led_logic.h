/*
 * SPDX-FileCopyrightText: 2026 Marcel Verpaalen
 * SPDX-License-Identifier: Apache-2.0
 *
 * Pure decision part of the RGB status LED: connection state -> colour, and
 * brightness percent -> level. No ESP-IDF; covered by the host tests.
 */
#pragma once

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    bool portal;     /* setup access point is up */
    bool wifi;       /* the network has a default route */
    bool sk;         /* Signal K stream connected */
    bool bus_data;   /* SeaTalk bus data seen in the last few seconds */
    bool bus_fault;  /* bus held low / RX deaf / PHY did not start */
} st_led_inputs_t;

typedef struct {
    uint8_t r, g, b; /* full-scale colour, 0..255, before brightness */
    bool blink;      /* shown on and off, about 1 Hz */
} st_led_pattern_t;

/* Highest priority first: portal (blue, blinking), no network (red), no
 * Signal K (orange), bus fault (red, blinking), no bus data (yellow), all
 * good (green). A bus fault ranks below the connection states so that it
 * replaces yellow/green instead of hiding behind them. */
st_led_pattern_t st_led_pattern(const st_led_inputs_t *in);

/* Shown from start-up until the first real state (dim white at the usual
 * brightness): a board stuck before that does not look healthy (#63). */
st_led_pattern_t st_led_starting(void);

/* Brightness percent (0..100, clamped) -> level 0..255. 0 stays 0; any
 * other value gives at least 1. */
uint8_t st_led_level(int percent);

/* Scale one full-scale colour byte by a level (0..255). */
uint8_t st_led_scale(uint8_t c, uint8_t level);

#ifdef __cplusplus
}
#endif
