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
    bool bus_data;   /* SeaTalk bus data flowing (st_led_bus_activity) */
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

/* "Bus data flowing": a byte from another device, or a send of our own
 * confirmed by its echo (tx_ok rose), within the window. So a board that only
 * sends, and sends correctly, is green (#73). A send without an echo does not
 * count: tx_ok only rises with a good echo, and while a NO-ECHO pause runs
 * (no_echo) nothing counts as flowing, so a lost echo shows yellow at once
 * instead of staying green for the window. Long on purpose: a quiet bus (an
 * autopilot that sends little) does not turn yellow; a new byte or confirmed
 * send makes it flowing again at once. */
#define ST_LED_BUS_DATA_WINDOW_MS (5 * 60 * 1000)

typedef struct {
    uint32_t foreign_bytes; /* counters at the previous call */
    uint32_t tx_ok;
    int64_t last_ms;        /* time of the last activity */
    bool seen;              /* any activity since start */
} st_led_activity_t;

/* Feed the current counters (they only grow, wrap included: any change
 * counts); returns whether bus data is flowing at now_ms. Start from a zeroed
 * st_led_activity_t: counters that are non-zero at the first call count as
 * activity then. */
bool st_led_bus_activity(st_led_activity_t *a, uint32_t foreign_bytes, uint32_t tx_ok, bool no_echo,
                         int64_t now_ms);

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
