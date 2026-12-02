/*
 * SPDX-FileCopyrightText: 2026 Marcel Verpaalen
 * SPDX-License-Identifier: Apache-2.0
 *
 * RGB status LED (addressable, one pixel). Shows setup portal, Wi-Fi, Signal K
 * and SeaTalk bus state; see st_status_led_logic.h for the colours.
 */
#pragma once

#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

/* Bring the LED up and set it off, as early as possible (a configured pin
 * otherwise shows a random colour). pin < 0: nothing is driven. Reads
 * seatalk_hw.rgb_led_order. Safe before the network is up. */
void st_status_led_init(int pin);

/* Start the periodic update (call after espos_start()). bus_running = the
 * SeaTalk core started; bus_fault_at_start = it was meant to run but did not
 * (bad pins, PHY start failed). No-op when st_status_led_init() had no pin. */
void st_status_led_start(bool bus_running, bool bus_fault_at_start);

#ifdef __cplusplus
}
#endif
