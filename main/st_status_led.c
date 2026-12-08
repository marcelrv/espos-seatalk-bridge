/*
 * SPDX-FileCopyrightText: 2026 Marcel Verpaalen
 * SPDX-License-Identifier: Apache-2.0
 *
 * A periodic esp_timer reads the state through public espOS getters and the
 * bridge's own counters; nothing here runs inside the Wi-Fi or Signal K tasks.
 * The config change callback only sets a flag; the timer re-reads the setting.
 */
#include "st_status_led.h"

#include <stdbool.h>
#include <stdint.h>
#include <string.h>

#include "esp_log.h"
#include "esp_timer.h"
#include "espos_config.h"
#include "espos_net.h"
#include "espos_sk.h"
#include "espos_wifi.h"
#include "led_strip.h"
#include "st_core.h"
#include "st_status_led_logic.h"

static const char *TAG = "st_status_led";

#define CFG_NS "seatalk_hw"
#define TICK_MS 250
#define BLINK_TICKS 2           /* on 500 ms, off 500 ms */
#define BUS_DATA_WINDOW_MS 5000 /* data this recently counts as flowing */
#define DEFAULT_BRIGHTNESS 5

static led_strip_handle_t s_strip;
static esp_timer_handle_t s_timer;
static volatile bool s_cfg_dirty = true;
static bool s_bus_running;
static bool s_fault_at_start;
static int s_brightness = DEFAULT_BRIGHTNESS;
static int s_last_brightness = -1;
static uint32_t s_tick;
static uint32_t s_last_foreign_bytes;
static int64_t s_last_data_ms;
static bool s_sent_valid;
static uint8_t s_sent[3];

static void send_rgb(uint8_t r, uint8_t g, uint8_t b)
{
    if (s_sent_valid && s_sent[0] == r && s_sent[1] == g && s_sent[2] == b) {
        return;
    }
    esp_err_t err;
    if (r == 0 && g == 0 && b == 0) {
        err = led_strip_clear(s_strip);
    } else {
        err = led_strip_set_pixel(s_strip, 0, r, g, b);
        if (err == ESP_OK) {
            err = led_strip_refresh(s_strip);
        }
    }
    if (err != ESP_OK) {
        s_sent_valid = false; /* retry on the next tick */
        return;
    }
    s_sent[0] = r;
    s_sent[1] = g;
    s_sent[2] = b;
    s_sent_valid = true;
}

void st_status_led_init(int pin)
{
    if (pin < 0 || s_strip) {
        return;
    }
    char order[8] = "rgb";
    (void)espos_config_get_str(CFG_NS, "rgb_led_order", order, sizeof order, NULL);
    const bool grb = (strcmp(order, "grb") == 0);

    const led_strip_config_t strip_cfg = {
        .strip_gpio_num = pin,
        .max_leds = 1,
        .led_model = LED_MODEL_WS2812,
        .color_component_format = grb ? LED_STRIP_COLOR_COMPONENT_FMT_GRB
                                      : LED_STRIP_COLOR_COMPONENT_FMT_RGB,
        .flags = {.invert_out = false},
    };
    const led_strip_rmt_config_t rmt_cfg = {
        .clk_src = RMT_CLK_SRC_DEFAULT,
        .resolution_hz = 10 * 1000 * 1000,
        .flags = {.with_dma = false},
    };
    const esp_err_t err = led_strip_new_rmt_device(&strip_cfg, &rmt_cfg, &s_strip);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "RGB LED on GPIO%d: %s", pin, esp_err_to_name(err));
        s_strip = NULL;
        return;
    }
    s_sent_valid = false;
    send_rgb(0, 0, 0); /* off; on failure the first tick retries */
    ESP_LOGI(TAG, "RGB LED on GPIO%d, %s order", pin, grb ? "GRB" : "RGB");
}

static void read_config(void)
{
    int32_t pct = DEFAULT_BRIGHTNESS;
    if (espos_config_get_i32(CFG_NS, "rgb_led_bright", &pct) != ESP_OK) {
        pct = DEFAULT_BRIGHTNESS;
    }
    s_brightness = (int)pct;
}

static void on_config_change(const char *ns, const char *key, void *arg)
{
    (void)arg;
    if (ns && key && strcmp(ns, CFG_NS) == 0 && strcmp(key, "rgb_led_bright") == 0) {
        s_cfg_dirty = true;
    }
}

static void gather(st_led_inputs_t *in, int64_t now_ms)
{
    espos_wifi_status_t ws;
    in->portal = (espos_wifi_get_status(&ws) == ESP_OK) && ws.sm.portal_active;
    in->wifi = espos_net_is_up();
    espos_sk_ws_status_t ss;
    in->sk = (espos_sk_ws_get_status(&ss) == ESP_OK) && ss.connected;

    in->bus_data = false;
    in->bus_fault = s_fault_at_start;
    if (s_bus_running) {
        st_core_stats_t cs;
        st_core_get_stats(&cs);
        if (cs.link.foreign_bytes != s_last_foreign_bytes) {
            s_last_foreign_bytes = cs.link.foreign_bytes;
            s_last_data_ms = now_ms;
        }
        in->bus_data = s_last_data_ms != 0 && (now_ms - s_last_data_ms) < BUS_DATA_WINDOW_MS;
        if (cs.bus_held_low || cs.deaf) {
            in->bus_fault = true;
        }
    }
}

static void tick_cb(void *arg)
{
    (void)arg;
    if (s_cfg_dirty) {
        s_cfg_dirty = false;
        read_config();
    }
    if (s_brightness != s_last_brightness) {
        s_last_brightness = s_brightness;
        s_sent_valid = false; /* force a resend at the new level */
    }
    /* Sample even while off, so turning the LED back on does not take an old
     * counter change for fresh bus data. */
    st_led_inputs_t in;
    gather(&in, esp_timer_get_time() / 1000);
    if (s_brightness <= 0) {
        send_rgb(0, 0, 0); /* a no-op after the first time */
        return;
    }
    s_tick++;
    const st_led_pattern_t p = st_led_pattern(&in);
    const bool lit = !p.blink || ((s_tick / BLINK_TICKS) & 1) == 0;
    if (!lit) {
        send_rgb(0, 0, 0);
        return;
    }
    const uint8_t lv = st_led_level(s_brightness);
    send_rgb(st_led_scale(p.r, lv), st_led_scale(p.g, lv), st_led_scale(p.b, lv));
}

void st_status_led_start(bool bus_running, bool bus_fault_at_start)
{
    if (!s_strip || s_timer) {
        return;
    }
    s_bus_running = bus_running;
    s_fault_at_start = bus_fault_at_start;
    read_config();
    const esp_err_t se = espos_config_subscribe(on_config_change, NULL);
    if (se != ESP_OK) {
        ESP_LOGW(TAG, "config subscribe failed: %s (brightness only read at boot)",
                 esp_err_to_name(se));
    }
    const esp_timer_create_args_t ta = {.callback = tick_cb, .name = "st_status_led"};
    if (esp_timer_create(&ta, &s_timer) != ESP_OK ||
        esp_timer_start_periodic(s_timer, (uint64_t)TICK_MS * 1000) != ESP_OK) {
        ESP_LOGE(TAG, "timer start failed");
        s_timer = NULL;
    }
}
