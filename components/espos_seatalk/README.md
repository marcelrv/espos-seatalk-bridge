# espos_seatalk

Raymarine SeaTalk 1 protocol stack and optional [espOS](https://github.com/signalk-espOS/espOS)
Signal K bridge component for ESP-IDF 6 (`esp32` and `esp32s3`).

## Architecture

- **PHY (`st_phy`)**: 4800 baud 9-bit UART (parity-bit command recovery), IRAM ISR, byte-by-byte self-echo collision detection, and TX-low bus safety.
- **Link (`st_link`)**: Datagram framing, echo filtering, and quiet-gap accounting.
- **Codec (`st_codec`)**: Decode/encode for common SeaTalk 1 datagrams (depth, wind, speed, log, water temperature, SOG, COG, heading, rudder, lamp; autopilot status 84 and 95, waypoint name 82, navigation 85, destination A1 and arrival A2, man overboard 6E and its cancel 36, wind alarm 66, alarm acknowledgement 68, course computer status 83, waypoint definition 9E, variation 99, and GPS position, time, date and fix 50, 51, 54, 56, 57, 58 and A5; of these 50, 51, 54, 56, 82, 85 and 99 can also be sent, off by default, the lamp level 30 and an autopilot key 86 once per Signal K PUT, also off by default; 85 is not verified against a real autopilot).
- **Scheduler (`st_sched`)**: Per-datagram mode (`off`, `to_sk`, `to_bus`, `both`, `auto`) and polite periodic transmit scheduling.
- **Core (`st_core`)**: Single bus task with collision backoff, bus-held-low fail-safe, and one-off TX queue.
- **Capture (`st_cap`)**: A recording of bus traffic in caller-provided memory (keep first or keep latest), its text format and a parser for it; fed from an `st_core_add_rx()` listener and the TX tap (`st_core_set_tx_tap()`).
- **Signal K adapter (`st_sk`, optional)**: Compiled automatically when `espos_sk`, `espos_config`, and `espos_net` are present in the build. Registers the `seatalk` settings namespace in the espOS web UI. Publishes the depth (00), wind (66), course computer (83) and autopilot (84) alarms and man overboard (6E, cancelled by 36) as Signal K notifications (`notifications.instrument.*`, `notifications.autopilot.PilotAutoRelease` / `.PilotDriveStopped`, `notifications.steering.autopilot.heading` / `.wind`, `notifications.mob`); see [`docs/architecture.md`](../../docs/architecture.md#alarm-and-man-overboard-notifications-00-66-84-68-6e-36).

## Quick start

Choose free GPIOs for your chip (on ESP32-S3, avoid SPI flash / PSRAM pins
GPIO26–37):

```c
#include "espos.h"
#include "espos_seatalk.h"
#include "sdkconfig.h"

#if CONFIG_IDF_TARGET_ESP32S3
#define SEATALK_RX_GPIO 13
#define SEATALK_TX_GPIO 12
#else
#define SEATALK_RX_GPIO 32
#define SEATALK_TX_GPIO 33
#endif

void app_main(void)
{
    st_phy_tx_idle(SEATALK_TX_GPIO, true); /* release bus at boot (inverting interface) */
    ESP_ERROR_CHECK(espos_start(NULL));

    st_core_config_t cfg = ST_CORE_CONFIG_DEFAULT();
    cfg.phy.uart_port = 1;
    cfg.phy.rx_gpio = SEATALK_RX_GPIO;
    cfg.phy.tx_gpio = SEATALK_TX_GPIO;
    cfg.phy.invert = true;
    ESP_ERROR_CHECK(espos_seatalk_start(&cfg));
}
```

## License

Apache-2.0.
