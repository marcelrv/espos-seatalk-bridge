# Hardware & SeaTalk 1 Bus Guide

This guide is for hardware builders and anyone who wants to understand the electrical interface between a 12 V Raymarine SeaTalk 1 bus and an ESP32 / ESP32-S3 microcontroller.

> **Just wiring an already-built board to your boat?** See [Connecting to SeaTalk 1](connecting.md) for the 3-pin connector pinout and pre-connection checks.

---

## 1. The SeaTalk 1 electrical bus

SeaTalk 1 is a **single-wire, 12 V open-collector (wired-AND) bus**:

- **Idle state (`1` / stop bit):** The yellow `DATA` line is pulled up to **~12 V** through pull-up resistors (typically 10 kΩ per device, or similar across the bus).
- **Active state (`0` / start bit):** Any transmitting device pulls `DATA` down toward **0 V** through an open-collector transistor.
- **Bit timing:** 4800 baud = **208.3 µs per bit** (11 bits per character = 2.29 ms).
- **Edge symmetry:** Falling edges on `DATA` are actively driven and sharp. **Rising edges are passive** through the bus pull-up resistors and cable capacitance, so they are slower on long runs. Standard UART mid-bit sampling handles this cleanly.
- **Self-echo:** Because `DATA` is a single shared wire, every device hears its own transmissions on RX. SeaTalk has no bus arbiter; collision detection relies on comparing each transmitted byte with its echo.

---

## 2. Inverted signal logic

Both reference circuits below **invert both RX and TX** between the 12 V `DATA` line and the ESP32's 3.3 V GPIOs:

| SeaTalk `DATA` | Bus meaning | ESP32 RX reads | ESP32 TX must be |
|---|---|---|---|
| **High (~12 V)** | Idle, stop bit, `1` bit | **LOW (0 V)** | **LOW (0 V)** — bus released |
| **Low (< ~2.4 V)** | Start bit, `0` bit | **HIGH (3.3 V)** | **HIGH (3.3 V)** — pulls `DATA` low |

In firmware, this corresponds to `invert = true` (`UART_SIGNAL_RXD_INV | UART_SIGNAL_TXD_INV`), which is the default in **Config → SeaTalk hardware**.

*(A non-inverted 3.3 V wired-AND bus also works for bench testing by setting `invert = false`.)*

---

## 3. Reference circuits

### Option A: Basic 6N137 + BC547 interface (ESP32 DevKit 30-pin)

A simple, proven interface built from through-hole parts around an ESP32 DevKit V1 (RX = GPIO 32, TX = GPIO 33):

![Basic 6N137 + BC547 SeaTalk 1 interface schematic](images/schematic-basic-6n137.png)

How it works:
- **Bus pull-up (`R3` 10 kΩ):** Provides a pull-up to `+12 V` so the board can also run standalone on the bench without other SeaTalk instruments attached.
- **Receive path (`R4` 10 kΩ, `R6` 3.3 kΩ, `Q1` BC547, `R5` 1 kΩ, `U3` 6N137, `R1` 2.2 kΩ):**
  - When `DATA` is idle (~12 V), the `R4`/`R6` divider biases `Q1` on (switching threshold ~2.4 V on `DATA`), turning on the 6N137 LED; its open-collector output pulls GPIO 32 **LOW**.
  - When `DATA` is pulled low, `Q1` and the 6N137 LED turn off, and `R1` (2.2 kΩ to 3.3 V) pulls GPIO 32 **HIGH**.
  - The 6N137 switches in < 100 ns — negligible compared to a 208 µs bit.
- **Transmit path (`R2` 1 kΩ, `R7` 10 kΩ, `Q2` BC547):**
  - Driving GPIO 33 **HIGH** feeds ~2.6 mA into `Q2`'s base, pulling `DATA` low.
  - When GPIO 33 is **LOW** or floating (reset/bootloader), `R7` (10 kΩ to GND) keeps `Q2` firmly off so `DATA` stays released.
- **Power (`U2` 7805, `C1` 100 µF / 25 V, `C2` 220 µF / 10 V):** Steps 12 V down to 5 V for the ESP32 `VIN` pin. `C2` buffers Wi-Fi transmit current spikes (300+ mA).

**Other basic variants** using the exact same firmware polarity and pinout:
- **PC817 variant:** Replaces the 6N137 with a PC817 (10 kΩ pull-up on RX) and drives TX through a second PC817 (`270 Ω` LED resistor) instead of `Q2`. Switching threshold is ~2.1 V on `DATA`.
- **Diode-protected variant:** Adds a series protection diode on RX (threshold ~2.8 V) and a series resistor (`100 Ω`) + diode on TX.

### Option B: SeaTalk S3 Remote rev B (protected ESP32-S3 SuperMini board)

For permanent boat installation, the **SeaTalk S3 Remote rev B** pairs an **ESP32-S3 SuperMini** with marine power protection, a cooler switching regulator, and activity indicators (email [marcel@verpaalen.com](mailto:marcel@verpaalen.com) for board availability):

![SeaTalk S3 Remote rev B boards and 3D-printed enclosure](images/seatalk-s3-boards.jpg)

Key hardware improvements over the basic circuit:
- **Input protection:** `D1` (SS14 Schottky) reverse-polarity protection, `F1` (0.5 A PTC) resettable fuse, and `D2` (SMBJ16A) TVS diode for 12 V marine transient/surge suppression.
- **Switching 5 V power:** `U2` (XL1509-5.0 buck converter + `L1` 68 µH 1.3 A inductor) replaces the linear 7805 so the board runs cool even at 14.4 V charging voltage (also has an optional footprint `U3` for a 7805 or R-78E drop-in regulator if `R13`/`R14` are removed).
- **High-voltage transistors:** Uses MMBT5551 NPN transistors (`Q1`–`Q3`) with series protection diodes (`1N4148W`) on the bus lines.
- **Activity & status LEDs:** Dedicated **RX (green)** and **TX (red)** bus activity LEDs switched via GPIO 11 (`led_en_pin`), plus the SuperMini's onboard RGB status LED on GPIO 48.
- **Daisy-chain wiring & enclosure:** Dual 3-pin screw terminals (`GND`, `DATA`, `+12 V` ×2) inside a compact 3D-printed enclosure with USB-C access ([`SeaTalkS3Remote_housing_v3.2.3mf`](models/SeaTalkS3Remote_housing_v3.2.3mf)).

| Feature | Basic ESP32 DevKit | SeaTalk S3 Remote rev B |
|---|---|---|
| MCU | ESP32 DevKit V1 (30-pin) | ESP32-S3 SuperMini |
| Default RX / TX | GPIO 32 / GPIO 33 | GPIO 13 / GPIO 12 |
| RX/TX activity LEDs | None (`-1`) | GPIO 11 enable (active HIGH) |
| RGB status LED | None (`-1`) | GPIO 48 |
| 5 V regulator | Linear 7805 | XL1509-5.0 buck (or R-78E / 7805 opt.) |
| Marine protection | Basic | PTC 0.5 A fuse, SS14 polarity, SMBJ16A TVS |

---

## 4. TX safety rules

Because SeaTalk is a shared wired-AND bus, **holding TX HIGH for more than one character jams the entire bus** — every Raymarine display and autopilot goes deaf.

Every board and firmware build must obey these rules:

1. **Hardware pull-down on TX:** Always fit a pull-down resistor (e.g., `R7` = 10 kΩ) on the TX transistor base or optocoupler input so the bus stays released while the MCU is in reset, bootloader, or unpowered.
2. **Avoid strapping, flash, and PSRAM pins:**
   - On **ESP32**: avoid GPIO 0, 2, 5, 12, 15 (strapping; GPIO 12 high at boot breaks flash voltage) and GPIO 34–39 for TX (input-only).
   - On **ESP32-S3**: avoid GPIO 26–37 (SPI flash / PSRAM) and USB/strapping pins.
3. **Startup order in firmware:** Initialize the TX GPIO as output **LOW** as the very first line of `app_main`, configure UART inversion **before** routing UART TX through the GPIO matrix, and never send a UART break condition.
4. **Bus-held-low fail-safe:** If RX sees `DATA` stuck low for more than 10 s (e.g., no 12 V supply or a bus short), the firmware automatically pauses TX and reports `bus_held_low: true`.

---

## 5. Power, heat, and USB notes

- **Linear 7805 heat:** On basic 7805 boards, all ESP32 current becomes heat in the regulator — at 14.4 V and 150 mA that is ~1.4 W, so a heatsink or a buck converter (such as the XL1509-5.0 or R-78E used on the S3 Remote) is strongly recommended for enclosed installations.
- **Brownout detector:** Keep the ESP32 brownout detector **enabled**. Wi-Fi startup draws 300+ mA peaks; if brownout trips, improve bulk capacitance (`C2` ≥ 220 µF) or power-supply wiring rather than disabling brownout detection.
- **USB + 12 V together:** On standard DevKit V1 and ESP32-S3 SuperMini modules, USB 5 V feeds `VIN` through an isolation diode:
  - **12 V on + USB connected:** Safe and normal for development/logging.
  - **USB only (no 12 V):** The ESP32 runs, but `DATA` has no 12 V pull-up so RX reads **HIGH** (bus held low). Do not trust bus data in this state, and avoid back-feeding a 7805 regulator from USB for long periods.

---

## 6. Bench test plan

Before connecting a newly built board to a real boat's SeaTalk bus, test it on the bench with only a **current-limited 12 V supply** on `J1` (`+12 V` and `GND`, leaving `DATA` open):

1. **Idle check:** Measure `DATA` to `GND` — `R3` should pull `DATA` to **~12 V**, and the ESP32 RX pin should read **LOW (0 V)**.
2. **TX/RX loopback:** Briefly drive the TX pin **HIGH** — `DATA` should drop to **~0.1 V** and the RX pin should read **HIGH (3.3 V)**. Drive TX **LOW** — both should immediately return to idle.
3. **Character & 9th-bit loopback:** Run the firmware's bench self-test (see [development.md](development.md#4-bench-console--simulator)) to verify every payload byte (`0x00`–`0xFF`) and the `0xF0` / `0xF1` command bytes (9th bit set, even and odd parity) echo back cleanly with zero errors.
4. **Forced collision:** While normal periodic or simulated-boat transmission is running (the bench self-test uses zero retries), briefly pull `DATA` to `GND` through a 1 kΩ resistor and then release it to simulate another talker, and confirm the firmware detects the echo mismatch, aborts, backs off, and retries once the bus is quiet.
5. **Real bus (receive-only first):** Connect to a real SeaTalk 1 bus, verify existing instruments continue working normally, and confirm datagrams decode cleanly in the **SeaTalk** web UI tab before enabling transmission.
