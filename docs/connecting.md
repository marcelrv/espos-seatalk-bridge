# Connecting to SeaTalk 1

This guide covers physically connecting your bridge board to a Raymarine / Autohelm SeaTalk 1 bus safely.

> **Building your own interface circuit?** See [Hardware & Bus Guide](hardware.md) for schematics, electrical theory, and bench testing.

---

## SeaTalk 1 wiring & connector pinout

SeaTalk 1 is a 3-wire bus carrying power, ground, and single-wire data:

| Pin | Signal | Standard wire color | Notes |
|---|---|---|---|
| **1** | **+12 V** | Red | 12 V bus power from the boat's instrument supply |
| **2** | **0 V / GND** | Screen (bare / black) | Common ground for power and data |
| **3** | **DATA** | Yellow | Single-wire open-collector bus; idles at ~12 V, pulled low to send |

### Raymarine / Autohelm ST50 3-pin round connector

![SeaTalk 1 3-pin round connector pinout](images/seatalk-connector-pinout.jpg)

- Both views show the **mating face** with the blue **KEY** at the top. Seen from the solder side, left and right swap.
- **DATA (yellow)** is always the pin opposite the key.
- Newer flat 3-pin SeaTalk 1 connectors use the same three wire colors (**red** = +12 V, **screen/black** = GND, **yellow** = DATA).

---

## Pre-connection multimeter check

Before connecting the bridge to your boat's SeaTalk bus, measure the bus wires with a multimeter:

1. **Red (+12 V) to Screen (GND):** should read **~12–14.4 V DC** (boat battery / instrument breaker on).
2. **Yellow (DATA) to Screen (GND):** should read **~11–12 V DC** when the bus is idle (it may flutter slightly lower when instruments are actively transmitting).

If polarity is reversed or DATA reads 0 V while the bus is powered, stop and trace the wiring before connecting the board.

> **Bus safety warning:** Never connect the SeaTalk yellow DATA line directly to an ESP32 GPIO — it is a 12 V signal and will damage the microcontroller. Always connect through a 12 V ↔ 3.3 V SeaTalk interface.

---

## Connecting the board

On boards with dual daisy-chain screw terminals (such as the **SeaTalk S3 Remote rev B**), the two `GND / DATA / 12V` groups are wired in parallel so you can tap directly inline between two SeaTalk cables or connect a single spur.

### Default GPIO pins

The firmware starts with these defaults in **Config → SeaTalk hardware** (`seatalk_hw`):

| Chip | RX | TX | RX/TX lights enable | RGB status LED | Typical board |
|---|---|---|---|---|---|
| **ESP32** | GPIO 32 | GPIO 33 | `-1` (none) | `-1` (none) | SeaTalk ESP32 Remote / DevKit V1 |
| **ESP32-S3** | GPIO 13 | GPIO 12 | GPIO 11 (active HIGH) | GPIO 48 | SeaTalk S3 Remote / ESP32-S3 SuperMini |

- Change pins only if your custom wiring differs, then restart the device.
- **Wrong TX pin warning:** On inverting interfaces, driving TX HIGH (or leaving the wrong pin undriven without a hardware pull-down) pulls SeaTalk DATA low and blanks every instrument and autopilot on the bus. The firmware refuses flash, PSRAM, and non-default strapping/USB pins to protect both the bus and your web UI access.

---

## Safe first-connection checklist

When connecting a newly built or newly wired bridge to a real boat's SeaTalk bus for the first time:

1. **Verify on the bench first** if you built the hardware yourself (see the [bench test plan](hardware.md#6-bench-test-plan)).
2. **Verify no bus jam (receive-only first):** Turn on **Receive only (TX off)** (`rx_only`) in **Config → SeaTalk bridge → General** before you connect: the bridge then sends nothing at all, whatever Signal K provides. Connect the bridge to the SeaTalk bus. Confirm all existing Raymarine instruments stay alive and continue updating normally. If instruments go blank or the RGB LED blinks red (`bus_held_low`), disconnect immediately and check your wiring and `invert` setting.
3. **Verify receive:** Open the **SeaTalk** tab in the web UI and confirm your existing instruments show up under **From the bus** (`other device sending`, received counter climbing).
4. **Enable and verify transmit:** Turn **Receive only** off again, approve the device in Signal K (if not already approved) and confirm Signal K data flows cleanly to your displays without collisions or errors on the **SeaTalk** tab. From then on the bridge sends every type Signal K has a value for (position, time, waypoint navigation included) unless another device on the bus already sends it; switch off a type the bus should not get from the bridge (its mode to `to_sk` or `off`, or its send period to `0`) before you turn **Receive only** off.

---

## Powering via USB while connected to the bus

- **12 V bus on + USB connected:** Normal for debugging or serial monitoring (check that your ESP32 module has a USB/VIN isolation diode; standard DevKit V1 and S3 SuperMini boards do).
- **USB only (no 12 V on the SeaTalk bus):** The ESP32 runs and the web UI works, but the SeaTalk bus has no 12 V pull-up. RX will read the bus as held low (`bus_held_low: true`) and the bridge will safely pause transmission. Avoid leaving linear-regulator (7805) boards back-fed from USB for extended periods.
