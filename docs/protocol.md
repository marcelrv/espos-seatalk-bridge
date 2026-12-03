# SeaTalk core: design spec

The design for the firmware that connects a SeaTalk 1 bus to Signal K (and later, without Signal K, to NMEA 0183). It builds on:
- the hardware brief, [hardware.md](hardware.md);
- the bench measurements made with the st50-emulator, a separate bench board with its own test plan (TESTPLAN). Neither is part of this repository.

Written 2026-11-13. Everything marked **measured** was measured on the bench: the SeaTalk ESP32 Remote board (variant A-6N137) with an ST50 Multi.

---

## 1. Decisions

| Topic | Decision | Why |
|---|---|---|
| Where SeaTalk is converted | On the ESP32 | Signal K has no general Signal K → SeaTalk encoder; keeps the device usable without Signal K |
| Framework | espOS (ESP-IDF 6) | SensESP's ESP-IDF successor. SensESP is explicitly not a target |
| SeaTalk code | Our own **SeaTalk core**: plain ESP-IDF components, independent of espOS | Reusable standalone (NMEA 0183 converter); the framework choice stays reversible |
| Receive PHY | Hardware UART (UART1), 9th bit from the parity flag | **Measured:** 0 errors in 302,823 bytes under WiFi and flash stress; software serial lost datagrams |
| Transmit PHY | Hardware UART, per-byte parity, echo check per byte | **Measured:** works; bit-bang has no arbitration advantage (§5.3); frees the CPU |
| Bus access | "Polite": ≥ 30 ms of quiet bus before sending, plus jitter | **Measured:** the ST50 waits ~26 ms. Shorter waits starve it or livelock (§5) |
| What the core outputs | Neutral values (quantity ID + SI number). Adapters map them to Signal K paths or NMEA 0183 sentences | One core for the Signal K firmware and a standalone NMEA 0183 converter |
| Direction per datagram | Configurable: `off` / `to_sk` / `to_bus` / `both` / `auto` (default) | No fixed "who wins"; `auto` lets a native bus instrument win |
| Data scope (v1) | Depth, wind, speed, water temperature, log; optionally heading/SOG/COG | Classic instruments; no AIS |
| `$STALK` raw stream | Later, not v1 | Nice to have (autopilot plugin, OpenCPN) |

---

## 2. Architecture

```
            +-----------------------------------------------------+
            |                  Adapters (per product)             |
            |  Signal K adapter (espOS)   |  NMEA 0183 / $STALK   |
            +--------------+--------------+-----------+-----------+
                           |  values (SI units, path ids) |
            +--------------v------------------------------v-------+
            |  st_codec   : datagram <-> value (pure functions)   |
            +--------------+--------------------------------------+
                           |  datagrams (bytes + metadata)
            +--------------v--------------------------------------+
            |  st_sched   : TX queue, rates, priorities, polite   |
            |               idle wait, retries, stale timeouts    |
            |  st_link    : RX framing, resync, echo suppression  |
            +--------------+--------------------------------------+
                           |  9-bit characters + timestamps
            +--------------v--------------------------------------+
            |  st_phy     : UART1 + IRAM ISR, parity 9th bit,     |
            |               per-byte TX with echo/collision check |
            +-----------------------------------------------------+
```

- **The core translates to neither Signal K nor NMEA 0183.** `st_codec` converts datagrams to and from **neutral values**: a quantity ID plus a number in SI units, e.g. `{ST_Q_DEPTH_BELOW_TRANSDUCER, 3.75}` in metres. The quantity list follows Signal K's meaning and units, because that's the richest model and NMEA 0183 can be derived from it. There's no dependency on Signal K.
  - The **Signal K adapter** maps quantity → path (nearly 1:1).
  - The **NMEA 0183 adapter** maps quantities → sentences and converts units (knots, feet, °C).
  - The **`$STALK` adapter** uses the raw datagram bytes, not the values.
- Every layer is an ESP-IDF component with a C API. C++ inside is fine.
- Only `st_phy` touches hardware. Everything above it can be unit-tested on a PC.
- The core doesn't depend on espOS. The Signal K adapter is the only part that does.
- One FreeRTOS task, `st_task`, runs the link layer and the scheduler. The ISR only moves characters.

### Proposed public API (sketch)

```c
// st_core.h
typedef struct { uint8_t len; uint8_t b[18]; uint32_t t_us; } st_datagram_t;

esp_err_t st_core_start(const st_config_t *cfg);           // pins, UART port, idle wait, ...
typedef void (*st_rx_cb_t)(const st_datagram_t *dg, void *arg);
void      st_core_on_rx(st_rx_cb_t cb, void *arg);        // foreign datagrams only (never our echo)

// Periodic datagram: the scheduler pulls fresh bytes at 'period_ms'.
// encode() returns 0 when its value is stale, and the slot then stays silent.
typedef uint8_t (*st_encode_fn)(uint8_t *out, void *arg);
st_slot_t st_core_add_periodic(uint8_t cmd, uint32_t period_ms, st_prio_t prio,
                               st_encode_fn encode, void *arg);
esp_err_t st_core_send_once(const uint8_t *b, uint8_t len, st_prio_t prio); // e.g. autopilot keys
void      st_core_stats(st_stats_t *out);
```

---

## 3. PHY (`st_phy`)

### 3.1 Pins and polarity
- UART1, RX = GPIO32, TX = GPIO33.
- **Both lines inverted** (`RXD_INV | TXD_INV`). The board inverts both directions (brief §3).
- Port and pins come from the config. The emulator also proved that a non-inverted setup on a 3.3 V wired-AND line works, which is useful for tests.

### 3.2 Startup safety (brief §3)
1. The **very first thing** in `app_main` (before espOS starts): GPIO33 as a GPIO output, LOW.
2. Configure UART1, inversion included, **before** routing TX to GPIO33. An inverted TX idles LOW, so the bus stays released.
3. Only then connect `U1TXD_OUT` to GPIO33 through the GPIO matrix.
4. Never send a break condition.
5. Fail-safe: if RX sees the bus held low for > 10 s, stop sending and report it (no 12 V, or a short).

### 3.3 Character format and the 9th bit
- 4800 baud, 1 start bit, 8 data bits, parity, 1 stop bit. The parity bit sits exactly where SeaTalk's command bit is.
- **TX:** per byte, choose EVEN or ODD parity so the parity bit equals the wanted command bit:
  `odd = parity8(data) != cmdBit`.
- **RX:** `cmdBit = expectedParityBit(data, currentMode) XOR parityErrorFlag`.
  When idle the mode is EVEN. While we transmit, it's whatever was set for the byte being sent, so echo bytes decode correctly too.
- `conf0.err_wr_mask = 0`, so bytes received with the parity-error flag set are still stored in the RX FIFO (the command bit is then recovered via the RX formula above, not equated with a parity error).

### 3.4 RX interrupt
- RX FIFO full threshold **1**: the ISR runs for every byte. ISR in IRAM (`ESP_INTR_FLAG_IRAM`). No flash calls, no `__builtin_parity`.
- The classic ESP32 FIFO keeps no per-byte error flags. The rules:
  - read FIFO count → raw interrupt flags → count again;
  - one byte waiting: the flags belong to it;
  - several bytes and a parity flag set: mark all as **AMBIGUOUS**; clear flags are certain for all;
  - after clearing the flags, anything still in the FIFO is treated as ambiguous if it shows a parity flag.
- Each character goes into a lock-free ring (1024 entries) as `{t_us (esp_timer), data, flags}`. Flags: CMD, AMBIGUOUS, FRAME_ERR, ECHO, ECHO_BAD.
- **Measured:** never more than one byte per ISR, worst echo latency 155 µs under WiFi and flash stress, 0 ambiguous in > 300,000 bytes.
- The emulator installs the ISR on core 0. In espOS, leave it wherever espOS puts the SeaTalk task; latency is far inside the 2.29 ms character time.

### 3.5 TX state machine (ISR-driven)
1. The task (after the idle wait, §5) loads the datagram, sets parity for byte 0, enables TX_DONE, writes byte 0.
2. The ISR, on the RX byte: if a datagram of ours is active, compare it with the byte sent (data, command bit, no framing error, not ambiguous) and flag it ECHO or ECHO_BAD.
3. The ISR, on TX_DONE:
   - echo bad → stop: **collision**;
   - no echo for the byte just sent → stop: **no echo** (hardware fault, no 12 V);
   - more bytes left → set parity for the next byte, write it;
   - otherwise → done.
4. `tx_idle_num = 0`. Gap between bytes is a few µs (ISR latency). **Measured:** the ST50 accepts it.
5. A collision is detected at the end of the character, not per bit. That's acceptable because bit-bang showed no arbitration advantage (§5.3).

### 3.6 Porting notes (emulator → espOS / IDF 6)
The emulator runs on Arduino core 2.0.17 (ESP-IDF 4.4). Check these when porting:
- `uart_ll_*` signatures changed between IDF 4.4 and 5/6 (baud rate / clock source in particular). Prefer `uart_param_config()` for setup and keep `uart_ll` for the ISR fast path.
- The UART pin signal tables changed (`uart_periph_signal[...]`). Use `U1RXD_IN_IDX` / `U1TXD_OUT_IDX` from `soc/gpio_sig_map.h`, which works on the classic ESP32.
- `esp_intr_alloc()`, `esp_rom_gpio_connect_*_signal()` and `esp_timer_get_time()` are unchanged in use.
- **Other chips (S3, C3, C6...):** the parity method works in principle, but error-flag behaviour and FIFO details differ. v1 targets the **classic ESP32** (the board). Other chips need their own bench validation with the emulator self-test.

---

## 4. Link layer (`st_link`)

### 4.1 Framing
- A character with the command bit set starts a datagram.
- Length = `(attr & 0x0F) + 3`, taken from byte 1. **Only the low nibble:** the ST50 sends `30 70 0X` (high nibble 7).
- Maximum datagram length is 18 bytes.
- A new command byte before the datagram is complete → count it as **incomplete** and start over (this is how the other device's abort-and-retry shows up).
- A data byte with no datagram open → **orphan**, dropped.
- A datagram containing an AMBIGUOUS or FRAME_ERR byte → dropped and counted (**flagged**). It must never reach the codec as a valid value.

### 4.2 Echo
- Bytes flagged ECHO never go to the parser or to Signal K. This is the first loop-prevention layer.
- After a collision, the rest of the other device's datagram is normal foreign data. Its start was lost, so it becomes an orphan or incomplete.

### 4.3 Timestamps
- Each datagram keeps the timestamp of its first byte. `idle-before` = start time − end of the previous byte on the bus.
- Keep these as diagnostics. They're how we measured the ST50's behaviour, and we'll need them for other devices (autopilot!).

---

## 5. Bus access and scheduler (`st_sched`)

### 5.1 Measured behaviour of the ST50 Multi
| Our quiet gap / idle wait | Result |
|---|---|
| ST50's own wait before talking | **25.7–26.0 ms** of quiet bus, every time |
| Gap 15 ms (we start after ~20 ms) | ST50 **starved**: never talks, 0 collisions |
| Gap 20 ms (we start after ~25 ms) | **Livelock**: starts coincide, 80–124 collisions/20–30 s, 0 ST50 datagrams. Happened with **both** UART and bit-bang |
| Gap 24–60 ms | ST50 gets through; a few collisions |
| **Idle wait 30 ms, gap 0** (polite) | UART: 74 ST50 datagrams/30 s, 4 collisions, **0 dropped**. Our load 24% |

### 5.2 Rules
1. **Idle wait:** before each datagram the bus must have been quiet for `IDLE_US = 30 ms + random(0..4 ms)`.
   - It must be longer than every Raymarine device's own wait, so they always go first. We're the guest on this bus.
   - The jitter stops us from starting in sync with another device's fixed timer, which is what caused the livelock.
   - Make it a config value. Other devices, the autopilot especially, may need a different value once measured.
2. **Retries:** after a collision, random back-off `2..15 ms`, then the full idle wait again. At most 5 retries, then drop and count it. **Measured:** 0 drops in polite mode.
3. **No echo / bus held low:** don't retry. Report it and pause sending.
4. **Capacity:** with a 30 ms idle wait our maximum is ≈ 20 datagrams/s (24% load). Plan for **≤ 50% of that** (~10 datagrams/s), leaving room for other devices.
5. **Priorities:**
   - `HIGH`: autopilot commands (0x86), sent at once (still politely);
   - `NORMAL`: periodic instrument data;
   - `LOW`: slow values (temperature, log).
6. **Per-datagram rate** (defaults, configurable):

   | Datagram | Rate |
   |---|---|
   | 10/11 apparent wind | 2 Hz |
   | 00 depth, 20 STW, 52 SOG, 53 COG, 9C heading | 1 Hz |
   | 27 water temperature, 25 log/trip | 0.2 Hz |

   This adds up to ≈ 9.4 datagrams/s.
7. **Stale data:** a slot whose source value is older than its timeout (default 5 s, 3× the source rate for fast values) **stops sending**. A display must go blank rather than show a frozen value.
8. **Direction is configured per datagram type** (see §7.1). In the default `auto` mode our slot pauses while that type has been received from another bus device in the last 10 s, and resumes 10 s after the native source goes quiet. This is the second loop-prevention layer, and it stops two sources fighting on the display.

### 5.3 Why not bit-bang
The idea was that releasing the bus at the first wrong bit lets the other device win cleanly, like CAN arbitration. **Measured:** it didn't help (124 collisions, 114 aborted ST50 datagrams at the bad gap). SeaTalk devices don't start on the same bit time, so both sides see a wrong bit and both abort. The real fix is timing (§5.2), and the UART does as well as bit-bang there, without busy-waiting with interrupts off.

---

## 6. Codec (`st_codec`)

Pure functions, SI units in and out (Signal K conventions: m, m/s, rad, K; latitude and longitude in degrees). A decoded datagram holds up to 8 values, each a number, a code (one of a fixed set), a short text, or a date or time part. The codec keeps no state: pairing parts from different datagrams (latitude with longitude, date with time) is up to the adapter. Unit-tested on a PC with the byte examples below.

### 6.1 v1 datagram set
"Display ✓" means our encoder output is shown correctly by the ST50 Multi (st50-emulator).

| Cmd | Layout | Meaning | Signal K path | Dir. | Display ✓ |
|---|---|---|---|---|---|
| 00 | `00 02 YZ XX XX` | Depth below transducer, XXXX/10 ft | `environment.depth.belowTransducer` | ↔ | ✓ |
| 10 | `10 01 XX YY` | Apparent wind angle, XXYY/2 °, big-endian | `environment.wind.angleApparent` | ↔ | ✓ |
| 11 | `11 01 XX 0Y` | Apparent wind speed, (XX&0x7F) + Y/10 kn; 0x80 = m/s | `environment.wind.speedApparent` | ↔ | ✓ |
| 20 | `20 01 XX XX` | Speed through water, XXXX/10 kn | `navigation.speedThroughWater` | ↔ | ✓ |
| 21 | `21 02 XX XX 0X` | Trip, XXXXX/100 nm | `navigation.trip.log` | ↔ | ✓ |
| 22 | `22 02 XX XX 00` | Total log, XXXX/10 nm | `navigation.log` | ↔ | ✓ |
| 23 | `23 Z1 XX YY` | Water temp, whole °C / °F | `environment.water.temperature` | → SK | (off: rounds) |
| 25 | `25 Z4 XX YY UU VV AW` | Total (/10 nm) + trip (/100 nm) | `navigation.log`, `navigation.trip.log` | ↔ | ✓ |
| 26 | `26 04 XX XX YY YY DE` | STW /100 kn (current, average) | `navigation.speedThroughWater` | ↔ | ✓ |
| 27 | `27 01 XX XX` | Water temp, (XXXX−100)/10 °C | `environment.water.temperature` | ↔ | ✓ |
| 52 | `52 01 XX XX` | SOG, XXXX/10 kn | `navigation.speedOverGround` | ↔ | ✓ |
| 53 | `53 U0 VW` | COG, magnetic | `navigation.courseOverGroundMagnetic` | ↔ | ✓ |
| 50 | `50 Z2 XX YY YY` | Latitude: `XX` degrees + `(YYYY & 0x7FFF)/100` minutes, `YYYY` little-endian; bit 15 = South | `navigation.position` (paired with 51) | ↔ (opt-in) | – |
| 51 | `51 Z2 XX YY YY` | Longitude, same format; bit 15 = **East** | `navigation.position` (paired with 50) | ↔ (opt-in) | – |
| 54 | `54 T1 RS HH` | UTC time: hour `HH`, minute `(RS & 0xFC)/4`, second `((S << 4) \| T) & 0x3F` | `navigation.datetime` (paired with 56) | ↔ (opt-in) | – |
| 56 | `56 M1 DD YY` | UTC date: month `M`, day `DD`, year 2000 + `YY` | `navigation.datetime` (paired with 54) | ↔ (opt-in) | – |
| 57 | `57 S0 DD` | `S` satellites; `DD` horizontal dilution, scale unknown | `navigation.gnss.satellites` (`DD` not published) | → SK (decode only) | – |
| 58 | `58 Z5 LA XX YY LO QQ RR` | Raw (unfiltered) position, both halves in one datagram | `navigation.position` | → SK (decode only) | – |
| 82 | `82 05 XX xx YY yy ZZ zz` | Waypoint name: four 6-bit characters, each complement byte follows its byte | `navigation.courseRhumbline.nextPoint.ID` | → SK (decode only) | – |
| 84 | `84 U6 VW XY 0Z 0M RR SS TT` | Autopilot status: heading, target heading, rudder, mode | `navigation.headingMagnetic`, `steering.autopilot.target.headingMagnetic`, `steering.rudderAngle`, `steering.autopilot.state` | → SK (decode only) | – |
| 85 | `85 X6 XX VU ZW ZZ YF 00 yf` | Navigation to waypoint: cross-track error, bearing and distance, each present only when its bit in `F` is set; `yf` = `FF − YF` | `navigation.courseRhumbline.crossTrackError`, `.nextPoint.bearingTrue` or `.nextPoint.bearingMagnetic`, `.nextPoint.distance` | → SK (decode only) | – |
| 89 | `89 U2 VW XY 2Z` | Compass heading, magnetic | `navigation.headingMagnetic` | ↔ | ✓ |
| 95 | `95 U6 VW XY 0Z 00 RR 00 0T` | Autopilot status while a value is being set (replaces 84): same fields as 84 | as 84 | → SK (decode only) | – |
| 99 | `99 00 XX` | Compass variation: XX signed degrees, positive = west, so published as −XX (east positive) | `navigation.magneticVariation` | ↔ (opt-in) | – |
| 9C | `9C U1 VW RR` | Heading + rudder | `navigation.headingMagnetic`, `steering.rudderAngle` | ↔ | ✓ |
| A5 | `A5 57 QQ HH ?? AA GG ZZ YY DD` (other forms and lengths exist) | GPS fix info: satellites, signal quality, HDOP | `navigation.gnss.satellites` (quality and HDOP not published) | → SK (decode only) | – |
| 30 | `30 X0 0Y` | Lamp level (ST50 sends `30 70 0X`) | – (internal / optional) | ← ST | **measured** RX |

Heading encoding (53/89/9C): base `deg = (U & 3)*90 + (VW & 0x3F)*2 + corr`. Per Knauf rev. 3.23, the fine correction is command-specific: for `53` and `89`, `corr = (U & 0xC) / 8` (e.g., `89 82 00 00 20` → 1°); for `9C`, `corr` is the number of set bits in `U & 0xC` (`0` for `0x0`, `1` for `0x4`/`0x8`, `2` for `0xC`, e.g., `9C 81 00 00` → 1°).

**84 and 95** (9 bytes, decode only, period 0, no `p_` key):
- Heading: as 9C (`U` high nibble of byte 1, `VW` byte 2), including the turning-right flag (`U & 8`).
- Target heading: `((V & 0xC) >> 2) * 90 + XY / 2` degrees, with `V` the **high** nibble of `VW` (bits 6-7 of byte 2; the heading uses the low 6 bits and `U`, so the two do not overlap). Half degrees are kept; 360 or more is not published.
- Rudder: `RR` as signed degrees, positive = starboard. Knauf: positive values steer right, `FE` = 2° left. The Signal K specification defines `steering.rudderAngle` as positive = rudder to starboard, so the sign is kept and only degrees become radians (as in 9C and SignalK's parser).
- State from `Z` (low nibble of byte 4): `Z & 2` clear = standby, set = auto, then `Z & 4` = wind, then `Z & 8` = route (later wins). Published as `standby`, `auto`, `wind`, `route`.
- 84 only: `M & 4` sets the off-course flag and `M & 8` the wind-shift flag (decoded, not published; see issue #14). 95 has no alarm byte.
- The remaining bytes (`SS`, `TT`, high nibbles of bytes 4 and 5) are ignored.
- 84 and 95 publish `navigation.headingMagnetic` and `steering.rudderAngle`, the same paths as 9C (and 89 for the heading). A pilot that sends both 84 and 9C therefore updates each path from both; both arrive under our source label, so Signal K shows whichever came last. Our own published values are never sent back to the bus (own-source rule, §7.2), so a pilot's 84 heading does not come back as our 89/9C.
- A received 84 or 95 does **not** pause our 89/9C transmission: `auto` detects a native sender per datagram type, and 84 is not 89 or 9C. Displays such as the ST50 read heading from 89, so an autopilot that sends only 84 must not silence it. Whether a pilot's 84 should hold back our 9C (it carries the same heading and rudder) is an open question (§11); there is no scheduler change.
- Both layouts come from Knauf rev. 3.23 and SignalK's parser; they are **not verified against a bus capture**, and 95 is not decoded by SignalK's parser at all. For 95 the field positions are Knauf's only (bytes 6 and 8 differ from 84: no `0M` alarm byte, no `SS`); it is decoded like 84 until a capture confirms it.
- The host tests compare the decoder with a C copy of SignalK's `0x84.ts` for every `U`, `VW`, `XY`, `Z` and `RR`. The only differences are ours on purpose: the heading wraps into 0..360 and a target of 360 or more is left out.

**99** (3 bytes, period 0 by default, sendable): `XX` is a signed byte in degrees, positive = **west**; Signal K is east positive, so the published value is −XX in radians (`01` = −1°, `FF` = +1°, `00` = +0). The attribute nibble of byte 1 is ignored. It is sent about every 10 s and only when variation is set on the instrument; no `99` means unknown. Besides being published, a forwarded 99 is also handed to the magnetic fallback (§7.2). Sending: the Signal K variation (radians, east positive) is negated, rounded to whole degrees and clamped to -127..127; `99 00 XX` with byte 1 = `00`, never a negative zero. Send period 0 by default (opt-in, see §7.2). The layout comes from Knauf rev. 3.23 and SignalK's parser and is **not verified against a bus capture**.

**85** (9 bytes, decode only, period 0, no `p_` key). `X` = high nibble of byte 1, `XX` = byte 2, `V`/`U` = high/low nibble of byte 3, `Z`/`W` = high/low nibble of byte 4, `ZZ` = byte 5, `Y`/`F` = high/low nibble of byte 6; byte 7 is ignored. The decoded values, in this order:
- `yf` (byte 8) must equal `FF − YF` (byte 6). SignalK does not check it; we do. On a mismatch nothing is decoded: status ok, no values, flag `ST_DF_INVALID`.
- Cross-track error (only when `F & 1`): `((XX << 4) | X) / 100` nm in metres, negative when `Y & 4` (steer right). Positive means the boat is right of the track, steer left. Zero is `+0`, never `-0`. Example: 2.61 nm is `X6 XX` = `56 10`.
- Bearing (only when `F & 2`): `(U & 3) * 90 + ((W << 4) | V) / 2` degrees, in radians; `U & 8` = true (`...nextPoint.bearingTrue`), else magnetic (`...nextPoint.bearingMagnetic`). 360 or more is not a bearing and is left out.
- Distance (only when `F & 4`): `(ZZ << 4) | Z`, divided by 100 when `Y & 1` (nm) else by 10 (nm), in metres. `0x201` is 5.13 nm with `Y & 1` and 51.3 nm without.
- A field whose bit is clear is not published (no zeros). `F & 8` (cross-track error is 0.3 nm or more) is ignored.
- Per Knauf, on a waypoint change the 85 comes before the 82. The decoder keeps no state, so this does not matter to it, but Signal K keeps the last value of each path: if that 85 has the distance bit clear, a client sees the previous waypoint's distance next to the new `nextPoint.ID` until an 85 with a distance arrives. The bridge does not clear the distance when the ID changes, because the 85 that carries the new waypoint's distance arrives before the 82 and would be wiped. Whether an instrument sends an 85 without a distance on a waypoint change is not verified against a bus capture.

**82** (8 bytes, decode only, period 0, no `p_` key): `82 05 XX xx YY yy ZZ zz`, where `xx`, `yy` and `zz` are the complements (`FF − byte`) of the byte before. Only the low nibble of byte 1 is the length; the high nibble is ignored (the man overboard waypoint is `82 A5 40 BF 92 6D 24 DB`). The four characters are `c1 = (XX & 0x3F) + 0x30`, `c2 = (YY & 0x0F) * 4 + (XX & 0xC0) / 64 + 0x30`, `c3 = (ZZ & 0x03) * 16 + (YY & 0xF0) / 16 + 0x30`, `c4 = (ZZ & 0xFC) / 4 + 0x30`, so they are in `0x30..0x6F`. All three complements must match, else status ok, no values and `ST_DF_INVALID`. Leading `0` characters are removed but at least one character stays (`0999` is published as `999`, `0000` as `0`, `WP10` unchanged). SignalK's parser also strips trailing zeros; we do not, since that would shorten names such as `WP10`. A character such as `\` is escaped in the JSON string.

Both 85 and 82 follow Knauf rev. 3.23 and SignalK's parser and are **not verified against a bus capture**. The bearing paths are the ones in the Signal K specification (`nextPoint.bearingTrue` / `nextPoint.bearingMagnetic`); SignalK's own parser uses `bearingToDestinationTrue` / `...Magnetic`, which the specification does not define. The specification has no path for the waypoint name; `nextPoint.ID` is the one SignalK's parser uses.

**50, 51, 58** (50, 51: period 0 by default, sendable, see below; 58: decode only, no `p_` key): degrees come out as a signed number (north and east positive, as in Signal K), not radians. `50` is the latitude (bit 15 of `YYYY` set = South, so negative) and `51` the longitude (bit 15 set = **East**, a clear bit is West, so negative); both are 5 bytes. `58` is 8 bytes, with both halves big-endian: latitude is `LA` whole degrees plus `(XX * 256 + YY) / 1000` minutes, i.e. `LA + (XX * 256 + YY) / 60000` decimal degrees; longitude the same with `LO`, `QQ`, `RR`, `Z & 1` = South, `Z & 2` = East. Minutes of 60 or more, a latitude beyond 90 (exactly 90 is valid) or a longitude beyond 180 are rejected: status ok, no values, flag `ST_DF_INVALID` (for `58` neither half is decoded). Zero is `+0`, never `-0`. The quantities are `ST_Q_LATITUDE`, `ST_Q_LONGITUDE` (50, 51) and `ST_Q_LATITUDE_RAW`, `ST_Q_LONGITUDE_RAW` (58); none has a path of its own, the adapter pairs them (§7).

**Sending 50 and 51:** the exact inverse of the decoder, byte 1 = `02` (Knauf `Z2`, `Z` = 0): `XX` is the whole degrees of the absolute value, `YYYY` the minutes times 100 rounded to the nearest 1/100 (60.00 minutes carries into the degree, so 52.99999 is sent as 53 00.00), bit 15 = South (50) or East (51). Zero is North / East, also for a value that rounds to zero. A value beyond 90 / 180 degrees or not finite is not sent (the slot stays silent). +180 is sent as 180 East. Not verified against a bus capture.

**54, 56** (4 bytes, period 0 by default, sendable, see below): `54` is the UTC time of day (`ST_V_TIME`): hour `HH`, minute `(RS & 0xFC) / 4`, second `((S << 4) | T) & 0x3F` with `S` the low nibble of `RS` and `T` the high nibble of byte 1; hour above 23, minute or second above 59 is rejected as above. `56` is the UTC date (`ST_V_DATE`): month `M` (high nibble of byte 1), day `DD`, year 2000 + `YY`; month 0 or above 12, or a day that does not exist in that month (leap years included, so 29 February only in a leap year) is rejected as above. Date and time are combined by the adapter (§7).

**Sending 54 and 56:** the value store holds one number per quantity, so towards the bus `ST_Q_TIME` and `ST_Q_DATE` both hold the same unix time (seconds since 1970, UTC, from one `navigation.datetime`); the decoder's `ST_V_TIME` / `ST_V_DATE` parts never enter the store. `54` sends the time of day (the fraction of a second is dropped): byte 1 = `((sec & 0x0F) << 4) | 01`, byte 2 = `(min << 2) | (sec >> 4)`, byte 3 = hour. `56` sends the civil date: byte 1 = `(month << 4) | 01`, day, year - 2000; a year outside 2000..2255 is not sent. Not verified against a bus capture.

**57** (3 bytes, decode only, no `p_` key): `S` (high nibble of byte 1) is the number of satellites, published on `navigation.gnss.satellites`. `DD` is decoded as the raw number (`ST_Q_HDOP_RAW`) but **not published**: Knauf gives no scale, only that it is `0x94` when `S` is 1.

**A5** (decode only, no `p_` key): several forms and lengths share this command, so its table length is 0 and the decoder checks it. Only form `A5 57` (byte 1 = `57`, 10 bytes) is decoded, each value only when its valid bit is set: satellites `(QQ & 0xE0) / 16 + (HH & 1)` when `HH & 2` (published, as for 57), signal quality `QQ & 0x0F` when `QQ & 0x10` (`ST_Q_GNSS_QUALITY`, not published) and HDOP bits `HH & 0x7C` raw when `HH & 0x80` (`ST_Q_HDOP_RAW`, not published, scale unknown). Any other `A5` form or length is status ok with no values: it is not a length error and not counted as one. The other fields (antenna height, geoid separation, differential age and station) are not decoded.

All of 50, 51, 54, 56, 57, 58 and A5 follow Knauf rev. 3.23 and SignalK's parser (58 and A5 Knauf only) and are **not verified against a bus capture**.

**Decoder rules:**
- Respect the unit/flag bits that Signal K's own parser ignores: metric flag in 00 (Y & 4), m/s flag in 11 (0x80), validity/MPH flags in 26.
- Unknown datagram types → raw callback only (for `$STALK` later), never dropped silently in the stats.

### 6.2 Later
- 86 (keystrokes) for the wireless remote and autopilot control. Key codes come from Knauf, not from memory (brief §8).

---

## 7. Signal K adapter (espOS)

### 7.1 Per-datagram configuration
Each datagram type (00, 10, 11, 20, ...) has its own entry in the config. The same table is used by the NMEA 0183 adapter.

| Setting | Values | Default |
|---|---|---|
| `mode` | `off` · `to_sk` (bus → Signal K only) · `to_bus` (Signal K → bus only) · `both` · `auto` | `auto` |
| `rate_ms` | Transmit period on the bus (only for `to_bus`, `both`, `auto`) | per §5.2 rule 6 |
| `stale_ms` | Stop sending once the source value is older than this | 5000 |
| `source` | Optional: only take this Signal K `$source` (e.g. the NMEA 2000 wind sensor) | any, except our own |

Types the bridge can only decode offer just `off`, `to_sk` and `auto` (30 keeps all five so saved settings stay valid). espOS replaces a stored value that is not in the list with the default `auto`.

- **`auto`:**
  - the type is always forwarded bus → Signal K;
  - Signal K → bus only while no other bus device sends that type (§5.2 rule 8);
  - an instrument on the bus therefore wins automatically, and our datagram fills the gap when there's none.
- **`both`:** both directions without the native-source check. Loop prevention (echo and `$source`) still applies.
- Shown and edited in the espOS web UI (JSON descriptor); the defaults work without any configuration.
- **Example: the owner's boat.**
  - The only native SeaTalk instrument is depth; everything else comes from Signal K. All types are set to `both`.
  - Depth goes bus → Signal K. Its Signal K value carries our own `$source`, so loop prevention stops it coming back to the bus.
  - Wind, speed, log, temperature, SOG/COG and heading go Signal K → bus for the ST50.

### 7.2 Data flow

- **Bus → Signal K:** every valid foreign datagram → codec → `espos_sk_publish_number(path, value)`.
  - Texts and codes go out as JSON strings with `espos_sk_publish_json()`, escaped because the bytes come from the bus.
  - **Position, date and time (50, 51, 58, 54, 56):** these only make a Signal K value as a pair, built on the bus task from the local arrival times (no lock, no clock needed). Unlike SignalK's parser there is an age limit, so an old half is never combined with a new one.
    - `navigation.position` is the JSON object `{"longitude":..,"latitude":..}` (degrees, 7 decimals). It is published when a filtered latitude (50) or longitude (51) arrives and the other half is at most 2000 ms old. The filtered position wins: a raw `58` (a complete position itself) is published only when no filtered pair was successfully published in the last 5000 ms. While filtered positions keep arriving, the raw one is not used.
    - `navigation.datetime` is the JSON string `"YYYY-MM-DDTHH:MM:SSZ"`. It is published when a time (54) arrives and the current date (56) was last received at most 60 s ago. A date alone publishes nothing.
      - A date later than the current one, seen when the last time was in the afternoon or evening (12:00 or later), is the next day sent early. It is held, and the current date is still used. In the morning it replaces the current date at once.
      - Midnight passed when the time goes back by more than 12 hours. A held date then becomes the current date. Without one, nothing is published until a later date arrives, or until the same earlier date keeps arriving for 60 s while the current date does not (see below). A late frame of the old day is ignored.
        - A held date that was last received more than 60 s before midnight is dropped, as if there were none: the rule above applies.
      - A held date also takes over when the current date has not arrived for 60 s, except in the last hour of the day. There it waits for midnight, so a stale current date publishes nothing meanwhile. Likewise, a date that is not later takes over (for example after a simulator reset), but only when that same date keeps arriving for 60 s while the current date does not.
        - A single late frame of the old day never brings it back. If the date stops arriving for more than 60 s, it starts over.
    - Only datagrams whose mode forwards to Signal K count.
  - The source label is espOS's own (`espos.<hostname>`), which is how loop prevention recognises our values.
  - Throttle at most per path, with espOS batching (`sk.batch_ms`).
- **Signal K → bus:**
  - `espos_sk_subscribe(path, period)` for each **configured** path. The subscription period throttles the input, and a value only lands in its slot when it's fresher than the slot's rate.
  - **Loop prevention, layer 3:** ignore updates whose `$source` is our own device. Never send a value back to SeaTalk that came from SeaTalk.
  - **Old values:** a value counts as fresh while its timestamp keeps pace with the device's own clock (no wall clock is needed). A frozen or recomputed old value stops after the stale timeout (counted as `sk_stale`); so does a repeat of one timestamp. A source is compared with the newest timestamp seen on any path until its timestamps have kept pace for the timeout, so an old value that arrives before any newer one is accepted (repeatedly, for at most the timeout) only until a newer timestamp shows up on any path, and a live value after it is accepted at once. A source that went back in time, or was refused because another source's clock is ahead, is accepted again once its timestamps have kept pace for the timeout. At most four sources per path: a new one takes the entry of one not heard for the timeout, else it is refused (counted as `sk_stale`). Updates without a readable timestamp are always accepted. A frozen value can still reach the bus for up to twice the timeout: accepted for the timeout here, then kept for the slot's own stale timeout. A `null` for variation always clears it. Limit: a replay of old data at real-time speed or faster looks like a live source, or a clock set forward, and is accepted. For variation the timeout is 10 minutes.
  - **Magnetic fallback:** magnetic = true − variation, used when the direct magnetic path has not arrived within the stale timeout. Variation from Signal K wins while it is known and at most 10 minutes old; otherwise the variation from the bus (99) is used under the same limit; otherwise there is no fallback. The bus value is handed from the bus task to the Signal K stream task under a spinlock, and only for datagrams whose mode forwards to Signal K. A Signal K `null` clears only the Signal K value. Our own published variation coming back from the server is ignored by the own-source rule.
  - **Position, date and time, variation (50, 51, 54, 56, 99):** sent only when their `m_XX` mode allows it **and** the send period `p_XX` is set (default 0 = off: an update must not put new traffic on a bus). With `auto` a native device's own datagram holds ours back, as for the others.
    - `navigation.position` (`{"latitude":..,"longitude":..}`, other members ignored) feeds latitude and longitude together; both are rejected unless both members are finite numbers within +-90 / +-180. `navigation.datetime` (ISO 8601 string, `Z` or any offset, converted to UTC; a year before 1970 or an impossible date is rejected) feeds time and date together, as one unix time in seconds in both (see §6.1). A JSON `null` clears both halves.
    - Halves of one value get the same timestamp, so they go stale together. The age check above applies to both subscriptions, and the scheduler stops sending a value that has not been refreshed within `stale_ms`: a GPS that stops updating stops being sent, one datagram at a time, without a last value being repeated. The variation is the exception: Signal K sends it only when it changes, which can be minutes apart, so `99` keeps sending the last value for up to 10 minutes (the limit of the magnetic fallback), and a `null` stops it at once.
    - The variation subscription now also feeds `99`; its use for the magnetic fallback is unchanged.
    - **Loop check (variation):** the bridge's own `99` cannot come back as the bus variation of the magnetic fallback. The PHY marks the bridge's own bytes as echo, `st_link` drops echo bytes without producing a datagram (§4.2), so no `99` we send reaches `on_rx`, the bus variation, or Signal K. Only another device's `99` does. A `99` of another sender, or of a second bridge, is a foreign datagram and is used as before. Likewise, values the bridge published to Signal K (position and datetime from 50, 51, 54, 56, 58, and `99`) carry its own source label and are ignored when they come back.
    - No source filter (`src_*`) for these: position, date and time, and variation are the one value of the boat, not per-instrument readings, and the filter's config keys and indices are fixed by the existing quantities. Add one when a boat with several GPS sources needs it.
  - What goes to the bus follows the per-datagram `mode` (§7.1).
- **Later: autopilot.** `espos_sk_put_handler_register("steering.autopilot.state", …)` and similar PUT handlers → 0x86 keystrokes at HIGH priority.
- Config through espOS's JSON descriptors (`config/seatalk.json`): idle wait, rates, path allow-list, stale timeouts.

---

## 8. Standalone NMEA 0183 / `$STALK` (later)
- A TCP server (port 10110) and/or UART2 (wired).
- Out: `$STALK,<cmd>,<attr>,<data...>*CS` for every foreign datagram, in hex, standard XOR checksum. Optionally NMEA sentences (DPT, MWV, VHW, MTW, VLW...) from the same codec values.
- In: `$STALK` lines → `st_core_send_once()` with NORMAL priority (HIGH for 0x86). This lets the existing signalk-autopilot plugin and OpenCPN work unchanged.

---

## 9. Diagnostics (keep from the emulator)
- Counters: TX ok / retried / collisions / no-echo / bus-busy / dropped; RX bytes / echo ok-bad / ambiguous / frame errors / overflow / max bytes per ISR; datagrams / incomplete / orphan / flagged; bus load (own / foreign); the last echo mismatch in detail.
- `idle-before` histogram per foreign datagram type, to learn each device's timing on a real boat.
- Expose them in Signal K under the device (e.g. `electrical.seatalk.*` or a plugin path) and in the espOS web UI.
- Boot count and reset reason at startup.

---

## 10. Acceptance tests
Run with the st50-emulator board as the test partner, or with the new firmware in place of the emulator.

| # | Test | Pass |
|---|---|---|
| 1 | Self-test pattern (all 256 values) through the new `st_phy` | 0 echo errors, 0 ambiguous |
| 2 | 20 min soak at the maximum polite load, WiFi + espOS Signal K running | 0 RX errors, max bytes/ISR 1, no reboot |
| 3 | ST50 light key every 2 s, our maximum load | Every lamp datagram received, 0 dropped of ours |
| 4 | Stale test: stop the Signal K source | Our datagram stops within the timeout; ST50 blanks |
| 5 | Loop test: same path from SeaTalk and Signal K | No echo back to the bus, no ping-pong |
| 6 | Startup and reset | GPIO33 never high outside a character (scope or logic analyser) |
| 7 | Forced collisions (jammer ESP, TESTPLAN §6) | Collisions recovered, no invalid values shown |

---

## 11. Open questions
1. **Other devices' timing:** autopilot, wind and depth instruments may wait less or more than 26 ms. Measure them on the boat with the `idle-before` diagnostics before freezing `IDLE_US`.
2. **Settled 2026-11-13:** direction is configured per datagram type (§7.1), with `auto` as the default, where a native bus instrument wins.
3. **Your boat's setup:** which datagram types to set to `to_bus` or `both`, for example wind from an NMEA 2000 sensor, or GPS SOG/COG. With `auto` everything works without configuring anything.
4. **The `30 70 0X` high nibble:** is it a device ID? Log it per device; it may identify senders.
5. **Chip:** v1 is the classic ESP32. Decide whether S3/C3 boards are wanted later (that needs PHY re-validation, §3.6).
6. **Autopilot 84 and our 9C:** an autopilot's 84 carries heading and rudder, as our 9C does, but `auto` mode does not treat it as a native 9C sender, so the bridge keeps sending 89/9C next to a pilot (§6.1). Decide, after a capture on a boat with a pilot, whether a received 84 should hold back our 9C (89 must stay for the ST50).
