# Architecture & Protocol Deep Dive

This document explains how Raymarine SeaTalk 1 works on the wire and how `espos-seatalk-bridge` solves the main engineering challenges: 9-bit UART framing on ESP32, collision detection, polite bus sharing with legacy instruments, loop prevention, and Signal K data quality.

> **Looking for the list of supported datagrams and Signal K paths?** See [Datagram Reference](datagrams.md).

---

## 1. SeaTalk 1 protocol primer

SeaTalk 1 is Raymarine / Autohelm's legacy single-wire instrument bus (documented in [Thomas Knauf's SeaTalk Technical Reference](http://www.thomasknauf.de/seatalk.htm)):

- **Serial format:** **4800 baud**, 1 start bit, **9 data bits**, 1 stop bit, LSB first (11 bits per character = 2.29 ms).
- **The 9th bit (command bit):** Set to `1` on the **first byte** of every datagram (the command byte) and `0` on all subsequent bytes of that datagram.
- **Datagram framing:**
  - Byte 0 (`cmd`, 9th bit = `1`): identifies the datagram type (e.g., `0x00` depth, `0x10` apparent wind angle).
  - Byte 1 (`attr`, 9th bit = `0`): **low nibble + 3 = total datagram length in bytes** (maximum 18 bytes). The high nibble often carries data or device flags (for example, the ST50 sends lamp level as `30 70 0X`), so only `attr & 0x0F` determines length.
  - Bytes 2..N (`9th bit = 0`): payload bytes.
- **No bus arbiter:** Multiple instruments share one wire. A device listens for a quiet bus before talking, reads back its own transmission (self-echo), and aborts/retries if another talker collides with it.

---

## 2. Software architecture

The SeaTalk stack lives in the standalone ESP-IDF component [`components/espos_seatalk/`](../components/espos_seatalk/) and is split into five clean layers:

```text
+-------------------------------------------------------------------+
|                      Adapters (per product)                       |
|   Signal K adapter (st_sk, espOS)   |   Future: NMEA 0183/$STALK  |
+------------------+------------------+--------------+--------------+
                   |  neutral values (quantity ID + SI units)
+------------------v---------------------------------v--------------+
|  st_codec  : pure datagram <-> value encode/decode (no state)     |
+------------------+------------------------------------------------+
                   |  datagrams (raw bytes + timestamps)
+------------------v------------------------------------------------+
|  st_sched  : per-type modes, TX periods, polite idle wait,        |
|              priorities, collision backoff, stale timeouts        |
|  st_link   : RX framing, resync, echo suppression, quiet gaps     |
+------------------+------------------------------------------------+
                   |  9-bit characters + timestamps (lock-free ring)
+------------------v------------------------------------------------+
|  st_phy    : Hardware UART + IRAM ISR, parity 9th-bit recovery,   |
|              per-byte TX with self-echo collision detection       |
+-------------------------------------------------------------------+
```

Key design principles:
- **Hardware isolation:** Only `st_phy` touches ESP32 registers. Everything above it (`st_link`, `st_codec`, `st_sched`, `st_core`, `st_sk` logic) is compiled and unit-tested natively on the host PC.
- **Protocol-neutral core:** `st_codec` converts datagrams to and from neutral SI values (metres, m/s, radians, Kelvin; degrees for lat/lon) with no dependency on Signal K or espOS. Only `st_sk` depends on espOS.
- **Single bus task:** One FreeRTOS task (`st_core`) runs `st_link` and `st_sched`; the IRAM ISR only moves 9-bit characters and verifies TX echoes.

---

## 3. PHY layer (`st_phy`): 9-bit UART without bit-banging

ESP32 hardware UARTs have no native 9-bit data mode. Instead of error-prone software serial or CPU-blocking bit-banging, `st_phy` uses the **hardware UART's parity bit** — which sits in the exact bit position of SeaTalk's 9th command bit:

- **On TX:** Before each byte, `st_phy` selects EVEN or ODD parity so that the transmitted parity bit equals the desired command bit:
  `odd = (parity8(data) != cmd_bit)`
- **On RX:** `conf0.err_wr_mask = 0` keeps bytes with parity errors in the RX FIFO. The ISR recovers the command bit from the parity-error flag:
  `cmd_bit = expected_parity(data, current_mode) XOR parity_error_flag`
  When idle, the UART stays in EVEN parity; while transmitting, it uses whatever parity was set for the current TX byte so echoes decode identically.

### IRAM ISR and ambiguity handling

- The RX FIFO full threshold is set to **1**, so the IRAM ISR (`ESP_INTR_FLAG_IRAM`) fires for every single byte without flash calls.
- Because the hardware FIFO does not tag each byte with its own error flag, if more than one byte is ever queued when a parity flag is set, those bytes are flagged `AMBIGUOUS` and `st_link` discards the entire datagram so corrupted values never reach Signal K.
- **Bench measurements:** Under heavy Wi-Fi and flash stress, `st_phy` achieved **0 errors and 0 ambiguous bytes in > 300,000 bytes** (max 1 byte per ISR, worst-case echo latency 155 µs vs. 2.29 ms character time).

### ISR-driven TX and why bit-banging was rejected

When `st_sched` initiates a transmit, the ISR sends byte 0, checks the RX echo against the sent byte (data + 9th bit + no framing/ambiguity error), and on `TX_DONE` either:
- advances to the next byte (setting its parity first, with `tx_idle_num = 0`), or
- aborts immediately on an echo mismatch (**collision**) or missing echo (**no-echo fault**, e.g. no 12 V supply).

*Why not bit-bang for bit-level CAN-style arbitration?* Bench testing against a real Raymarine ST50 Multi showed bit-banging had **no arbitration advantage** — SeaTalk devices do not synchronize on the same bit edge, so colliding talkers both see a bad bit and both abort anyway. Hardware UART achieves the same collision recovery without disabling interrupts or burning CPU cycles.

---

## 4. Link layer (`st_link`)

- **Framing & resync:** Any byte with the command bit set starts a new datagram; length is `(byte[1] & 0x0F) + 3`. A new command byte mid-datagram counts the previous frame as **incomplete** and starts fresh (which is how another device's abort-and-retry appears). Data bytes outside a datagram are dropped as **orphans**. Any datagram containing an `AMBIGUOUS` or `FRAME_ERR` byte is dropped as **flagged**.
- **Echo suppression:** Bytes tagged `ECHO` by `st_phy` are discarded before parsing — this is **loop-prevention layer 1**.
- **Quiet-gap timestamps:** Every received datagram records `idle-before` (time since the previous byte ended on the bus), which makes it possible to measure how long real boat instruments wait before transmitting.

---

## 5. Polite bus access & scheduler (`st_sched`)

Bench measurements with a Raymarine ST50 Multi revealed why naive SeaTalk transmitters break existing instruments:

| Bridge quiet wait before sending | Measured result with ST50 Multi |
|---|---|
| ST50's own wait | **25.7–26.0 ms** of quiet bus, every time |
| ~20 ms (15 ms gap) | ST50 **starved** (never gets to talk) |
| ~25 ms (20 ms gap) | **Livelock** (80–124 collisions in 20–30 s; 0 ST50 datagrams get through — occurred with both UART and bit-bang) |
| **30 ms + 0–4 ms jitter (polite)** | ST50 talks freely (74 datagrams / 30 s), only 4 collisions, **0 dropped** |

Based on this, `st_sched` enforces:

1. **Polite idle wait:** Wait at least `idle_us` (default **30 ms**) plus random jitter `0..jitter_us` (default **0–4 ms**) of completely quiet bus before every transmission. Native Raymarine instruments always go first, and the jitter prevents fixed-period lockstep livelocks.
2. **Collision backoff:** On collision, back off randomly for **2–15 ms**, wait a full polite idle window again, and retry up to **5 times** before dropping and counting it.
3. **Fault pause:** On `no_echo` or `bus_held_low` (> 10 s), stop retrying and pause TX until cleared.
4. **Bus capacity budget:** With a 30 ms idle wait, theoretical max throughput is ~20 datagrams/s (~24% bus load). Default periodic rates add up to **~9.4 datagrams/s**, leaving plenty of headroom for native instruments.
5. **Priorities:** `HIGH` (one-off commands such as future `0x86` autopilot keys), `NORMAL` (navigation/instrument data), `LOW` (slow values like water temp and log).

---

## 6. Three-layer loop prevention

Bridging a shared bus bidirectionally to Signal K can easily cause feedback loops. `espos-seatalk-bridge` prevents loops at three independent layers:

1. **PHY / Link echo filter:** Bytes transmitted by the bridge are flagged `ECHO` in the ISR and stripped by `st_link`, so the bridge never parses or publishes its own SeaTalk transmissions.
2. **Native-instrument deferral (`auto` mode):** In the default `auto` mode, whenever another SeaTalk device sends a datagram type, the bridge holds back its own TX slot for that type for **10 seconds** (`native_hold_ms`). If the native instrument goes offline, the bridge automatically takes over after 10 s.
3. **Signal K `$source` filter:** Every value published by the bridge to Signal K carries its own source label (`espos.<hostname>`). On incoming Signal K subscriptions, updates carrying our own `$source` are ignored so SeaTalk data never bounces back onto SeaTalk.

---

## 7. Signal K adapter (`st_sk`) data quality rules

### Stale-value detection without a wall clock

SeaTalk displays should blank rather than freeze on an old number when a sensor drops out. Even without NTP or a synced wall clock, `st_sk` tracks whether incoming Signal K timestamps keep pace with the ESP32's monotonic clock:
- Frozen, repeated, or recomputed stale timestamps stop being accepted after `stale_ms` (default 5 s; 10 min for magnetic variation) and are counted as `sk_stale`.
- Up to four concurrent Signal K sources are tracked per path; updates without a readable timestamp are accepted.
- In addition, `st_sched` checks each slot's age before every transmission and stops sending once a value exceeds `stale_ms`.

### Magnetic fallback (`mag_fallback`)

SeaTalk heading (`89`/`9C`) and COG (`53`) are magnetic. When `mag_fallback` is enabled and the direct magnetic Signal K path is missing or stale, the bridge computes:

$$\text{magnetic} = \text{true} - \text{variation}$$

- Variation from Signal K (`navigation.magneticVariation`) wins while known and ≤ 10 minutes old.
- Otherwise, variation received from another instrument on the SeaTalk bus (`99`) is used (if its mode forwards to Signal K and it is ≤ 10 minutes old).
- A Signal K `null` clears the Signal K variation immediately.

### Paired datagrams (position & UTC date/time)

Because SeaTalk splits position (`50` lat + `51` lon) and datetime (`54` time + `56` date) across separate datagrams, `st_sk` pairs them with strict age limits so old halves are never mixed with new ones:
- **Position (`navigation.position`):** Published when `50` or `51` arrives and the other half is ≤ 2 s old. Filtered `50`/`51` always takes priority over raw `58` (which is only published if no filtered pair was published in the last 5 s).
- **UTC Date/Time (`navigation.datetime`):** Published when time (`54`) arrives and the current date (`56`) was received ≤ 60 s ago. Handles midnight rollovers safely — a next-day date arriving early in the afternoon/evening is held until time wraps past midnight, and late frames from the previous day are ignored.
