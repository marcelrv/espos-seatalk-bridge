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
6. **Text values:** Besides one numeric slot per quantity, the scheduler keeps a small text store (`ST_SCHED_TEXT_SLOTS` = 1 slot of `ST_SCHED_TEXT_MAX` = 16 bytes) for the waypoint name of `82`, with the same `stale_ms` rule. A longer text keeps its last 16 bytes, never half a UTF-8 character. The encoder reads numbers through `st_value_get_fn` and texts through `st_text_get_fn` (`st_codec_encode_ex()`).
7. **Lead datagrams:** A datagram may name a lead (`st_codec_lead`: `82` has `85`). It is only sent while the lead could be encoded (for `85`: a fresh cross-track error), and after its text changes it waits until the lead has been sent once, if the lead can be sent at all. A name change does not make `85` due by itself: when the scheduler next selects a sendable `82` with changed text (at the `82`'s own due time; a name that arrives just after an `82` waits up to `p_82`), it pulls the `85` forward once (made due at once, restarting its period), and the `82` follows after a successful `85`; a collided `85` is retried first. If that attempt fails, the `82` waits for the `85`'s next regular send. An `85` encoded before a further name change does not release the newer name (`st_core` sends outside its lock). If the `85` is not sent at all (period `0`, mode, native sender), the `82` goes on its own.
8. **Check before the PHY:** `st_core` encodes a datagram before its quiet-bus wait, which can take long on a busy bus. An `82` or `85` is therefore checked again just before it goes to the PHY (`st_sched_recheck`, under the lock): it is re-encoded from the values held now, or dropped back to the scheduler without counting or releasing anything when it can no longer be sent (course cleared or stale) or when the name it carries changed meanwhile (that name needs its own `85` first).

---

## 6. Three-layer loop prevention

Bridging a shared bus bidirectionally to Signal K can easily cause feedback loops. `espos-seatalk-bridge` prevents loops at three independent layers:

1. **PHY / Link echo filter:** Bytes transmitted by the bridge are flagged `ECHO` in the ISR and stripped by `st_link`, so the bridge never parses or publishes its own SeaTalk transmissions.
2. **Native-instrument deferral (`auto` mode):** In the default `auto` mode, whenever another SeaTalk device sends a datagram type, the bridge holds back its own TX slot for that type for **10 seconds** (`native_hold_ms`). If the native instrument goes offline, the bridge automatically takes over after 10 s.
3. **Signal K `$source` filter:** Every value published by the bridge to Signal K carries its own source label (`espos.<hostname>`). On incoming Signal K subscriptions, updates carrying our own `$source` are ignored so SeaTalk data never bounces back onto SeaTalk.

---

## 7. Signal K adapter (`st_sk`) data quality rules

### Source filters (`src_*`)

A source filter takes one Signal K input from a single `$source`: when set, only updates whose `$source` is exactly this label are used, the others count as `filtered` (`sk_filtered`). Empty (the default) accepts any source except the bridge itself. The filter belongs to a Signal K input, not to one datagram, and is checked before the value is parsed and before the age check:

| Key | Signal K paths | Feeds |
|---|---|---|
| `src_depth`, `src_awa`, `src_aws`, `src_stw`, `src_trip`, `src_log`, `src_wtemp`, `src_sog`, `src_rudder` | The path of that value | Its datagrams |
| `src_hdg`, `src_cog` | The magnetic path, and the true path of the [magnetic fallback](#magnetic-fallback-mag_fallback) | Heading (`89`, `9C`), COG (`53`) |
| `src_position` | `navigation.position` | `50`, `51` (one value, both halves) |
| `src_datetime` | `navigation.datetime` | `54`, `56` (one value, both halves) |
| `src_variation` | `navigation.magneticVariation` | `99` and the magnetic fallback (a filtered `null` does not clear it) |
| `src_course` | All 16 paths of the three [course families](#waypoint-navigation-85-82), numbers and names | `85`, `82` |

- One filter per input, so the two halves of position or of date and time never come from different sources.
- One `src_course` covers all three course families. A filtered update does not count as seen for the family choice and does not touch the waypoint identity, so the filter also picks the family: set it to the plotter and the server's own course API is ignored, or the other way round.
- The variation from the bus (`99` of another device) is not affected: the filters are about Signal K sources.
- **Changing a filter:** updates from the old source are filtered from then on, so they can neither refresh nor clear what they left. Values held only `stale_ms` (position, date and time, the numeric values) simply run out. Those held for minutes are dropped at once, but only when the filter's value actually changes (saving another key keeps them, as Signal K sends them only on a change): a new `src_variation` clears the variation (`99` and the magnetic fallback, otherwise held 10 minutes), a new `src_course` clears the course numbers and the waypoint name (`82`, otherwise held 10 minutes) and forgets the family choice, the waypoint identities and the last name of every family. Either change also forgets the timestamp age state of the paths that filter feeds, so sources of the old filter cannot keep the new one out while they hold all four per-path source slots.

### Stale-value detection without a wall clock

SeaTalk displays should blank rather than freeze on an old number when a sensor drops out. Even without NTP or a synced wall clock, `st_sk` tracks whether incoming Signal K timestamps keep pace with the ESP32's monotonic clock:
- Frozen, repeated, or recomputed stale timestamps stop being accepted after `stale_ms` (default 5 s; 10 min for magnetic variation) and are counted as `sk_stale`.
- The waypoint name paths are exempt from this timestamp check; the name is held for 10 minutes from receipt instead (see [waypoint navigation](#waypoint-navigation-85-82)). The checks on a change of destination still apply to them.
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

### Waypoint navigation (`85`, `82`)

Sent only when `m_85` / `m_82` allow it **and** `p_85` / `p_82` are non-zero (default `0` = off). The bridge subscribes to three Signal K course families:

| Family | Cross-track error, bearing (true, magnetic), distance | Name | Emitted by |
|---|---|---|---|
| Rhumb line | `navigation.courseRhumbline.crossTrackError`, `.nextPoint.bearingTrue`, `.nextPoint.bearingMagnetic`, `.nextPoint.distance` | `.nextPoint.ID`, `.nextPoint.name` | NMEA 0183 RMB/APB/XTE (`ID`), NMEA 2000 129283/129284/129285 (`name`) |
| Great circle | The same under `navigation.courseGreatCircle` | `.nextPoint.name` | NMEA 0183 BWC, NMEA 2000 when the plotter calculates great circle |
| Signal K v2 | `navigation.course.calcValues.crossTrackError`, `.bearingTrue`, `.bearingMagnetic`, `.distance` | `name` member of `navigation.course.nextPoint` | The server's course API |

- **One family at a time, never a mix:** rhumb line is preferred, then great circle, then v2. A family is used unless a preferred one had an update with data in the last `stale_ms`; a `null` or empty name only clears its own field. When the family in use changes, everything the previous one left is cleared first. Held-back updates count as `filtered`. So a plotter's RMB wins over the server's own course calculation.
- **Name as text:** a JSON string (escapes decoded, `\uXXXX` to UTF-8; control characters become spaces, `\u0000` is refused) or a whole number; trailing spaces are dropped and the last 16 bytes kept. A `nextPoint` object with invalid JSON anywhere is refused.
- **Waypoint identity:** each name path keeps the identity of the last destination (a hash of the full name; for a v2 `nextPoint`, of its `href`, name and position). When it changes, the course numbers still held belong to the old waypoint and are cleared, so the order on the bus is `85` with the new numbers, then `82` with the new name. Clearing the numbers and replacing the name is one `st_core` step (`st_core_change_leg`, one lock), so the bus task sees the whole old leg or the whole new one. The first destination, a repeat, or a cleared name clears nothing.
  - Numbers that carry the same update timestamp as the new destination are kept: they came in the same delta, listed before it, and belong to the new leg. The bridge processes a delta's items in the order the server lists them and has no end-of-delta signal, so when a new bearing or distance is listed before the destination, an `85` sent in the short window between the two items can still combine that new number with the previous leg's cross-track error (it corrects itself with the destination item, and the new name is not released by it). A source that lists the destination first has no such window.
  - With two name paths in one family (rhumb line `ID` and `name`), a path that keeps repeating the previous destination after the other one changed is *lagging*: its name is ignored (counted as `stale`) until it catches up, or until the other path has been silent for `stale_ms`.
  - After a change, a course number older than the update that carried the new destination is refused as `stale` for `stale_ms`, so a late distance of the old leg cannot send `85` (and the new name in `82`) early. After that (the sources may use different clocks), and when the change had no readable timestamp, a number must be newer than every number of the family used before the change, for up to 10 minutes. A delayed copy of an earlier destination is ignored the same way, and so is a delayed `null` name: older than the change, it does not clear the new name.
- **Name timing:** the server sends `navigation.course.nextPoint` only when it changes, and on reconnect with the time the course was set. The name paths are therefore **exempt from the timestamp age check** and the name is held for **10 minutes** from receipt (the `82` slot's `stale_ms`). The last name of every family is kept, so switching back to a family within those 10 minutes restores it (as a change: `82` still waits for a fresh `85`).
- **No name without a course:** `82` is only sent while `85` could be encoded (a fresh cross-track error; Knauf: `85` without it causes data errors), whatever the `85` mode or period (counted as a stale skip of `82`).
- **Loop prevention and filters:** the bridge's own `85`/`82`, published on the rhumb line paths, are ignored when they come back. The paths of one family share one age state. One `$source` filter, `src_course`, for all of them (see [source filters](#source-filters-src_)).
- **Budget:** 32 Signal K subscriptions in all, of the 48 espOS allows (`ESPOS_SK_MAX_SUBS`).

### Destination name (`A1`) and arrival notifications (`A2`)

- **Destination name (`A1`):** published to `navigation.courseRhumbline.nextPoint.name` as a JSON string, escaped. The Signal K specification has no path for the name; `nextPoint.name` is the one n2k-signalk uses for PGN 129285, and Signal K's course API calls the field `name` too. The 4-character waypoint ID from `82` stays on `nextPoint.ID` (as Signal K's parser publishes it): the two come from different datagrams and differ in form (`82` strips leading zeros, `A1` does not), so they are kept apart rather than alternating on one path.
  - A single record (`X` = 0) is the name. A first record (`X` = 1) is held; the last record (`X` = 3) is joined to it only when it arrives at most 2000 ms after it **and** both carry the same last four characters (`GG..JJ`). Either way the held record is then dropped, and a single record in between drops it too. So two records of different waypoints are never combined, and a last record without its first publishes nothing.
  - The bridge also reads `nextPoint.name` as an input for [`82`](#waypoint-navigation-85-82); a name it published itself from `A1` is ignored there by the own-`$source` check.
- **Arrival (`A2`):** the two flags become the notifications `notifications.navigation.course.arrivalCircleEntered` and `notifications.navigation.course.perpendicularPassed`, the paths and value shape that signalk-server's course provider uses (and that Freeboard-SK and signalk-to-nmea2000 read). Raised: `{"state":"alert","method":["visual","sound"],"message":"Arrival circle entered: WP12"}`; cleared: `{"state":"normal","method":[],"message":""}` (the course provider clears with `null`; clients take both).
  - Published on change: a raise when a bit gets set (or is set for another waypoint), a clear when it drops. The first `A2` after a start publishes both, so a notification left raised from before a restart is cleared.
  - When no `A2` arrives for 10 s, raised notifications are cleared. This is checked on every received datagram and once a second by the `st_sk` task, so a silent bus (a cable pulled) clears them too, at most about 1 s late; the restate after a reconnect also runs there. The task and the bus task share the state under one mutex, held only for non-blocking publish calls. Knauf does not say how often `A2` is sent; if it is sent only once, the notification lasts 10 s.
  - A raise is published live (`ESPOS_SK_PUB_LIVE`): dropped while the stream is down, never replayed from the offline buffer, so an arrival that has ended cannot look current after a reconnect. When the stream reconnects (`ESPOS_EVENT_SK_STREAM_CONNECTED`) the raised ones are restated within about a second. A clear goes through the offline buffer, so it is never lost.
  - Turning `m_a2` off clears the raised ones at once and empties the state, so nothing is restated after a reconnect while A2 is off. When the setting cannot be read, A2 falls back to off (its default), the other types to auto.
  - **Off by default** (`m_a2` = `off`, unlike the other types): these are the paths signalk-server's course provider writes, so with both running they would collide, and a raised `arrivalCircleEntered` can make a client such as Freeboard-SK advance its route to the next point. Enable it only when no Signal K course provider manages the route, i.e. when the SeaTalk plotter or autopilot does the navigation.
