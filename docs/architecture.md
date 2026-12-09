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
   - **NO-ECHO back-off:** a send without an echo pauses all sending for 5 s; from the fourth NO-ECHO in a row the pause doubles (10, 20, 40 ... s, at most 300 s). Any send whose echo came back (also a collision) ends the streak.
   - **Deaf:** at least 3 NO-ECHO results in a row and no byte received for 30 s: the board can't hear the bus, so it can't see its own collisions either, and stops sending altogether (no retry timer). One valid datagram from another device proves the RX path: the state ends and the next send tests the echo again. Raised as the espOS health condition `seatalkDeaf` (warning, no reboot) and shown as a bus fault on the RGB LED. Found on the bench: a board with a working TX and a dead RX put a damaged datagram on the bus every 5 s.
   - **Receive only** (`seatalk.rx_only`, `st_core_set_rx_only()`): nothing at all is sent (periodic, one-offs, self-test); one-offs are refused at once. `st_core_pause()` (the bench console) stops periodic sending only.
   - `GET /api/v1/seatalk` reports what stops sending as `tx_state` (`rx_only`, `bus_held_low`, `deaf`, `no_echo`, `paused` or `ok`, the first that applies). The decisions (`st_sched_no_echo_pause_ms()`, `st_sched_deaf()`, `st_sched_tx_state()`) are pure functions, host-tested.
4. **Bus capacity budget:** With a 30 ms idle wait, theoretical max throughput is ~20 datagrams/s (~24% bus load). Every type the bridge can send has a non-zero default period; together they add up to **~16.1 datagrams/s** (about 75 bytes/s, ~17% of the wire time) in the worst case, when Signal K supplies every value and no other device sends any of them. In practice it is less: `85`/`82` only go while a course is active, and in `auto` a type that another device sends is held back, so the native sender takes its place rather than adding to it. A periodic datagram that finds the bus busy is dropped for that period, never queued, so a full bus does not build a backlog.
5. **Priorities:** `HIGH` (one-off commands: the `0x86` autopilot keys), `NORMAL` (navigation/instrument data, the one-off lamp level `30`), `LOW` (slow values like water temp and log).
   - **One-off datagrams** (`st_core_send_once()`) are sent politely, before periodic slots of the same or lower priority, with the same retry rules, unless the caller asks for fewer (`st_core_send_once_opts()`: the autopilot keys are never retried after a collision) and, optionally, a callback on `st_task` with the outcome (sent, dropped or expired). The expiry and retry decisions are a pure function, `st_sched_once_step()`, host-tested. A one-off is a command for now, never for later: it expires (`st_core_send_once_ex()`, 2 s by default for `st_core_send_once()`). An item still queued at its expiry (sending blocked by a bus held low or the no-echo pause, or a busy bus) is dropped and counted as `once_expired`, no attempt or collision retry starts after it, and the quiet-bus wait of an attempt ends at the expiry. So nothing is replayed when sending resumes, and nothing is sent late, with one exception: the expiry is checked immediately before the transmission starts, so only a task preemption in the short gap between that check and the PHY write can start a one-off after its expiry.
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

Sent when `m_85` / `m_82` allow it **and** `p_85` / `p_82` are non-zero (default 1000 ms / 5000 ms, so on by default; `0` = off). An autopilot in Track mode steers on the `85` cross-track error: see the [safety note](datagrams.md#waypoint-name-82-and-navigation-85). The bridge subscribes to three Signal K course families:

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
- **Budget:** 33 Signal K subscriptions in all (the last one is `notifications.mob`, see [man overboard](#alarm-and-man-overboard-notifications-00-66-84-68-6e-36)), of the 48 espOS allows (`ESPOS_SK_MAX_SUBS`).

### Destination name (`A1`) and arrival notifications (`A2`)

- **Waypoint position (`9E`):** published to `navigation.courseRhumbline.nextPoint.position` as `{"latitude":…,"longitude":…}` on every `9E` (the datagram carries both halves). **Off by default** (`m_9e`), as `A2`: signalk-server's course provider writes the same path.
- **Destination name (`A1`):** published to `navigation.courseRhumbline.nextPoint.name` as a JSON string, escaped. The Signal K specification has no path for the name; `nextPoint.name` is the one n2k-signalk uses for PGN 129285, and Signal K's course API calls the field `name` too. The 4-character waypoint ID from `82` stays on `nextPoint.ID` (as Signal K's parser publishes it): the two come from different datagrams and differ in form (`82` strips leading zeros, `A1` does not), so they are kept apart rather than alternating on one path.
  - A single record (`X` = 0) is the name. A first record (`X` = 1) is held; the last record (`X` = 3) is joined to it only when it arrives at most 2000 ms after it **and** both carry the same last four characters (`GG..JJ`). Either way the held record is then dropped, and a single record in between drops it too. So two records of different waypoints are never combined, and a last record without its first publishes nothing.
  - The bridge also reads `nextPoint.name` as an input for [`82`](#waypoint-navigation-85-82); a name it published itself from `A1` is ignored there by the own-`$source` check.
- **Arrival (`A2`):** the two flags become the notifications `notifications.navigation.course.arrivalCircleEntered` and `notifications.navigation.course.perpendicularPassed`, the paths and value shape that signalk-server's course provider uses (and that Freeboard-SK and signalk-to-nmea2000 read). Raised: `{"state":"alert","method":["visual","sound"],"message":"Arrival circle entered: WP12"}`; cleared: `{"state":"normal","method":[],"message":""}` (the course provider clears with `null`; clients take both).
  - Published on change: a raise when a bit gets set (or is set for another waypoint), a clear when it drops. The first `A2` after a start publishes both, so a notification left raised from before a restart is cleared.
  - When no `A2` arrives for 10 s, raised notifications are cleared. This is checked on every received datagram and once a second by the `st_sk` task, so a silent bus (a cable pulled) clears them too, at most about 1 s late; the restate after a reconnect also runs there. The task and the bus task share the state under one mutex, held only for non-blocking publish calls. Knauf does not say how often `A2` is sent; if it is sent only once, the notification lasts 10 s.
  - A raise is published live (`ESPOS_SK_PUB_LIVE`): dropped while the stream is down, never replayed from the offline buffer, so an arrival that has ended cannot look current after a reconnect. On each new stream connection the raised ones are restated within about a second: the housekeeping polls espOS's connection counter (`espos_sk_ws_status_t.reconnects`), so this works in every build, with or without `espos_event`. A clear goes through the offline buffer, so it is never lost.
  - Turning `m_a2` off clears the raised ones at once and empties the state, so nothing is restated after a reconnect while A2 is off. When the setting cannot be read, A2 falls back to off (its default), the other types to auto.
  - **Off by default** (`m_a2` = `off`, unlike the other types): these are the paths signalk-server's course provider writes, so with both running they would collide, and a raised `arrivalCircleEntered` can make a client such as Freeboard-SK advance its route to the next point. Enable it only when no Signal K course provider manages the route, i.e. when the SeaTalk plotter or autopilot does the navigation.

### Alarm and man overboard notifications (`00`, `66`, `84`; `68`; `6E`, `36`)

The depth alarms of `00`, the wind alarms of `66`, the course computer failures of `83` and the off course and wind shift alarms of `84` are published as Signal K notifications, and a man overboard (`6E`) raises `notifications.mob` until `36` cancels it. They use the value shape of the specification (`state`, `method`, `message`). Raised: `{"state":"alarm","method":["visual","sound"],"message":"Shallow water"}` (man overboard: `"state":"emergency"`, `"message":"Man overboard"`); cleared: `{"state":"normal","method":[],"message":""}`, as for `A2` and as n2k-signalk clears the SeaTalkNG alarms (the specification also allows `null`; clients take both).

- **Paths.** The specification defines only one of these: the well-known `notifications.mob`. For the rest:
  - The instrument alarms use the names n2k-signalk gives the same Raymarine alarms when they arrive from SeaTalkNG (PGN 65288, `notifications.<group>.<alarm ID without spaces>`): `notifications.instrument.ShallowDepth`, `.DeepDepth`, `.AWALow`, `.AWAHigh`, `.AWSLow`, `.AWSHigh`, `.TWALow`, `.TWAHigh`, `.TWSLow`, `.TWSHigh`. So a client that handles a SeaTalkNG system handles these too. SeaTalkNG has `ShallowAnchor` and `DeepAnchor`; `00` has one anchor bit, so it is `notifications.instrument.Anchor` (message "Anchor alarm (depth)").
  - Not the value paths with zones (`notifications.environment.depth.belowTransducer`, `notifications.environment.wind.speedApparent`, ...): signalk-server raises and clears those itself from the zones in the metadata, and would fight with the bridge. One path per alarm also lets shallow and deep (or low and high) be raised and cleared independently.
  - Not `notifications.navigation.anchor`: that is the anchor alarm plugin's position-based alarm, a different condition.
  - Off course and wind shift (`84`) use signalk-server's normalised autopilot alarm paths `notifications.steering.autopilot.heading` and `notifications.steering.autopilot.wind`, which autopilot clients watch. An autopilot provider plugin for the same pilot writes the same paths. Signal K holds one value per path, so the bridge clears only what it raised (below): it never ends an off course or wind shift alarm the provider raised on its own. When both raised the same condition, the bridge's clear (the pilot's `84` bit dropped, or `84` stopped for 10 s) ends it for both, which is the same condition ending.
- **Course computer (`83`)** uses n2k-signalk's names for the same Raymarine pilot alarms from SeaTalkNG (group `Autopilot`): `notifications.autopilot.PilotAutoRelease` (message "Course computer failure: auto release error") and `notifications.autopilot.PilotDriveStopped` ("Course computer failure: drive stopped"); `83` with `XX` = `0` clears both. With `track_confirm` on (off by default), a turn onto the track that waits for confirmation (`XX & 2`) raises `notifications.autopilot.PilotWayPointAdvancePort` or `.PilotWayPointAdvanceStbd` (`XX & 4`), state `alert` as n2k-signalk gives SeaTalkNG's waypoint advance, message "Autopilot: press TRACK to confirm the turn to port". The autopilot stops sending `83` once the turn is confirmed (bus capture), so these clear when the bit drops or after 5 s without `83`. Turning `track_confirm` or `m_83` off clears them.
- **Published on change.** `00` and `84` repeat (about once a second): a raise when a bit gets set, a clear when it drops, nothing for repeats. `66` the same, but its end (`XY` = `00`) is sent once.
- **Only what the bridge raised is cleared.** A clear (a bit dropped, a timeout, a type turned off) is published only for an alarm whose raise espos_sk accepted in this run while the stream was up; a raise that never got out is dropped without a clear. So the bridge does not end another source's alarm on the same path (an autopilot provider on the `84` paths, or n2k-signalk on the instrument paths when a SeaTalkNG instrument reports the same alarm), and the first datagram after a start clears nothing. The cost: a notification the bridge raised before a restart, ended while it was down, stays raised in Signal K until it is cleared there or the bridge raises and clears that alarm again. Man overboard has its own, stricter rule (below).
- **Timeouts.** When no `00` (or `84`) arrives for 10 s, its raised alarms are cleared; for `66` and `83` the hold is 30 s, because how often they repeat is unknown (Knauf: auto release once a second; drive stopped not said): if one is sent only once, the alarm lasts 30 s, and a missed end (`66` `XY` = `00`, `83` `XX` = `0`) still clears. Checked on every received datagram and once a second by the `st_sk` task, as for `A2`, so a silent bus (a cable pulled) clears them too. Only datagrams whose mode forwards to Signal K count.
- **Turning a type off** (its mode `off` or `to_bus`) clears its raised alarms at once and empties their state, as `m_a2` does for the arrival notifications: `m_00` the depth alarms, `m_66` the wind alarms, `m_84` off course and wind shift, `m_83` the course computer failures, `m_6e` man overboard (the only way the bridge clears one without a `36`; held and sent as for a `36`). Nothing of a type that is off is restated after a reconnect, and a datagram still in flight when it was turned off is dropped. `m_68` and `m_36` gate nothing: with them off, acknowledgements or the cancel just do not arrive. Like `A2`, the gate opens before the new mode reaches `st_core` and closes after it, so no datagram forwarded right after turning a type on is lost, and none is forwarded after its state was cleared.
- **Acknowledgement (`68`)** does not end the condition, so it clears nothing. A raised alarm of that type is republished as still raised, with `"method":["visual"]` (no sound), as n2k-signalk does for a SeaTalkNG alarm that is "met and silenced". An acknowledgement for an alarm that is not raised, a repeated one, or one for a type the bridge does not know does nothing. When the alarm clears and is raised again, it sounds again. `84`'s and `83`'s alarms and man overboard have no acknowledgement code.
- **Man overboard.** `6E` raises `notifications.mob` once (repeats publish nothing); only `36 00 01` clears it.
  - **No timeout:** a man overboard is never cleared because `6E` stopped. A missed cancel (a stuck alarm someone clears by hand) is better than a lost man overboard.
  - **The bus is the source of truth.** The bridge's man overboard stays raised, and is restated after a reconnect, until a `36` from the bus cancels it or `m_6e` is turned off. Clearing `notifications.mob` in Signal K while the instrument's man overboard is active stays cleared until the stream reconnects, which restates it (a repeated `6E` does not: it is already raised, and repeats publish nothing). End it by cancelling the man overboard on the instrument (`36`).
  - **Someone else's man overboard:** the bridge subscribes to `notifications.mob` only to know who wrote it last, in the order the stream delivers. Our raise, once espos_sk accepts it, and our own updates coming back make the path ours; any update from another source (a phone app raising its own man overboard, or a clear in Signal K), whatever its value, makes it theirs. Each observation belongs to the connection it came on (espOS counts the connections; the housekeeping polls that count in every build, with or without `espos_event`): after a reconnect the owner is unknown until a value of the new connection (the server sends the value it holds when the stream subscribes again), and such a value counts even when it arrives before the housekeeping notices the reconnect. When the `36` arrives (or `m_6e` is turned off) while the path is someone else's, the bridge drops its own man overboard and publishes no clear, so it does not end a man overboard another source raised after it. No source filter or age check applies to this subscription.
  - **The cancel is held, and never buffered.** Otherwise the bridge drops its man overboard at once (it is not restated) and holds the clear for 2 s, so `notifications.mob` updates in flight arrive first. Then:
    - the path is ours and the stream is up: the clear is published live, and retried at most once a second (however often datagrams arrive) until espos_sk accepts it;
    - another source wrote the path meanwhile, or our own clear is already there: dropped, nothing is published;
    - a reconnect during the hold does not shorten it: the clear needs both the end of the hold and the new connection's value;
    - the owner is unknown (after a reconnect, or our raise was never accepted), or the stream is down: it waits for the first value of the (new) connection, however long the stream is down. A clear about to be sent when a reconnect is noticed waits the same way; it is never sent on an owner seen on an older connection. The connection counter is polled right before each send decision; a reconnect between that decision and the send itself (a few instructions, espos_sk cannot bind a publish to a connection) is part of the residual race below. Our raise there: published live. Our clear or another source's value: dropped. Once the stream is up and no value comes within 10 s, it is dropped too: the path was never set, the server lost it, or it does not send our own updates back; the deadline keeps it from acting on a much later, unrelated update.
    - It is never sent through the offline buffer: while the stream is down the bridge cannot see what other sources write, and a replayed `normal` would end a man overboard a phone app raised meanwhile. A new man overboard from the bus ends a held clear: a received datagram is applied before the held clear is checked, so a `6E` that arrives when the hold has run out still ends it. Likewise a `36` in the datagram that first notices a reconnect is applied before the restate and the retries, so the ended man overboard is not restated.
  - **Residual race:** Signal K holds one value per path, and the bridge cannot read and write it in one step. A man overboard another source raises just as the bridge sends its clear (after the hold, before its update reaches the bridge) can still be overwritten. The hold narrows this to a very small window; it is not closed.
  - **No replay:** the raise is live, like all raises here, so a man overboard that ended while the stream was down is not replayed. One still raised is restated when the stream reconnects.
  - **After a restart** the bridge does not know about an earlier man overboard. It does not clear `notifications.mob` at start (another source, such as a phone app, may have raised it), and a `36` then clears nothing either: the bridge only clears a man overboard it raised in this run, and only while it wrote `notifications.mob` last (see above). A cancel on the bus still clears the shared path when another source raised a man overboard there before the bridge did and nobody wrote it since, since Signal K holds one value per path. The cost: a man overboard the bridge raised before a restart, cancelled after it, stays raised in Signal K until it is cleared there (or a new `6E`/`36` pair passes).
  - Keep `m_36` on whenever `m_6e` is: with `36` off a man overboard is never cleared from the bus (only by turning `m_6e` off).
- Raises are published live (`ESPOS_SK_PUB_LIVE`) and restated on each new connection (polled, as for `A2`, in every build; one already accepted on that connection, such as a raise in the datagram that noticed it, is not published twice), clears go through the offline buffer, exactly as for `A2`; except the man overboard clear, which is held and live only (see above). A raise is not tried while the stream is down (espos_sk would drop it): it counts as rejected. A raise or clear espos_sk rejects is retried until it is accepted or the alarm changes state again, at most once a second, the first a second after the housekeeping finds it, however often datagrams arrive; a new change is published at once. A rejected man overboard raise is not sent while another source's active man overboard is on the path, but stays pending: once that source clears it (or after a reconnect, when the owner is unknown) ours is retried, since the bus still has one. It is dropped only when our man overboard ends (`36`, `m_6e` off). The reconnect restate follows the same rule: when the new connection already showed another source's active man overboard, ours is not restated over it but kept pending the same way.
- **On by default** (`m_36`, `m_66`, `m_68`, `m_6e`, `m_83` = `auto`; the `00` and `84` alarms follow `m_00` and `m_84`). Unlike `A2`'s paths, these collide with no Signal K plugin that manages them (except an autopilot provider, see above, which reports the same condition), and raising them only alerts people; nothing advances a route. A man overboard on the bus must reach Signal K without configuration.

### Lamp level (`30`)

- **Receiving:** a `30` forwarded per `m_30` (`to_sk`, `both` or `auto`; `off` and `to_bus` publish nothing) is published on `environment.seatalk.lampLevel` as a number 0..3. The specification has no path for an instrument lamp level, so it is bridge-specific, under `environment.seatalk`. The bridge's own `30` never comes back this way (`st_link` drops its echo).
- **Sending, off by default:** with the bool `lamp_put` on, an espOS inbound PUT handler is registered on that path (unregistered again when it is turned off, so a PUT is then answered 405). The handler runs on the Signal K stream task and does not block: it accepts only a JSON number that is a whole number 0..3 (`st_sk_parse_lamp_level()`), builds `30 00 0Y` and queues it **once** with `st_core_send_once()` at `NORMAL` priority; the periodic scheduler is not involved. `m_30` is not a send switch: sending is `lamp_put` alone.
  - **Answers** (espos_sk turns the return code into the reply): 200 when queued, 400 for a bad value (`null`, a fraction, out of range, a string), 502 when the core is not running, sending is stopped right now (bus held low, no-echo pause) or the queue is full. 200 means queued, not sent: the handler has no request ID, so it cannot answer later from the transmission result; the outcome shows in the `once_sent`, `once_dropped` and `once_expired` counters. After a 200 the requested level is published on the path.
  - **Expiry:** the one-off expires after 2 s (see [one-off datagrams](#5-polite-bus-access--scheduler-st_sched)), so a lamp command is never sent more than 2 s after the PUT. The expiry is the only limit: a Signal K reconnect within those 2 s does not cancel it. A collision retry within the expiry is harmless: the level is absolute, so the same command twice sets the same level.
- **Routing:** signalk-server sends a PUT to a device only for a path it has seen that device publish on the current connection. So while `lamp_put` is on, the bridge publishes the path once per connection (on each (re)connect and when the setting is turned on): the last level seen on the bus or sent, or `null` while it is unknown. A new connection is noticed by the same notification housekeeping that restates the arrival and alarm notifications (it polls espOS's connection counter, `espos_sk_ws_status_t.reconnects`, on every received datagram and once a second, so in every build, with or without `espos_event`); the announcement follows within about a second. It is live (`ESPOS_SK_PUB_LIVE`), never replayed from the offline buffer; a rejected one is retried at most once a second. Whether signalk-server takes a `null` as enough to route the PUT is a bench check; once an instrument sends a `30` or a PUT succeeded, a number is announced.
- **Threading:** the path is published from three tasks (the bus task for a level from the bus, the stream task for a PUT, the housekeeping on the bus task or the `st_sk` task for the announcement), all under the notification mutex, so the level is published in the order it changed: an announcement never publishes an older level after a newer one.
- **Bench test:** `PUT` `{"value": 3}` as in [getting started](getting-started.md#lamp-level-from-signal-k), then check the backlights, the `once_*` counters (`GET /api/v1/seatalk`, bench console `t`), and whether an instrument answers with a `30` of its own.

### Autopilot keys (`86`)

Signal K PUTs that send one autopilot key ([key table](datagrams.md#autopilot-keys-86)). **These commands steer the boat**, so the rules are stricter than for the lamp level.

- **Off by default:** with the bool `ap_put` off no handler is registered on the three paths, so the bridge answers 405 and no new key can reach the bus (a key queued before it was turned off can still go out within its second). A PUT that espOS had already handed to the handler when it was turned off is answered 502 (`ESP_ERR_NOT_SUPPORTED`; the gate is closed under the lock before the handlers go) and queues nothing. Turned on, `st_sk` registers PUT handlers on `steering.autopilot.state`, `steering.autopilot.actions.adjustHeading` and `steering.autopilot.actions.tack`, the paths of the `signalk-autopilot` plugin (v1), so its clients work as they are. All three or none: if one cannot be registered, the others are taken back.
- **Accepted values only:** the state strings `"auto"`, `"standby"`, `"wind"`, `"route"` (Track); the numbers `-10`, `-1`, `1`, `10`; `"port"`, `"starboard"`. Everything else is answered 400 (`st_sk_parse_ap_*_key()`, host-tested). There is no PUT for an absolute target heading: it would take a series of keys.
- **One key, once:** the handler (Signal K stream task, never blocks) queues `86 11 YY yy` with `st_core_send_once_opts()` at `HIGH` priority, with an expiry of 1 s (`ST_SK_AP_MAX_AGE_MS`) and **no collision retry**. A pilot that already took a key that collided late would act on it twice (two `+10` = 20°); a dropped key is safer. A collided or dropped key may still have reached the pilot, so the next ±1/±10 is only checked from a status received 3 s after it (the same after a key received from another device, a remote or a pilot head; such a key, or one of ours that collided or had no echo, also ends a check still waiting as `unchecked`, since the next status can show either key), and the user should look at the pilot's state before sending another key. A key that cannot go out within 1 s is dropped (`expired`), not sent late (the expiry is checked right before the transmission starts; only a preemption between that check and the PHY write could start it later), and never after a restart (the queue is RAM only). A Signal K reconnect does not cancel it: a key queued just before the connection dropped can still go out within its second.
- **One key at a time:** until the previous key's outcome callback (which every queued key gets), a new PUT is refused (502 `ESP_ERR_NOT_FINISHED`): keys never pile up in the queue, and a new key never overtakes one that is still pending. Not just until its expiry: a stalled core task could still start the old key a little after that. After 10 s without a callback the gate opens anyway, as a guard against a lost callback; only a core task stalled that long right before its send could then still put the old key on the bus ahead of the new one. A bus that is stopped (held low, no-echo pause) or a full queue is answered 502 at once.
- **Answer:** 200 means queued, as for the lamp. espOS does not give a handler the PUT's request id, so the answer cannot wait for the pilot (`ESPOS_SK_PUT_PENDING` needs it; requested from espOS). Instead the outcome is checked afterwards and shown in `/api/v1/seatalk` (`ap`) and the log: once the key is on the bus, the next autopilot status (`84` or `95`, any `m_84`) within 3 s must show it (`st_sk_ap_check_*()`, host-tested): the mode for Auto/Standby/Wind/Track, the target heading moved by exactly the step for ±1/±10 in auto mode. `confirmed`, `not_taken` (statuses came, none matched), `no_status` (none came: no pilot?) or `unchecked` (tack, or an adjustment outside auto mode, cannot be seen in the status). A key sent while the previous one still waits for its status ends that check without a verdict (`superseded`); whether that one moved the pilot is then open, so a ±1/±10 after it is checked only from a status received 3 s after it. Only a status that started after the key went out counts as its reply: its time is the receive timestamp of its first byte, so one that waited in the receive buffer during the send does not. The key's time is the start of its send (passed to the outcome callback), and its starting point is the last status received before that (`st_sk_ap_pick_baseline()`); a reply that came in before the callback ran is judged right away. While a key is queued, the statuses that arrive are kept (the last 8) and judged in its outcome callback: the ones from before its send against the previous key's check, the later ones against its own, each at its arrival time. A ±1/±10 is only checked from a status that already shows the previous key (it was confirmed) or one received at least 3 s after it (`st_sk_ap_baseline_ok()`); otherwise a second `+10` would be measured from the first one's old target and "confirmed" by the first one's result, so it is `unchecked`.
- **Authorisation** is the Signal K server's: it routes a PUT only for a user with write permission. The bridge cannot check who sent it.
- **Routing:** as for the lamp level, while `ap_put` is on the bridge announces the three paths once per connection, live: `steering.autopilot.state` with the last mode seen in an `84`/`95` (`null` while none was seen), the two action paths with `null`. With a pilot on the bus the state is published from its `84` anyway. A server with the `signalk-autopilot` plugin (seen on the bench with a `raymarineN2K` provider) answers a PUT without a source itself, so the bridge only gets PUTs that name its source (its device name, `<hostname>.XX`); with another bridge on the same paths the client must name a source too. Don't let two senders drive one pilot.
- **Turning it off** unregisters the handlers at once; a key queued in the second before that can still go out.
- **Threading:** the key state (in flight, the last status, the check, the counters) is guarded by the notification mutex: the PUT handler (stream task) queues under it, so the outcome callback (`st_task`) waits until the key is marked in flight; the status and the timeout run on `st_task` and in the housekeeping.
- **Bench test (2026-12-08, the sending bridge on signalk-server 2.38 with the `signalk-autopilot` plugin, no autopilot on the bus):** PUTs naming the bridge's source: `adjustHeading` 1, 10, −1, −10, `state` standby, auto, wind, route, `tack` port, starboard each answered 200 and gave exactly one `86` with a matching echo (13 PUTs, 13 sent, no collision, nothing dropped or expired); `2` and `"Auto"` 400 and nothing sent; three simultaneous PUTs 200, 200 and 502 `ESP_ERR_NOT_FINISHED`; with `ap_put` off 405; without a source the plugin answered. With no `84` on the bus the results were `unchecked` and `no_status`, as expected; the check against a real pilot's status is still to be seen. The receiving board dropped off the network, so the count on the bus side rests on the sender's echo.

---

## 8. Bus capture (`st_cap`)

The web UI can record the bus for a bug report ([getting started](getting-started.md#recording-bus-traffic-for-a-bug-report), [API](development.md#apiv1seatalkcapture)). Recording must never disturb the bus task, so it only copies:

- **Recording points:** an `st_core_add_rx()` listener (RX datagrams, and the `FLAGGED` and `INCOMPLETE` link events with the bytes that arrived) and a TX tap (`st_core_set_tx_tap()`), called on `st_task` after each send that put bytes on the bus: sent, collided or no echo, with the bytes up to the failing one. Both return at once when nothing records.
- **Buffer:** `st_cap` (pure C, host-tested) stores records as kind, length, ms since the start and the bytes, about 12 bytes for a datagram, in memory the caller gives it: *keep first* refuses what does not fit, *keep latest* drops the oldest whole records. No text, no allocation and no flash access on `st_task`; the time is the receive timestamp of the first byte (TX: the start of the send).
- **Memory:** allocated on the first Start, reused by the next ones (a failed allocation never throws away the previous recording) and freed on Clear: 256 KB of PSRAM when the board has it, otherwise up to 24 KB of internal RAM, and only as much as keeps espOS's `lowMemory` warning levels (whole heap and internal RAM) plus 8 KB free. Nothing in flash: no wear, lost on a restart.
- **Download:** formatted line by line while it streams (`st_cap_format()`), so the text never has to fit in RAM; the note of each datagram (its type and decoded values in instrument units) is decoded then, not while recording. Allowed only while not recording, and Start and Clear are refused while it runs, so it reads the buffer without the lock.
- **Format:** one line per record, `st_cap_parse()` reads it back; `test_st_cap` replays the files in `test/host/captures/` through `st_link` and `st_codec`. A `$STALK` export of the same records belongs to the NMEA 0183 layer ([#70](https://github.com/marcelrv/espos-seatalk-bridge/issues/70)).
