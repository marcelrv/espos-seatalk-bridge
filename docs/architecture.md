# Architecture & Protocol

How SeaTalk 1 works on the wire, and how the bridge sends on it without disturbing other instruments.

> For the supported datagrams and their Signal K paths, see the [Datagram Reference](datagrams.md).

---

## 1. SeaTalk 1 protocol primer

SeaTalk 1 is Raymarine's older single-wire instrument bus. The reference is [Thomas Knauf's SeaTalk Technical Reference](http://www.thomasknauf.de/seatalk.htm).

- **Serial format:** 4800 baud, 1 start bit, **9 data bits**, 1 stop bit, LSB first. One character takes 2.29 ms.
- **The 9th bit (command bit)** is `1` on the first byte of a datagram and `0` on all other bytes.
- **Framing:**
  - Byte 0 is the command: the datagram type (for example `00` depth).
  - Byte 1: the low nibble + 3 is the datagram length (at most 18 bytes). The high nibble can carry data (the ST50 sends `30 70 0X`), so only `attr & 0x0F` sets the length.
  - The other bytes are the payload.
- **No bus master:** all devices share one wire. A device waits for a quiet bus, reads back its own bytes, and stops and retries when another device talks at the same time.

---

## 2. Software architecture

The SeaTalk code is the ESP-IDF component [`components/espos_seatalk/`](../components/espos_seatalk/), in five layers:

```text
+-------------------------------------------------------------------+
|                      Adapters (per product)                       |
|   Signal K adapter (st_sk, espOS)   |   Future: NMEA 0183/$STALK  |
+------------------+------------------+--------------+--------------+
                   |  neutral values (quantity ID + SI units)
+------------------v---------------------------------v--------------+
|  st_codec  : datagram <-> value encode/decode (no state)          |
+------------------+------------------------------------------------+
                   |  datagrams (raw bytes + timestamps)
+------------------v------------------------------------------------+
|  st_sched  : modes, send periods, polite wait, collision backoff, |
|              stale timeouts                                       |
|  st_link   : framing, resync, echo removal, quiet gaps            |
+------------------+------------------------------------------------+
                   |  9-bit characters + timestamps
+------------------v------------------------------------------------+
|  st_phy    : hardware UART + interrupt, 9th bit from parity,      |
|              self-echo collision detection                        |
+-------------------------------------------------------------------+
```

- **Only `st_phy` touches hardware.** Everything above it runs and is unit-tested on a PC.
- **`st_codec` knows nothing about Signal K.** It works in SI units. Only `st_sk` depends on espOS.
- **One bus task** (`st_core`) runs the link and the scheduler. The interrupt only moves characters and checks echoes.

---

## 3. 9-bit UART without bit-banging (`st_phy`)

The ESP32 UART has no 9-bit mode, but its **parity bit** sits exactly where SeaTalk's 9th bit is.

- **Sending:** before each byte, pick even or odd parity so that the parity bit equals the wanted command bit.
- **Receiving:** bytes with a parity error are kept. The command bit follows from the parity mode and the parity error flag.
- The interrupt runs from IRAM for every byte. If more than one byte waits when a parity error shows, it can't tell which byte had it. Those bytes are marked *ambiguous* and the link layer drops the datagram.
- **Bench result:** 0 errors and 0 ambiguous bytes in more than 300,000 bytes under heavy Wi-Fi and flash load. Worst-case echo delay was 155 µs, against 2.29 ms per character.

**Sending and collisions:** the interrupt sends one byte, then checks its echo. A wrong echo is a **collision**: stop at once. No echo at all is a **no-echo fault** (for example, no 12 V on the bus).

**Why not bit-banging?** Tests with a Raymarine ST50 showed it gives no advantage. SeaTalk devices don't start on the same bit edge, so both talkers see the collision and both stop anyway. The UART does the same without blocking interrupts.

---

## 4. Link layer (`st_link`)

- **Framing:** a byte with the command bit starts a datagram. A new command byte in the middle of one ends the old one as *incomplete* (this is how another device's retry looks). Data bytes outside a datagram are *orphans*. A datagram with an ambiguous or broken byte is dropped.
- **Echo removal:** the bridge's own bytes are dropped here. This is loop prevention layer 1.
- **Quiet gaps:** each datagram records how long the bus was quiet before it. That is how the timing of real instruments was measured.

---

## 5. Polite bus access (`st_sched`)

Bench tests with an ST50 showed why a careless sender breaks other instruments:

| Bridge waits for quiet bus | Result with ST50 |
|---|---|
| ST50's own wait | 25.7–26.0 ms, every time |
| ~20 ms | ST50 never gets to talk |
| ~25 ms | Livelock: 80–124 collisions in 20–30 s, no ST50 datagram gets through |
| **30 ms + 0–4 ms random** | ST50 talks freely: 74 datagrams in 30 s, 4 collisions, 0 dropped |

So the bridge:

1. **Waits politely:** at least 30 ms of quiet bus plus 0–4 ms random before every send. Raymarine instruments always go first, and the random part prevents lockstep.
2. **Backs off on a collision:** waits 2–15 ms, then a full polite wait again. It tries at most 5 times, then drops the datagram.
3. **Stops on faults:**
   - **Bus held low** for more than 10 s: no sending.
   - **No echo:** a send without an echo pauses all sending for 5 s. From the fourth one in a row the pause doubles (10, 20, 40 … s, at most 300 s). Any echo ends the streak.
   - **Deaf:** 3 or more no-echo results in a row and nothing received for 30 s means the board can't hear the bus. Then it can't see its collisions either, so it stops sending completely. One valid datagram from another device ends this state. This was found on the bench: a board with a dead receiver put a broken datagram on the bus every 5 s. It raises the espOS health warning `seatalkDeaf` and shows as a bus fault on the LED.
   - **Receive only** (`rx_only`): nothing is sent at all.
   - What stops sending right now is shown as `tx_state` in the [HTTP API](development.md#get-apiv1seatalk).
4. **Stays within the bus budget:** with a 30 ms wait the bus fits about 20 datagrams/s. Everything the bridge can send adds up to about 16 datagrams/s at worst (about 17% of the wire time). In practice it is less: `85`/`82` only go while a course is active, and in `auto` a type that another device sends is held back. A periodic datagram that finds the bus busy is skipped, not queued, so no backlog builds up.
5. **Uses priorities:** high for the autopilot keys (`86`), normal for navigation and instrument data and the lamp level (`30`), low for slow values like water temperature.
6. **Sends one-offs once.** The lamp level and the autopilot keys are one-off commands, not periodic. A one-off is for now, not for later: it expires (2 s; 1 s for autopilot keys). If it can't go out in time it is dropped, never sent late and never replayed when sending resumes.
7. **Keeps `82` behind `85`.** The waypoint name (`82`) is only sent while the navigation datagram (`85`) can be sent. After a name change the `85` goes first, then the `82`. Both are checked again just before sending, so a course that was cleared or changed during the wait is not sent.

---

## 6. Three-layer loop prevention

A two-way bridge between a shared bus and Signal K can easily loop. Three independent layers prevent it:

1. **Echo filter:** the bridge's own bytes are dropped by the link layer, so it never publishes its own SeaTalk datagrams.
2. **Native instruments first (`auto` mode):** when another device sends a datagram type, the bridge holds back its own sending of that type, and of [other types with the same value](datagrams.md#same-value-in-two-types-auto) (but `9C` does not stop `89`), for 10 s. When the device goes quiet, the bridge takes over.
3. **Own `$source` ignored:** everything the bridge publishes to Signal K carries its own source (`espos.<hostname>`). Updates with that source coming back from Signal K are ignored.

---

## 7. Signal K data rules (`st_sk`)

### Source filters (`src_*`)

A source filter takes a Signal K input from one `$source` only. Other sources are counted as `filtered`. Empty (the default) accepts any source except the bridge itself.

| Key | Signal K paths | Feeds |
|---|---|---|
| `src_depth`, `src_awa`, `src_aws`, `src_stw`, `src_trip`, `src_log`, `src_wtemp`, `src_sog`, `src_rudder` | The path of that value | Its datagrams |
| `src_hdg`, `src_cog` | The magnetic path, and the true path for the [magnetic fallback](#magnetic-fallback-mag_fallback) | Heading (`89`, `9C`), COG (`53`) |
| `src_position` | `navigation.position` | `50`, `51` |
| `src_datetime` | `navigation.datetime` | `54`, `56` |
| `src_variation` | `navigation.magneticVariation` | `99` and the magnetic fallback |
| `src_course` | All paths of the three [course families](#waypoint-navigation-85-82) | `85`, `82` |

- One filter per input, so the two halves of position (or of date and time) never come from different sources.
- `src_course` also picks the course family: set it to the plotter and the server's own course API is ignored, or the other way round.
- Variation received from the bus (`99`) is not affected.
- Changing a filter drops the values held for minutes (variation, course and waypoint name) at once. The others run out after `stale_ms`.

### Stale values without a clock

A SeaTalk display should go blank, not freeze on an old number, when a sensor stops. The bridge has no synced clock, so it checks that the Signal K timestamps keep moving forward with its own clock.

- Timestamps that stop moving are refused after `stale_ms` (5 s; 10 min for variation) and counted as `sk_stale`.
- Up to four sources are tracked per path. Updates without a readable timestamp are accepted.
- The scheduler also checks each value's age before every send.
- The waypoint name is the exception: it is held for 10 minutes from receipt (see [waypoint navigation](#waypoint-navigation-85-82)).

### Magnetic fallback (`mag_fallback`)

SeaTalk heading (`89`/`9C`) and COG (`53`) are magnetic. With `mag_fallback` on, and no fresh magnetic value from Signal K, the bridge computes:

$$\text{magnetic} = \text{true} - \text{variation}$$

- Variation from Signal K wins while it is at most 10 minutes old.
- Otherwise it uses a `99` from another instrument on the bus, at most 10 minutes old.
- A Signal K `null` clears the variation at once.

### Paired datagrams (position & date/time)

SeaTalk splits position (`50` + `51`) and date/time (`54` + `56`) over two datagrams. The bridge only combines halves that belong together:

- **Position:** published when one half arrives and the other is at most 2 s old. `50`/`51` win over `58`, which is only used when no `50`/`51` pair was published in the last 5 s.
- **Date/time:** published when `54` arrives and `56` is at most 60 s old. Midnight is handled: a next-day date is held until the time passes midnight.

### Waypoint navigation (`85`, `82`)

The bridge sends `85` (cross-track error, bearing, distance) and `82` (waypoint name) from Signal K. An autopilot in Track mode steers on the `85`: read the [safety note](datagrams.md#waypoint-name-82-and-navigation-85). It reads three course families:

| Family | Cross-track error, bearing, distance | Name | Written by |
|---|---|---|---|
| Rhumb line | `navigation.courseRhumbline.crossTrackError`, `.nextPoint.bearingTrue`, `.nextPoint.bearingMagnetic`, `.nextPoint.distance` | `.nextPoint.ID`, `.nextPoint.name` | NMEA 0183 RMB/APB/XTE, NMEA 2000 129283–129285 |
| Great circle | The same under `navigation.courseGreatCircle` | `.nextPoint.name` | NMEA 0183 BWC, NMEA 2000 great circle |
| Signal K v2 | `navigation.course.calcValues.*` | `name` of `navigation.course.nextPoint` | The server's course API |

- **One family at a time, never mixed.** Rhumb line first, then great circle, then v2. A family is used unless a preferred one had data in the last `stale_ms`. When the family changes, everything from the old one is cleared. So a plotter's RMB wins over the server's own course.
- **New waypoint:** the course numbers of the old waypoint are cleared, so the bus sees `85` with the new numbers first, then `82` with the new name. Late numbers of the old leg, and late copies of an old name, are refused.
- **Name timing:** the server sends the name only when it changes. So the name skips the timestamp check and is held for 10 minutes.
- **No name without a course:** `82` is only sent while a fresh cross-track error exists (Knauf: `85` without it causes data errors).
- The bridge's own `85`/`82`, published on the rhumb line paths, are ignored when they come back.
- 33 Signal K subscriptions in all, of the 48 espOS allows.

### Destination name (`A1`) and arrival notifications (`A2`)

The datagram layouts are in [datagrams.md](datagrams.md#destination-name-a1-and-arrival-a2).

- **Destination name (`A1`):** published to `navigation.courseRhumbline.nextPoint.name`, the path n2k-signalk uses. The 4-character ID from `82` stays on `nextPoint.ID`; the two differ in form, so they are kept apart.
  - A name sent in two records is joined only when the second arrives within 2 s and both carry the same last four characters. So two different waypoints are never mixed.
- **Arrival (`A2`):** the flags become `notifications.navigation.course.arrivalCircleEntered` and `.perpendicularPassed`, the paths of signalk-server's course provider (read by Freeboard-SK and others). That is why `m_a2` is off by default.
  - Published on change. The first `A2` after a start publishes both, so a notification left over from before a restart is cleared.
  - Without an `A2` for 10 s, raised notifications are cleared. This also works on a silent bus (a pulled cable).
  - A raise is published live: never replayed from the offline buffer, so an old arrival can't look current after a reconnect. Raised ones are restated on each new connection. A clear goes through the offline buffer, so it is never lost.
  - Turning `m_a2` off clears them at once.

### Alarm and man overboard notifications (`00`, `66`, `84`; `68`; `6E`, `36`)

Alarms from the bus become Signal K notifications: depth (`00`), wind (`66`), course computer (`83`), off course and wind shift (`84`), and man overboard (`6E`, cancelled by `36`). Raised: `{"state":"alarm","method":["visual","sound"],"message":"Shallow water"}` (man overboard: state `emergency`). Cleared: `{"state":"normal","method":[],"message":""}`.

| Alarm | Path | Why this path |
|---|---|---|
| Man overboard (`6E`) | `notifications.mob` | The one the specification defines |
| Depth, anchor, wind (`00`, `66`) | `notifications.instrument.ShallowDepth`, `.DeepDepth`, `.Anchor`, `.AWALow`, `.AWAHigh`, `.AWSLow`, `.AWSHigh`, `.TWALow`, `.TWAHigh`, `.TWSLow`, `.TWSHigh` | n2k-signalk's names for the same Raymarine alarms from SeaTalkNG |
| Off course, wind shift (`84`) | `notifications.steering.autopilot.heading`, `.wind` | signalk-server's autopilot alarm paths |
| Course computer (`83`) | `notifications.autopilot.PilotAutoRelease`, `.PilotDriveStopped`; with `track_confirm` on, `.PilotWayPointAdvancePort` / `.PilotWayPointAdvanceStbd` (state `alert`) | n2k-signalk's names for the same pilot alarms |

The value paths with zones (like `notifications.environment.depth.belowTransducer`) are not used: signalk-server raises and clears those itself and would fight the bridge.

- **Published on change:** a raise when a bit gets set, a clear when it drops, nothing for repeats.
- **Timeouts:** without the datagram for 10 s (`00`, `84`), 30 s (`66`, `83`) or 5 s (the `83` turn prompt), raised alarms are cleared. This also works on a silent bus.
- **Only clears what it raised.** A clear is only sent for an alarm the bridge itself raised in this run. So it never ends another source's alarm on the same path (an autopilot plugin, or a SeaTalkNG instrument via n2k-signalk). The cost: an alarm raised before a restart and ended while the bridge was down stays raised in Signal K.
- **Acknowledgement (`68`)** doesn't end an alarm. The raised alarm is republished without sound, as n2k-signalk does.
- **Turning a type off** (mode `off` or `to_bus`) clears its raised alarms at once.
- Raises are live and restated on each new connection, clears go through the offline buffer, as for `A2`. A rejected raise or clear is retried once a second.
- **On by default:** a man overboard on the bus must reach Signal K without setup. Unlike `A2`'s paths, nothing advances a route on these.

**Man overboard** has stricter rules, because losing one is worse than a stuck alarm:

- `6E` raises `notifications.mob`. Only an exact `36 00 01` clears it. There is **no timeout**.
- **The bus is the source of truth:** the bridge's man overboard stays raised, and is restated after a reconnect, until a `36` arrives or `m_6e` is turned off.
- **Someone else's man overboard:** the bridge watches who wrote `notifications.mob` last. If another source (a phone app, or a clear in Signal K) wrote it, the bridge's cancel publishes nothing, so it never ends someone else's man overboard.
- **The cancel is held for 2 s** so updates in flight arrive first, and it is never sent through the offline buffer: while offline the bridge can't see what others write. If the owner is unknown (after a reconnect), it waits for the server's value first; with no value in 10 s it is dropped.
- **Known gap:** Signal K holds one value per path and can't be read and written in one step. A man overboard another source raises at the very moment the bridge clears can still be overwritten. The hold makes this window very small, not zero.
- **After a restart** the bridge doesn't know about an earlier man overboard and clears nothing at start.
- Keep `m_36` on whenever `m_6e` is on, or a man overboard is never cleared from the bus.

### Lamp level (`30`)

- **Receiving:** a `30` from the bus is published on `environment.seatalk.lampLevel` (0 to 3). Signal K has no path for it, so this one is bridge-specific.
- **Sending, off by default:** with `lamp_put` on, the bridge accepts a Signal K PUT on that path and sends `30 00 0Y` **once**, as a one-off. `m_30` only governs receiving. How to use it: [getting started](getting-started.md#lamp-level-from-signal-k).
- **Answers:** 200 means queued, not sent: the handler can't answer later. The outcome shows in the `once_*` counters. 400 for a bad value, 502 when sending is stopped or the queue is full, 405 with `lamp_put` off.
- **Expiry:** sent within 2 s or not at all. A retry after a collision is harmless: the level is absolute.
- **Routing:** signalk-server only sends a PUT to a device that published the path on its current connection. So while `lamp_put` is on, the bridge publishes the path once per connection (the last known level, or `null`).

### Autopilot keys (`86`)

A Signal K PUT sends one autopilot key ([key table](datagrams.md#autopilot-keys-86), [how to use it](getting-started.md#autopilot-keys-from-signal-k)). **These commands steer the boat**, so the rules are stricter than for the lamp level.

- **Off by default.** With `ap_put` off the bridge answers 405. With it on, it takes PUTs on the paths of the `signalk-autopilot` plugin, so its apps work as they are.
- **Only the listed values** are accepted; anything else gets 400. There is no absolute target heading: that would take a series of keys.
- **One key, once, never retried.** If a key collided late, the pilot may already have taken it, so a retry could act twice (two `+10` = 20°). A dropped key is safer. A key that can't go out within 1 s is dropped, never sent late, and never after a restart.
- **One key at a time:** a new PUT is refused (502) until the previous key is sent or dropped, so keys never pile up or overtake each other.
- **200 means queued.** espOS doesn't give the handler the PUT's request id, so the answer can't wait for the pilot. Instead, the next autopilot status (`84`/`95`) within 3 s is checked: the mode, or the target heading moved by exactly the step. The result is `confirmed`, `not_taken`, `no_status` (no pilot?) or `unchecked` (a tack, or a step outside auto mode). It shows in `/api/v1/seatalk` (`ap`) and the log. Only a status that started after the key went out counts. A ±1/±10 right after another key is only checked once the earlier one shows, otherwise it is `unchecked`.
- **Authorisation** is up to the Signal K server: it only routes a PUT from a user with write permission.
- **Routing:** as for the lamp level, the bridge announces the paths once per connection. A server running the `signalk-autopilot` plugin answers a PUT itself unless it names the bridge as source. Don't let two senders drive one pilot.
- Tested on the bench with signalk-server and the `signalk-autopilot` plugin: every key gave exactly one `86`, bad values got 400, and a third PUT at the same time got 502. Not yet tested with a real autopilot.

---

## 8. Recording bus traffic

The Record card ([getting started](getting-started.md#recording-bus-traffic-for-a-bug-report)) only listens and doesn't slow down the bus. While it records, it keeps each datagram as raw bytes with its time, in memory: 256 KB on boards with PSRAM, a few KB otherwise. Nothing is written to flash. The readable text, with the decoded values, is made only when you download the file. A `$STALK` export is planned in [#70](https://github.com/marcelrv/espos-seatalk-bridge/issues/70).
