# Supported SeaTalk 1 Datagrams

Complete reference of SeaTalk 1 datagrams supported by `espos-seatalk-bridge`, their Signal K mappings, default send periods, and verification status.

- **Direction:** `↔` = decode (bus → Signal K) and encode (Signal K → bus); `→ SK` = decode only.
- **Default TX period:** how often the bridge sends the type while Signal K has a fresh value for it. Every type the bridge can send is sent by default (mode `auto` holds it back while another device on the bus sends it, or [the same value in another type](#same-value-in-two-types-auto)). To stop sending one, set its mode to `off` or `to_sk`, or its send period (`p_XX`) to `0`, in **Config → SeaTalk bridge**. `–` means the type is never sent periodically.
- **ST50 ✓:** Encoder output verified on a real Raymarine ST50 Multi display on the bench.

---

## Datagram table

| Cmd | Layout | Meaning | Signal K path(s) | Dir. | Default TX | ST50 ✓ |
|---|---|---|---|---|---|---|
| **`00`** | `00 02 YZ XX XX` | Depth below transducer (`XXXX/10` ft); alarms: anchor (`Y & 8`), deep (`Z & 2`), shallow (`Z & 1`) | `environment.depth.belowTransducer`; alarms *(→ SK only)*: `notifications.instrument.ShallowDepth`, `.DeepDepth`, `.Anchor` | ↔ | 1000 ms | ✓ |
| **`10`** | `10 01 XX YY` | Apparent wind angle (`XXYY/2` °, big-endian) | `environment.wind.angleApparent` | ↔ | 500 ms | ✓ |
| **`11`** | `11 01 XX 0Y` | Apparent wind speed (`(XX&0x7F) + Y/10` kn; `0x80` = m/s) | `environment.wind.speedApparent` | ↔ | 500 ms | ✓ |
| **`20`** | `20 01 XX XX` | Speed through water (`XXXX/10` kn) | `navigation.speedThroughWater` | ↔ | 1000 ms | ✓ |
| **`21`** | `21 02 XX XX 0X` | Trip log (`XXXXX/100` nm) | `navigation.trip.log` | ↔ | 5000 ms | ✓ |
| **`22`** | `22 02 XX XX 00` | Total log (`XXXX/10` nm; not sent above 6553.5 nm; `25` carries a larger total, but only together with a fresh trip log) | `navigation.log` | ↔ | 5000 ms | ✓ |
| **`23`** | `23 Z1 XX YY` | Water temperature (whole °C / °F) | `environment.water.temperature` | ↔ | 5000 ms | – |
| **`25`** | `25 Z4 XX YY UU VV AW` | Total log (`/10` nm) + trip log (`/100` nm) | `navigation.log`, `navigation.trip.log` | ↔ | 5000 ms | ✓ |
| **`26`** | `26 04 XX XX YY YY DE` | Precise STW (`/100` kn, current & average) | `navigation.speedThroughWater` | ↔ | 2000 ms | ✓ |
| **`27`** | `27 01 XX XX` | Water temperature (`(XXXX − 100)/10` °C) | `environment.water.temperature` | ↔ | 5000 ms | ✓ |
| **`30`** | `30 X0 0Y` | Instrument lamp level: `Y` = `0` L0 (off), `4` L1, `8` L2, `C` L3 (`ST50` sends `30 70 0X`) | `environment.seatalk.lampLevel` *(bridge-specific, 0..3)* | → SK; → bus once on a Signal K PUT (opt-in, `lamp_put`) | – *(never periodic)* | RX ✓ |
| **`36`** | `36 00 01` | Cancel man overboard | clears `notifications.mob` | → SK | – | – |
| **`50`** | `50 Z2 XX YY YY` | Latitude (`XX`° + `(YYYY&0x7FFF)/100`', bit 15 = S) | `navigation.position` *(paired with `51`)* | ↔ | 1000 ms | – |
| **`51`** | `51 Z2 XX YY YY` | Longitude (same format; bit 15 = **E**) | `navigation.position` *(paired with `50`)* | ↔ | 1000 ms | – |
| **`52`** | `52 01 XX XX` | Speed over ground (`XXXX/10` kn) | `navigation.speedOverGround` | ↔ | 1000 ms | ✓ |
| **`53`** | `53 U0 VW` | Course over ground (magnetic) | `navigation.courseOverGroundMagnetic` | ↔ | 1000 ms | ✓ |
| **`54`** | `54 T1 RS HH` | UTC time of day | `navigation.datetime` *(paired with `56`)* | ↔ | 1000 ms | – |
| **`56`** | `56 M1 DD YY` | UTC date (`2000 + YY`) | `navigation.datetime` *(paired with `54`)* | ↔ | 5000 ms | – |
| **`57`** | `57 S0 DD` | GPS satellite count (`S`); raw `DD` not published | `navigation.gnss.satellites` | → SK | – | – |
| **`58`** | `58 Z5 LA XX YY LO QQ RR` | Raw (unfiltered) latitude + longitude | `navigation.position` *(fallback to `50`/`51`)* | → SK | – | – |
| **`66`** | `66 00 XY` | Wind alarm: `X` apparent, `Y` true; `8` angle low, `4` angle high, `2` speed low, `1` speed high; `00` = ended (sent once) | `notifications.instrument.AWALow`, `.AWAHigh`, `.AWSLow`, `.AWSHigh`, `.TWALow`, `.TWAHigh`, `.TWSLow`, `.TWSHigh` | → SK | – | – |
| **`68`** | `68 X1 YY 00` | Alarm acknowledged at an instrument (`X` = which alarm) | silences the raised notification *(no path of its own)* | → SK | – | – |
| **`6E`** | `6E 07 00 00 00 00 00 00 00 00` | Man overboard | `notifications.mob` | → SK | – | – |
| **`82`** | `82 05 XX xx YY yy ZZ zz` | Waypoint name (four 6-bit chars + complements) | `navigation.courseRhumbline.nextPoint.ID` | ↔ | 5000 ms | – |
| **`83`** | `83 07 XX 00 00 00 00 80 00 00` | Course computer status: `XX` = `1` auto release error, `8` drive stopped, `0` cleared; `2` a turn onto the track waits for confirmation (`4`: to port) | `notifications.autopilot.PilotAutoRelease`, `.PilotDriveStopped`; with `track_confirm`: `.PilotWayPointAdvancePort`, `.PilotWayPointAdvanceStbd` | → SK | – | – |
| **`84`** | `84 U6 VW XY 0Z 0M RR SS TT` | Autopilot status (heading, target, rudder, mode); alarms: off course (`M & 4`), wind shift (`M & 8`) | `navigation.headingMagnetic`, `steering.autopilot.target.headingMagnetic`, `steering.rudderAngle`, `steering.autopilot.state`; alarms: `notifications.steering.autopilot.heading`, `.wind` | → SK | – | – |
| **`85`** | `85 X6 XX VU ZW ZZ YF 00 yf` | Navigation to waypoint (XTE, bearing, distance) | `navigation.courseRhumbline.crossTrackError`, `.nextPoint.bearingTrue` / `.bearingMagnetic`, `.nextPoint.distance` | ↔ | 1000 ms | – |
| **`86`** | `86 X1 YY yy` | Autopilot key (`YY`, `yy` = `0xFF − YY`); the bridge sends `X` = 1 like the Z101 remote | `steering.autopilot.state`, `steering.autopilot.actions.adjustHeading`, `steering.autopilot.actions.tack` *(PUT only)* | → bus once per Signal K PUT (opt-in, `ap_put`); received ones are logged only | – *(never periodic)* | – |
| **`89`** | `89 U2 VW XY 2Z` | Compass heading (magnetic) | `navigation.headingMagnetic` | ↔ | 1000 ms | ✓ |
| **`95`** | `95 U6 VW XY 0Z 00 RR 00 0T` | Autopilot status while adjusting a setting (replaces `84`) | Same as `84`, except the alarm notifications | → SK | – | – |
| **`99`** | `99 00 XX` | Compass magnetic variation (signed °, + = West) | `navigation.magneticVariation` *(east positive)* | ↔ | 5000 ms | – |
| **`9C`** | `9C U1 VW RR` | Compass heading (magnetic) + rudder angle | `navigation.headingMagnetic`, `steering.rudderAngle` | ↔ | 1000 ms | ✓ |
| **`9E`** | `9E FD 00 00 00 XX AA BB YY OO PP GG HH II JJ KK` | Waypoint definition: position (`XX`° + `AAAA/100`', `YY`° + `OOOO/100`'), last four characters of the name | `navigation.courseRhumbline.nextPoint.position` | → SK (**off** by default) | – | – |
| **`A1`** | `A1 XD 49 49 GG HH II JJ C1 C2 C3 C4 C5 C6 C7 C8` | Destination waypoint name, in one or two records (`X`), joined by the bridge | `navigation.courseRhumbline.nextPoint.name` | → SK | – | – |
| **`A2`** | `A2 X4 00 WW XX YY ZZ` | Arrival: perpendicular passed (`X & 2`), arrival circle entered (`X & 4`), waypoint `WW..ZZ` | `notifications.navigation.course.perpendicularPassed`, `notifications.navigation.course.arrivalCircleEntered` | → SK (**off** by default) | – | – |
| **`A5`** | `A5 57 QQ HH ...` | GPS fix info (form `A5 57`, 10 bytes: satellites) | `navigation.gnss.satellites` | → SK | – | – |

---

## Codec & mapping notes

### General decoder rules
- Respects unit and validity bits that some other parsers ignore: metric flag in `00` (`Y & 4`), m/s flag in `11` (`0x80`), and validity/MPH flags in `26`.
- Unknown datagram types are still counted on the **SeaTalk** page (never silently dropped).

### Heading fine correction (`53`, `89`, `9C`)
Base angle is `(U & 3) * 90 + (VW & 0x3F) * 2 + corr` degrees. Per Knauf rev. 3.23:
- For **`53`** and **`89`**: `corr = (U & 0xC) / 8` (e.g., `89 82 00 00 20` → 1°).
- For **`9C`**: `corr` is the number of set bits in `U & 0xC` (`0` for `0x0`, `1` for `0x4`/`0x8`, `2` for `0xC`, e.g., `9C 81 00 00` → 1°).

### Lamp level (`30`)
- **Decode:** the level is `(Y & 0xC) >> 2`, 0..3; the high nibble of byte 1 and the low bits of `Y` are ignored. The ST50 on the bench sends `30 70 0X` on each press of its light key (measured). Published on `environment.seatalk.lampLevel`; Signal K has no standard path for it.
- **Encode:** `30 00 0Y` with `Y` = level × 4 (`30 00 00` off, `30 00 04`, `30 00 08`, `30 00 0C`); a level outside 0..3 is refused. Byte 1 is `00`, Knauf's layout `X0` with `X` = 0.
- **Never sent periodically:** there is no send period (`p_30`) and the scheduler never sends `30`. It goes to the bus only once per Signal K PUT, with `lamp_put` on (off by default); `m_30` governs receiving only. See [lamp level](architecture.md#lamp-level-30) and [setting it from Signal K](getting-started.md#lamp-level-from-signal-k).
- **Open bench question:** the ST50 sends `70` in byte 1, so `X` may be a device ID. Whether the ST50 and other instruments accept a `30` with `X` = 0 from another device, whether `X` must copy the ST50's `7`, and whether an instrument answers with its own `30` (which `auto` would then count as a native sender of `30`) is not yet checked.

### Same value in two types (`auto`)
A type is also held while another device sends the same value in another type:

- Boat speed: `20` and `26`, both ways.
- Water temperature: `23` and `27`, both ways.
- Logs: `21` and `25`, `22` and `25`, both ways. `21` and `22` don't hold each other.
- Heading: `89` holds `9C`, so the rudder angle from Signal K stops too. `9C` does not hold `89`: the ST50 reads heading only from `89`.

### Autopilot status (`84` and `95`)
- Decode-only (implemented from Knauf rev. 3.23 and cross-checked in host unit tests against Signal K's `0x84.ts` for every field combination; not yet verified against a live bus capture, and `95` is not decoded by Signal K's parser).
- Extracts magnetic heading (using `9C` rules, wrapped into `0..360`), target heading (`((V & 0xC) >> 2) * 90 + XY / 2` °, half-degree precision; values ≥ 360 are omitted), signed rudder angle (`RR` in degrees, positive = starboard / steer right, `0xFE` = 2° left, converted to radians matching Signal K `steering.rudderAngle`), and autopilot state (`standby`, `auto`, `wind`, `route` from `Z`).
- `84` and `95` publish to the same `navigation.headingMagnetic` and `steering.rudderAngle` paths as `9C` (and `89` for heading). Own-source loop prevention ensures values published from `84`/`95` never bounce back onto the bus as `89`/`9C`.
- `84` only: `M & 4` is the off course alarm and `M & 8` the wind shift alarm; the Signal K adapter turns them into [notifications](architecture.md#alarm-and-man-overboard-notifications-00-66-84-68-6e-36). `95` has no alarm byte.
- Receiving `84` or `95` does **not** pause the bridge's `89`/`9C` transmission (`auto` only yields to types the bridge can send itself, and displays such as the ST50 read heading from `89`; whether `84` should pause `9C` remains an open question pending a real autopilot bus capture).

### Autopilot keys (`86`)
- **Sent only on a Signal K PUT, off by default** (`ap_put`, group *84 autopilot_status*), one key per PUT, never periodically and never repeated. Not verified against a real autopilot: the bench has none. See [autopilot keys](architecture.md#autopilot-keys-86) and [setting it up](getting-started.md#autopilot-keys-from-signal-k).
- Key codes (Knauf rev. 3.23; the same as the `signalk-autopilot` plugin's `raymarinest.js`), bytes after `86`:

  | Key | Bytes | PUT |
  |---|---|---|
  | Auto | `11 01 FE` | `steering.autopilot.state` = `"auto"` |
  | Standby | `11 02 FD` | `"standby"` |
  | Track | `11 03 FC` | `"route"` |
  | Wind (Standby + Auto) | `11 23 DC` | `"wind"` |
  | −1 / +1 | `11 05 FA` / `11 07 F8` | `steering.autopilot.actions.adjustHeading` = `-1` / `1` |
  | −10 / +10 | `11 06 F9` / `11 08 F7` | `-10` / `10` |
  | Port / starboard tack (−1 −10 / +1 +10) | `11 21 DE` / `11 22 DD` | `steering.autopilot.actions.tack` = `"port"` / `"starboard"` |

- The check byte is always computed, never copied: Knauf prints `60 DF` for one long press, which breaks the rule. Long presses, other combinations and hold-to-repeat codes are never sent.
- **Received** `86` (a remote or a pilot head, `X` = 0, 1 or 2): logged and counted (`ap.rx_keys`, `ap.last_rx_key` in `/api/v1/seatalk`), never acted on or published. A complete one with a wrong length or check byte is counted as `ap.rx_bad` and dropped (a truncated one shows in the link diagnostics instead). `86` has no codec table entry (no slot, no `m_86`).

### Waypoint name (`82`) and navigation (`85`)
- Implemented from Knauf rev. 3.23 and Signal K's parser (not yet verified against a live bus capture).
- **`82` decode:** Verifies all three complement bytes (`xx = 0xFF − XX`, etc.); only the low nibble of byte 1 is the length (the man overboard waypoint is `82 A5 ...`). Strips leading `0` characters while keeping at least one character and preserving trailing zeros (so `WP10` stays `WP10`, `0999` becomes `999`).
- **`85` decode:** Verifies the `yf = 0xFF − YF` check byte. Cross-track error, bearing (true or magnetic per `U & 8`), and distance are published only when their validity bits in `F` are set. Uses the standard Signal K specification paths (`nextPoint.bearingTrue` / `nextPoint.bearingMagnetic`). Positive cross-track error = right of the track (steer left).
- **Sent by default** (`p_85` = 1000 ms, `p_82` = 5000 ms) while Signal K has a course; set `p_85` / `p_82` to `0` (or the mode to `off` / `to_sk`) to stop. Read the **safety** note below before an autopilot uses it. Signal K inputs come from one course family at a time (rhumb line, great circle, or the v2 course API); see [waypoint navigation](architecture.md#waypoint-navigation-85-82).
- **`85` encode:** Each field (cross-track error, bearing, distance) is sent only while its own value is fresh; a missing or stale bearing or distance clears its `F` bit. The cross-track error is required: Knauf lists `F` = 2, 4, 6 and 8 (bearing and/or distance without cross-track error) as causing data errors, and only `F` = 1, 3, 5, 7 (`| 8`) as valid, so without a fresh cross-track error nothing is sent (the decoder still accepts the other combinations).
  - Cross-track error in 1/100 nm, clamped to 40.95 nm (the side is kept); `Y & 4` (steer right) when the Signal K value is negative (left of the track). `F & 8` is set at 0.3 nm or more. Example: +2.61 nm is `85 56 10 00 00 00 09 00 F6`, −2.61 nm `85 56 10 00 00 00 49 00 B6`.
  - Bearing: magnetic when available, else true (`U & 8`), rounded to half degrees.
  - Distance: 1/100 nm (`Y & 1`) below 10 nm, else 1/10 nm up to 409.5 nm, as Knauf describes; beyond that it is left out. The limits are checked before rounding (9.996 nm is sent as 10.00 in 1/100 nm).
- **`82` encode:** The **last** four characters of the name, as `A1`/`A2` carry them. Spaces at either end are dropped, `a`–`z` become upper case, any other character outside `0x30..0x6F` (space, `-`, `.`, non-ASCII) becomes `_`, and shorter names are padded with leading `0` (`Route 1 - WP 12` → `P_12`, `wp01` → `WP01`, `999` → `0999`). An empty name is not sent.
- **Order:** On a waypoint change the `85` goes before the `82` (Knauf), and `82` is only sent while `85` could be sent (a fresh cross-track error), so a waypoint name never appears on the bus without a course. If the `85` cannot be sent (period `0`, mode, or a native sender holds it) but has fresh values, the `82` goes on its own.
- **Safety:** An autopilot in track mode steers on the cross-track error of `85`; a wrong sign steers the boat **away** from the track. The sign follows Signal K (negative = left of the track) and Knauf, but is **not verified against a real autopilot**. With the autopilot in standby, check it on both sides of the track (an ST display or the autopilot shows the side) before relying on Track mode.

### Destination name (`A1`) and arrival (`A2`)
- Implemented from Knauf rev. 3.23 only (Signal K's parser does not decode them); **not verified against a bus capture**: how often they are sent, and whether the characters are always upper case, is not known.
- Decode only, no send period (`p_` key).
- **`A1`** (16 bytes): `X` (high nibble of byte 1) is the record: `0` the whole name, `1` the first part with one more record following, `3` the last part; any other value is invalid. Only the low nibble of byte 1 is the length (`D`, 13 more bytes). Bytes 2 and 3 (`49 49`) are ignored. `GG HH II JJ` are the last four characters of the name, the same in both records of one name; `C1`..`C8` are this record's part of the name.
  - Both fields are printable ASCII (`0x20..0x7E`) followed only by `00` bytes for the unused places; the part has at least one character. Anything else (a control or 8-bit character, a character after a `00`, an empty part) is rejected as invalid. No characters are stripped.
  - The decoder gives the part, the record and the last four characters; the Signal K adapter joins the records into one name (see [destination name](architecture.md#destination-name-a1-and-arrival-notifications-a2)).
- **`A2`** (7 bytes): `X & 2` is *perpendicular passed*, `X & 4` *arrival circle entered*; the other bits and byte 2 are ignored. `WW XX YY ZZ` are the last four characters of the waypoint's name, with the same character rule as `A1` (they may be empty). An invalid character rejects the whole datagram, flags included. The adapter turns the flags into [notifications](architecture.md#destination-name-a1-and-arrival-notifications-a2).
- **`m_a2` is `off` by default** (unlike every other type): its notifications use the paths of signalk-server's course provider, and a raised `arrivalCircleEntered` can make Freeboard-SK advance its route. Enable it only when no Signal K course provider manages the route.
- **`9E`** (waypoint definition): Knauf gives 15 bytes, `9E FC 49 49 03 XX AA BB YY OO PP GG HH II JJ`; real devices send **16**, `9E FD 00 00 00 XX AA BB YY OO PP GG HH II JJ KK` (a Raymarine plotter in the [spirit_ap bus log](https://github.com/Leijoma/spirit_ap), a SeaTalk-to-SeaTalkNG converter in the [OpenCPN wiki](https://opencpn.org/wiki/dokuwiki/doku.php?id=opencpn:supplementary_software:seatalk)). Both lengths are accepted; `KK` is not a simple sum or XOR and is ignored, as are bytes 2 to 4, the attribute's high nibble and bits `0x60` of `BB` and `PP`.
  - Latitude `XX`° + `(AA + (BB & 0x1F) * 256) / 100`', `BB & 0x80` south; longitude `YY`° + `(OO + (PP & 0x1F) * 256) / 100`', `PP & 0x80` east (clear: west). `GG HH II JJ` are the last four characters of the name, with the same character rule as `A2`.
  - **The scale:** Knauf calls the minutes "min&sec" without a scale. 1/100 minute comes from the spirit_ap capture: its `9E` for waypoint `0001` puts the waypoint 0.37 nm at 314° from the boat's own `50`/`51` position, and the plotter's `85` in the same log says 0.38 nm at 315° true (as seconds it would be 7 nm away). The OpenCPN wiki reads it the same way ("min*100").
  - Out of range (minutes ≥ 60, beyond 90° / 180°) or a name that is not printable ASCII rejects the datagram.
  - Published to `navigation.courseRhumbline.nextPoint.position` as `{"latitude":…,"longitude":…}`, the waypoint the plotter navigates to (in the capture it is the `82`/`85` waypoint). **`m_9e` is `off` by default**, like `m_a2`: signalk-server's course provider writes the same path. Enable it only when no Signal K course provider manages the route.

### Alarms and man overboard (`00`, `66`, `68`, `6E`, `36`)
- Implemented from Knauf rev. 3.23 only (Signal K's parser does not decode `36`, `66`, `68` or `6E`); **not verified against a bus capture**: in particular how often `6E` and `66` repeat while the condition lasts is not known.
- `36`, `66`, `68` and `6E` are decode only, with no send period, and **on (`auto`) by default**, so a man overboard reaches Signal K without configuration. The `00` and `84` alarms follow `m_00` and `m_84`. The adapter turns all of them into [notifications](architecture.md#alarm-and-man-overboard-notifications-00-66-84-68-6e-36).
- **`00` alarms:** besides the depth, `Y & 8` is the anchor alarm, `Z & 2` the deep alarm and `Z & 1` the shallow alarm (also when the sensor is defective, `Z & 4`). The anchor alarm is one bit: Knauf does not say whether the depth went below the shallow or above the deep anchor limit.
- **`6E`** (10 bytes): man overboard, sent by an ST80. It carries no values. Knauf shows every other byte as `00`, but the decoder ignores them: a man overboard is never dropped for a byte whose meaning is unknown. Knauf says a "waypoint 999" `82 A5 40 BF 92 6D 24 DB` comes before it: that is an ordinary `82` (only the low nibble of `A5` is the length) and is published as `nextPoint.ID` = `999` like any other.
- **`36`** (3 bytes): cancel man overboard. Only the exact form `36 00 01` is accepted; anything else is rejected as invalid, because a false cancel would lose a man overboard. The raise is lenient and the cancel strict on purpose.
- **`66`** (3 bytes): wind alarm. `XY` (byte 2) is one code: `X` (apparent) and `Y` (true) each have `8` angle low, `4` angle high, `2` speed low, `1` speed high. `XY` = `00` means the alarm ended and, per Knauf, is sent only once. Byte 1 must be `00`; a high nibble there is not a form Knauf knows and is rejected.
- **`68`** (4 bytes): an alarm was acknowledged with a keystroke at an instrument (Knauf: `68 X1 01 00` and `68 X1 03 00` from an ST80, `68 41 15 00` from an ST40 wind instrument). `X` is the alarm: 1 shallow, 2 deep, 3 anchor, 4 true wind speed high, 5 true wind speed low, 6 true wind angle high, 7 true wind angle low, 8 apparent wind speed high, 9 apparent wind speed low, A apparent wind angle high, B apparent wind angle low. Knauf's list is laid out badly; "True Wind High" and "Apparent Wind high" are read as the speed alarms since the angle alarms are listed separately, which fits the ST40 example (`X` = 4 for the wind-high alarm that `66` `Y & 1` causes on an ST40). `X` = 0 or C..F is rejected. `YY` (01, 03, 15) and byte 3 are not understood and ignored.

### Course computer status (`83`)
- Signal K's parser does not decode it. **Layout from a bus capture** (the [spirit_ap log](https://github.com/Leijoma/spirit_ap)): `83 07 XX 00 00 00 00 80 00 00`, 10 bytes as the attribute says. Knauf prints 11 bytes, `83 07 XX 00 00 00 00 00 80 00 00`, one `00` too many. The decoder accepts 10 and 11 bytes. The bridge cuts every datagram at its attribute, so with `07` an 11th byte would arrive as a stray byte (counted as an orphan); a course computer that sends `83 08 …` is decoded as 11 bytes. Any other length is a length error. Only `XX` is read: the other bytes are ignored, so a failure is never dropped for a byte whose meaning is unknown.
- **`XX`**, bits:
  - `1` auto release error (Knauf; repeated once a second) and `8` drive stopped (Knauf). Neither is in a capture yet. They raise `notifications.autopilot.PilotAutoRelease` and `notifications.autopilot.PilotDriveStopped` (both may be on); `XX` = `0` clears them (Knauf: also sent once after power-up).
  - `2`: a turn onto the track waits for confirmation with TRACK; with `4` the turn is to port, else to starboard. The capture shows `83 07 06 …` and `83 07 02 …` about once a second right after Track was selected; the autopilot then stops sending `83`, without an `XX` = `0`. [dotnet/iot](https://github.com/dotnet/iot/blob/main/src/devices/Seatalk1/Messages/CourseComputerWarnings.cs) reads the bits the same way and waits for bit `2` before confirming a turn. Published only with **`track_confirm`** on (off by default), as `notifications.autopilot.PilotWayPointAdvancePort` / `.PilotWayPointAdvanceStbd` (state `alert`), SeaTalkNG's alarm for the same prompt.
  - Other bits raise nothing.
- Decode only, no send period. `m_83` is **on (`auto`) by default** like the other alarms; `track_confirm` needs it on too. The adapter turns the bits into [notifications](architecture.md#alarm-and-man-overboard-notifications-00-66-84-68-6e-36).

### GPS position (`50`, `51`, `58`), time/date (`54`, `56`), and fix (`57`, `A5`)
- Implemented from Knauf rev. 3.23 (not yet verified against a live bus capture).
- **`50` / `51` / `54` / `56`** are sent by default (`50`/`51`/`54` every 1000 ms, `56` every 5000 ms) while Signal K has a position or time, unless another device on the bus already sends them (`auto`). Up to 0.8.0 they were opt-in (`p_XX = 0`). If another GPS source on the bus should be the only one, set their mode to `to_sk` or `off`, or `p_50`, `p_51`, `p_54`, `p_56` to `0`.
- Out-of-range coordinates (minutes ≥ 60, |lat| > 90, |lon| > 180) and impossible dates (including leap-year validation) are rejected as invalid.
- **`57` and `A5`:** Publish `navigation.gnss.satellites`. Only the 10-byte `A5 57` form of `A5` is decoded; other `A5` forms are ignored without counting as length errors. Raw HDOP (`DD` / `HH`) and quality bits are decoded internally but not published because their SeaTalk scaling is undocumented.

### Magnetic variation (`99`)
- SeaTalk encodes variation as signed degrees **positive West**; Signal K uses radians **positive East**, so the sign is inverted in both directions.
- Sent by default every 5000 ms (up to 0.8.0 opt-in, `p_99 = 0`); set `p_99` to `0` or `m_99` to `to_sk` / `off` to stop. Because Signal K typically sends variation only when it changes, `99` stays valid for up to **10 minutes** (matching the magnetic fallback timeout) and stops immediately on a Signal K `null`.
- Foreign `99` datagrams forwarded to Signal K also feed the bridge's [magnetic fallback](architecture.md#magnetic-fallback-mag_fallback).

### Planned / future
- **`83` (course computer):** capture the failure bits `1` and `8`, and how often drive stopped repeats (see [above](#course-computer-status-83)).
- **`86` (keystrokes):** answer the PUT from the pilot's next status (200 or an error) instead of at queueing, once espOS gives a PUT handler its request id; `$STALK` input for the `signalk-autopilot` plugin.
- **`30` (lamp level):** settle the high nibble of byte 1 on the bench (see [above](#lamp-level-30)).
- **NMEA 0183 / `$STALK`:** Standalone TCP/UART `$STALK` raw stream and NMEA 0183 sentence output.
