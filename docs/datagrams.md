# Supported SeaTalk 1 Datagrams

Complete reference of SeaTalk 1 datagrams supported by `espos-seatalk-bridge`, their Signal K mappings, default send periods, and verification status.

- **Direction:** `↔` = decode (bus → Signal K) and encode (Signal K → bus); `→ SK` = decode only.
- **Default TX period:** `0` means **opt-in** (received automatically in `auto` mode, not transmitted onto the bus unless you set a non-zero send period in **Config → SeaTalk bridge**).
- **ST50 ✓:** Encoder output verified on a real Raymarine ST50 Multi display on the bench.

---

## Datagram table

| Cmd | Layout | Meaning | Signal K path(s) | Dir. | Default TX | ST50 ✓ |
|---|---|---|---|---|---|---|
| **`00`** | `00 02 YZ XX XX` | Depth below transducer (`XXXX/10` ft) | `environment.depth.belowTransducer` | ↔ | 1000 ms | ✓ |
| **`10`** | `10 01 XX YY` | Apparent wind angle (`XXYY/2` °, big-endian) | `environment.wind.angleApparent` | ↔ | 500 ms | ✓ |
| **`11`** | `11 01 XX 0Y` | Apparent wind speed (`(XX&0x7F) + Y/10` kn; `0x80` = m/s) | `environment.wind.speedApparent` | ↔ | 500 ms | ✓ |
| **`20`** | `20 01 XX XX` | Speed through water (`XXXX/10` kn) | `navigation.speedThroughWater` | ↔ | 1000 ms | ✓ |
| **`21`** | `21 02 XX XX 0X` | Trip log (`XXXXX/100` nm) | `navigation.trip.log` | ↔ | 0 (opt-in) | ✓ |
| **`22`** | `22 02 XX XX 00` | Total log (`XXXX/10` nm) | `navigation.log` | ↔ | 0 (opt-in) | ✓ |
| **`23`** | `23 Z1 XX YY` | Water temperature (whole °C / °F) | `environment.water.temperature` | ↔ | 0 (opt-in) | – |
| **`25`** | `25 Z4 XX YY UU VV AW` | Total log (`/10` nm) + trip log (`/100` nm) | `navigation.log`, `navigation.trip.log` | ↔ | 5000 ms | ✓ |
| **`26`** | `26 04 XX XX YY YY DE` | Precise STW (`/100` kn, current & average) | `navigation.speedThroughWater` | ↔ | 0 (opt-in) | ✓ |
| **`27`** | `27 01 XX XX` | Water temperature (`(XXXX − 100)/10` °C) | `environment.water.temperature` | ↔ | 5000 ms | ✓ |
| **`30`** | `30 X0 0Y` | Instrument lamp level (`ST50` sends `30 70 0X`) | *(internal / optional)* | → SK | – | RX ✓ |
| **`50`** | `50 Z2 XX YY YY` | Latitude (`XX`° + `(YYYY&0x7FFF)/100`', bit 15 = S) | `navigation.position` *(paired with `51`)* | ↔ | 0 (opt-in) | – |
| **`51`** | `51 Z2 XX YY YY` | Longitude (same format; bit 15 = **E**) | `navigation.position` *(paired with `50`)* | ↔ | 0 (opt-in) | – |
| **`52`** | `52 01 XX XX` | Speed over ground (`XXXX/10` kn) | `navigation.speedOverGround` | ↔ | 1000 ms | ✓ |
| **`53`** | `53 U0 VW` | Course over ground (magnetic) | `navigation.courseOverGroundMagnetic` | ↔ | 1000 ms | ✓ |
| **`54`** | `54 T1 RS HH` | UTC time of day | `navigation.datetime` *(paired with `56`)* | ↔ | 0 (opt-in) | – |
| **`56`** | `56 M1 DD YY` | UTC date (`2000 + YY`) | `navigation.datetime` *(paired with `54`)* | ↔ | 0 (opt-in) | – |
| **`57`** | `57 S0 DD` | GPS satellite count (`S`); raw `DD` not published | `navigation.gnss.satellites` | → SK | – | – |
| **`58`** | `58 Z5 LA XX YY LO QQ RR` | Raw (unfiltered) latitude + longitude | `navigation.position` *(fallback to `50`/`51`)* | → SK | – | – |
| **`82`** | `82 05 XX xx YY yy ZZ zz` | Waypoint name (four 6-bit chars + complements) | `navigation.courseRhumbline.nextPoint.ID` | → SK | – | – |
| **`84`** | `84 U6 VW XY 0Z 0M RR SS TT` | Autopilot status (heading, target, rudder, mode) | `navigation.headingMagnetic`, `steering.autopilot.target.headingMagnetic`, `steering.rudderAngle`, `steering.autopilot.state` | → SK | – | – |
| **`85`** | `85 X6 XX VU ZW ZZ YF 00 yf` | Navigation to waypoint (XTE, bearing, distance) | `navigation.courseRhumbline.crossTrackError`, `.nextPoint.bearingTrue` / `.bearingMagnetic`, `.nextPoint.distance` | → SK | – | – |
| **`89`** | `89 U2 VW XY 2Z` | Compass heading (magnetic) | `navigation.headingMagnetic` | ↔ | 1000 ms | ✓ |
| **`95`** | `95 U6 VW XY 0Z 00 RR 00 0T` | Autopilot status while adjusting a setting (replaces `84`) | Same as `84` | → SK | – | – |
| **`99`** | `99 00 XX` | Compass magnetic variation (signed °, + = West) | `navigation.magneticVariation` *(east positive)* | ↔ | 0 (opt-in) | – |
| **`9C`** | `9C U1 VW RR` | Compass heading (magnetic) + rudder angle | `navigation.headingMagnetic`, `steering.rudderAngle` | ↔ | 0 (opt-in) | ✓ |
| **`A5`** | `A5 57 QQ HH ...` | GPS fix info (form `A5 57`, 10 bytes: satellites) | `navigation.gnss.satellites` | → SK | – | – |

---

## Codec & mapping notes

### General decoder rules
- Respects unit and validity bits that some other parsers ignore: metric flag in `00` (`Y & 4`), m/s flag in `11` (`0x80`), and validity/MPH flags in `26`.
- Unknown datagram types are still passed to the raw RX callback and counted in diagnostics (never silently dropped).

### Heading fine correction (`53`, `89`, `9C`)
Base angle is `(U & 3) * 90 + (VW & 0x3F) * 2 + corr` degrees. Per Knauf rev. 3.23:
- For **`53`** and **`89`**: `corr = (U & 0xC) / 8` (e.g., `89 82 00 00 20` → 1°).
- For **`9C`**: `corr` is the number of set bits in `U & 0xC` (`0` for `0x0`, `1` for `0x4`/`0x8`, `2` for `0xC`, e.g., `9C 81 00 00` → 1°).

### Autopilot status (`84` and `95`)
- Decode-only (implemented from Knauf rev. 3.23 and cross-checked in host unit tests against Signal K's `0x84.ts` for every field combination; not yet verified against a live bus capture, and `95` is not decoded by Signal K's parser).
- Extracts magnetic heading (using `9C` rules, wrapped into `0..360`), target heading (`((V & 0xC) >> 2) * 90 + XY / 2` °, half-degree precision; values ≥ 360 are omitted), signed rudder angle (`RR` in degrees, positive = starboard / steer right, `0xFE` = 2° left, converted to radians matching Signal K `steering.rudderAngle`), and autopilot state (`standby`, `auto`, `wind`, `route` from `Z`).
- `84` and `95` publish to the same `navigation.headingMagnetic` and `steering.rudderAngle` paths as `9C` (and `89` for heading). Own-source loop prevention ensures values published from `84`/`95` never bounce back onto the bus as `89`/`9C`.
- Receiving `84` or `95` does **not** pause the bridge's `89`/`9C` transmission (`auto` detects native senders per datagram type, and displays such as the ST50 read heading from `89`; whether `84` should pause `9C` remains an open question pending a real autopilot bus capture).

### Waypoint name (`82`) and navigation (`85`)
- Decode-only (Knauf rev. 3.23; not yet verified against a live bus capture).
- **`82`:** Verifies all three complement bytes (`xx = 0xFF − XX`, etc.) and strips leading `0` characters while keeping at least one character and preserving trailing zeros (so `WP10` stays `WP10`, `0999` becomes `999`).
- **`85`:** Verifies the `yf = 0xFF − YF` check byte. Cross-track error, bearing (true or magnetic per `U & 8`), and distance are published only when their validity bits in `F` are set. Uses the standard Signal K specification paths (`nextPoint.bearingTrue` / `nextPoint.bearingMagnetic`).

### GPS position (`50`, `51`, `58`), time/date (`54`, `56`), and fix (`57`, `A5`)
- Implemented from Knauf rev. 3.23 (not yet verified against a live bus capture).
- **`50` / `51` / `54` / `56`** are opt-in for transmit (`p_XX = 0` by default) so firmware updates never inject unexpected GPS traffic onto a boat's bus.
- Out-of-range coordinates (minutes ≥ 60, |lat| > 90, |lon| > 180) and impossible dates (including leap-year validation) are rejected as invalid.
- **`57` and `A5`:** Publish `navigation.gnss.satellites`. Only the 10-byte `A5 57` form of `A5` is decoded; other `A5` forms are ignored without counting as length errors. Raw HDOP (`DD` / `HH`) and quality bits are decoded internally but not published because their SeaTalk scaling is undocumented.

### Magnetic variation (`99`)
- SeaTalk encodes variation as signed degrees **positive West**; Signal K uses radians **positive East**, so the sign is inverted in both directions.
- Opt-in for transmit (`p_99 = 0` by default). Because Signal K typically sends variation only when it changes, `99` stays valid for up to **10 minutes** (matching the magnetic fallback timeout) and stops immediately on a Signal K `null`.
- Foreign `99` datagrams forwarded to Signal K also feed the bridge's [magnetic fallback](architecture.md#magnetic-fallback-mag_fallback).

### Planned / future
- **`86` (keystrokes):** Autopilot control (`Auto`, `Standby`, `-1`, `+1`, `-10`, `+10`) via Signal K PUT handlers at `HIGH` priority.
- **NMEA 0183 / `$STALK`:** Standalone TCP/UART `$STALK` raw stream and NMEA 0183 sentence output.
