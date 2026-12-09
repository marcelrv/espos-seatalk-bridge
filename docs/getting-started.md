# Getting Started

This guide walks you through flashing the firmware, connecting the bridge to your boat's Wi-Fi and Signal K server, configuring datagrams in the web UI, and checking that everything works.

> **Wiring to the boat?** See [Connecting to SeaTalk 1](connecting.md) for the 3-pin connector pinout, wire colors, and voltage checks before plugging into your instruments.

---

## 1. What you need

- **An ESP32 or ESP32-S3 board** (4 MB, 8 MB, or 16 MB flash). Classic ESP32 boards need chip revision 3 or later (e.g., ESP32-WROOM-32E) for signed OTA updates.
- **A SeaTalk 1 electrical interface** between the 12 V single-wire SeaTalk bus and 3.3 V UART pins (either a custom board such as the SeaTalk S3 Remote, or a DIY interface built from [hardware.md](hardware.md)).
- **A Signal K server** on your boat's Wi-Fi network.

---

## 2. Flash the firmware

Pick whichever method is easiest:

- **Browser (easiest):** Connect the board via USB and flash directly from Chrome or Edge using the [espOS Web Flasher](https://signalk-espos.github.io/signalk-espos-manager/flash/).
- **From Signal K:** If you run **signalk-espos-manager** on your Signal K server, use **New board** to flash and provision the device.
- **Command line (`esptool`):** Download `<name>-<chip>-v<ver>-merged.bin` from GitHub Releases and flash at offset `0x0`:
  ```sh
  esptool.py --port /dev/ttyACM0 write_flash 0x0 espos-seatalk-bridge-esp32s3-vX.Y.Z-merged.bin
  ```

---

## 3. Join Wi-Fi and approve in Signal K

1. Power the board (USB or 12 V SeaTalk power). On first boot it starts a temporary setup Wi-Fi access point named `espOS-xxxx` (the RGB status LED blinks **blue** if fitted).
2. Connect your phone or laptop to `espOS-xxxx` and open `http://192.168.4.1`.
3. Select your boat's Wi-Fi network, enter its password, and save. The board reboots and joins the boat network.
4. Reconnect your phone or laptop to the boat Wi-Fi.
5. Open your Signal K server's web UI, go to **Security → Access Requests**, and approve the new `espos-xxxx` device.

Once approved, the device web UI is available at `http://<device>.local/` (for example `http://espos-b270.local/`).

---

## 4. Using the web UI

### The SeaTalk card on the Status page

The **Status** page, the first page you see, has a **SeaTalk** card below the Wi-Fi, Signal K and device cards. It sums up the bus in plain words:

- **Bus:** running or stopped, and what the bridge does on it: receiving, sending, *receive only* (setting `rx_only`), *TX paused: no echo from the bus*, *TX stopped: this board hears nothing on the bus (check the RX wiring)*, *bus held low*, or *sending paused* from the bench console.
- **Traffic** and **Problems:** datagrams received and sent per second, and receive errors, collisions and dropped datagrams per minute, over the last minute (plus the totals since start). A rising rate stands out more than a large total.
- **Signal K:** values published and received, and how many types set to `to_bus` or `both` are waiting for fresh Signal K data.
- **Warnings** for anything that needs a look, and links to the SeaTalk page, its datagram table and the settings.

### The SeaTalk overview tab

The **SeaTalk** tab gives you the complete picture on one screen: the bus state, a live table with one row per datagram type, per-path Signal K counts, and a summary of your bridge and hardware settings at the bottom.

In the top menu bar, a coloured **status dot** next to **SeaTalk** shows live bus activity from any page: **green** = traffic on the bus (receiving, with or without sending), **blue** = sending only, **yellow** = idle, sending paused or no echo, **red** = bus stopped, bus held low, the board hears nothing on the bus, or status unavailable (hover or focus the tab for the exact reason).

![Live SeaTalk overview tab showing per-datagram status](images/seatalk-tab.png)

- **Bold values** differ from the factory default, so any customization stands out immediately.
- **Click any value** to jump straight to the matching section on the **Config** page (then pick the datagram's tab).
- **Change many types at once:** tick the types in the table (the box in the header selects all shown types; with **only changed** ticked, the hidden types are not selected and stay as they are), pick a mode and click **Apply**. All selected types change in one save. A type that can't do the chosen mode gets the closest one it can (a receive-only type gets `to_sk` instead of `to_bus` or `both`), and the message says so. A type that is off by default (such as 9E and A2, which can make a chart plotter advance its route) is only switched on after a second question that shows why it is off; Cancel leaves it off. **Reset to defaults** puts the mode and send period of the selected types back to their defaults. Then change the one or two types you want different. Above the table, **Modes now** shows the current mix (for example `32 auto · 3 off`).
- **Live columns** refresh every 3 seconds:
  - **From the bus** shows whether another SeaTalk instrument is actively transmitting that type, how many datagrams have been received, and when the last one arrived.
  - **To the bus** shows whether the bridge is sending it, holding it back because another instrument is already talking (`held: other device sending`), or waiting for fresh Signal K data (`no fresh value from Signal K`).
- **Signal K section** (below the datagram table) shows per Signal K path how many updates arrived, how many were used, why any were ignored (`own` loop prevention, `filtered` by `$source`, `stale` timestamp, or `bad` value), and how many values were published — directly answering *"why is this datagram not being sent?"*.

### Recording bus traffic for a bug report

Is an instrument not working with the bridge: a datagram not decoded, a wrong value, an instrument ignoring what the bridge sends? Record the bus while it happens and attach the file to a [GitHub issue](https://github.com/marcelrv/espos-seatalk-bridge/issues), with a sentence about what happened and the instrument models. The **Record bus traffic** card on the **SeaTalk** tab does it:

1. Choose the options, then press **Start**:
   - **Length:** 1, 5 or 15 minutes, or until stopped.
   - **When full:** *keep the first* stops when the memory is full; *keep the latest* drops the oldest lines instead, so you can leave it running, make the problem happen and press **Stop**.
   - **Include what the bridge sends** (on by default): the datagrams the bridge sends and its collisions, needed when the question is whether an instrument reacts to them.
   - **Leave out position** (off by default): leaves out the position (`50`, `51`, `58`) and the waypoint names and positions (`82`, `9E`, `A1`, `A2`), if you don't want to share where you are.
2. While it records, type what you do into **Marker** and press **Add marker** ("pressed +10 on the ST2000", "lamp to 3 on the ST60"). It adds a line to the file, so the press can be matched to the datagrams around it.
3. Press **Stop**, then **Download**. You get `seatalk-<device>-<date>-<time>.txt`.

The file is plain text: one line per datagram with the time in ms since the start, the kind, the bytes, and the type's name with what the bridge decodes from it (in degrees, knots, nautical miles, metres and °C); the bridge's and espOS's versions, the device name, the `seatalk` and `seatalk_hw` settings as they were at the start and the bus counters at the start and the end in the header. No Wi-Fi details, keys or Signal K token; look through it before you post it. Every datagram received is in it, also the ones the bridge cannot decode, and the incomplete ones and the ones with a doubtful byte:

```text
# ms      dir    bytes                          note
0         RX     10 01 02 92                   wind_angle: wind_angle_apparent=-31.0 deg
120       RX     85 F6 FF 22 B2 41 4F 00 B0    waypoint_nav: cross_track_error=-40.950 nm, waypoint_bearing_magnetic=197.0 deg, waypoint_distance=105.100 nm
236       TX     20 01 52 00                   stw: speed_through_water=8.20 kn
240       COL    20 01                         collision
410       INC    85 06                         incomplete (cut off)
2210      MARK   pressed +10 on the ST2000
```

`RX` is received, `TX` sent by the bridge, `COL` a send that collided and `NOECHO` one that did not come back (both with the bytes that left), `FLAG` received with a doubtful byte, `INC` cut off, `MARK` a marker.

The recording is kept in the device's memory only: 256 KB on boards with PSRAM (about 20 000 datagrams, 15 to 30 minutes of a busy bus), and up to 24 KB on boards without it, as much as the memory can spare (a few minutes). It is lost on a restart; **Clear** frees the memory. Recording only listens, so it is safe in every mode; together with **Receive only** it is the safe way to look at an unknown installation.

### Configuring the bridge (`Config → SeaTalk bridge`)

The defaults work out of the box for most boats, so you normally do not need to change anything. When you do want to customize behavior, open **Config → SeaTalk bridge** (`seatalk`):

![Config page with SeaTalk bridge settings](images/config-page.jpg)

#### Per-datagram mode

Every supported datagram type has its own `mode`:

| Mode | Bus → Signal K | Signal K → Bus | When to use |
|---|---|---|---|
| **`auto`** *(default)* | Always | Only while no other bus device has sent this type in the last 10 s | Best for most boats: native SeaTalk instruments win automatically, and Signal K fills in any missing instruments. |
| **`to_sk`** | Always | Never | Receive-only for a specific instrument (good for initial testing). |
| **`to_bus`** | Never | Always | Push Signal K data onto the bus without forwarding bus traffic back. |
| **`both`** | Always | Always | Both directions without the 10 s native-device hold (echo and `$source` loop prevention still protect against loops). |
| **`off`** | Never | Never | Ignore this datagram type completely. |

*Decode-only datagrams (such as autopilot status `84`/`95`) only offer `off`, `to_sk`, and `auto`. All modes default to `auto` except `A2` (arrival, `m_a2`) and `9E` (waypoint position, `m_9e`), which default to `off`: they publish on the paths of Signal K's own course provider, and an arrival can make a chart plotter such as Freeboard-SK advance the route, so turn them on only when no Signal K course provider manages the route (see [arrival notifications](architecture.md#destination-name-a1-and-arrival-notifications-a2)). The autopilot's turn confirmations (`83`, `track_confirm`) are off by default too. The alarm and man overboard types (`36`, `66`, `68`, `6E`, `83`) are on, so a man overboard reaches Signal K without configuration; keep `m_36` (cancel) on whenever `m_6e` is, or a man overboard is never cleared from the bus (see [alarm notifications](architecture.md#alarm-and-man-overboard-notifications-00-66-84-68-6e-36)).*

#### Other useful settings

- **Send period (`p_XX`):** How often (ms) the bridge sends this type. Every type has a default and goes on the bus while Signal K has a fresh value and no other device sends it; `0` (or mode `to_sk`/`off`) stops it. A period already stored on the board keeps its value after an update. For `85`: check the cross-track side with the autopilot in **STANDBY** before using Track mode ([safety note](datagrams.md#waypoint-name-82-and-navigation-85)).
- **Receive only (TX off) (`rx_only`):** Off by default. When on, the bridge sends nothing on the bus: no Signal K values, no autopilot keys or lamp level, no self-test; it keeps receiving and publishing to Signal K. Applies within a fraction of a second (a datagram already going out finishes). Use it to check a new or rewired board before it may send ([safe first connection](connecting.md#safe-first-connection-checklist)). Independently of it, the bridge stops sending by itself when it can't hear the bus (`tx_state: "deaf"`, see [troubleshooting](#common-issues)).
- **Source filter (`src_*`):** Optional Signal K `$source` filter (for example, to pick a specific NMEA 2000 wind sensor when multiple sensors publish to the same path). Leave empty to accept any source except the bridge itself. There is one per instrument value, plus `src_position` (`50`/`51`), `src_datetime` (`54`/`56`), `src_variation` (`99` and the magnetic fallback) and `src_course` (all course paths of `85`/`82`; it also picks the course family). See [source filters](architecture.md#source-filters-src_).
- **Value timeout (`stale_ms`):** Default `5000 ms`. If a Signal K value stops updating, the bridge stops sending it so your SeaTalk display blanks instead of showing a frozen number.
- **Magnetic from true (`mag_fallback`):** Enabled by default. If magnetic heading or COG is missing, the bridge calculates it from true heading/COG minus `navigation.magneticVariation`.
- **Substitutes (`stw_from_sog`, `hdg_from_cog`):** Optionally feed GPS SOG into boat speed (`20`) or COG into heading (`89`/`9C`), either as `fallback` (only when the primary sensor is stale) or `replace` (always). In `auto` mode, a native log or compass on the bus still wins.
- **Lamp level from Signal K (`lamp_put`):** Off by default. Lets Signal K set the instruments' lamp (backlight) level; see [below](#lamp-level-from-signal-k). `m_30` only governs receiving the level from the bus.
- **Autopilot keys from Signal K (`ap_put`):** Off by default. **Steers the boat:** lets Signal K send autopilot keys (Auto, Standby, Wind, Track, ±1, ±10, tack); see [below](#autopilot-keys-from-signal-k).
- **Quiet bus before sending (`idle_us`) & random extra wait (`jitter_us`):** Default `30 ms` + `0–4 ms`. Do not lower `idle_us` below `24 ms` — Raymarine ST50 instruments wait ~26 ms before talking and can be starved or livelocked if the bridge talks sooner.

#### Lamp level from Signal K

The lamp (backlight) level the instruments share with datagram `30` is published on `environment.seatalk.lampLevel` (`0` = off to `3`), a bridge-specific path (Signal K has none for it), whenever an instrument on the bus sends it and `m_30` forwards it (`to_sk`, `both` or `auto`).

With **`lamp_put`** on (group *30 lamp*, **off by default**) the bridge also accepts a Signal K PUT on that path and sends `30 00 0Y` to the bus **once** (not on a timer); the other instruments follow it. Through the Signal K server's REST API, with a token of a user that may write:

```sh
TOKEN=$(curl -s -X POST http://<server>:3000/signalk/v1/auth/login \
  -H 'Content-Type: application/json' -d '{"username":"<user>","password":"..."}' | jq -r .token)
curl -s -X PUT http://<server>:3000/signalk/v1/api/vessels/self/environment/seatalk/lampLevel \
  -H "Authorization: Bearer $TOKEN" -H 'Content-Type: application/json' -d '{"value": 2}'
```

Over plain `http://` the password and the token cross the network unencrypted, so anyone on the same Wi-Fi can read them. Use `https://` if your Signal K server has TLS enabled, and log in as a user that only has the write permission this needs, not as the admin.

- The server routes the PUT to the bridge only after the bridge has published the path on its current connection, which it does (`null` while the level is unknown) on every connect while `lamp_put` is on.
- When more than one device publishes `environment.seatalk.lampLevel` to the same server (for example two bridges on one bus), the server answers a PUT without a source with 400 "there are multiple sources for the given path". Name the bridge that should send it: `-d '{"value": 2, "source": "<bridge-source>"}'`. The sources are the keys of `values` in `GET http://<server>:3000/signalk/v1/api/vessels/self/environment/seatalk/lampLevel`; a bridge's source looks like `espos-5034.XX` (its device name, as in its log line "own Signal K source"). Pick the one with `lamp_put` on. With a single publisher the example above works as is.
- A level other than a whole number 0 to 3 is answered 400; a bus that is stopped (held low, no echo) or a full send queue 502; with `lamp_put` off 405.
- 200 means the datagram was queued: a command that cannot go out within 2 s is dropped, never sent late. The `once_sent`, `once_dropped` and `once_expired` counters in `/api/v1/seatalk` are totals over all one-off sends: they show how many went out, were dropped or expired, not which outcome a particular command had.
- `m_30` only governs receiving; sending is `lamp_put` alone. Whether all instruments accept a `30` from another device is still to be checked on the bench (see the [`30` notes](datagrams.md#lamp-level-30)).

#### Autopilot keys from Signal K

With **`ap_put`** on (group *84 autopilot_status*, **off by default**) the bridge acts as an autopilot remote: each Signal K PUT sends **one** key press (`86`) to the pilot, never repeated. Not yet tested with a real autopilot: try it in harbour, or with the pilot in standby, before relying on it. The paths and values are those of the `signalk-autopilot` plugin, so apps that work with that plugin work with the bridge; **don't run both for the same pilot**.

| PUT path | Values | Key |
|---|---|---|
| `steering.autopilot.state` | `"auto"`, `"standby"`, `"wind"`, `"route"` | Auto, Standby, Wind (Standby + Auto), Track |
| `steering.autopilot.actions.adjustHeading` | `-10`, `-1`, `1`, `10` | −10, −1, +1, +10 |
| `steering.autopilot.actions.tack` | `"port"`, `"starboard"` | tack to port / starboard |

```sh
curl -s -X PUT http://<server>:3000/signalk/v1/api/vessels/self/steering/autopilot/actions/adjustHeading \
  -H "Authorization: Bearer $TOKEN" -H 'Content-Type: application/json' -d '{"value": -10}'
```

(`$TOKEN` as for the [lamp level](#lamp-level-from-signal-k), from a user with write permission.)

- **200 means the key was queued**, not that the pilot acted on it. Whether it did shows afterwards in `GET /api/v1/seatalk` → `ap` (`last_result`: `queued`, `waiting`, `confirmed`, `not_taken`, `no_status`, `unchecked`, `dropped`, `expired`) and in the bridge's log, checked against the pilot's next status (`84`) within 3 s.
- A value not in the table is answered 400; a PUT while the previous key is still on its way, a stopped bus or a full queue 502; with `ap_put` off 405.
- A key that cannot go out within 1 s is dropped, never sent late. A key that collides with another device is **not** retried (the pilot might have taken it, and acting twice on `+10` turns 20°). `not_taken` and `dropped` are no proof that the pilot did nothing: check the pilot's actual mode and heading before sending another key.
- The paths are announced while `ap_put` is on, so the server can route the PUTs to the bridge. **A server running the `signalk-autopilot` plugin answers a PUT on these paths itself** (for example 400 "Autopilot not in auto or wind mode") unless the request names the bridge as its source: `-d '{"value": -10, "source": "<bridge-source>"}'` (the bridge's source is a key of `values` in `GET http://<server>:3000/signalk/v1/api/vessels/self/steering/autopilot/state`, which the bridge announces while `ap_put` is on, or its device name from its log line "own Signal K source", like `espos-5034.XX`). Apps that don't send a source then drive the plugin's pilot, not the bridge. With another bridge publishing the same paths, name the source too.

### Hardware settings (`Config → SeaTalk hardware`)

Open **Config → SeaTalk hardware** (`seatalk_hw`) only if your board uses non-default wiring or you want to adjust LEDs:

- **SeaTalk RX / TX pins & inversion:** Pre-configured for the target chip (see [connecting.md](connecting.md#default-gpio-pins)). Restart required after changes. Pins reserved by flash/PSRAM, or strapping/USB pins other than the build defaults, are refused to keep the web UI reachable for recovery.
- **RX/TX lights (`led_en_pin`, `led_act_hi`, `leds`):** Enable or toggle the board's bus activity LEDs (`leds` applies immediately).
- **RGB status LED (`rgb_led_pin`, `rgb_led_bright`, `rgb_led_order`):** Set pin (`-1` = none), brightness (`0–100 %`, default `5`, applies immediately), and color order (`rgb` or `grb` — if green looks red, switch this and restart).

---

## 5. Status LEDs

On boards with an addressable RGB status LED (such as the ESP32-S3 SuperMini on GPIO 48), the LED shows the highest-priority condition:

| Priority | RGB LED | Meaning |
|---|---|---|
| 1 | **Blue, blinking** | Setup portal / Wi-Fi access point active (`espOS-xxxx`) |
| 2 | **Red, solid** | No Wi-Fi connection (no network route) |
| 3 | **Orange, solid** | Wi-Fi connected, waiting for Signal K connection / approval |
| 4 | **Red, blinking** | Signal K connected, but SeaTalk bus is held low, the bridge can't hear the bus (`tx_state: "deaf"`), or the bus failed to start |
| 5 | **Yellow, solid** | Signal K connected, but nothing on the SeaTalk bus for 5 minutes, or sends without an echo |
| 6 | **Green, solid** | Signal K connected and SeaTalk bus data flowing (received, or own sends confirmed by their echo) |
| – | **Dim white, solid** | Starting up, before the first state above is known (normally a few seconds at most). If it stays, start-up is hanging |
| – | **Off** | Restarting (OTA, settings, health watchdog, restart from the web UI), or no power. An orderly restart turns the LED off (best effort: skipped if an LED update is stuck for 100 ms). After a crash, a watchdog or brownout reset the LED keeps its colour until start-up clears it, early in the boot |

On boards with separate bus activity LEDs (such as the SeaTalk S3 Remote), the **green RX LED** blinks on all bus traffic (including the bridge's own transmissions, since SeaTalk echoes TX on the shared wire) and the **red TX LED** blinks when the bridge transmits.

*(On ESP32-S3 SuperMini modules, the separate **red** power LED and **blue** TP4054 charge LED next to the USB port are hardware-driven and not controlled by the firmware; the blue LED normally blinks ~1 Hz when no battery is connected.)*

---

## 6. Firmware updates (OTA)

The bridge checks for new releases automatically after boot and every 24 hours by default (configurable via `check_h`, 1–168 hours, in the **OTA** settings) via the project's OTA manifest:

`https://raw.githubusercontent.com/marcelrv/espos-seatalk-bridge/ota-manifest/manifest.json`

Open the **OTA** tab in the web UI to click **Install** when a newer release is available, or tick **Install automatically**. If you use **signalk-espos-manager** on your Signal K server, its **Fix this** button can also route updates through the Signal K server.

---

## 7. Verifying & troubleshooting

### Quick health check

Open `http://<device>.local/api/v1/seatalk` in a browser. Look for (only this API has the bus state; Signal K gets the counters under `espos.<hostname>.seatalk.*`, see [development.md](development.md)):
- `"running": true`
- `"bus_held_low": false`
- `"tx_state": "ok"` (or `"rx_only"` when you turned on **Receive only**)
- `"rx_datagrams"` or `"tx_ok"` incrementing with `"rx_errors": 0`

### Common issues

| Symptom | Likely cause & fix |
|---|---|
| RGB LED blinking **red** (`bus_held_low: true`) | No 12 V on the SeaTalk bus (e.g., powered by USB only), a short on DATA, or wrong RX/TX inversion setting. Check 12 V power and wiring ([connecting.md](connecting.md)). |
| `tx_state: "no_echo"` (`no_echo_pause: true`) | The bridge tried to transmit but did not hear its own echo back on RX. Usually means no 12 V bus supply or a wiring fault on the TX/RX interface. The bridge pauses sending, 5 s at first and longer (up to 5 min) when it keeps happening. |
| `tx_state: "deaf"`, RGB LED blinking **red**, Signal K notification `seatalkDeaf` | Sends get no echo and the bridge receives nothing at all: its RX path is dead (wiring, RX pin, `invert`, or the interface's RX side). It stops sending, so it cannot disturb the bus, and starts again by itself once it hears a valid datagram. Check `rx_bytes`: if it stays 0 while other devices talk, fix the RX side. |
| RGB LED shows red instead of green | Different WS2812 color order on your board. Change `rgb_led_order` between `rgb` and `grb` in **Config → SeaTalk hardware** and restart. |
| Bridge stopped starting the bus after a pin edit | An invalid or reserved GPIO was configured. The web UI remains reachable so you can fix the pin in **Config → SeaTalk hardware** and restart. |
| An instrument does not work with the bridge | Record the bus while it happens ([Recording bus traffic](#recording-bus-traffic-for-a-bug-report)) and attach the file to a GitHub issue. |
| Signal K value not appearing on SeaTalk display | Check the **SeaTalk** tab: verify `mode` allows sending, `Send period` is non-zero, `From the bus` does not show another device holding it in `auto` mode, and `To the bus` does not say `no fresh value from Signal K`. |
