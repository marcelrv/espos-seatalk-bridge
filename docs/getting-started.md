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

### The SeaTalk overview tab

The **SeaTalk** tab gives you the complete picture on one screen: the bus state, a live table with one row per datagram type, per-path Signal K counts, and a summary of your bridge and hardware settings at the bottom.

In the top menu bar, a coloured **status dot** next to **SeaTalk** shows live bus activity from any page: **green** = receiving and sending, **blue** = receiving only, **violet** = sending only, **yellow** = idle or sending paused, **red** = bus fault or status unavailable (hover or focus the tab for the exact reason).

![Live SeaTalk overview tab showing per-datagram status](images/seatalk-tab.png)

- **Bold values** differ from the factory default, so any customization stands out immediately.
- **Click any value** to jump straight to the matching section on the **Config** page (then pick the datagram's tab).
- **Live columns** refresh every 3 seconds:
  - **From the bus** shows whether another SeaTalk instrument is actively transmitting that type, how many datagrams have been received, and when the last one arrived.
  - **To the bus** shows whether the bridge is sending it, holding it back because another instrument is already talking (`held: other device sending`), or waiting for fresh Signal K data (`no fresh value from Signal K`).
- **Signal K section** (below the datagram table) shows per Signal K path how many updates arrived, how many were used, why any were ignored (`own` loop prevention, `filtered` by `$source`, `stale` timestamp, or `bad` value), and how many values were published — directly answering *"why is this datagram not being sent?"*.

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

*Decode-only datagrams (such as autopilot status `84`/`95`) only offer `off`, `to_sk`, and `auto`. All modes default to `auto` except `A2` (arrival, `m_a2`), which defaults to `off`: its notifications use the paths of Signal K's own course provider and can make a chart plotter such as Freeboard-SK advance the route, so turn it on only when no Signal K course provider manages the route (see [arrival notifications](architecture.md#destination-name-a1-and-arrival-notifications-a2)). The alarm and man overboard types (`36`, `66`, `68`, `6E`) are on, so a man overboard reaches Signal K without configuration; keep `m_36` (cancel) on whenever `m_6e` is, or a man overboard is never cleared from the bus (see [alarm notifications](architecture.md#alarm-and-man-overboard-notifications-00-66-84-68-6e-36)).*

#### Other useful settings

- **Send period (`p_XX`):** How often (in ms) to transmit a datagram onto the bus. Set `0` to disable sending. GPS position (`50`/`51`), time/date (`54`/`56`), magnetic variation (`99`), and waypoint navigation (`85`/`82`) default to `0` (opt-in) so the bridge does not add unexpected traffic to your bus. **Before relying on Track mode**, enable `p_85` with the autopilot in **STANDBY** and check on a SeaTalk display (or the autopilot's own display) that the cross-track side is right on both sides of the track: the cross-track error sign is not yet verified against a real autopilot. See the [`85` safety note](datagrams.md#waypoint-name-82-and-navigation-85).
- **Source filter (`src_*`):** Optional Signal K `$source` filter (for example, to pick a specific NMEA 2000 wind sensor when multiple sensors publish to the same path). Leave empty to accept any source except the bridge itself. There is one per instrument value, plus `src_position` (`50`/`51`), `src_datetime` (`54`/`56`), `src_variation` (`99` and the magnetic fallback) and `src_course` (all course paths of `85`/`82`; it also picks the course family). See [source filters](architecture.md#source-filters-src_).
- **Value timeout (`stale_ms`):** Default `5000 ms`. If a Signal K value stops updating, the bridge stops sending it so your SeaTalk display blanks instead of showing a frozen number.
- **Magnetic from true (`mag_fallback`):** Enabled by default. If magnetic heading or COG is missing, the bridge calculates it from true heading/COG minus `navigation.magneticVariation`.
- **Substitutes (`stw_from_sog`, `hdg_from_cog`):** Optionally feed GPS SOG into boat speed (`20`) or COG into heading (`89`/`9C`), either as `fallback` (only when the primary sensor is stale) or `replace` (always). In `auto` mode, a native log or compass on the bus still wins.
- **Quiet bus before sending (`idle_us`) & random extra wait (`jitter_us`):** Default `30 ms` + `0–4 ms`. Do not lower `idle_us` below `24 ms` — Raymarine ST50 instruments wait ~26 ms before talking and can be starved or livelocked if the bridge talks sooner.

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
| 4 | **Red, blinking** | Signal K connected, but SeaTalk bus is held low or failed to start |
| 5 | **Yellow, solid** | Signal K connected, no SeaTalk bus traffic in the last 5 s |
| 6 | **Green, solid** | Signal K connected and SeaTalk bus data flowing |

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

Open `http://<device>.local/api/v1/seatalk` in a browser (or check `espos.<hostname>.seatalk.*` in Signal K Data Browser, updated every 10 s). Look for:
- `"running": true`
- `"bus_held_low": false`
- `"no_echo_pause": false`
- `"rx_datagrams"` or `"tx_ok"` incrementing with `"rx_errors": 0`

### Common issues

| Symptom | Likely cause & fix |
|---|---|
| RGB LED blinking **red** (`bus_held_low: true`) | No 12 V on the SeaTalk bus (e.g., powered by USB only), a short on DATA, or wrong RX/TX inversion setting. Check 12 V power and wiring ([connecting.md](connecting.md)). |
| `no_echo_pause: true` | The bridge tried to transmit but did not hear its own echo back on RX. Usually means no 12 V bus supply or a wiring fault on the TX/RX interface. |
| RGB LED shows red instead of green | Different WS2812 color order on your board. Change `rgb_led_order` between `rgb` and `grb` in **Config → SeaTalk hardware** and restart. |
| Bridge stopped starting the bus after a pin edit | An invalid or reserved GPIO was configured. The web UI remains reachable so you can fix the pin in **Config → SeaTalk hardware** and restart. |
| Signal K value not appearing on SeaTalk display | Check the **SeaTalk** tab: verify `mode` allows sending, `Send period` is non-zero, `From the bus` does not show another device holding it in `auto` mode, and `To the bus` does not say `no fresh value from Signal K`. |
