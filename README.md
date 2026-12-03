# espos-seatalk-bridge

A bidirectional **Raymarine SeaTalk 1 ↔ Signal K** bridge for ESP32 and ESP32-S3 boards, built on [espOS](https://github.com/signalk-espOS/espOS) (ESP-IDF 6).

Connect legacy Raymarine / Autohelm SeaTalk 1 instruments (such as ST50/ST60 displays, depth, wind, log, compass, GPS, and autopilots) to a Signal K server over Wi-Fi — with automatic loop prevention, polite bus sharing, magnetic fallback, OTA updates, and a built-in web UI.

![Live SeaTalk overview tab in the device web UI](docs/images/seatalk-tab.png)

## Key features

- **Bidirectional bridging** for depth, apparent wind, boat speed (STW), trip & total log, water temperature, SOG, COG, compass heading, rudder angle, GPS position/time/date, magnetic variation, and waypoint navigation; the instrument lamp level is received and can be set from Signal K (opt-in); GPS fix info, autopilot status, the destination waypoint name and arrival, and instrument alarms and man overboard (as Signal K notifications) are received only. See the [full datagram reference](docs/datagrams.md).
- **Safe, polite bus sharing** — uses hardware UART 9-bit framing with per-byte self-echo collision detection, waits for native Raymarine instruments to go first, and holds TX released at boot so it never jams your bus.
- **Zero-config defaults (`auto` mode)** — forwards SeaTalk instruments to Signal K automatically and only transmits Signal K data onto the bus when no native SeaTalk instrument is already sending that datagram.
- **Built-in web UI** — live per-datagram status table, per-type direction and send-rate controls, `$source` filters, SOG/COG substitutes, and automatic or one-click OTA firmware updates.

## Hardware options

To use the bridge you need an **ESP32** (rev 3+, e.g. ESP32-WROOM-32E) or **ESP32-S3** board and a **12 V ↔ 3.3 V SeaTalk 1 electrical interface**:

- **DIY interface:** Build a simple optocoupler/transistor level shifter (6N137 or PC817 + BC547) using the schematic and bench-test guide in [docs/hardware.md](docs/hardware.md).
- **Protected ESP32-S3 boards:** A few custom ESP32-S3 SuperMini boards (**SeaTalk S3 Remote**) have been designed with additional marine protection features — reverse-polarity protection (SS14), a 0.5 A resettable PTC fuse, TVS surge protection (SMBJ16A), a 5 V switching buck converter, switchable RX/TX activity LEDs, and dual daisy-chain screw terminals inside a compact 3D-printed enclosure. If you are interested in a board, please email [marcel@verpaalen.com](mailto:marcel@verpaalen.com) for availability.

![SeaTalk S3 Remote rev B boards and 3D-printed enclosure](docs/images/seatalk-s3-boards.jpg)

## Quick start

1. **Flash the firmware** over USB from your browser using the [espOS Web Flasher](https://signalk-espos.github.io/signalk-espos-manager/flash/) or **signalk-espos-manager** (**New board**).
2. **Connect to your SeaTalk 1 bus** following [docs/connecting.md](docs/connecting.md) (check voltages first!).
3. **Join Wi-Fi & approve in Signal K** — connect to `espOS-xxxx`, pick your boat's Wi-Fi at `http://192.168.4.1`, and approve the device in Signal K **Security → Access Requests**.
4. **Check live status** at `http://<device>.local/` under the **SeaTalk** tab.

See [docs/getting-started.md](docs/getting-started.md) for the complete step-by-step setup, configuration, status LED guide, and troubleshooting.

## Documentation

Choose the guide that fits what you want to do:

| Audience | Guide | What it covers |
|---|---|---|
| **Using the bridge** | [Getting Started](docs/getting-started.md) | Flashing, Wi-Fi & Signal K setup, web UI & configuration, status LEDs, OTA updates, troubleshooting |
| **Wiring to your boat** | [Connecting to SeaTalk 1](docs/connecting.md) | 3-pin SeaTalk connector pinout, wire colors, multimeter safety checks, board default GPIOs |
| **Building hardware** | [Hardware & Bus Guide](docs/hardware.md) | SeaTalk 1 electrical bus, schematics (6N137 / PC817 / protected S3), TX safety rules, power/USB notes, bench test plan |
| **Understanding how it works** | [Architecture & Protocol](docs/architecture.md) | SeaTalk 1 framing, 5-layer stack, 9-bit UART parity trick, polite bus timing, 3-layer loop prevention, stale & magnetic fallbacks |
| **Supported data** | [Datagram Reference](docs/datagrams.md) | Every supported SeaTalk 1 datagram, Signal K mapping, direction, default rates, and special rules |
| **Developing & contributing** | [Development Guide](docs/development.md) | Building firmware (Linux/macOS/Windows), Web UI (Vite), host unit tests, bench console, HTTP API, releases |
| **Reusing the stack** | [espos_seatalk Component](components/espos_seatalk/README.md) | Standalone ESP-IDF component (`st_phy`, `st_link`, `st_codec`, `st_sched`, `st_core`, optional `st_sk`) |

## Project status

Tested on the bench with a Raymarine ST50 Multi display and `signalk-server`:
- PHY self-test and extended soak runs on a real bus (0 RX errors under Wi-Fi and flash stress);
- Signal K → SeaTalk verified on the ST50 for depth, wind, speed, SOG, COG, and heading;
- SOG/COG substitutes (`stw_from_sog`, `hdg_from_cog`) and stable heap over time.

SeaTalk → Signal K is implemented and unit-tested, and awaiting extended on-boat testing with transmitting SeaTalk instruments.

## License

Apache-2.0 ([LICENSE](LICENSE)), the same as espOS. Every source file carries SPDX headers; [REUSE.toml](REUSE.toml) covers files that cannot.
