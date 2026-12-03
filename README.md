# espos-seatalk-bridge

A Raymarine SeaTalk 1 <-> Signal K bridge for ESP32 and ESP32-S3 boards, built on
[espOS](https://github.com/signalk-espOS/espOS) (ESP-IDF 6).

It bridges SeaTalk 1 datagrams (depth, apparent wind, boat speed, log, water
temperature, SOG, COG, compass heading, rudder angle, lamp level) to and from a
Signal K server over Wi-Fi, with automatic loop prevention, magnetic fallback,
and configurable per-datagram direction and send rates in the device web UI.

## What you need

* **An ESP32 or ESP32-S3 board** (4 MB, 8 MB, or 16 MB flash). Classic ESP32
  needs chip revision 3 or later (e.g., ESP32-WROOM-32E) for signed OTA updates.
* **A SeaTalk 1 electrical interface** (transistor/optocoupler level shifter
  between the 12 V single-wire SeaTalk DATA line and 3.3 V UART RX/TX). See
  [docs/hardware.md](docs/hardware.md) for schematics and TX safety rules.

### Default pins

The settings under **SeaTalk hardware** (`seatalk_hw`) in the device's web UI
start at these pins, and the page shows this build's defaults. Change them only
if your board is wired differently, then restart: a wrong TX pin can hold the
whole bus. Pins reserved by flash or PSRAM, and strapping or USB pins other
than this build's defaults, are refused and logged, leaving the web UI
reachable for recovery.

The same page sets the RGB status LED: `rgb_led_pin` (`-1` = none), `rgb_led_bright`
(0-100 %, 0 = off, default 5) and `rgb_led_order` (`rgb` or `grb`). See
[docs/hardware.md](docs/hardware.md#status-leds-esp32-s3-supermini).

| Chip | Default RX | Default TX | Default LED enable | Default RGB LED | Notes |
|---|---|---|---|---|---|
| **ESP32** | GPIO 32 | GPIO 33 | none (`-1`) | none (`-1`) | Matches the SeaTalk ESP32 Remote board |
| **ESP32-S3** | GPIO 13 | GPIO 12 | GPIO 11 (active HIGH) | GPIO 48 | Matches the ESP32-S3 SuperMini wiring; USB-C is USB Serial/JTAG |

> **Bus safety:** On inverted optocoupler/transistor interfaces, driving TX HIGH
> pulls SeaTalk DATA low and jams the bus. Ensure your TX driver has a hardware
> pull-down resistor (e.g., 10 kΩ) so the bus stays released during reset and
> bootloader execution.

## Setup

1. **Flash the firmware.** Use **signalk-espos-manager** (**New board**) or the
   [espOS web flasher](https://signalk-espos.github.io/signalk-espos-manager/flash/)
   from your browser over USB; or download `<name>-<chip>-v<ver>-merged.bin`
   from GitHub Releases and flash at offset `0x0` with `esptool`.
2. **Join Wi-Fi.** On first boot the board opens `espOS-xxxx`. Join it, select
   your boat's Wi-Fi at `http://192.168.4.1`, and reconnect on the boat network.
3. **Approve in Signal K.** Open Signal K **Security → Access Requests** and
   approve the device.
4. **Configure.** Open `http://<device>.local/` to adjust:
   * **SeaTalk hardware** (`seatalk_hw`): RX/TX pins, inversion, RX/TX lights
     enable pin and live switch.
   * **SeaTalk bridge** (`seatalk`): per-datagram mode (`off`, `to_sk`,
     `to_bus`, `both`, `auto`), transmit periods, `$source` filters, idle wait,
     and SOG/COG substitutes.
5. **Updates.** The device checks this project's releases on its own: its
   **OTA** page's update source starts at
   `https://raw.githubusercontent.com/marcelrv/espos-seatalk-bridge/ota-manifest/manifest.json`,
   checked after boot and then every 24 hours, and offers **Install** when a
   newer release is out (tick **install automatically** to skip that). With
   **signalk-espos-manager** on your Signal K server, its **Fix this** button
   switches the device to updates through the server instead; either works.

![espOS config page with the SeaTalk bridge settings](docs/config-page.jpg)

### The SeaTalk page

The **SeaTalk** tab of the web UI shows the whole setup on one page: the bus
state, the general and hardware settings, and a table with one row per
datagram type (mode, send period, Signal K source filter). Values that differ
from the default are in bold, so what has been changed stands out; every value
links to the **Config** page to edit it (it opens the right section; pick the
type's tab there). The table also shows, refreshed every few seconds, whether
another device sends the type on the bus, when it was last received, and
whether the bridge is sending it. The live part comes from
`GET /api/v1/seatalk/datagrams`, one entry per type:

```json
{"running": true, "native_hold_ms": 10000, "types": [
  {"cmd": "52", "name": "sog", "can_decode": true, "can_encode": true,
   "default_period_ms": 1000, "src": ["sog"], "live": true,
   "mode": "auto", "period_ms": 1000, "stale_ms": 5000, "prio": "normal",
   "to_sk": true, "ready": true, "sending": true, "native": false, "rx_age_ms": null,
   "rx": 0, "tx": 812, "retried_ok": 1, "collisions": 1, "dropped": 0,
   "stale_skips": 3, "native_pauses": 0}]}
```

`native` is true while another device has sent the type within
`native_hold_ms` (in `auto` mode the bridge then holds its own back);
`rx_age_ms` is the time since then (`null`: never); `ready` says the values
the datagram needs are present and younger than `stale_ms` (the scheduler's
own check), and `sending` that the scheduler sends it when due: a mode that
sends, a period above 0, no other sender in `auto`, and `ready`; `src` names the source
filter settings (`src_<name>`). With the bus stopped, `running` and `live`
are false and only the static fields are given.

The page's **Signal K** section shows per Signal K path how many updates came
in and what became of them, and how many values went out, so it answers "why
is this datagram not sent?". It comes from `GET /api/v1/seatalk/sk`:

```json
{"sk_running": true,
 "in": [{"path": "navigation.headingMagnetic", "received": 640, "used": 0,
         "own": 0, "filtered": 640, "stale": 0, "bad": 0}],
 "out": [{"path": "environment.depth.belowTransducer", "published": 312}]}
```

`in` has one row per subscribed path: every update `received` counts once as
`used` (it can reach the bus) or as ignored: `own` (it came from this device,
loop prevention), `filtered` (another `$source` than the source filter takes),
`stale` (an old or frozen timestamp) or `bad` (not a valid value for the path: a number, a position object or a date string, or null). `out`
has one row per path the bridge publishes. All counts run since start; with
the Signal K adapter off, `sk_running` is false and both lists are empty.

## Is it working?

Check `http://<device>.local/api/v1/seatalk` from any browser:

```json
{
  "running": true,
  "tx_pin": 12,
  "rx_pin": 13,
  "invert": true,
  "bus_held_low": false,
  "no_echo_pause": false,
  "paused": false,
  "rx_datagrams": 412,
  "rx_bytes": 1840,
  "rx_errors": 0,
  "tx_ok": 95,
  "tx_collisions": 0,
  "tx_dropped": 0,
  "sk_published": 120,
  "sk_received": 95,
  "sk_own_ignored": 0,
  "sk_filtered": 0,
  "sk_stale": 0
}
```

Diagnostics are also published to Signal K under `espos.<hostname>.seatalk.*`
every 10 s. They do not include `sk_filtered` and `sk_stale`.

## Status

Tested on the bench with a Raymarine ST50 Multi display and `signalk-server`:
- PHY self-test and soak runs on a real bus;
- Signal K → SeaTalk: depth, wind, speed, SOG, COG, and heading verified on the
  ST50;
- SOG/COG substitutes (`stw_from_sog`, `hdg_from_cog`);
- Stable heap over time.

SeaTalk → Signal K is implemented and unit-tested, and awaiting extended on-boat
testing with transmitting SeaTalk instruments.

## Reusable component (`components/espos_seatalk`)

The entire SeaTalk 1 stack (`st_phy`, `st_link`, `st_codec`, `st_sched`,
`st_core`, and optional `st_sk`) is packaged as a single ESP-IDF component in
[components/espos_seatalk/](components/espos_seatalk/) with its own
`idf_component.yml`, host unit tests, and standalone `from_registry` example.
See [components/espos_seatalk/README.md](components/espos_seatalk/README.md).

## Build from source

Requires ESP-IDF matching [`.idf-version`](.idf-version) (`v6.1.1`, matching
espOS `v0.33.0`).

### Linux

```sh
git clone --recursive https://github.com/marcelrv/espos-seatalk-bridge.git
cd espos-seatalk-bridge
. $IDF_PATH/export.sh

# Build esp32 or esp32s3 in separate build directories:
scripts/build.sh -B build-esp32   -DSDKCONFIG=build-esp32/sdkconfig   -DIDF_TARGET=esp32   build
scripts/build.sh -B build-esp32s3 -DSDKCONFIG=build-esp32s3/sdkconfig -DIDF_TARGET=esp32s3 build
idf.py -B build-esp32s3 -p /dev/ttyACM0 flash monitor
```

`scripts/build.sh` forwards to espOS's build wrapper, which serialises builds
machine-wide and caps parallelism. It needs `flock`, `nproc` and `ionice`.

### Web UI

The device's web UI is espOS's, with the SeaTalk page added by the small Vite
project in [ui/](ui/) (`ui/src/seatalk.tsx`). Its built, gzipped bundle
`ui/dist-gz/` is committed and embedded in the app image, so a firmware build
needs no Node. After changing anything under `ui/`, rebuild it with Node 24
and commit the result; CI fails when the committed bundle does not match the
sources. The bundle includes espOS's UI, so it also changes with the `espos`
submodule: the espOS tracking PRs (`track-espos.yml`) rebuild it themselves,
but a submodule moved by hand needs the same rebuild:

```sh
cd ui && npm ci && npm run build   # typecheck, bundle, gzip into ui/dist-gz/
npm run lint
ESPOS_API=http://<device> npm run dev   # work on it against a device
```

### macOS

macOS lacks those tools, so call `idf.py` directly with the same arguments:

```sh
git clone --recursive https://github.com/marcelrv/espos-seatalk-bridge.git
cd espos-seatalk-bridge
. $IDF_PATH/export.sh
idf.py -B build-esp32s3 -DSDKCONFIG=build-esp32s3/sdkconfig -DIDF_TARGET=esp32s3 build
idf.py -B build-esp32s3 -p /dev/cu.usbmodem* flash monitor
```

### Windows (PowerShell)

`tools\idf-env.ps1` loads ESP-IDF from `D:\Programming\esp` by default. Point
it at your own install first: the ESP-IDF checkout and its tools folder
(usually `%USERPROFILE%\.espressif`).

```powershell
$env:ST_IDF_PATH = 'C:\esp\v6.1.1\esp-idf'
$env:ST_IDF_TOOLS_PATH = "$env:USERPROFILE\.espressif"
git submodule update --init
. .\tools\idf-env.ps1
idf.py -B build-esp32s3 -DSDKCONFIG=build-esp32s3/sdkconfig -DIDF_TARGET=esp32s3 build
idf.py -B build-esp32s3 -p COMx flash monitor
```

The first local configure generates a development signing key
`secure_boot_signing_key.pem` (git-ignored). Devices only accept OTA images
signed with the key they were flashed with; official GitHub releases are signed
with a persistent CI key (`SIGNING_KEY_PEM`).

## Releases

`release-please` watches `main`, opens a `chore: release <version>` PR, and on
merge tags `vX.Y.Z` and runs espOS's reusable `release-firmware.yml` workflow
to build, sign, attach (`-ota.bin`, `-merged.bin`, `-merged-{4,8,16}mb.bin`),
and mirror images to the `release-assets` branch for the espOS Web Flasher and
`signalk-espos-manager`. It then writes the update manifest devices check on
their own (`tools/ota_manifest.py`) to the `ota-manifest` branch; the
firmware's default update source (`CONFIG_ST_BRIDGE_OTA_MANIFEST_URL`) points
there.

To rebuild and re-sign an existing release, run the **release-please** workflow
by hand (**Actions → release-please → Run workflow**) with its tag.

Repository setup required for automated releases:
* **Settings → Actions → General**: enable *"Allow GitHub Actions to create and
  approve pull requests"* with read/write workflow permissions.
* **`SIGNING_KEY_PEM` secret**: persistent RSA-3072 signing key PEM (back up
  offline; losing it prevents future OTA updates to deployed devices).
* Optional: `DOCKERHUB_USERNAME` variable + `DOCKERHUB_TOKEN` secret to avoid
  Docker Hub anonymous pull limits on GitHub runners.

### Bench console (opt-in)

The USB serial bench console (`CONFIG_ST_BRIDGE_BENCH`), unauthenticated LAN
telnet mirror (`CONFIG_ST_BRIDGE_TELNET`), and simulated boat
(`CONFIG_ST_BRIDGE_SIM`) are **off by default** in release builds. To enable
them locally without modifying tracked files, create a git-ignored
`sdkconfig.local` in the project root:

```ini
CONFIG_ST_BRIDGE_BENCH=y
# CONFIG_ST_BRIDGE_TELNET=y
# CONFIG_ST_BRIDGE_SIM=y
```

Delete `build-<target>/sdkconfig` after changing `sdkconfig.local` so IDF
re-applies defaults.

## Host unit tests

```powershell
# Windows (MSVC + Ninja)
powershell -File tools\host-test.ps1 -Clean
```

```sh
# Linux / macOS
cmake -S components/espos_seatalk/test/host -B build-host && cmake --build build-host && ctest --test-dir build-host --output-on-failure
```

## Documentation

- [docs/hardware.md](docs/hardware.md) — SeaTalk interface schematics, signal polarity, TX safety rules
- [docs/protocol.md](docs/protocol.md) — SeaTalk 1 PHY/link/codec/scheduler/Signal K specification

## License

Apache-2.0 ([LICENSE](LICENSE)), the same as espOS. Every source file carries
SPDX headers; [REUSE.toml](REUSE.toml) covers files that cannot.
