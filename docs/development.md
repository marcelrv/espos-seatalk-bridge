# Development & Maintainer Guide

This guide covers building the firmware and web UI from source, running host unit tests, enabling the bench console and boat simulator, using the HTTP status APIs, and managing signed releases.

> **Reusing the SeaTalk stack in another ESP-IDF project?** See [components/espos_seatalk/README.md](../components/espos_seatalk/README.md).

---

## 1. Building firmware from source

Requires ESP-IDF matching [`.idf-version`](../.idf-version) (`v6.1.1`, matching espOS `v0.37.0`).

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

`scripts/build.sh` forwards to espOS's build wrapper, which serializes builds machine-wide and caps parallelism (requires `flock`, `nproc`, and `ionice`).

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

`tools\idf-env.ps1` loads ESP-IDF from `D:\Programming\esp` by default. Point it at your own ESP-IDF checkout and tools folder (usually `%USERPROFILE%\.espressif`):

```powershell
$env:ST_IDF_PATH = 'C:\esp\v6.1.1\esp-idf'
$env:ST_IDF_TOOLS_PATH = "$env:USERPROFILE\.espressif"
git submodule update --init
. .\tools\idf-env.ps1
idf.py -B build-esp32s3 -DSDKCONFIG=build-esp32s3/sdkconfig -DIDF_TARGET=esp32s3 build
idf.py -B build-esp32s3 -p COMx flash monitor
```

### Local signing keys

The first local configure generates a git-ignored development signing key `secure_boot_signing_key.pem`. Devices only accept OTA images signed with the key they were originally flashed with; official GitHub Releases are signed with a persistent CI key (`SIGNING_KEY_PEM`).

---

## 2. Web UI development

The device's web UI is espOS's, extended with the **SeaTalk** page by the Vite/Preact project in [`ui/`](../ui/) (`ui/src/seatalk.tsx`).

- **Status page:** espOS has no way to add a card to its Status page, so `ui/src/main.tsx` registers its own `/` with the page from `ui/src/status_card.tsx`, which renders espOS's `StatusPage` unchanged with the SeaTalk card below it. No part of espOS's page is copied: an espOS update brings its Status cards as they are.
- **Logic in pure, tested modules:** `bus_state.ts` (menu-bar dot, `txState()`), `bus_summary.ts` (the Status card's state, warnings and rates), `modes.ts` (the mass mode update). `npm test` runs their tests.
- **`npm run dev` writes to the device it proxies to:** saving a setting in the dev UI sends the PUT to `ESPOS_API`. Check which device that is before you click **Apply** or **Save**, and stop an old dev server before you start one for another device.

- The prebuilt, gzipped bundle in [`ui/dist-gz/`](../ui/dist-gz/) is committed and embedded into the firmware image, so a standard firmware build does not require Node.
- After changing anything under `ui/` — or after manually advancing the `espos` submodule — rebuild with **Node 24** and commit `ui/dist-gz/`. CI fails if the committed bundle does not match the sources. (`track-espos.yml` rebuilds it automatically on espOS tracking PRs.)

```sh
cd ui
npm ci
npm run build                        # typecheck, bundle, gzip into ui/dist-gz/
npm run lint
npm test
ESPOS_API=http://<device> npm run dev  # live dev server proxied to a real device
```

---

## 3. Host unit tests

All layers above `st_phy` (`st_link`, `st_codec`, `st_sched`, `st_core`, `st_sk` logic, and status LED logic) run natively on the host PC:

```sh
# Linux / macOS
cmake -S components/espos_seatalk/test/host -B build-host && cmake --build build-host && ctest --test-dir build-host --output-on-failure
```

```powershell
# Windows (MSVC + Ninja)
powershell -File tools\host-test.ps1 -Clean
```

`test_st_cap` replays the bus recordings in `components/espos_seatalk/test/host/captures/` (the web UI's [Record card](getting-started.md#recording-bus-traffic-for-a-bug-report)): every `RX` line goes through the link layer as the PHY would deliver it and must come out as the same datagram, and a type the codec decodes must still decode. To turn a user's recording into a regression test, add the file there and to `ST_CAP_CAPTURE_FILES` in the test's `CMakeLists.txt`.

---

## 4. Bench console & simulator

The USB serial bench console (`CONFIG_ST_BRIDGE_BENCH`), unauthenticated LAN telnet mirror (`CONFIG_ST_BRIDGE_TELNET`), and simulated boat (`CONFIG_ST_BRIDGE_SIM`) are **disabled by default** in release builds.

To enable them locally without modifying tracked files, create a git-ignored `sdkconfig.local` in the repository root:

```ini
CONFIG_ST_BRIDGE_BENCH=y
# CONFIG_ST_BRIDGE_TELNET=y
# CONFIG_ST_BRIDGE_SIM=y
```

Delete `build-<target>/sdkconfig` after changing `sdkconfig.local` so ESP-IDF re-applies defaults.

---

## 5. HTTP API & Signal K diagnostics

### `GET /api/v1/seatalk`

Returns live bus health and aggregate counters:

```json
{
  "running": true,
  "tx_pin": 12,
  "rx_pin": 13,
  "invert": true,
  "bus_held_low": false,
  "no_echo_pause": false,
  "paused": false,
  "tx_state": "ok",
  "rx_only": false,
  "deaf": false,
  "tx_no_echo": 0,
  "no_echo_streak": 0,
  "no_echo_pause_s": 0,
  "rx_idle_s": 0,
  "deaf_count": 0,
  "rx_datagrams": 412,
  "rx_bytes": 1840,
  "rx_errors": 0,
  "tx_ok": 95,
  "tx_collisions": 0,
  "tx_dropped": 0,
  "once_sent": 2,
  "once_dropped": 0,
  "once_expired": 0,
  "sk_published": 120,
  "sk_received": 95,
  "sk_own_ignored": 0,
  "sk_filtered": 0,
  "sk_stale": 0
}
```

`tx_state` says what stops sending right now, the first that applies of: `rx_only` (the **Receive only** setting, `seatalk.rx_only`: nothing is sent), `bus_held_low`, `deaf` (see below), `no_echo` (a NO-ECHO pause is running), `paused` (periodic sending paused from the bench console), else `ok`; `stopped` while the bus driver is not running. `tx_no_echo` counts sends without an echo, `no_echo_streak` those in a row (reset by any send whose echo came back), `no_echo_pause_s` is the length of the latest NO-ECHO pause: 5 s for the first three in a row, then 10, 20, 40 ... up to 300 s. `rx_idle_s` is the time since the last byte was received (own echo included; -1 = none since start). `deaf` is set after at least 3 NO-ECHO results in a row with nothing received for 30 s: a board that hears nothing cannot see collisions either, so it sends nothing at all until it receives a valid datagram from another device, then the next send tests the echo again. `deaf_count` counts how often it went deaf; while deaf, the espOS health condition `seatalkDeaf` (warning) is raised, which espOS forwards to Signal K as a notification.

`once_*` count the one-off datagrams (a lamp level PUT): sent, given up after collisions or a no-echo, and dropped at their expiry without being sent. The bench console's `t` command shows them too, with `queue-full`.

Some counters are also published to Signal K under `espos.<hostname>.seatalk.*` every 10 s: `tx_ok`, `tx_collisions`, `tx_dropped`, `tx_bus_busy`, the received, flagged and incomplete datagrams, bus load and the Signal K counts. The states (`tx_state`, `bus_held_low`, `deaf` and the rest) are only in this API; a deaf bus also raises the `seatalkDeaf` notification.

### `GET /api/v1/seatalk/datagrams`

Powers the **SeaTalk** web UI tab, returning one entry per supported datagram type:

```json
{
  "running": true,
  "native_hold_ms": 10000,
  "types": [
    {
      "cmd": "52",
      "name": "sog",
      "can_decode": true,
      "can_encode": true,
      "default_period_ms": 1000,
      "src": ["sog"],
      "live": true,
      "mode": "auto",
      "period_ms": 1000,
      "stale_ms": 5000,
      "prio": "normal",
      "to_sk": true,
      "ready": true,
      "sending": true,
      "native": false,
      "rx_age_ms": null,
      "rx": 0,
      "tx": 812,
      "retried_ok": 1,
      "collisions": 1,
      "dropped": 0,
      "stale_skips": 3,
      "native_pauses": 0
    }
  ]
}
```

Key fields:
- `native`: `true` while another bus device has sent this type within `native_hold_ms` (in `auto` mode, the bridge holds its own transmission back).
- `rx_age_ms`: milliseconds since the last foreign datagram of this type (`null` = never seen).
- `ready`: required input values are present and fresher than `stale_ms`.
- `sending`: scheduler is actively transmitting when due (mode allows TX, `period_ms > 0`, not held by a native sender in `auto`, and `ready`).
- `src`: names of the matching `src_<name>` source-filter settings.
- When the bus is stopped, `running` and `live` are `false` and only static fields are returned.

### `GET /api/v1/seatalk/sk`

Powers the **Signal K** section on the **SeaTalk** web UI tab, reporting per-path inbound and outbound counts since boot:

```json
{
  "sk_running": true,
  "in": [
    {
      "path": "navigation.headingMagnetic",
      "received": 640,
      "used": 0,
      "own": 0,
      "filtered": 640,
      "stale": 0,
      "bad": 0
    }
  ],
  "out": [
    {
      "path": "environment.depth.belowTransducer",
      "published": 312
    }
  ]
}
```

- `in`: one row per subscribed Signal K path. Every `received` update is counted once as `used` (eligible for the bus; includes `null` updates that clear a value) or ignored as `own` (from this device, loop prevention), `filtered` (rejected by the `$source` filter), `stale` (old or frozen timestamp), or `bad` (invalid value for the path).
- `out`: one row per Signal K path published by the bridge.
- When the Signal K adapter is stopped, `sk_running` is `false` and both lists are empty.

---

### `/api/v1/seatalk/capture`

The bus recording behind the **Record bus traffic** card (`main/st_capture.c`). Like the rest of the API, it needs authentication when a key is set.

- `POST /api/v1/seatalk/capture` with `Content-Type: application/json`:
  - `{"action":"start","length_s":300,"keep":"first","tx":true,"no_position":false}` starts a new recording and throws away the previous one (its buffer is reused). `length_s` is whole seconds, at most 86400, or 0 for until stopped (which still ends after 46 days, before the ms timestamps wrap); `keep` is `first` (stop when full) or `latest` (drop the oldest); `tx` includes what the bridge sends and its collisions; `no_position` leaves out `50`, `51`, `58`, `82`, `9E`, `A1` and `A2`. The values shown are the defaults. 409 when the bus is not running or a download is running, 507 when there is not enough free memory.
  - `{"action":"mark","note":"pressed +10"}` adds a marker (up to 64 printable characters) while recording; 409 when it was not stored (not recording, or the buffer is full).
  - `{"action":"stop"}` and `{"action":"clear"}` (frees the memory; 409 while a download runs).
  - Every action takes an optional `"id"` (the download `?id=<n>`): the `id` of the recording the caller looked at. When another client started a new one since, the action is refused with 409 `changed`, so a confirmation never applies to a recording the caller did not see. The web UI always sends it.
  - The body must be one JSON object and nothing after it.
- `GET /api/v1/seatalk/capture/status` (every POST answers with it too):

```json
{"state":"recording","bus_running":true,"records":128,"bytes":1306,"capacity":262144,"dropped":0,
 "left_out":0,"elapsed_s":14,"length_s":300,"keep":"first","tx":true,"no_position":false,"psram":true,
 "stop_reason":null,"downloading":false,"downloaded":false,"id":3}
```

  `state` is `idle` (no buffer), `recording` or `stopped`; `stop_reason` `stopped`, `length reached` or `buffer full`; `dropped` counts the oldest lines dropped (`keep` `latest`) or the lines not recorded (`first`, full); `left_out` the position datagrams left out; `id` is bumped by every Start; `downloaded` is true once the current recording was streamed out completely (the card asks before Start or Clear throws away one that was not).
- `GET /api/v1/seatalk/capture` streams the recording as `text/plain` with `Content-Disposition: attachment; filename="seatalk-<device>-<date>-<time>.txt"`. 409 while recording (stop first), 404 when nothing was recorded. The format is in [getting started](getting-started.md#recording-bus-traffic-for-a-bug-report) and [`st_cap.h`](../components/espos_seatalk/include/st_cap.h).

---

## 6. Releases & signing

`release-please` watches `main`, opens a `chore: release <version>` PR, and on merge tags `vX.Y.Z` and runs espOS's reusable `release-firmware.yml` workflow to:
1. Build and sign images (`-ota.bin`, `-merged.bin`, `-merged-{4,8,16}mb.bin`) and attach them to the GitHub Release.
2. Mirror images to the `release-assets` branch for the espOS Web Flasher and `signalk-espos-manager`.
3. Update the device OTA manifest (`tools/ota_manifest.py`) on the `ota-manifest` branch (`CONFIG_ST_BRIDGE_OTA_MANIFEST_URL`).

To rebuild and re-sign an existing release, trigger **Actions → release-please → Run workflow** with its tag.

### Repository setup for automated releases

- **Settings → Actions → General:** enable *"Allow GitHub Actions to create and approve pull requests"* with read/write workflow permissions.
- **`SIGNING_KEY_PEM` secret:** persistent RSA-3072 signing key PEM (back up offline; losing it prevents future OTA updates to deployed devices).
- *(Optional)* `DOCKERHUB_USERNAME` variable + `DOCKERHUB_TOKEN` secret to avoid Docker Hub anonymous pull limits on GitHub runners.
