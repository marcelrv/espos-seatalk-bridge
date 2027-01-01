# Changelog

## [0.9.3](https://github.com/marcelrv/espos-seatalk-bridge/compare/v0.9.2...v0.9.3) (2027-01-01)


### Fixed

* bump espOS to v0.46.0 ([#94](https://github.com/marcelrv/espos-seatalk-bridge/issues/94)) ([90a1ec7](https://github.com/marcelrv/espos-seatalk-bridge/commit/90a1ec7f4d45bf803005867bf79c9f95e0c50717))
* in auto, don't send a value another device already sends in another type ([549f86c](https://github.com/marcelrv/espos-seatalk-bridge/commit/549f86c4896ca720849942f556ce279a113636df)), refs [#92](https://github.com/marcelrv/espos-seatalk-bridge/issues/92)
* keep the "To the bus" column in view on the SeaTalk tab ([#96](https://github.com/marcelrv/espos-seatalk-bridge/issues/96)) ([2b30aae](https://github.com/marcelrv/espos-seatalk-bridge/commit/2b30aaeadb7f351adb3eedea5ecf90f7b3ef3416)), refs [#93](https://github.com/marcelrv/espos-seatalk-bridge/issues/93)

## [0.9.2](https://github.com/marcelrv/espos-seatalk-bridge/compare/v0.9.1...v0.9.2) (2026-12-27)


### Fixed

* bump espOS to v0.45.1 ([#85](https://github.com/marcelrv/espos-seatalk-bridge/issues/85)) ([9cadf5d](https://github.com/marcelrv/espos-seatalk-bridge/commit/9cadf5db9cdc6542af10a4cde73bd34fa182f98f))

## [0.9.1](https://github.com/marcelrv/espos-seatalk-bridge/compare/v0.9.0...v0.9.1) (2026-12-17)


### Fixed

* bump espOS to v0.42.1 ([#79](https://github.com/marcelrv/espos-seatalk-bridge/issues/79)) ([766f26e](https://github.com/marcelrv/espos-seatalk-bridge/commit/766f26e6751294e809476141008498140c61a768))

## [0.9.0](https://github.com/marcelrv/espos-seatalk-bridge/compare/v0.8.0...v0.9.0) (2026-12-09)


### ⚠ BREAKING CHANGES

* after an update, a bridge starts sending 21, 22, 23, 26, 50, 51, 54, 56, 82, 85, 99 and 9C whenever Signal K has the value and no other device on the bus sends it. This includes GPS position, time and date, magnetic variation, and waypoint navigation for an autopilot in Track mode. A send period you changed yourself keeps its value. To keep a type off the bus, set its mode to to_sk or off, or its send period to 0.

### Added

* record SeaTalk bus traffic from the web UI for bug reports ([#56](https://github.com/marcelrv/espos-seatalk-bridge/issues/56)) ([#75](https://github.com/marcelrv/espos-seatalk-bridge/issues/75)) ([f1f0ba8](https://github.com/marcelrv/espos-seatalk-bridge/commit/f1f0ba802bf6ad4f83f22b444783b76bea6df2db))
* send every sendable datagram type by default ([#72](https://github.com/marcelrv/espos-seatalk-bridge/issues/72)) ([bb2ed54](https://github.com/marcelrv/espos-seatalk-bridge/commit/bb2ed540892620f7828a98e2b389ca78b19e0d75))


### Fixed

* bump espOS to v0.39.0 ([#76](https://github.com/marcelrv/espos-seatalk-bridge/issues/76)) ([2d4d397](https://github.com/marcelrv/espos-seatalk-bridge/commit/2d4d397a72b1be26e3c21e0a9e94e66d0e33a1b3))
* **led:** green for a board that only sends; 5 min bus data window ([#74](https://github.com/marcelrv/espos-seatalk-bridge/issues/74)) ([07421c6](https://github.com/marcelrv/espos-seatalk-bridge/commit/07421c6dfe5a6aabae2d3fc31a0c48ac9ffbe440)), closes [#73](https://github.com/marcelrv/espos-seatalk-bridge/issues/73)
* **ui:** one green for bus traffic in the menu dot; no TX after a restart ([#69](https://github.com/marcelrv/espos-seatalk-bridge/issues/69)) ([3f4628b](https://github.com/marcelrv/espos-seatalk-bridge/commit/3f4628ba6b1df745bebd908219c211bde1d95d1f)), closes [#68](https://github.com/marcelrv/espos-seatalk-bridge/issues/68)

## [0.8.0](https://github.com/marcelrv/espos-seatalk-bridge/compare/v0.7.1...v0.8.0) (2026-12-09)


### Added

* decode course computer status and waypoint definition (83, 9E) ([#60](https://github.com/marcelrv/espos-seatalk-bridge/issues/60)) ([080d326](https://github.com/marcelrv/espos-seatalk-bridge/commit/080d32658f2be579f7dbe00ba159ec2b4c48bf38))
* receive-only setting, NO-ECHO back-off and deaf state; self-test parity; LED off on restart ([#67](https://github.com/marcelrv/espos-seatalk-bridge/issues/67)) ([8ae8437](https://github.com/marcelrv/espos-seatalk-bridge/commit/8ae8437dce49433795e64b315751ed68b784b528)), closes [#45](https://github.com/marcelrv/espos-seatalk-bridge/issues/45) [#44](https://github.com/marcelrv/espos-seatalk-bridge/issues/44) [#63](https://github.com/marcelrv/espos-seatalk-bridge/issues/63)
* send autopilot keys (86) from Signal K PUTs ([#65](https://github.com/marcelrv/espos-seatalk-bridge/issues/65)) ([5eb6307](https://github.com/marcelrv/espos-seatalk-bridge/commit/5eb6307bff9084fe6f8cb4ba7c83cedc52c7a2b6))
* **ui:** SeaTalk card on the Status page and mass mode update ([#62](https://github.com/marcelrv/espos-seatalk-bridge/issues/62), [#64](https://github.com/marcelrv/espos-seatalk-bridge/issues/64)) ([#66](https://github.com/marcelrv/espos-seatalk-bridge/issues/66)) ([72cd429](https://github.com/marcelrv/espos-seatalk-bridge/commit/72cd429f07a014eb9f205d369b4d51e72fbeced0))


### Fixed

* bump espOS to v0.38.0 ([#59](https://github.com/marcelrv/espos-seatalk-bridge/issues/59)) ([a112865](https://github.com/marcelrv/espos-seatalk-bridge/commit/a112865a618ea5e0e59917a7097d76302c2698c9))

## [0.7.1](https://github.com/marcelrv/espos-seatalk-bridge/compare/v0.7.0...v0.7.1) (2026-12-07)


### Fixed

* bump espOS to v0.37.1 ([#57](https://github.com/marcelrv/espos-seatalk-bridge/issues/57)) ([e7250ef](https://github.com/marcelrv/espos-seatalk-bridge/commit/e7250ef0ec929b12cf9e92892ea62f822a60d0b1))

## [0.7.0](https://github.com/marcelrv/espos-seatalk-bridge/compare/v0.6.1...v0.7.0) (2026-12-04)


### Added

* **codec:** decode autopilot status (84, 95) ([#28](https://github.com/marcelrv/espos-seatalk-bridge/issues/28)) ([79626ce](https://github.com/marcelrv/espos-seatalk-bridge/commit/79626ceaf61e83e308f8be0b34dc14623fee4c88))
* **codec:** decode compass variation (99) ([#29](https://github.com/marcelrv/espos-seatalk-bridge/issues/29)) ([8945757](https://github.com/marcelrv/espos-seatalk-bridge/commit/8945757ef951f06ba12cf556ddd67a2233dcba00)), closes [#11](https://github.com/marcelrv/espos-seatalk-bridge/issues/11)
* **codec:** decode GPS position, date, time and fix info (50-58, A5) ([#35](https://github.com/marcelrv/espos-seatalk-bridge/issues/35)) ([72460b0](https://github.com/marcelrv/espos-seatalk-bridge/commit/72460b0ce2a53beb02e2013e371d039cfa847821)), closes [#13](https://github.com/marcelrv/espos-seatalk-bridge/issues/13)
* **codec:** decode waypoint name and arrival (A1, A2) ([#49](https://github.com/marcelrv/espos-seatalk-bridge/issues/49)) ([3ae0da0](https://github.com/marcelrv/espos-seatalk-bridge/commit/3ae0da0fb77ec76ee9d19cc73b21f0997d434b61))
* **codec:** decode waypoint navigation (85, 82) ([#30](https://github.com/marcelrv/espos-seatalk-bridge/issues/30)) ([fa25f54](https://github.com/marcelrv/espos-seatalk-bridge/commit/fa25f54100f9a102d8fd7493ca0365836eb47588))
* **codec:** send position, date, time and variation to the bus (50, 51, 54, 56, 99) ([#39](https://github.com/marcelrv/espos-seatalk-bridge/issues/39)) ([d29dc75](https://github.com/marcelrv/espos-seatalk-bridge/commit/d29dc75f09a99b8bb665fceff1197a034e9efa7a))
* **codec:** send waypoint navigation to the bus (85, 82) ([#47](https://github.com/marcelrv/espos-seatalk-bridge/issues/47)) ([7ad9075](https://github.com/marcelrv/espos-seatalk-bridge/commit/7ad90751e44713f5e6fa68b4d6f43bd78c646c70))
* **codec:** set the instrument lamp level from Signal K (30) ([#53](https://github.com/marcelrv/espos-seatalk-bridge/issues/53)) ([04cc9fb](https://github.com/marcelrv/espos-seatalk-bridge/commit/04cc9fbb2bdbd13a1b64bb7fcd5dcdb797c1ff93))
* link the web UI to the project, docs and issues pages ([#50](https://github.com/marcelrv/espos-seatalk-bridge/issues/50)) ([87eab22](https://github.com/marcelrv/espos-seatalk-bridge/commit/87eab227b7cabf4a96a4b30d007a78a3ba586e30))
* show connection status on the RGB LED ([#37](https://github.com/marcelrv/espos-seatalk-bridge/issues/37)) ([942f53b](https://github.com/marcelrv/espos-seatalk-bridge/commit/942f53b8aa0d577f86b4aa4ce70f2b832c449944))
* **sk:** publish alarms and man overboard as notifications (00, 66, 68, 6E, 36) ([#52](https://github.com/marcelrv/espos-seatalk-bridge/issues/52)) ([87f2dee](https://github.com/marcelrv/espos-seatalk-bridge/commit/87f2dee90e61a487efd4f2b1b0106982497ec8d3))
* **sk:** source filters for position, date/time and course inputs ([#48](https://github.com/marcelrv/espos-seatalk-bridge/issues/48)) ([1204b02](https://github.com/marcelrv/espos-seatalk-bridge/commit/1204b02f715b3f071426f0dfc2a58d68d9ec4bb3)), closes [#33](https://github.com/marcelrv/espos-seatalk-bridge/issues/33)
* **ui:** add a SeaTalk overview page ([#38](https://github.com/marcelrv/espos-seatalk-bridge/issues/38)) ([938c0bb](https://github.com/marcelrv/espos-seatalk-bridge/commit/938c0bbef6667a36e2009107f70a2a2e24c0f448))
* **ui:** SeaTalk bus status dot, card order, and scrollable Signal K tables ([#46](https://github.com/marcelrv/espos-seatalk-bridge/issues/46)) ([5770c43](https://github.com/marcelrv/espos-seatalk-bridge/commit/5770c432904ad38251558611b29062ee8d45a2c7))
* **ui:** show Signal K counts per path on the SeaTalk page ([#40](https://github.com/marcelrv/espos-seatalk-bridge/issues/40)) ([06b1ed0](https://github.com/marcelrv/espos-seatalk-bridge/commit/06b1ed054cc136ac3e58baf917c7efc3e44b620c))


### Fixed

* **build:** build the bench console for esp32s3 again ([#25](https://github.com/marcelrv/espos-seatalk-bridge/issues/25)) ([a36a29d](https://github.com/marcelrv/espos-seatalk-bridge/commit/a36a29dcf919b19c8b4493ffe48e84c72980ca8c))
* bump espOS to v0.35.0 ([#27](https://github.com/marcelrv/espos-seatalk-bridge/issues/27)) ([3dc9f40](https://github.com/marcelrv/espos-seatalk-bridge/commit/3dc9f400dbc2a7a8e8749f6277303b546a25e837))
* bump espOS to v0.37.0 ([#51](https://github.com/marcelrv/espos-seatalk-bridge/issues/51)) ([7aa64a9](https://github.com/marcelrv/espos-seatalk-bridge/commit/7aa64a91d3ea74abc0066aa20a865dce1ae7cbd0))
* **sk:** do not send values whose timestamp does not advance ([#26](https://github.com/marcelrv/espos-seatalk-bridge/issues/26)) ([da2e146](https://github.com/marcelrv/espos-seatalk-bridge/commit/da2e146588ad19d31718fc2a56bd88ee0186bed0))


### Changed

* **codec:** carry more values and non-numeric data per datagram ([#21](https://github.com/marcelrv/espos-seatalk-bridge/issues/21)) ([846ac33](https://github.com/marcelrv/espos-seatalk-bridge/commit/846ac33b1b7f3cbc782737289e4ce3e87fef42fc))

## [0.6.1](https://github.com/marcelrv/espos-seatalk-bridge/compare/v0.6.0...v0.6.1) (2026-12-01)


### Fixed

* bump espOS to v0.34.0 ([#18](https://github.com/marcelrv/espos-seatalk-bridge/issues/18)) ([ef46d0a](https://github.com/marcelrv/espos-seatalk-bridge/commit/ef46d0ae5d535b7e64a5a4417ed42450b037442c))

## [0.6.0](https://github.com/marcelrv/espos-seatalk-bridge/compare/v0.5.0...v0.6.0) (2026-11-28)


### Added

* **ota:** publish an update manifest and check it by default ([#15](https://github.com/marcelrv/espos-seatalk-bridge/issues/15)) ([9fd6602](https://github.com/marcelrv/espos-seatalk-bridge/commit/9fd66029dff5754dd6a3f875fc30659a32b0d6b8))

## [0.5.0](https://github.com/marcelrv/espos-seatalk-bridge/compare/v0.4.3...v0.5.0) (2026-11-28)


### Added

* add runtime hardware config, /api/v1/seatalk endpoint, and release defaults ([012d8aa](https://github.com/marcelrv/espos-seatalk-bridge/commit/012d8aa05ad7549e1e2b04925eb2c2ef712b695b))
* **bench:** show 8-bit internal heap, largest block and OTA progress ([006a26e](https://github.com/marcelrv/espos-seatalk-bridge/commit/006a26e5f4cae9887b46a9d45c307c477699ad52))


### Fixed

* bump espOS to v0.33.0 ([ce611c4](https://github.com/marcelrv/espos-seatalk-bridge/commit/ce611c4a7934db0622bc9b52171da4956b03cdf5))
* bump espOS to v0.33.0 ([9638304](https://github.com/marcelrv/espos-seatalk-bridge/commit/9638304933fa19b6a41cf6a95d3041ef4ac3a83e))
* configure the TX pin once, silencing the gpio conflict warnings ([50bb887](https://github.com/marcelrv/espos-seatalk-bridge/commit/50bb887f6799b017dd5143ce13ba9e9467b86603))
* **espos_seatalk:** address CodeRabbit review on example manifest, Kconfig, and README pins ([682a1ea](https://github.com/marcelrv/espos-seatalk-bridge/commit/682a1eacb7f70d6b1c66268c5d5a1a7e55d78097))
* **main:** always release the old default TX pin with a pull-down ([6611258](https://github.com/marcelrv/espos-seatalk-bridge/commit/66112586445283a66d1a3d5dac96c8849945e882))
* **main:** guard default TX pin reset and preserve RX/TX conflict check ([062d908](https://github.com/marcelrv/espos-seatalk-bridge/commit/062d908ced8747258ab6edfce59b956d2cdcbef5))
* **main:** keep the lights pin off a released default TX pin ([562eb2e](https://github.com/marcelrv/espos-seatalk-bridge/commit/562eb2e7b02e2b13decde90ea7ac2ef58f965a01))
* **main:** refuse strapping and USB pins from the hardware config ([4e404e5](https://github.com/marcelrv/espos-seatalk-bridge/commit/4e404e5e1c140913c4cdbf9c6534a5695270daf4))
* **main:** safe TX pin handling, build-default pins in the config page ([5fd194f](https://github.com/marcelrv/espos-seatalk-bridge/commit/5fd194f1b269fb862b0b3151452af6484834795b))
* **phy:** idle TX HIGH for a non-inverting interface ([6b61fe2](https://github.com/marcelrv/espos-seatalk-bridge/commit/6b61fe2f6433c499cf76451327e7e8a2cd24a4b5))
* **seatalk:** release the bus at boot with the configured inversion ([71aa734](https://github.com/marcelrv/espos-seatalk-bridge/commit/71aa734c2a87dec12c7a77d464247c45d7fb6bed))
* **sk:** keep the bus-load baseline current while Signal K is down ([867828f](https://github.com/marcelrv/espos-seatalk-bridge/commit/867828f3eed660d81961bbe0198e2206ac107a22))
* **sk:** publish diagnostics only while the Signal K stream is connected ([d1576e4](https://github.com/marcelrv/espos-seatalk-bridge/commit/d1576e4cee31820abbef88f9fa2f17be05e0a1dc))


### Changed

* consolidate st_* layers into components/espos_seatalk ([a1566e1](https://github.com/marcelrv/espos-seatalk-bridge/commit/a1566e146f28a99ee7eedabbea8938fd86a86e64))

## Changelog

All notable changes to `espos-seatalk-bridge` are managed by
[release-please](https://github.com/googleapis/release-please) from
conventional commit messages on `main`.
