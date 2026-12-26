# Changelog

Format: [Keep a Changelog](https://keepachangelog.com/). Versions: semantic; a change of the Home
Assistant contract is a new major version.

## [2.0.0] - 2026-12-26

### Added
- Restart reason entity; enum entities for the environment sensor status and the IAQ accuracy.
- Safe mode after three crash restarts in a row (WiFi and OTA only, 15 minutes). Panics, `abort` and
  failed asserts count too and are reported as `exception`, not `software`.
- Optional second WiFi network.
- Host tests of the whole station logic, Home Assistant contract tests, CI.

### Changed
- Built on `HA-Device-Kit` 1.0.0 and PubSubClient3 3.3.2; all values in one JSON state document.
- VOC, CO2 and IAQ cause a message only when they change by the larger of the fixed threshold
  (0.02 ppm, 10 ppm, 2) and 4 %, 2 %, 2 % of the last sent value: in polluted air the noise alone
  caused one every 15 s. The RSSI never causes a message.
- Reconnect pause grows from 5 to 60 s; a connect starts right after a BSEC sample.
- BSEC state is kept in two checksummed flash slots.
- The RSSI entity is disabled by default; "Wi-Fi Signal" is now named "Signal strength".
- Discovery is no longer sent again when Home Assistant comes online; it is retained.

### Fixed
- A blocking reconnect every 5 s disturbed the BSEC sampling.
- A stalled sensor could look alive again after 49.7 days.
- Fixed identifiers allowed only one station per broker.
- A failed subscription to Home Assistant's status was only logged.
- The memory layout flag of the build lived in the secrets file.

### Contract / migration
- Needs Home Assistant 2026.12.2 or newer (1.3.0: 2025.10).
- Topics: the `air-quality-station/<value>` topics become `air-quality-station/state`.
- Every `unique_id` changes: `mqtt_<platform>_air_quality_station_<key>` becomes
  `air_quality_station_<key>`. Remove the old device before the first start of 2.0.0.
- Entity ids are kept, except `…_bme680_status`, which becomes `…_environment_sensor_status`.
  New: `…_restart_reason`.
- IAQ accuracy changes from a number to `stabilizing` … `calibrated`; uptime from seconds to the time
  of the last start. The environment status is `ok`, `no_data`, `sensor_error`, `algorithm_error`.
- "Pressure" is now named "Atmospheric pressure", "CO2" "Carbon dioxide".
- Digital inputs report `ON`/`OFF` in the document; `ON` still means the contact is open.
- Settings: `WIFI_PASSWD` is `WIFI_PASSWORD`, `MQTT_SERVER` is `MQTT_HOST`, `MQTT_SERVER_PORT` is
  `MQTT_PORT`; `MQTT_LOGIN`, `HOSTNAME` and `OTA_HOSTNAME` are gone; the override file has an
  `[override]` section. `scripts/migrate_override.py` converts it.
- The BSEC calibration is imported from the 1.x layout, which stays untouched: after a rollback 1.x
  finds its calibration as it was before the update.

### Coming from 1.2.0
These changes were made in 1.3.0.
- Topics no longer start with `/`. Clear the retained `/air-quality-station/availability`.
- Digital inputs are disabled by default: `-DDIGITAL_INPUTS_ENABLED=1` keeps them.
- Values are published when they change, not every 15 s.
- A failed BME680 no longer takes the station down: one restart, then it works on without the sensor.
- An empty mandatory setting stops the build.

## [1.3.0] - 2026-12-24
Values are published when they change, the station works on without a failed BME680, topics have no
leading `/`, digital inputs are off by default. Details:
[release 1.3.0](https://github.com/SenMorgan/Air-Quality-Station/releases/tag/v1.3.0).
