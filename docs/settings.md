# Settings

The settings are `WIFI_SSID`, `WIFI_PASSWORD`, `MQTT_HOST`, `MQTT_PORT`, `MQTT_PASSWORD` (as build
flags in the `[override]` section) and `ota_password`, `ota_host`. Optional: `WIFI_SSID_2` and
`WIFI_PASSWORD_2` (a second network), `-DDIGITAL_INPUTS_ENABLED=1`, `HAKIT_SLUG` and
`HAKIT_DEVICE_ID` (a second unit). The build fails if a mandatory setting is empty.

The broker login is always the slug, `air-quality-station`.

`platformio_override.ini` holds your credentials and is ignored by git, as is `.vscode/`, where
PlatformIO writes them too. No firmware binaries are published: they would contain passwords.

With a host name (not an IP address) in `MQTT_HOST`, a connection attempt can take about 2 s longer
and disturb the timing of the BSEC library.

## Calibration and build notes
- BSEC calibration state is saved to flash when IAQ accuracy first reaches 3, then every 6 hours,
  before an OTA update and before a restart caused by a sensor error.
- `scripts/bsec_irom.py` moves the precompiled BSEC library from IRAM to flash during the build.
