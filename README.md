# Air Quality Station

Smart Air Quality Station based on Wemos D1 mini (ESP8266), Bosch BME680 (using BSEC Arduino Library to get IAQ (Indoor Air Quality) and other environmental data) and the PM2.5 sensor from IKEA VINDRIKTNING. Two optional digital inputs can also be exposed.
WiFi and MQTT is used to send data to the Home Assistant.<br>
The project was created in PlatformIO 04.06.2022

[![ESP8266](https://img.shields.io/badge/ESP-8266-000000.svg?longCache=true&style=flat&colorA=AA101F)](https://www.espressif.com/en/products/socs/esp8266)<br>
[![Build with PlatformIO](https://img.shields.io/badge/Build%20with-PlatformIO-orange)](https://platformio.org/)<br>
[![License: MIT](https://img.shields.io/badge/License-MIT-brightgreen.svg)](https://opensource.org/licenses/MIT)

<br>

## Build and settings
1. Install [PlatformIO](https://platformio.org/).
2. Copy `platformio_override.ini.example` to `platformio_override.ini` and replace every `***`.
   The settings are `WIFI_SSID`, `WIFI_PASSWORD`, `MQTT_HOST`, `MQTT_PORT`, `MQTT_PASSWORD` (as build
   flags in the `[override]` section) and `ota_password`, `ota_host`. Optional: `WIFI_SSID_2` and
   `WIFI_PASSWORD_2` (a second network), `-DDIGITAL_INPUTS_ENABLED=1`, `HAKIT_SLUG` and
   `HAKIT_DEVICE_ID` (a second unit). The build fails if a mandatory setting is empty.
3. The broker login is always the slug, `air-quality-station`; create it with the password you set.
4. `pio run -e d1_mini -t upload` (USB), or `pio run -e d1_mini-OTA -t upload` (over the air; the
   computer's port is fixed to 41000, allow it in your firewall).

`platformio_override.ini` holds your credentials and is ignored by git, as is `.vscode/`, where
PlatformIO writes them too. No firmware binaries are published: they would contain passwords.

With a host name (not an IP address) in `MQTT_HOST`, a connection attempt can take about 2 s longer
and disturb the timing of the BSEC library.

### Notes
- BSEC calibration state is saved to flash when IAQ accuracy first reaches 3, then every 6 hours,
  before an OTA update and before a restart caused by a sensor error.
- `scripts/bsec_irom.py` moves the precompiled BSEC library from IRAM to flash during the build.
- On a BME680 error the status LED blinks for 10 seconds and the device restarts once. If that does
  not help, the station works on without the BME680: its values are `null`, the status entity says
  `sensor_error` or `algorithm_error`, PM2.5 and the inputs go on. Another restart is allowed after
  an hour without errors or a power cycle.
- Safe mode: after three crash restarts in a row (exception, watchdog, panic, failed assert), each
  within 5 minutes of the start, only WiFi and OTA run, so a broken build can be replaced over the
  air. It ends with a restart after 15 minutes.
- Tests on the PC: `pio test -e native` (needs gcc). To simulate a missing BME680, build with
  swapped I2C pins: `-DSDA_PIN=14 -DSCL_PIN=12`.

## Migrating from 1.x
First create the broker login `air-quality-station` (step 3 above).

1. Convert your settings: `python scripts/migrate_override.py`, then
   `python scripts/migrate_override.py --check`. The script needs the new broker login as a
   commented block in the file (a line containing `New broker login for this device`, followed by
   `;   user: air-quality-station` and `;   password: <password>`). The original is kept in
   `.rollback/`. Coming from 1.2.0, add `-DDIGITAL_INPUTS_ENABLED=1` if you use the inputs: they are
   off by default since 1.3.0.
2. **Before the first start of 2.0.0**, remove the old device in Home Assistant: delete it in the
   MQTT integration, or publish an empty retained message to
   `homeassistant/device/air_quality_station/config` while 1.x can no longer announce itself.
   Over the air, 1.x still answers under its old host name, so name its address for this upload:
   `pio run -e d1_mini-OTA -t upload --upload-port <address>`.
3. All entity ids stay except the status: `sensor.air_quality_station_bme680_status` becomes
   `sensor.air_quality_station_environment_sensor_status`. Area, custom names and the enabled state
   of the RSSI entity have to be set again.
4. The old state topics were not retained. Only 1.2.0 leaves something on the broker: publish an empty
   retained message to `/air-quality-station/availability`.
5. The BSEC calibration is imported automatically. It is kept for a rollback to 1.x, but what 2.0.0
   has learned since is not seen by 1.x.

## Wiring (Wemos D1 mini)
| Signal                       | GPIO | Pin |
|------------------------------|------|-----|
| BME680 SDA                   | 12   | D6  |
| BME680 SCL                   | 14   | D5  |
| IKEA VINDRIKTNING TX (REST)  | 13   | D7  |
| Not connected, reserved (*)  | 16   | D0  |
| Digital input 1 (optional)   | 5    | D1  |
| Digital input 2 (optional)   | 4    | D2  |

(*) D0 is driven as the unused TX pin of the software serial port for the IKEA VINDRIKTNING, do not connect anything to it.

## BME680 Sensor
The BME680 is a low-power gas, pressure, humidity and temperature sensor. The sensor is based on a metal oxide (MOX) gas sensor and an integrated heater. The heater is used to heat up the MOX gas sensor and to desorb VOCs from the sensor surface.

## BSEC library
>*From BSEC Software Library:*<br><br>
Bosch Sensortec Environmental Cluster (BSEC) Software<br><br>
The BSEC fusion library has been conceptualized to provide a higher-level signal processing and fusion for the BME680. The library receives compensated sensor values from the sensor API. It processes the BME680 signals to provide the requested sensor outputs.<br>
Key features:<br>
>- Precise calculation of ambient air temperature outside the device<br>
>- Precise calculation of ambient relative humidity outside the device
>- Precise calculation of pressure outside the device
>- Precise calculation of air quality (IAQ) level outside the device

## About IAQ value
>*From BSEC Software Library:*<br><br>
The IAQ scale ranges from **0** (clean air) to **500** (heavily polluted air). During operation, algorithms automatically calibrate and adapt themselves to the typical environments where the sensor is operated (e.g., home, workplace, inside a car, etc.).This automatic background calibration ensures that users experience consistent IAQ performance. The calibration process considers the recent measurement history (typ. up to four days) to ensure that **IAQ=25** corresponds to typical good air and **IAQ=250** indicates typical polluted air.

## About IAQ accuracy
 >*From BSEC Software Library:*<br><br>
The IAQ accuracy is reflects the current state of the background calibration process, such as:<br>
**IAQ Accuracy=0** could either mean:<br>
BSEC was just started, and the sensor is stabilizing (this lasts normally 5min in LP mode or 20min in ULP mode),
there was a timing violation (i.e. BSEC was called too early or too late), which should be indicated by a warning/error flag by BSEC,<br>
**IAQ Accuracy=1** means the background history of BSEC is uncertain. This typically means the gas sensor data was too stable for BSEC to clearly define its references,<br>
**IAQ Accuracy=2** means BSEC found a new calibration data and is currently calibrating,<br>
**IAQ Accuracy=3** means BSEC calibrated successfully.

## Home Assistant
Home Assistant 2026.12.2 or newer. The station announces itself with a retained
[device discovery](https://www.home-assistant.io/integrations/mqtt/#mqtt-discovery) message on
`homeassistant/device/air_quality_station/config` after every connection to the broker, and needs no
YAML. All values are one JSON document on `air-quality-station/state` (not retained). The station
takes no commands.

Availability: `air-quality-station/availability` (`online` / `offline`, retained, `offline` is the
last will). Sensors expire after 900 s without a message.

| Key | Entity (`air_quality_station_…`) | Unit | `null` when |
|---|---|---|---|
| `temperature` | `sensor.…_temperature` | °C | no BME680 sample for 60 s, or a sensor error |
| `humidity` | `sensor.…_humidity` | % | the same |
| `pressure` | `sensor.…_pressure` | hPa | the same, or a reading of 0 |
| `iaq` | `sensor.…_iaq` (static IAQ) | IAQ | the same, or IAQ accuracy 0 |
| `iaq_accuracy` | `sensor.…_iaq_accuracy`: `stabilizing`, `uncertain`, `calibrating`, `calibrated` | | no data |
| `co2` | `sensor.…_co2` (equivalent) | ppm | no data, or IAQ accuracy 0 |
| `voc` | `sensor.…_voc` (breath VOC equivalent) | ppm | no data, or IAQ accuracy 0 |
| `pm25` | `sensor.…_pm2_5` | µg/m³ | fewer than 5 frames, or none for 5 minutes |
| `environment_sensor_status` | `sensor.…_environment_sensor_status`: `ok`, `no_data`, `sensor_error`, `algorithm_error` | | never |
| `digital_input_1`, `_2` (optional) | `binary_sensor.…_digital_input_1`, `_2`: `ON` = contact open | | never |
| `rssi` | `sensor.…_rssi` (disabled by default) | dBm | never |
| `restart_reason` | `sensor.…_restart_reason` | | never |
| `uptime` | `sensor.…_uptime`, shown as the time of the last start | | never |

Values are checked every 15 seconds and sent when one differs enough from the last message, and at
least every 5 minutes. A change of a digital input is sent at once; a pulse that ends while the
station is busy (a gas measurement, or a connection attempt of up to about 5 s) can be missed. All
values are also sent 10 seconds after discovery and after Home Assistant's `online`.

| Value | Sent when it has changed by |
|---|---|
| Temperature, humidity, pressure | 0.1 °C, 0.2 %, 0.1 hPa |
| VOC | 0.02 ppm, or 4 % of the last sent value if that is more (above 0.5 ppm) |
| CO2 | 10 ppm, or 2 % (above 500 ppm) |
| IAQ | 2, or 2 % (above 100) |
| PM2.5 | 1 µg/m³ |
| IAQ accuracy, sensor status, a value that becomes `null` or valid | any change |
| RSSI, uptime | never the reason for a message |

The percentages exist because the noise of the gas values grows with the value: at 19 ppm of VOC it
is about 0.5 ppm.

## Hardware checklist
- Firmware version and restart reason on the device page.
- Only discovery and availability are retained; a state message at least every 5 minutes or so.
- Breathing on the sensor changes humidity within 15 s.
- Broker away for 10 minutes: no restart loop, clean recovery.
- Home Assistant restart: values return without a device restart.
- Power cut: `offline` appears; afterwards the calibration is restored.
- Each digital input changes its entity within a second.
- Swapped I2C pins: one restart, then `sensor_error`, PM2.5 and inputs still reported.
- OTA: same version accepted, wrong password refused.
- A deliberately crashing build (`-DTEST_CRASH_AFTER_S=20`) reaches safe mode and is replaced over the air.
- 24-hour soak without `unavailable` gaps.

## Dependencies
Installed by PlatformIO: `HA-Device-Kit` v1.0.0, PubSubClient3 3.3.2, BSEC Software Library 1.8.1492,
Unity 2.6.1 (tests).

## Copyright
Copyright (c) 2022 Sen Morgan. Licensed under the MIT license, see LICENSE.md