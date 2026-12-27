# Home Assistant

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

## Migrating from 1.x
First create the broker login `air-quality-station` (step 3 of the [quick start](../README.md#quick-start)).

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
