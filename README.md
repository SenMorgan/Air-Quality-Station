# Air Quality Station
[![ESP8266](https://img.shields.io/badge/ESP-8266-000000.svg?longCache=true&style=flat&colorA=AA101F)](https://www.espressif.com/en/products/socs/esp8266) [![Build with PlatformIO](https://img.shields.io/badge/Build%20with-PlatformIO-orange)](https://platformio.org/) [![License: MIT](https://img.shields.io/badge/License-MIT-brightgreen.svg)](https://opensource.org/licenses/MIT)

Smart air quality station based on Wemos D1 mini (ESP8266), a Bosch BME680 and the PM2.5 sensor of an IKEA VINDRIKTNING. The BSEC library turns the BME680 readings into IAQ (Indoor Air Quality) and other environmental data. WiFi and MQTT are used to send the data to Home Assistant.

The project was created in PlatformIO on 04.06.2022.

## Features
- **Air quality**: IAQ with its accuracy, CO2 equivalent, breath VOC equivalent and PM2.5.
- **Climate**: temperature, humidity and pressure.
- **Two optional digital inputs**, for example door contacts.
- **Publishing on change**: checked every 15 seconds, sent when a value differs enough, and at least every 5 minutes.
- **Calibration that survives a restart**: the BSEC state is kept in flash.
- **Works on without the BME680**: PM2.5 and the inputs are still reported when the sensor fails.
- **Safe mode**: after three crashes in a row a broken build can be replaced over the air.

## Quick start
1. Install [PlatformIO](https://platformio.org/).
2. Copy `platformio_override.ini.example` to `platformio_override.ini` and replace every `***`. The file is git-ignored because it holds passwords.
3. Create the broker login `air-quality-station` (always the slug) with the password you set. Home Assistant must be 2026.12.2 or newer.
4. Build and flash over USB: `pio run -e d1_mini -t upload`.
5. The entities appear in Home Assistant. The IAQ values follow when the sensor has calibrated itself.

Later updates can go over the air: `pio run -e d1_mini-OTA -t upload`. The upload listens on TCP port 41000 of the computer; let the router and the firewall through to it.

Coming from 1.x, read [Migrating from 1.x](docs/home-assistant.md#migrating-from-1x) **before** the first start of 2.0.0. All settings: [docs/settings.md](docs/settings.md).

## Home Assistant
The station announces itself through MQTT discovery; no YAML is needed. It takes no commands.

| Entity | Key | Unit |
|---|---|---|
| Temperature | `temperature` | °C |
| Humidity | `humidity` | % |
| Pressure | `pressure` | hPa |
| IAQ (static) | `iaq` | IAQ |
| IAQ accuracy | `iaq_accuracy` | |
| CO2 (equivalent) | `co2` | ppm |
| VOC (breath VOC equivalent) | `voc` | ppm |
| PM2.5 | `pm25` | µg/m³ |
| Environment sensor status | `environment_sensor_status` | |
| Digital inputs 1 and 2 (optional) | `digital_input_1`, `_2` | |
| WiFi signal (disabled by default) | `rssi` | dBm |
| Restart reason | `restart_reason` | |
| Uptime | `uptime` | |

Entity ids, topics, when a value is `null` and when it is sent: [docs/home-assistant.md](docs/home-assistant.md).

## Documentation
| Page | What is in it |
|---|---|
| [Hardware](docs/hardware.md) | Wiring, the BME680, the BSEC library |
| [Settings](docs/settings.md) | Build-time settings, calibration in flash |
| [Home Assistant](docs/home-assistant.md) | Entities, topics, publish thresholds, migrating from 1.x |
| [IAQ](docs/iaq.md) | What the IAQ value and its accuracy mean |
| [Troubleshooting](docs/troubleshooting.md) | Sensor errors, safe mode |
| [Development](docs/development.md) | Tests, hardware checklist |
| [Changelog](CHANGELOG.md) | What changed in each version |

## Dependencies
Installed by PlatformIO: `HA-Device-Kit` v1.0.0, PubSubClient3 3.3.2, BSEC Software Library 1.8.1492,
Unity 2.6.1 (tests).

## Copyright
Copyright (c) 2022 Sen Morgan. Licensed under the MIT license, see [LICENSE.md](LICENSE.md).
