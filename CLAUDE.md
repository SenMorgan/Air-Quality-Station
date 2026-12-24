# Air Quality Station: notes for agents

## Device
Wemos D1 mini (ESP8266, 4 MB, `eagle.flash.4m1m.ld`, DOUT), Bosch BME680 with the BSEC library,
IKEA Vindriktning PM1006 over software serial, two optional digital inputs (the owner's unit has
them enabled). Class M device: mains powered, MQTT, Home Assistant discovery.

Being migrated from 1.3.0 to 2.0.0 on the shared library `ha-device-kit`, on branch
`feat/ha-device-kit` (plan `../ha-device-plans/02-air-quality-station.md`).

## Commands
    pio run -e d1_mini                    # build
    pio test -e native                    # host tests
    pio run -e d1_mini-OTA -t upload      # upload over the air
If `pio` is not on PATH: `~/.platformio/penv/Scripts/pio.exe`.

## Forbidden
- Never open, print or quote `platformio_override.ini` (credentials). Never use `pio run -v`,
  `-t envdump` or espota debug output: they print the values.
- Never open `.vscode/c_cpp_properties.json`: PlatformIO writes the credentials into it.
- No personal values (room, address, network name) in tracked files.

## Invariants of 1.3.0 (replaced by the 2.0.0 contract during the migration)
- Topics `air-quality-station/<value>`, `unique_id` `mqtt_<platform>_air_quality_station_<key>`.
- RTC user memory block 64: the "restart on sensor error used" mark.
- EEPROM sector: byte 0 is the size of the saved BSEC state, the state follows.

## Flash wear
BSEC state: when IAQ accuracy first reaches 3, then every 6 h, before an OTA update and before a
restart caused by a sensor error. At most 5 sector writes a day.

## Reaching the device
Host name = the slug; it has a fixed address in the IoT network (kept in the agent memory, not
here). For OTA, VPNs and gateways that take the default route must be off. The computer's port is
fixed: `--host_port=41000`.

To simulate a missing BME680, build with swapped I2C pins: `-DSDA_PIN=14 -DSCL_PIN=12`.

## Rules
Common rules of these devices: `docs/RULES.md` of `ha-device-kit`.
