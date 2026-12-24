# Air Quality Station: notes for agents

## Device
Wemos D1 mini (ESP8266, 4 MB, `eagle.flash.4m1m.ld`, DOUT), Bosch BME680 with BSEC, IKEA
Vindriktning PM1006 over software serial, two optional digital inputs (the owner's unit has them
enabled). Class M: mains powered, MQTT, Home Assistant discovery. Firmware 2.0.0 on
`ha-device-kit` v1.0.0. The hardware cut-over is in `../ha-device-plans/02-air-quality-station.md`,
tasks 10-13.

## Layout
`lib/` holds all decisions (header-only, no Arduino, host-tested): `station/` (state document,
`StationApp`), `pm25/`, `debouncer/`, `sensor_guard/`, `bsec_state/`, `boot_guard/`,
`station_tokens/`, `ha_discovery/`, `defs/`. `src/` is glue only.

## Commands
    pio test -e native                                   # layers 1 and 2
    pio run -e d1_mini                                   # with the local settings
    pio run -e d1_mini-inputs                            # inputs compiled in
    pio run -e d1_mini-OTA -t upload --upload-port <DEVICE_IP>
    python -m unittest scripts/test_migrate_override.py
    HAKIT_UPDATE_GOLDEN=1 pio test -e native -f test_discovery -f test_discovery_no_inputs
    docker run --rm -v "${PWD}:/work" -w /work hakit-contract:1.0.0 python -m hakit_contract.lint contract contract/no_inputs
    docker run --rm -v "${PWD}:/work" -w /work hakit-contract:1.0.0 pytest contract -q
    python ../ha-device-kit/tools/check_secrets.py .
If `pio` is not on PATH: `~/.platformio/penv/Scripts/pio.exe`. The contract image is built with
`docker build -t hakit-contract:1.0.0 ../ha-device-kit/contract` (add
`--build-arg HA_VERSION=2026.12.2` for the minimum version).

While the kit tag is not on GitHub, the git-ignored override file has
`[kit] lib = symlink://../ha-device-kit` at its end; remove it after the tag is published.

## Forbidden
- Never open, print or quote `platformio_override.ini`, `.rollback/` or `.vscode/`. Never use
  `pio run -v`, `-t envdump` or espota debug output: they print credentials.
- No personal values (room, address, network name) in tracked files.
- `ha-device-kit` is not patched from here.

## Invariants
- State keys and their order, `unique_id`s and `def_ent_id`s are frozen; `contract/` pins them.
  `HA_OID_pm25` stays for good.
- The state is not retained; only discovery and availability are.
- `LinkConfig` is complete before `MqttLink` is constructed, and the state is published to
  `HA_TOPIC_STATE`: the link's own `publishState()` takes its topic at construction.
- One kit storage holds one blob. RTC blocks: 64 the crash counter (kit `SafeModeCounter`),
  72 the sensor-restart mark (magic `0x41515331`). Flash: BSEC state, magic `0x42534531`, in the two
  sectors below the EEPROM sector (`belowEepromFlashRegion`). The EEPROM sector keeps the 1.x
  calibration and is never written (rollback).
- Never add a filesystem: the lower state sector is the last one of the filesystem area.
- The discovery header is included by one translation unit only.

## Flash wear
BSEC state: when IAQ accuracy first reaches 3, then every 6 h: 4 sector writes a day
(`test_wear_budget_is_four_writes_a_day`), plus one before an OTA update or a sensor-error restart.

## Test hooks (hardware checks only)
Pass them as environment, never in the override file:
`PLATFORMIO_BUILD_FLAGS='-DTEST_BROKER_HOST=\"192.0.2.1\"'` (broker that does not answer),
`-DTEST_CRASH_AFTER_S=20` (safe mode), `-DSDA_PIN=14 -DSCL_PIN=12` (missing BME680). Unset the
variable and rebuild afterwards.

## Flash and rollback
Every flash is preceded by a review by an independent agent. "The device came back": within 3
minutes it answers ping and accepts the same image again over OTA. The computer's OTA port is 41000;
VPNs and gateways that take the default route must be off. The device has a fixed address in the
IoT network (agent memory, not here); its host name is the slug.

Rollback to 1.3.0, whenever the device answers OTA (safe mode included):

    Remove-Item Env:PLATFORMIO_BUILD_FLAGS -ErrorAction SilentlyContinue
    pio run -e d1_mini-OTA
    Copy-Item .rollback\firmware-1.3.0.bin .pio\build\d1_mini-OTA\firmware.bin -Force
    pio run -e d1_mini-OTA -t nobuild -t upload --upload-port <DEVICE_IP>

The plain build comes first on purpose: after a build with other flags PlatformIO empties
`.pio/build` on its next run, and with it the copied image. Check that the uploaded size is
389 904 bytes. The same sequence with `-e d1_mini` (folder `.pio\build\d1_mini`) writes it over
USB; without `-t nobuild` it would build and write 2.0.0.

1.3.0 uses the previous broker login. In Home Assistant, publish an empty retained message to the
discovery topic first. If the device does not answer OTA, connect USB.

## Release
`check_version.py --tag v2.0.0 --define HAKIT_FW_VERSION --file lib/defs/def.h`, green CI,
annotated tag, no binaries attached; then update `docs/FLEET.md` of the kit.

## Measured (2026-12-24, inputs enabled)
Image 396 064 B (flash use 391 904 B), static RAM 37 352 B of 81 920, IRAM 30 484 B of 49 152,
`BSEC_MAX_STATE_BLOB_SIZE` 155, discovery payload 4 313 B.
