# Development

## Tests
- Tests on the PC: `pio test -e native` (needs gcc). To simulate a missing BME680, build with
  swapped I2C pins: `-DSDA_PIN=14 -DSCL_PIN=12`.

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
