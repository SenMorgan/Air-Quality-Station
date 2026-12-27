# Troubleshooting

- On a BME680 error the status LED blinks for 10 seconds and the device restarts once. If that does
  not help, the station works on without the BME680: its values are `null`, the status entity says
  `sensor_error` or `algorithm_error`, PM2.5 and the inputs go on. Another restart is allowed after
  an hour without errors or a power cycle.
- Safe mode: after three crash restarts in a row (exception, watchdog, panic, failed assert), each
  within 5 minutes of the start, only WiFi and OTA run, so a broken build can be replaced over the
  air. It ends with a restart after 15 minutes.
- **The build fails at once**: a mandatory setting in `platformio_override.ini` is empty.
- **An OTA upload fails**: wrong `ota_password`, or port 41000 of the computer is blocked. USB always works.
