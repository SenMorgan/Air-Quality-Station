/**
 * @file def.h
 * @author SenMorgan https://github.com/SenMorgan
 * @date 2022-06-05
 *
 * @copyright Copyright (c) 2021 Sen Morgan
 *
 */

#ifndef _DEF_H_
#define _DEF_H_

// Identity (macros only: the discovery macros use them). A second unit overrides slug and id.
#ifndef HAKIT_SLUG
#define HAKIT_SLUG         "air-quality-station"
#endif
#ifndef HAKIT_DEVICE_ID
#define HAKIT_DEVICE_ID    "air_quality_station"
#endif
#define HAKIT_DEVICE_CLASS 'M'
#define HAKIT_FW_VERSION   "2.0.0"
#define HAKIT_REPO_URL     "https://github.com/SenMorgan/Air-Quality-Station"

// Personal settings come from platformio_override.ini. The empty defaults make a missing one
// reach the message of HAKIT_REQUIRE_STRING instead of "not declared"
#ifndef WIFI_SSID
#define WIFI_SSID ""
#endif
#ifndef WIFI_PASSWORD
#define WIFI_PASSWORD ""
#endif
#ifndef WIFI_SSID_2
#define WIFI_SSID_2 ""
#endif
#ifndef WIFI_PASSWORD_2
#define WIFI_PASSWORD_2 ""
#endif
#ifndef MQTT_HOST
#define MQTT_HOST ""
#endif
#ifndef MQTT_PORT
#define MQTT_PORT 0
#endif
#ifndef MQTT_PASSWORD
#define MQTT_PASSWORD ""
#endif
#ifndef OTA_PASSWORD
#define OTA_PASSWORD ""
#endif

// Timing of the station logic, ms
#define CHECK_INTERVAL_MS   15000     // how often values are checked for a change
#define BME_STALE_MS        60000     // BME680 values turn null without a new sample
#define PM25_STALE_MS       300000    // PM2.5 turns null without a valid frame
#define DEBOUNCE_MS         50        // digital inputs
#define SENSOR_STABLE_MS    3600000   // error-free time that allows another restart on an error
#define CONNECT_WINDOW_MS   500       // MQTT connects only this soon after a BSEC sample
// Buffers. The state document and its topic must fit the MQTT client buffer
#define STATE_JSON_SIZE     384
#define MQTT_BUFFER_SIZE    512

// Firmware version, reported to Home Assistant via MQTT discovery
#define FIRMWARE_VERSION "1.3.0"

// MQTT definitions
#define DEFAULT_TOPIC             "air-quality-station/"
#define MQTT_WILL_TOPIC           DEFAULT_TOPIC "availability"
#define MQTT_QOS                  1
#define MQTT_RETAIN               1
#define MQTT_WILL_MESSAGE         "offline"
#define MQTT_AVAILABILITY_TOPIC   DEFAULT_TOPIC "availability"
#define MQTT_AVAILABILITY_MESSAGE "online"
#define MQTT_UPTIME_TOPIC         DEFAULT_TOPIC "uptime"
#define MQTT_RSSI_TOPIC           DEFAULT_TOPIC "rssi"
#define MQTT_BME680_STATUS_TOPIC  DEFAULT_TOPIC "bme680Status"

// How often to check for changed values
#define MQTT_CHECK_INTERVAL         15000 // 15 seconds
// Every value is published at least once per this time, even if it has not changed.
// Must be well below "exp_aft" in ha_discovery.h (15 minutes)
#define MQTT_HEARTBEAT_INTERVAL     (5UL * 60 * 1000) // 5 minutes
// Minimal changes to publish a value before its heartbeat
#define MIN_CHANGE_TEMPERATURE      0.1F  // °C
#define MIN_CHANGE_HUMIDITY         0.2F  // %
#define MIN_CHANGE_PRESSURE         0.1F  // hPa
#define MIN_CHANGE_IAQ              2.0F
#define MIN_CHANGE_CO2              10.0F // ppm
#define MIN_CHANGE_VOC              0.02F // ppm
#define MIN_CHANGE_PM25             1.0F  // µg/m³
#define MIN_CHANGE_RSSI             5.0F  // dBm
// Random delay of discovery after the Home Assistant start
#define DISCOVERY_MAX_DELAY         5000
// Delay of publishing all states after discovery
#define STATES_AFTER_DISCOVERY_DELAY 10000
// Reconnecting to MQTT server delay
#define RECONNECT_DELAY             5000
// Limits for the blocking parts of connecting to MQTT server
#define MQTT_TCP_TIMEOUT            2000 // ms
#define MQTT_RESPONSE_TIMEOUT       3    // seconds
// Period of saving BSEC calibration state to EEPROM (flash)
#define BSEC_STATE_SAVE_PERIOD      (6UL * 60 * 60 * 1000) // 6 hours
// Time to blink the status LED before restarting on a sensor error
#define ERROR_RESTART_DELAY         10000 // 10 seconds
// The sensor must work without errors for this time to allow another restart
#define SENSOR_STABLE_TIME          (60UL * 60 * 1000) // 1 hour
// BME680 values are not published if there was no new sample for this time
#define BSEC_STALE_TIMEOUT          (60UL * 1000) // 1 minute
// PM2.5 value is not published if no valid Vindriktning frame came for this time
#define PM25_STALE_TIMEOUT          (5UL * 60 * 1000) // 5 minutes
// Digital input debounce delay
#define DIG_IN_DEBOUNCE_DELAY       50

// Digital inputs are optional, enable them in platformio_override.ini
// with -DDIGITAL_INPUTS_ENABLED=1
#ifndef DIGITAL_INPUTS_ENABLED
#define DIGITAL_INPUTS_ENABLED 0
#endif

// IO pins
// #define LED_BUILTIN 2    // D4 - already defined in pins_arduino.h
// I2C pins can be overridden with build flags, e.g. to simulate a missing sensor
#ifndef SDA_PIN
#define SDA_PIN         12 // D6
#endif
#ifndef SCL_PIN
#define SCL_PIN         14 // D5
#endif
#define IKEA_VKG_RX_PIN 13 // D7
#define IKEA_VKG_TX_PIN 16 // D0 - not used, but must be defined
#define DIG_INPUT_1_PIN 5  // D1
#define DIG_INPUT_2_PIN 4  // D2

#endif // _DEF_H_