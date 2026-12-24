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

// MQTT publish interval
#define MQTT_PUBLISH_INTERVAL       15000 // 15 seconds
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