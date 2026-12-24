/**
 * @file def.h
 * @author SenMorgan https://github.com/SenMorgan
 * @date 2022-06-05
 *
 * @copyright Copyright (c) 2021 Sen Morgan
 *
 * Identity, timing and pins. Macros only: the discovery macros and C files can use them.
 */
#pragma once

// Identity. A second unit overrides slug and id in platformio_override.ini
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

// Test hook (hardware checks only, never in platformio_override.ini): point the firmware at a
// broker that does not answer, e.g. PLATFORMIO_BUILD_FLAGS=-DTEST_BROKER_HOST=\"192.0.2.1\"
#ifdef TEST_BROKER_HOST
#undef MQTT_HOST
#define MQTT_HOST TEST_BROKER_HOST
#endif

// Timing, ms
#define CHECK_INTERVAL_MS      15000     // how often values are checked for a change
#define BME_STALE_MS           60000     // BME680 values turn null without a new sample
#define PM25_STALE_MS          300000    // PM2.5 turns null without a valid frame
#define DEBOUNCE_MS            50        // digital inputs
#define SENSOR_STABLE_MS       3600000   // error-free time that allows another restart on an error
#define ERROR_RESTART_DELAY_MS 10000     // the LED blinks this long before that restart
#define CONNECT_WINDOW_MS      500       // MQTT connects only this soon after a BSEC sample
#define TCP_TIMEOUT_MS         2000

// Buffers. The state document and its topic must fit the MQTT client buffer
#define STATE_JSON_SIZE        384
#define MQTT_BUFFER_SIZE       512

// Digital inputs are optional, enable them in platformio_override.ini
// with -DDIGITAL_INPUTS_ENABLED=1
#ifndef DIGITAL_INPUTS_ENABLED
#define DIGITAL_INPUTS_ENABLED 0
#endif

// IO pins. LED_BUILTIN (D4) comes from pins_arduino.h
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
