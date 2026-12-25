#pragma once

// Everything Home Assistant learns about the station, in one place: one compile-time string in
// flash. rssi, restart_reason and uptime are emitted by HA_BEGIN. The golden files in contract/
// pin the result; unique_id and default entity ids are frozen. Include in ONE translation unit
// (every further one adds a copy to the flash image).

#include "def.h"
#include "migration_ids.h"
#include "station_tokens.h"

#include <hakit/config_check.h>
#include <hakit/discovery.h>
#include <hakit/discovery_macros.h>

#if DIGITAL_INPUTS_ENABLED
#define AQS_DIGITAL_INPUTS \
    HA_BINARY_SENSOR(digital_input_1, HA_NAME("Digital input 1") HA_ICON("mdi:toggle-switch-variant")) \
    HA_BINARY_SENSOR(digital_input_2, HA_NAME("Digital input 2") HA_ICON("mdi:toggle-switch-variant"))
#else
// Tombstones: a build without inputs removes the entities of one that had them (rule 6.9)
#define AQS_DIGITAL_INPUTS \
    HA_REMOVED("binary_sensor", digital_input_1) HA_REMOVED("binary_sensor", digital_input_2)
#endif

HAKIT_CHECK_IDS();
HAKIT_DISCOVERY(kDiscoveryPayload,
    HA_BEGIN("Air Quality Station", "SenMorgan (DIY)", "ESP8266 + BME680 + IKEA Vindriktning", "rev1")
    HA_SENSOR(temperature, HA_MEASUREMENT("temperature", "°C", 1))
    HA_SENSOR(humidity, HA_MEASUREMENT("humidity", "%", 1))
    HA_SENSOR(pressure, HA_MEASUREMENT("atmospheric_pressure", "hPa", 1))
    HA_SENSOR(iaq, HA_NAME("IAQ") HA_UNIT("IAQ") HA_STAT_MEASUREMENT HA_PRECISION(0) HA_ICON("mdi:air-filter"))
    HA_SENSOR(iaq_accuracy, HA_NAME("IAQ accuracy") HA_ENUM(IAQ_ACCURACY_OPS) HA_DIAGNOSTIC
              HA_ICON("mdi:check-decagram"))
    HA_SENSOR(co2, HA_MEASUREMENT("carbon_dioxide", "ppm", 0))
    HA_SENSOR(voc, HA_NAME("VOC") HA_MEASUREMENT("volatile_organic_compounds_parts", "ppm", 2))
    HA_SENSOR(pm25, HA_MEASUREMENT("pm25", "µg/m³", 0))
    HA_SENSOR(environment_sensor_status, HA_NAME("Environment sensor status") HA_ENUM(ENV_SENSOR_STATUS_OPS)
              HA_DIAGNOSTIC HA_ICON("mdi:alert-circle-outline"))
    AQS_DIGITAL_INPUTS
    HA_END);
