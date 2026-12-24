#pragma once

// The state document "<slug>/state": every value in every message, null for a value that failed
// or is not ready (rule 4.2). No Arduino dependencies: tested on the host.

#include <math.h>
#include <stddef.h>
#include <stdint.h>

#include <hakit/json_state.h>

#include "def.h"                        // the identity macros, before the discovery macros
#include "station_tokens.h"

#include <hakit/discovery_macros.h>

// 7: the header of an MQTT publish packet
static_assert(STATE_JSON_SIZE + sizeof(HA_TOPIC_STATE) + 7 <= MQTT_BUFFER_SIZE,
              "the state document must fit the MQTT client buffer");

struct StationValues {
    int rssi;
    const char* restartReason;
    uint32_t uptimeS;
    float temperature, humidity, pressure, iaq, co2, voc;   // NAN = null; pressure in hPa
    int iaqAccuracy;                                        // -1 = null, 0..3
    int pm25;                                               // -1 = null
    SensorStatus status;
    bool digitalInputs, input1, input2;                     // true = pin high (contact open) = "ON"
};

// The values that decide whether the document is worth sending: document order, without
// restart_reason, which cannot change while the device runs
constexpr size_t kFilterValues = 13;
constexpr float kMinChange[kFilterValues] = {
    INFINITY,    // rssi: the heartbeat only, it says nothing about the air
    INFINITY,    // uptime: the heartbeat only
    0.1f,        // temperature, °C
    0.2f,        // humidity, %
    0.1f,        // pressure, hPa
    2,           // iaq
    0.5f,        // iaq_accuracy (index)
    10,          // co2, ppm
    0.02f,       // voc, ppm
    1,           // pm25, µg/m³
    0.5f,        // environment_sensor_status (index)
    0.5f,        // digital_input_1
    0.5f,        // digital_input_2
};

// The same as a share of the last published value; the larger of the two counts (StationFilter).
// Measured within one minute in polluted air, largest difference between two readings:
// VOC 18.929..19.486 ppm = 2.9 %, CO2 2103..2115 ppm and IAQ 210.3..211.5 = 0.6 %.
// VOC 4 %: above that noise, and up to 0.5 ppm (clean air) the absolute 0.02 ppm stays in force.
// CO2 and IAQ 2 %: over three times the noise; the absolute values hold up to 500 ppm and IAQ 100.
constexpr float kMinRelativeChange[kFilterValues] = {
    0, 0, 0, 0, 0,
    0.02f,       // iaq
    0,
    0.02f,       // co2
    0.04f,       // voc
    0, 0, 0, 0,
};

inline void filterVector(const StationValues& v, float (&out)[kFilterValues]) {
    out[0] = static_cast<float>(v.rssi);
    out[1] = static_cast<float>(v.uptimeS);
    out[2] = v.temperature;
    out[3] = v.humidity;
    out[4] = v.pressure;
    out[5] = v.iaq;
    out[6] = v.iaqAccuracy < 0 ? NAN : static_cast<float>(v.iaqAccuracy);
    out[7] = v.co2;
    out[8] = v.voc;
    out[9] = v.pm25 < 0 ? NAN : static_cast<float>(v.pm25);
    out[10] = static_cast<float>(v.status);
    out[11] = v.digitalInputs ? static_cast<float>(v.input1) : NAN;
    out[12] = v.digitalInputs ? static_cast<float>(v.input2) : NAN;
}

// False: the document did not fit and must not be sent
inline bool writeStateJson(const StationValues& v, hakit::JsonState& json) {
    json.integer("rssi", v.rssi)
        .str("restart_reason", v.restartReason)
        .uinteger("uptime", v.uptimeS)
        .num("temperature", v.temperature, 2)
        .num("humidity", v.humidity, 2)
        .num("pressure", v.pressure, 2)
        .num("iaq", v.iaq, 1)
        .str("iaq_accuracy", iaqAccuracyToken(v.iaqAccuracy))
        .num("co2", v.co2, 0)
        .num("voc", v.voc, 3);
    if (v.pm25 < 0) json.null("pm25");
    else json.integer("pm25", v.pm25);
    json.str("environment_sensor_status", sensorStatusToken(v.status));
    if (v.digitalInputs) {
        json.str("digital_input_1", v.input1 ? "ON" : "OFF")
            .str("digital_input_2", v.input2 ? "ON" : "OFF");
    }
    return json.finish();
}
