#pragma once

// The values of the two enum entities: the "ops" lists of the discovery payload and the tokens
// the state document carries. test_sensor_guard checks that they agree.

#include <stdint.h>

#define ENV_SENSOR_STATUS_OPS "\"ok\",\"no_data\",\"sensor_error\",\"algorithm_error\""
#define IAQ_ACCURACY_OPS      "\"stabilizing\",\"uncertain\",\"calibrating\",\"calibrated\""

enum class SensorStatus : uint8_t { Ok, NoData, SensorError, AlgorithmError };
enum class SensorErrorSource : uint8_t { Sensor, Algorithm };      // BME68x driver, BSEC

inline const char* sensorStatusToken(SensorStatus status) {
    switch (status) {
        case SensorStatus::Ok: return "ok";
        case SensorStatus::NoData: return "no_data";
        case SensorStatus::SensorError: return "sensor_error";
        case SensorStatus::AlgorithmError: return "algorithm_error";
    }
    return nullptr;
}

// BSEC accuracy 0..3; anything else: nullptr, which the document writes as null
inline const char* iaqAccuracyToken(int accuracy) {
    switch (accuracy) {
        case 0: return "stabilizing";
        case 1: return "uncertain";
        case 2: return "calibrating";
        case 3: return "calibrated";
        default: return nullptr;
    }
}
