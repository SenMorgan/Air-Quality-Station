#pragma once

#include <stdint.h>

#include "station_tokens.h"

/**
 * Decides what to do when the BME680/BSEC reports an error.
 *
 * The first error restarts the device, which cures transient failures. If the
 * error is still there after the restart, the station keeps working without the
 * sensor. Another restart is allowed only after the sensor has worked without
 * errors for stableMs, so a flaky sensor can't cause a reboot loop.
 *
 * Has no Arduino dependencies, so it is tested on the host: pio test -e native
 */
class SensorGuard {
public:
    explicit SensorGuard(uint32_t stableMs) : stableMs_(stableMs) {}

    // restartedBefore: the restart was already used, must survive the reboot
    void begin(bool restartedBefore) { restartUsed_ = restartedBefore; }

    // True if the device has to be restarted
    bool onError(SensorErrorSource source) {
        source_ = source;
        hasError_ = true;
        working_ = false;
        if (restartUsed_) return false;
        restartUsed_ = true;
        return true;
    }

    // Must be called on every valid sample. True if the restart has just become allowed again
    bool onSample(uint32_t now) {
        hasError_ = false;
        if (!working_) {
            working_ = true;
            workingSince_ = now;
        }
        if (restartUsed_ && now - workingSince_ >= stableMs_) {
            restartUsed_ = false;
            return true;
        }
        return false;
    }

    bool hasError() const { return hasError_; }

    SensorStatus status(bool dataIsFresh) const {
        if (hasError_) {
            return source_ == SensorErrorSource::Sensor ? SensorStatus::SensorError : SensorStatus::AlgorithmError;
        }
        return dataIsFresh ? SensorStatus::Ok : SensorStatus::NoData;
    }

private:
    const uint32_t stableMs_;
    uint32_t workingSince_ = 0;
    bool working_ = false;
    bool restartUsed_ = false;
    bool hasError_ = false;
    SensorErrorSource source_ = SensorErrorSource::Sensor;
};
