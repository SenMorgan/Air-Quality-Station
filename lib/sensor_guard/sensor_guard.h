#pragma once

#include <stdint.h>
#include <stdio.h>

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
    explicit SensorGuard(uint32_t stableMs) : stableMs(stableMs) {}

    // restartedBefore: the restart was already used, must survive the reboot
    void begin(bool restartedBefore) { restartUsed = restartedBefore; }

    /**
     * @return true if the device has to be restarted
     */
    bool onError(const char *source, int code) {
        snprintf(error, sizeof(error), "%s error %d", source, code);
        working = false;
        if (restartUsed) {
            return false;
        }
        restartUsed = true;
        return true;
    }

    /**
     * @brief Must be called on every valid sample.
     * @return true if the restart has just become allowed again
     */
    bool onSample(uint32_t now) {
        error[0] = '\0';
        if (!working) {
            working = true;
            workingSince = now;
        }
        if (restartUsed && now - workingSince >= stableMs) {
            restartUsed = false;
            return true;
        }
        return false;
    }

    bool hasError() const { return error[0] != '\0'; }

    const char *status(bool dataIsFresh) const {
        if (hasError()) {
            return error;
        }
        return dataIsFresh ? "OK" : "No data";
    }

private:
    const uint32_t stableMs;
    uint32_t workingSince = 0;
    bool working = false;
    bool restartUsed = false;
    char error[32] = "";
};
