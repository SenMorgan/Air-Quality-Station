#pragma once

#include <math.h>
#include <stdint.h>

/**
 * Decides if a value is worth publishing: it has changed by at least minChange
 * since the last published one, or was not published for heartbeatMs.
 *
 * The change is counted from the last published value, not from the previous
 * reading, so a slow drift is not lost.
 *
 * Has no Arduino dependencies, so it is tested on the host: pio test -e native
 */
class PublishFilter {
public:
    PublishFilter(float minChange, uint32_t heartbeatMs) : minChange(minChange), heartbeatMs(heartbeatMs) {}

    bool isDue(float value, uint32_t now) const {
        return !published || fabsf(value - lastValue) >= minChange || now - lastMs >= heartbeatMs;
    }

    // Must be called only if the value was really sent, otherwise it is retried
    void markPublished(float value, uint32_t now) {
        published = true;
        lastValue = value;
        lastMs = now;
    }

private:
    const float minChange;
    const uint32_t heartbeatMs;
    bool published = false;
    float lastValue = 0;
    uint32_t lastMs = 0;
};
