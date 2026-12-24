#pragma once

// A level is accepted after the raw reading has stayed unchanged for delayMs.
// No Arduino dependencies: tested on the host.

#include <stdint.h>

class Debouncer {
public:
    explicit Debouncer(bool initialLevel, uint32_t delayMs = 50)
        : level_(initialLevel), raw_(initialLevel), delayMs_(delayMs) {}

    // True when the stable level has just changed
    bool update(bool rawLevel, uint32_t now) {
        if (rawLevel != raw_) {
            raw_ = rawLevel;
            changedAt_ = now;
            return false;
        }
        if (raw_ == level_ || now - changedAt_ < delayMs_) return false;
        level_ = raw_;
        return true;
    }

    bool level() const { return level_; }

private:
    bool level_;
    bool raw_;
    uint32_t delayMs_;
    uint32_t changedAt_ = 0;
};
