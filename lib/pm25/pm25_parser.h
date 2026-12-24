#pragma once

// PM2.5 sensor of the IKEA Vindriktning (PM1006): 20-byte frames at 9600 baud.
//   16 11 0B DF1 ... DF16 CS      PM2.5 = DF3 << 8 | DF4, the sum of all 20 bytes is 0
// No Arduino dependencies: tested on the host.

#include <stddef.h>
#include <stdint.h>
#include <string.h>

class Pm25Parser {
public:
    static constexpr uint8_t kFrameLength = 20;
    static constexpr uint32_t kGapMs = 200;        // a longer pause inside a frame restarts it
    static constexpr uint16_t kMaxValue = 1000;    // sensor range, ug/m3

    // True when a valid frame has just completed; pm25 is written only then
    bool feed(uint8_t byte, uint32_t now, uint16_t& pm25) {
        if (length_ > 0 && now - lastByteMs_ > kGapMs) length_ = 0;
        lastByteMs_ = now;
        buffer_[length_++] = byte;
        keepFromHeader(0);
        if (length_ < kFrameLength) return false;

        uint8_t sum = 0;
        for (uint8_t i = 0; i < kFrameLength; ++i) sum = static_cast<uint8_t>(sum + buffer_[i]);
        const uint16_t value = static_cast<uint16_t>(buffer_[5] << 8 | buffer_[6]);
        if (sum != 0 || value > kMaxValue) {
            ++rejected_;
            keepFromHeader(1);                     // a new frame may have started inside this one
            return false;
        }
        length_ = 0;
        pm25 = value;
        return true;
    }

    uint32_t rejected() const { return rejected_; }

private:
    // Drops bytes from the front until the buffer can be the start of a frame again
    void keepFromHeader(uint8_t from) {
        static constexpr uint8_t kHeader[3] = {0x16, 0x11, 0x0B};
        for (; from < length_; ++from) {
            uint8_t i = 0;
            while (i < sizeof kHeader && from + i < length_ && buffer_[from + i] == kHeader[i]) ++i;
            if (i == sizeof kHeader || from + i == length_) break;
        }
        length_ = static_cast<uint8_t>(length_ - from);
        if (from > 0) memmove(buffer_, buffer_ + from, length_);
    }

    uint8_t buffer_[kFrameLength] = {};
    uint8_t length_ = 0;
    uint32_t lastByteMs_ = 0;
    uint32_t rejected_ = 0;
};

// Average of blocks of kWindow readings, rounded to nearest
class Pm25Average {
public:
    static constexpr uint8_t kWindow = 5;

    // True when a window has just completed
    bool add(uint16_t reading, uint16_t& average) {
        sum_ += reading;
        if (++count_ < kWindow) return false;
        average = static_cast<uint16_t>((sum_ + kWindow / 2) / kWindow);
        reset();
        return true;
    }

    void reset() {
        sum_ = 0;
        count_ = 0;
    }

private:
    uint32_t sum_ = 0;
    uint8_t count_ = 0;
};
