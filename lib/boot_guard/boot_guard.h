#pragma once

// What survives a restart in RTC memory: the crash counter of the safe mode (the kit's
// SafeModeCounter, rule 9.7) and the mark that the one restart on a sensor error was used.
// Each has its own storage: one storage holds one blob. No Arduino dependencies.

#include <stddef.h>
#include <stdint.h>

#include <hakit/persist.h>
#include <hakit/rtc_layout.h>
#include <hakit/safe_mode.h>

namespace boot_guard {

constexpr uint8_t kCrashLimit = 3;                // crash resets in a row before the safe mode
constexpr uint32_t kHealthyAfterMs = 300000;      // 5 min of normal work clear the counter
constexpr uint32_t kSafeModeMs = 900000;          // the safe mode ends with a restart after 15 min

constexpr uint32_t kSafeModeBlock = 64;           // RTC memory, 4-byte blocks
constexpr uint32_t kRestartMarkBlock = 72;
constexpr size_t kRtcBytes = 20;                  // 16 of the blob header + 4

// An RtcStorage outside the project's range silently has capacity 0
static_assert(hakit::esp::isProjectRtcRange(kSafeModeBlock, kRtcBytes), "crash counter: not a project RTC range");
static_assert(hakit::esp::isProjectRtcRange(kRestartMarkBlock, kRtcBytes), "restart mark: not a project RTC range");
static_assert(kSafeModeBlock + kRtcBytes / 4 <= kRestartMarkBlock, "the RTC ranges overlap");

// True: start in the safe mode. An unusable record (another kind of blob, a damaged one) is
// erased first: the counter swallows a failed write, so it would silently disable the safe mode
inline bool begin(hakit::SafeModeCounter& counter, hakit::Storage& rtc, const char* restartReason, uint32_t now) {
    uint32_t record;
    if (hakit::loadBlob(rtc, hakit::SafeModeCounter::kMagic, hakit::SafeModeCounter::kVersion, record) !=
        hakit::LoadResult::Ok) {
        hakit::eraseStorage(rtc);
    }
    return counter.begin(restartReason, now);
}

}  // namespace boot_guard

class SensorRestartMark {
public:
    static constexpr uint32_t kMagic = 0x41515331;   // "AQS1"
    static constexpr uint16_t kVersion = 1;

    explicit SensorRestartMark(hakit::Storage& rtc) : rtc_(rtc) {}

    bool used() const {
        uint32_t value = 0;
        return hakit::loadBlob(rtc_, kMagic, kVersion, value) == hakit::LoadResult::Ok && value == 1;
    }

    void set(bool used) {
        const uint32_t value = used ? 1 : 0;
        if (hakit::saveBlob(rtc_, kMagic, kVersion, value)) return;
        hakit::eraseStorage(rtc_);                   // a foreign blob is in the way
        hakit::saveBlob(rtc_, kMagic, kVersion, value);
    }

private:
    hakit::Storage& rtc_;
};
