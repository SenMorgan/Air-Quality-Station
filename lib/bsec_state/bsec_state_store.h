#pragma once

// Keeps the BSEC calibration state: when to save it (rule 9.5), in two checksummed flash slots,
// and the one-time import of the 1.x layout. No Arduino dependencies: tested on the host.
//
// The 1.x firmware kept the state in the EEPROM sector (byte 0 = blob size, the blob follows).
// The new slots are other sectors and the old one is never written, so a rollback to 1.x finds
// its calibration again.

#include <stddef.h>
#include <stdint.h>
#include <string.h>

#include <hakit/persist.h>

template <size_t N>                              // N = BSEC_MAX_STATE_BLOB_SIZE
class BsecStateStore {
    static_assert(N < 255, "the 1.x layout keeps the size in one byte");

public:
    static constexpr uint32_t kMagic = 0x42534531;   // "BSE1"
    static constexpr uint16_t kVersion = 1;
    enum class Loaded : uint8_t { None, Current, Legacy };

    explicit BsecStateStore(hakit::Storage& storage, uint32_t periodMs = 21600000, uint32_t retryMs = 600000)
        : storage_(storage), periodMs_(periodMs), retryMs_(retryMs) {}

    // legacy: the first N + 1 bytes of the 1.x EEPROM sector, or nullptr. It is looked at only when
    // the storage has never held a state. out is written unless None is returned. Writes nothing
    Loaded load(uint8_t out[N], uint32_t now, const uint8_t* legacy = nullptr) {
        Blob blob;
        const hakit::LoadResult result = hakit::loadBlob(storage_, kMagic, kVersion, blob);
        if (result == hakit::LoadResult::Ok) {
            memcpy(out, blob.data, N);
            schedule(now, periodMs_);        // the stored state is good: no write on every boot
            return Loaded::Current;
        }
        if (result == hakit::LoadResult::Empty && legacy != nullptr && legacy[0] == N) {
            memcpy(out, legacy + 1, N);
            schedule(now, periodMs_);
            return Loaded::Legacy;
        }
        return Loaded::None;
    }

    // BSEC refused the loaded state: behave as if nothing were stored
    void rejected() { scheduled_ = false; }

    // Must be called on every sample, whatever the accuracy: the period is latched here
    bool due(int accuracy, uint32_t now) {
        if (scheduled_ && !elapsed_ && now - since_ >= wait_) elapsed_ = true;
        return accuracy == 3 && (!scheduled_ || elapsed_);
    }

    // False on a failed write; then due again after retryMs
    bool save(const uint8_t state[N], uint32_t now) {
        Blob blob;
        memcpy(blob.data, state, N);
        const bool saved = hakit::saveBlob(storage_, kMagic, kVersion, blob);
        schedule(now, saved ? periodMs_ : retryMs_);
        return saved;
    }

private:
    struct Blob {
        uint8_t data[N];
    };

    void schedule(uint32_t now, uint32_t wait) {
        scheduled_ = true;
        elapsed_ = false;
        since_ = now;
        wait_ = wait;
    }

    hakit::Storage& storage_;
    const uint32_t periodMs_;
    const uint32_t retryMs_;
    uint32_t since_ = 0;
    uint32_t wait_ = 0;
    bool scheduled_ = false;                     // false: nothing is stored, due at once
    bool elapsed_ = false;
};
