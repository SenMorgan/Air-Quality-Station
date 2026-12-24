#pragma once

// When the state document is worth sending. The kit's StateFilter knows only fixed thresholds, but
// the noise of the gas values grows with the value: their threshold is the larger of kMinChange
// and a share of the last published value.

#include <math.h>
#include <stddef.h>
#include <stdint.h>

#include <hakit/state_filter.h>

#include "station_state.h"

class StationFilter {
public:
    StationFilter() : filter_(kMinChange) {}

    bool isDue(const float (&values)[kFilterValues], uint32_t now) const { return filter_.isDue(values, now); }

    // Only after a successful publish. The thresholds depend on nothing but the published values,
    // so a filter with the new thresholds takes over here
    void markPublished(const float (&values)[kFilterValues], uint32_t now) {
        float minChange[kFilterValues];
        for (size_t i = 0; i < kFilterValues; ++i) {
            const float relative = kMinRelativeChange[i] * fabsf(values[i]);
            minChange[i] = relative > kMinChange[i] ? relative : kMinChange[i];   // null: NAN, the absolute one
        }
        filter_ = hakit::StateFilter<kFilterValues>(minChange);
        filter_.markPublished(values, now);
    }

private:
    hakit::StateFilter<kFilterValues> filter_;
};
