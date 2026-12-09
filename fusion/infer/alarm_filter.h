#pragma once

// Inference layer: turns per-frame distances into edge-triggered alarms with a
// hysteresis reset, keyed by object identity.

#include <unordered_map>

#include "fusion/config/fusion_config.h"
#include "fusion/database/fusion_types.h"

namespace lcf::fusion {

class AlarmFilter {
public:
    explicit AlarmFilter(const FusionConfig &config);

    // Marks object->alarm with the latched state and returns true exactly once
    // per entry into the alarm zone.
    bool evaluate(FusionObject *object, double now, AlarmEvent *event);

    // Drops state for objects that have not been seen for alarm_stale_sec.
    void prune(double now);

private:
    struct State {
        bool latched = false;
        double last_seen = 0.0;
    };

    FusionConfig config_;
    std::unordered_map<int, State> states_;
};

}  // namespace lcf::fusion
