#pragma once

// Manager layer: decides which sensors the pipeline may use right now. It never
// touches data, only health flags, so a failing sensor cannot stall it.

#include "fusion/database/fusion_types.h"

namespace lcf::fusion {

class ModeController {
public:
    ModeController(bool lidar_enabled, bool camera_enabled, double warmup_sec);

    // Healthy means "enabled and delivered data within the timeout". When both
    // are unhealthy the previous mode is kept so the state does not flap.
    PipelineMode update(bool lidar_healthy, bool camera_healthy, double now);

    static const char *name(PipelineMode mode);

private:
    bool lidar_enabled_;
    bool camera_enabled_;
    double warmup_sec_;
    double start_ts_ = -1.0;
    PipelineMode mode_ = PipelineMode::kWarmup;
};

}  // namespace lcf::fusion
