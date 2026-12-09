#include "fusion/manager/mode_controller.h"

namespace lcf::fusion {

ModeController::ModeController(bool lidar_enabled, bool camera_enabled, double warmup_sec)
    : lidar_enabled_(lidar_enabled), camera_enabled_(camera_enabled), warmup_sec_(warmup_sec) {}

PipelineMode ModeController::update(bool lidar_healthy, bool camera_healthy, double now) {
    if (start_ts_ < 0.0) start_ts_ = now;

    if (now - start_ts_ < warmup_sec_) {
        mode_ = PipelineMode::kWarmup;
        return mode_;
    }

    if (lidar_healthy && camera_healthy) {
        mode_ = PipelineMode::kFusion;
    } else if (lidar_healthy) {
        mode_ = PipelineMode::kLidarOnly;
    } else if (camera_healthy) {
        mode_ = PipelineMode::kCameraOnly;
    }
    return mode_;
}

const char *ModeController::name(PipelineMode mode) {
    switch (mode) {
        case PipelineMode::kWarmup: return "warmup";
        case PipelineMode::kFusion: return "fusion";
        case PipelineMode::kLidarOnly: return "lidar_only";
        case PipelineMode::kCameraOnly: return "camera_only";
    }
    return "unknown";
}

}  // namespace lcf::fusion
