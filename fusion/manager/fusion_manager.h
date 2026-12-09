#pragma once

// Manager layer: consumes both sensor publishers, runs the fusion chain and
// owns the supervision state machine. This is the only place that knows all
// three stages at once.

#include <atomic>
#include <string>
#include <thread>

#include "camera/publish/camera_publisher.h"
#include "common/infrastructure/metrics.h"
#include "fusion/channel/pair_channel.h"
#include "fusion/config/fusion_config.h"
#include "fusion/database/fusion_types.h"
#include "fusion/infer/alarm_filter.h"
#include "fusion/infer/fusion_infer.h"
#include "fusion/manager/mode_controller.h"
#include "fusion/publish/alarm_publisher.h"
#include "fusion/publish/visual_publisher.h"
#include "lidar/publish/lidar_publisher.h"

namespace lcf::fusion {

class FusionManager {
public:
    FusionManager(const FusionConfig &config, bool lidar_enabled, bool camera_enabled,
                  camera::CameraPublisher *camera_publisher,
                  lidar::LidarPublisher *lidar_publisher);
    ~FusionManager();

    FusionManager(const FusionManager &) = delete;
    FusionManager &operator=(const FusionManager &) = delete;

    bool init(std::string *error);
    bool start(std::string *error);
    void stop();

    PipelineMode mode() const { return mode_.load(); }
    void print_status() const;

private:
    void loop();
    void handle(FusionInput &input);

    FusionConfig config_;
    bool lidar_enabled_;
    bool camera_enabled_;
    camera::CameraPublisher *camera_publisher_;
    lidar::LidarPublisher *lidar_publisher_;

    PairChannel channel_;
    FusionInfer infer_;
    AlarmFilter alarm_filter_;
    ModeController mode_controller_;
    AlarmPublisher alarm_publisher_;
    VisualPublisher visual_publisher_;

    std::thread thread_;
    std::atomic<bool> running_{false};
    std::atomic<PipelineMode> mode_{PipelineMode::kWarmup};
    common::RateCounter fused_rate_;
};

}  // namespace lcf::fusion
