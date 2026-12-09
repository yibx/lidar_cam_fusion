#include "fusion/manager/fusion_manager.h"

#include "common/infrastructure/log.h"
#include "common/infrastructure/time_util.h"

namespace lcf::fusion {

using common::now_sec;

FusionManager::FusionManager(const FusionConfig &config, bool lidar_enabled, bool camera_enabled,
                             camera::CameraPublisher *camera_publisher,
                             lidar::LidarPublisher *lidar_publisher)
    : config_(config),
      lidar_enabled_(lidar_enabled),
      camera_enabled_(camera_enabled),
      camera_publisher_(camera_publisher),
      lidar_publisher_(lidar_publisher),
      channel_(config, lidar_enabled, camera_enabled),
      infer_(config),
      alarm_filter_(config),
      mode_controller_(lidar_enabled, camera_enabled, config.warmup_sec),
      visual_publisher_(config) {}

FusionManager::~FusionManager() { stop(); }

bool FusionManager::init(std::string *error) {
    if (!infer_.init(error)) return false;
    return visual_publisher_.init(error);
}

bool FusionManager::start(std::string *error) {
    if (running_) return true;
    if (lidar_enabled_) {
        lidar_publisher_->subscribe([this](const lidar::LidarResult &result) {
            channel_.push_lidar(result);
        });
    }
    if (camera_enabled_) {
        camera_publisher_->subscribe([this](const camera::CameraResult &result) {
            channel_.push_camera(result);
        });
    }
    if (lidar_publisher_->subscribers() == 0 && camera_publisher_->subscribers() == 0) {
        if (error != nullptr) *error = "fusion: no sensor subscribed";
        return false;
    }

    running_ = true;
    thread_ = std::thread(&FusionManager::loop, this);
    return true;
}

void FusionManager::stop() {
    if (!running_) return;
    running_ = false;
    channel_.close();
    if (thread_.joinable()) thread_.join();
    visual_publisher_.close();
    LOG_INFO("fusion stopped, frames=" << fused_rate_.total() << " alarms="
                                       << alarm_publisher_.total());
}

void FusionManager::loop() {
    PipelineMode previous = PipelineMode::kWarmup;
    while (running_) {
        FusionInput input;
        const bool received = channel_.poll(&input, 100);

        const double now = now_sec();
        const double lidar_ts = lidar_publisher_->last_ts();
        const double camera_ts = camera_publisher_->last_ts();
        const bool lidar_healthy =
            lidar_enabled_ && lidar_ts > 0.0 && now - lidar_ts <= config_.sensor_timeout_sec;
        const bool camera_healthy =
            camera_enabled_ && camera_ts > 0.0 && now - camera_ts <= config_.sensor_timeout_sec;

        const PipelineMode mode = mode_controller_.update(lidar_healthy, camera_healthy, now);
        if (mode != previous) {
            LOG_INFO("pipeline mode " << ModeController::name(previous) << " -> "
                                      << ModeController::name(mode));
            previous = mode;
        }
        mode_.store(mode);

        if (received) handle(input);
    }
}

void FusionManager::handle(FusionInput &input) {
    const PipelineMode mode = mode_.load();
    FusionResult result;

    if (mode == PipelineMode::kFusion && input.has_lidar && input.has_camera) {
        result = infer_.fuse(input.lidar, input.camera);
    } else if (input.has_lidar) {
        result = infer_.lidar_only(input.lidar);
    } else if (input.has_camera) {
        result = infer_.camera_only(input.camera);
    } else {
        return;
    }
    result.mode = mode;

    const double now = now_sec();
    for (auto &object : result.objects) {
        AlarmEvent event;
        // The filter also writes the latched state back for the visualiser.
        if (alarm_filter_.evaluate(&object, now, &event)) alarm_publisher_.publish(event);
    }
    alarm_filter_.prune(now);

    visual_publisher_.publish(result);
    fused_rate_.tick();
}

void FusionManager::print_status() const {
    LOG_INFO("fusion: mode " << ModeController::name(mode_.load()) << ", " << fused_rate_.rate()
                             << " frame/s, rendered " << visual_publisher_.rendered()
                             << ", pair queue " << channel_.pending() << ", pair drop "
                             << channel_.dropped() << ", alarms " << alarm_publisher_.total());
}

}  // namespace lcf::fusion
