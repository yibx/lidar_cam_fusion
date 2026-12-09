#include "camera/manager/camera_manager.h"

#include <chrono>
#include <utility>

#include "common/infrastructure/log.h"
#include "common/infrastructure/time_util.h"

namespace lcf::camera {

CameraManager::CameraManager(const CameraConfig &config, CameraPublisher *publisher)
    : config_(config),
      publisher_(publisher),
      channel_(config.channel_capacity),
      device_(config),
      infer_(config) {}

CameraManager::~CameraManager() { stop(); }

bool CameraManager::start(std::string *error) {
    if (running_) return true;
    if (!config_.enabled) {
        LOG_INFO("camera chain disabled by configuration");
        return true;
    }
    if (!infer_.init(error)) return false;

    // A camera that is offline at boot is not a fatal error: the capture thread
    // keeps retrying with backoff while the fusion manager degrades to lidar.
    std::string device_error;
    if (!device_.open(&device_error)) {
        LOG_WARN(device_error << " (capture thread will retry)");
    }

    running_ = true;
    capture_thread_ = std::thread(&CameraManager::capture_loop, this);
    infer_thread_ = std::thread(&CameraManager::infer_loop, this);
    return true;
}

void CameraManager::stop() {
    if (!running_) return;
    running_ = false;
    channel_.close();
    join_threads();
    device_.close();
    LOG_INFO("camera chain stopped, frames=" << publisher_->published() << " drop=" << channel_.dropped());
}

void CameraManager::join_threads() {
    if (capture_thread_.joinable()) capture_thread_.join();
    if (infer_thread_.joinable()) infer_thread_.join();
}

void CameraManager::capture_loop() {
    CameraFrame frame;
    while (running_) {
        if (!device_.grab(&frame)) {
            std::this_thread::sleep_for(std::chrono::milliseconds(50));
            continue;
        }
        const CameraFramePtr shared = std::make_shared<CameraFrame>(std::move(frame));
        channel_.push(shared);
        capture_rate_.tick();
    }
}

void CameraManager::infer_loop() {
    CameraFramePtr frame;
    while (running_) {
        if (!channel_.pop(&frame, 100)) continue;

        CameraResult result;
        std::string error;
        if (!infer_.detect(*frame, &result, &error)) {
            LOG_WARN(error);
            continue;
        }
        publisher_->publish(std::move(result));
        infer_rate_.tick();
    }
}

void CameraManager::print_status() const {
    LOG_INFO("camera: capture " << capture_rate_.rate() << " fps, infer " << infer_rate_.rate()
                                << " fps, total " << infer_rate_.total() << " frame(s), queue "
                                << channel_.size() << ", drop " << channel_.dropped()
                                << ", reconnects " << device_.reconnect_count()
                                << (device_.connected() ? ", stream up" : ", stream down"));
}

}  // namespace lcf::camera
