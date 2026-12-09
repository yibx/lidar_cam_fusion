#pragma once

// Manager layer: owns the camera threads and wires device -> channel -> infer
// -> publisher. Nothing else knows which threads exist.

#include <atomic>
#include <cstdint>
#include <string>
#include <thread>

#include "camera/channel/camera_channel.h"
#include "camera/config/camera_config.h"
#include "camera/device/camera_device.h"
#include "camera/infer/camera_infer.h"
#include "camera/publish/camera_publisher.h"
#include "common/infrastructure/metrics.h"

namespace lcf::camera {

class CameraManager {
public:
    CameraManager(const CameraConfig &config, CameraPublisher *publisher);
    ~CameraManager();

    CameraManager(const CameraManager &) = delete;
    CameraManager &operator=(const CameraManager &) = delete;

    bool start(std::string *error);
    void stop();

    void print_status() const;

private:
    void capture_loop();
    void infer_loop();
    void join_threads();

    CameraConfig config_;
    CameraPublisher *publisher_;
    CameraChannel channel_;
    CameraDevice device_;
    CameraInfer infer_;

    std::thread capture_thread_;
    std::thread infer_thread_;
    std::atomic<bool> running_{false};

    common::RateCounter capture_rate_;
    common::RateCounter infer_rate_;
};

}  // namespace lcf::camera
