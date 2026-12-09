#pragma once

// Manager layer: owns the lidar threads and wires device -> channel -> infer
// -> publisher.

#include <atomic>
#include <cstdint>
#include <string>
#include <thread>

#include "common/infrastructure/metrics.h"
#include "lidar/channel/lidar_channel.h"
#include "lidar/config/lidar_config.h"
#include "lidar/device/lidar_device.h"
#include "lidar/infer/lidar_infer.h"
#include "lidar/publish/lidar_publisher.h"

namespace lcf::lidar {

class LidarManager {
public:
    LidarManager(const LidarConfig &config, LidarPublisher *publisher);
    ~LidarManager();

    LidarManager(const LidarManager &) = delete;
    LidarManager &operator=(const LidarManager &) = delete;

    bool start(std::string *error);
    void stop();

    void print_status() const;

private:
    void receive_loop();
    void infer_loop();
    void join_threads();

    LidarConfig config_;
    LidarPublisher *publisher_;
    LidarChannel channel_;
    LidarDevice device_;
    LidarInfer infer_;

    std::thread receive_thread_;
    std::thread infer_thread_;
    std::atomic<bool> running_{false};

    common::RateCounter scan_rate_;
    common::RateCounter infer_rate_;
};

}  // namespace lcf::lidar
