#pragma once

// Channel layer: pairs a lidar result with a camera result by timestamp and
// degrades to single-sensor frames when one side stops delivering.

#include <condition_variable>
#include <cstddef>
#include <cstdint>
#include <deque>
#include <mutex>

#include "camera/database/camera_result.h"
#include "fusion/config/fusion_config.h"
#include "lidar/database/lidar_result.h"

namespace lcf::fusion {

struct FusionInput {
    bool has_lidar = false;
    bool has_camera = false;
    lidar::LidarResult lidar;
    camera::CameraResult camera;
};

class PairChannel {
public:
    PairChannel(const FusionConfig &config, bool lidar_enabled, bool camera_enabled);

    void push_lidar(const lidar::LidarResult &result);
    void push_camera(const camera::CameraResult &result);

    bool poll(FusionInput *input, int timeout_ms);

    void close();
    std::size_t pending() const;
    std::uint64_t dropped() const;

private:
    // Called with mutex_ held; moves every resolvable pair into ready_.
    void try_emit();
    void emit(const FusionInput &input);

    FusionConfig config_;
    bool lidar_enabled_;
    bool camera_enabled_;

    mutable std::mutex mutex_;
    std::condition_variable ready_condition_;
    lidar::LidarResult lidar_;
    camera::CameraResult camera_;
    bool has_lidar_ = false;
    bool has_camera_ = false;
    double lidar_arrival_ = 0.0;   // wall clock of the last push, for liveness
    double camera_arrival_ = 0.0;

    std::deque<FusionInput> ready_;
    std::uint64_t dropped_ = 0;
    bool closed_ = false;
};

}  // namespace lcf::fusion
