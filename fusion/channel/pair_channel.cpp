#include "fusion/channel/pair_channel.h"

#include <chrono>
#include <cmath>

#include "common/infrastructure/time_util.h"

namespace {

constexpr std::size_t kReadyCapacity = 4;

}  // namespace

namespace lcf::fusion {

PairChannel::PairChannel(const FusionConfig &config, bool lidar_enabled, bool camera_enabled)
    : config_(config), lidar_enabled_(lidar_enabled), camera_enabled_(camera_enabled) {
    // Start the liveness clocks now, so a partner that never appears is treated
    // as dead after one timeout instead of instantly.
    lidar_arrival_ = common::now_sec();
    camera_arrival_ = common::now_sec();
}

void PairChannel::push_lidar(const lidar::LidarResult &result) {
    {
        std::lock_guard<std::mutex> lock(mutex_);
        if (closed_) return;
        lidar_arrival_ = common::now_sec();
        lidar_ = result;
        has_lidar_ = true;
        try_emit();
    }
    ready_condition_.notify_one();
}

void PairChannel::push_camera(const camera::CameraResult &result) {
    {
        std::lock_guard<std::mutex> lock(mutex_);
        if (closed_) return;
        camera_arrival_ = common::now_sec();
        camera_ = result;
        has_camera_ = true;
        try_emit();
    }
    ready_condition_.notify_one();
}

void PairChannel::try_emit() {
    if (has_lidar_ && has_camera_) {
        FusionInput input;
        const double delta = lidar_.ts - camera_.ts;
        if (std::fabs(delta) <= config_.time_tolerance) {
            input.has_lidar = true;
            input.has_camera = true;
            input.lidar = lidar_;
            input.camera = camera_;
        } else if (delta > 0.0) {
            // The camera frame is too old to describe this scan.
            input.has_lidar = true;
            input.lidar = lidar_;
            ++dropped_;
        } else {
            input.has_camera = true;
            input.camera = camera_;
            ++dropped_;
        }
        has_lidar_ = false;
        has_camera_ = false;
        emit(input);
        return;
    }

    // Only one side is buffered: emit it alone once the partner has been silent
    // for longer than the sensor timeout, which is exactly the degradation path.
    if (has_lidar_ && lidar_enabled_) {
        const bool partner_silent =
            !camera_enabled_ ||
            common::now_sec() - camera_arrival_ > config_.sensor_timeout_sec;
        if (partner_silent) {
            FusionInput input;
            input.has_lidar = true;
            input.lidar = lidar_;
            has_lidar_ = false;
            emit(input);
        }
    } else if (has_camera_ && camera_enabled_) {
        const bool partner_silent =
            !lidar_enabled_ ||
            common::now_sec() - lidar_arrival_ > config_.sensor_timeout_sec;
        if (partner_silent) {
            FusionInput input;
            input.has_camera = true;
            input.camera = camera_;
            has_camera_ = false;
            emit(input);
        }
    }
}

void PairChannel::emit(const FusionInput &input) {
    if (ready_.size() >= kReadyCapacity) {
        ready_.pop_front();
        ++dropped_;
    }
    ready_.push_back(input);
}

bool PairChannel::poll(FusionInput *input, int timeout_ms) {
    std::unique_lock<std::mutex> lock(mutex_);
    if (!ready_condition_.wait_for(lock, std::chrono::milliseconds(timeout_ms),
                                   [this] { return closed_ || !ready_.empty(); })) {
        return false;
    }
    if (ready_.empty()) return false;
    *input = std::move(ready_.front());
    ready_.pop_front();
    return true;
}

void PairChannel::close() {
    {
        std::lock_guard<std::mutex> lock(mutex_);
        closed_ = true;
    }
    ready_condition_.notify_all();
}

std::size_t PairChannel::pending() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return ready_.size();
}

std::uint64_t PairChannel::dropped() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return dropped_;
}

}  // namespace lcf::fusion
