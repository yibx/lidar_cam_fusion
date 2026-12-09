#include "lidar/publish/lidar_publisher.h"

#include <utility>

namespace lcf::lidar {

void LidarPublisher::subscribe(Subscriber subscriber) {
    std::lock_guard<std::mutex> lock(mutex_);
    subscribers_.push_back(std::move(subscriber));
}

void LidarPublisher::publish(LidarResult result) {
    auto snapshot = std::make_shared<const LidarResult>(std::move(result));
    std::vector<Subscriber> targets;
    {
        std::lock_guard<std::mutex> lock(mutex_);
        latest_ = snapshot;
        ++published_;
        targets = subscribers_;
    }
    for (const auto &subscriber : targets) {
        if (subscriber) subscriber(*snapshot);
    }
}

double LidarPublisher::last_ts() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return latest_ != nullptr ? latest_->ts : 0.0;
}

std::uint64_t LidarPublisher::published() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return published_;
}

std::uint64_t LidarPublisher::subscribers() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return subscribers_.size();
}

}  // namespace lcf::lidar
