#include "camera/publish/camera_publisher.h"

#include <utility>

namespace lcf::camera {

void CameraPublisher::subscribe(Subscriber subscriber) {
    std::lock_guard<std::mutex> lock(mutex_);
    subscribers_.push_back(std::move(subscriber));
}

void CameraPublisher::publish(CameraResult result) {
    auto snapshot = std::make_shared<const CameraResult>(std::move(result));
    std::vector<Subscriber> targets;
    {
        std::lock_guard<std::mutex> lock(mutex_);
        latest_ = snapshot;
        ++published_;
        targets = subscribers_;
    }
    // Subscribers only enqueue, so calling them inline stays cheap and keeps
    // the producer thread from blocking on a slow consumer.
    for (const auto &subscriber : targets) {
        if (subscriber) subscriber(*snapshot);
    }
}

double CameraPublisher::last_ts() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return latest_ != nullptr ? latest_->ts : 0.0;
}

std::uint64_t CameraPublisher::published() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return published_;
}

std::uint64_t CameraPublisher::subscribers() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return subscribers_.size();
}

}  // namespace lcf::camera
