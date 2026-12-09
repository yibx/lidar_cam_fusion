#pragma once

// Publish layer: exposes finished lidar results to the fusion manager.

#include <cstdint>
#include <functional>
#include <memory>
#include <mutex>
#include <vector>

#include "lidar/database/lidar_result.h"

namespace lcf::lidar {

class LidarPublisher {
public:
    using Subscriber = std::function<void(const LidarResult &)>;

    void subscribe(Subscriber subscriber);
    void publish(LidarResult result);

    double last_ts() const;

    std::uint64_t published() const;
    std::uint64_t subscribers() const;

private:
    mutable std::mutex mutex_;
    std::shared_ptr<const LidarResult> latest_;
    std::vector<Subscriber> subscribers_;
    std::uint64_t published_ = 0;
};

}  // namespace lcf::lidar
