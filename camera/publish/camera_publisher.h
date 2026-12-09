#pragma once

// Publish layer: fans a finished camera result out to whoever consumes it
// (currently the fusion manager) and keeps the newest snapshot for pairing.

#include <cstdint>
#include <functional>
#include <memory>
#include <mutex>
#include <vector>

#include "camera/database/camera_result.h"

namespace lcf::camera {

class CameraPublisher {
public:
    using Subscriber = std::function<void(const CameraResult &)>;

    void subscribe(Subscriber subscriber);
    void publish(CameraResult result);

    double last_ts() const;

    std::uint64_t published() const;
    std::uint64_t subscribers() const;

private:
    mutable std::mutex mutex_;
    std::shared_ptr<const CameraResult> latest_;
    std::vector<Subscriber> subscribers_;
    std::uint64_t published_ = 0;
};

}  // namespace lcf::camera
