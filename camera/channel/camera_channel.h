#pragma once

// Channel layer: the only hand-off between the capture thread and the
// inference thread, with a bounded capacity and drop-oldest policy.

#include <cstddef>
#include <cstdint>

#include "camera/database/camera_frame.h"
#include "common/infrastructure/bounded_queue.h"

namespace lcf::camera {

class CameraChannel {
public:
    explicit CameraChannel(std::size_t capacity);

    bool push(const CameraFramePtr &frame);
    bool pop(CameraFramePtr *frame, int timeout_ms);

    void close();
    std::size_t size() const;
    std::uint64_t dropped() const;

private:
    common::BoundedQueue<CameraFramePtr> queue_;
};

}  // namespace lcf::camera
