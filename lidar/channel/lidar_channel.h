#pragma once

// Channel layer: bounded hand-off between the receive thread and the
// inference thread.

#include <cstddef>
#include <cstdint>

#include "common/infrastructure/bounded_queue.h"
#include "lidar/database/lidar_frame.h"

namespace lcf::lidar {

class LidarChannel {
public:
    explicit LidarChannel(std::size_t capacity);

    bool push(const LidarFramePtr &frame);
    bool pop(LidarFramePtr *frame, int timeout_ms);

    void close();
    std::size_t size() const;
    std::uint64_t dropped() const;

private:
    common::BoundedQueue<LidarFramePtr> queue_;
};

}  // namespace lcf::lidar
