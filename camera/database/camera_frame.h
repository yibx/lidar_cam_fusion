#pragma once

// Data type layer: the raw camera frame as it leaves the device.

#include <cstdint>
#include <memory>

#include <opencv2/core.hpp>

namespace lcf::camera {

struct CameraFrame {
    cv::Mat image;              // BGR, 8 bit
    double ts = 0.0;            // capture time on the process monotonic clock
    std::uint64_t seq = 0;      // monotonically increasing capture index

    bool valid() const;
};

using CameraFramePtr = std::shared_ptr<CameraFrame>;

}  // namespace lcf::camera
