#pragma once

// Inference layer entry point: frame in, tracked objects out. This is what the
// manager calls; the processor and tracker are implementation detail below it.

#include <string>

#include "lidar/config/lidar_config.h"
#include "lidar/database/lidar_frame.h"
#include "lidar/database/lidar_result.h"
#include "lidar/infer/cloud_processor.h"
#include "lidar/infer/tracker.h"

namespace lcf::lidar {

class LidarInfer {
public:
    explicit LidarInfer(const LidarConfig &config);

    bool init(std::string *error);

    // False when the frame is unusable; a valid frame with no cluster still
    // produces a result (empty object list) so the consumer keeps running.
    bool process(const LidarFrame &frame, LidarResult *result);

private:
    CloudProcessor processor_;
    Tracker tracker_;
    double last_ts_ = -1.0;
};

}  // namespace lcf::lidar
