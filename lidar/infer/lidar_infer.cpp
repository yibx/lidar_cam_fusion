#include "lidar/infer/lidar_infer.h"

namespace lcf::lidar {

LidarInfer::LidarInfer(const LidarConfig &config) : processor_(config), tracker_(config) {}

bool LidarInfer::init(std::string *error) { return processor_.init(error); }

bool LidarInfer::process(const LidarFrame &frame, LidarResult *result) {
    if (!frame.valid()) return false;

    std::vector<TrackedObject> detections;
    processor_.process(frame, &detections);

    // The tracker integrates over the real time between scans and clamps it, so
    // a stalled pipeline cannot blow up the prediction.
    const double dt = last_ts_ > 0.0 ? frame.ts - last_ts_ : 0.1;
    last_ts_ = frame.ts;

    result->ts = frame.ts;
    result->seq = frame.seq;
    result->objects = tracker_.update(detections, dt);
    result->cloud = processor_.clustered_cloud();
    return true;
}

}  // namespace lcf::lidar
