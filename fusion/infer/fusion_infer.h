#pragma once

// Inference layer: builds FusionResult for the three supported input
// combinations. No hardware and no threads here.

#include <string>
#include <vector>

#include <opencv2/core.hpp>

#include "camera/database/camera_result.h"
#include "fusion/config/fusion_config.h"
#include "fusion/database/fusion_types.h"
#include "fusion/infer/projection.h"
#include "lidar/database/lidar_result.h"

namespace lcf::fusion {

class FusionInfer {
public:
    explicit FusionInfer(const FusionConfig &config);

    bool init(std::string *error);

    // lidar geometry + camera labels, matched by box overlap
    FusionResult fuse(const lidar::LidarResult &lidar_result,
                      const camera::CameraResult &camera_result);

    // lidar only: geometry and distance, no class
    FusionResult lidar_only(const lidar::LidarResult &lidar_result);

    // camera only: class labels and a pinhole distance estimate
    FusionResult camera_only(const camera::CameraResult &camera_result);

private:
    void fill_from_track(const lidar::TrackedObject &track, FusionObject *object) const;

    FusionConfig config_;
    Projection projection_;

    struct CameraHint {
        cv::Rect2f box;
        int id = -1;
    };
    std::vector<CameraHint> camera_hints_;
    int next_camera_id_ = -1;  // negative ids never collide with lidar track ids
};

}  // namespace lcf::fusion
