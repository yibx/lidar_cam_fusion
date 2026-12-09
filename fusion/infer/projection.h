#pragma once

// Inference layer: lidar frame -> image plane projection of a 3D box.

#include <opencv2/core.hpp>

#include <Eigen/Dense>

#include "fusion/config/fusion_config.h"
#include "lidar/database/lidar_result.h"

namespace lcf::fusion {

class Projection {
public:
    explicit Projection(const FusionConfig &config);

    // Projects the eight corners of the box and returns the enclosing pixel
    // rectangle, clipped to the image. False when the box is behind the camera
    // or falls outside the image.
    bool project(const lidar::TrackedObject &object, const cv::Size &image_size,
                 cv::Rect2f *rect) const;

private:
    Eigen::Matrix3d camera_matrix_;
    Eigen::Matrix4d extrinsic_;
};

}  // namespace lcf::fusion
