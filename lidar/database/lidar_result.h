#pragma once

// Data type layer: tracked obstacle list produced by the lidar inference chain.

#include <cstdint>
#include <string>
#include <vector>

#include <Eigen/Dense>

#include "lidar/database/lidar_frame.h"

namespace lcf::lidar {

struct TrackedObject {
    int id = -1;                       // stable track id, -1 for raw detections
    Eigen::Vector3f center = Eigen::Vector3f::Zero();  // lidar frame: x fwd, y left, z up
    Eigen::Vector3f size = Eigen::Vector3f::Zero();    // x length, y width, z height
    Eigen::Vector3f velocity = Eigen::Vector3f::Zero();
    float yaw = 0.0f;                  // rotation around z, rad
    int point_count = 0;
    bool is_static = true;

    bool valid() const;
};

struct LidarResult {
    double ts = 0.0;
    std::uint64_t seq = 0;
    std::vector<TrackedObject> objects;
    CloudPtr cloud;                    // clustered cloud, reused for the BEV view
};

}  // namespace lcf::lidar
