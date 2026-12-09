#pragma once

// Configuration layer for the fusion stage: extrinsics, matching thresholds,
// alarm policy and visualisation.

#include <nlohmann/json.hpp>
#include <string>

#include <Eigen/Dense>

namespace lcf::fusion {

struct FusionConfig {
    // Time pairing
    double time_tolerance = 0.08;       // lidar/camera timestamp match window

    // Matching
    float iou_threshold = 0.35f;

    // Alarm
    float alarm_distance = 5.0f;
    float alarm_reset_distance = 5.5f;  // hysteresis, must exceed alarm_distance
    double alarm_stale_sec = 3.0;

    // Camera-only ranging
    float mono_known_height = 1.7f;     // assumed object height in metres
    float mono_max_range = 60.0f;
    float mono_warn_height_ratio = 0.5f;  // box taller than this fraction of the image

    // Sensor supervision
    double warmup_sec = 2.0;
    double sensor_timeout_sec = 1.0;

    // Calibration: camera intrinsics and lidar->camera extrinsics
    Eigen::Matrix3d camera_matrix = Eigen::Matrix3d::Identity();
    Eigen::Matrix4f extrinsic = Eigen::Matrix4f::Identity();

    // Visualisation
    bool show_window = true;
    bool draw_bev = true;
    float bev_range = 30.0f;            // metres covered by half the BEV canvas
    int save_interval = 0;              // >0 saves every Nth fused frame
    std::string save_directory = "output";

    bool load(const nlohmann::json &document, std::string *error);
    bool validate(std::string *error) const;
    // Signed projection distance along the optical axis, used for the BEV range.
    float distance_from_origin(const Eigen::Vector3f &position) const;
};

}  // namespace lcf::fusion
