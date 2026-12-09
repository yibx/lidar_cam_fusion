#pragma once

// Data type layer for the fusion stage: the object that leaves the pipeline and
// the alarm event handed to the publish layer.

#include <cstdint>
#include <string>
#include <vector>

#include <Eigen/Dense>
#include <opencv2/core.hpp>

namespace lcf::fusion {

// Pipeline degradation state, owned by the mode controller but carried through
// the data types so the publish layer can label its output.
enum class PipelineMode { kWarmup, kFusion, kLidarOnly, kCameraOnly };

struct FusionObject {
    int id = -1;                       // lidar track id, or a negative pseudo id in camera-only mode
    std::string class_name = "object";
    Eigen::Vector3f position = Eigen::Vector3f::Zero();
    Eigen::Vector3f size = Eigen::Vector3f::Zero();
    float yaw = 0.0f;
    float distance = 0.0f;             // metres from the sensor origin

    cv::Rect2f rect;                   // projected or detected box in the image
    bool has_rect = false;
    bool matched = false;              // lidar box confirmed by a camera detection
    bool is_static = true;
    bool proximity_warn = false;       // camera-only: box too large to trust the estimate
    bool alarm = false;                // latched state for visualisation
};

struct FusionResult {
    double ts = 0.0;
    std::uint64_t frame_id = 0;
    PipelineMode mode = PipelineMode::kWarmup;
    std::vector<FusionObject> objects;
    cv::Mat image;                     // camera frame, empty in lidar-only mode

    bool has_image() const;
};

struct AlarmEvent {
    int id = -1;
    std::string class_name;
    float distance = 0.0f;
    bool is_static = true;
    bool proximity_warn = false;
    double ts = 0.0;
};

}  // namespace lcf::fusion
