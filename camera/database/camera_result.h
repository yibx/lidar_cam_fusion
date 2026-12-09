#pragma once

// Data type layer: detector output for one camera frame.

#include <cstdint>
#include <string>
#include <vector>

#include <opencv2/core.hpp>

namespace lcf::camera {

struct Detection2D {
    cv::Rect2f box;             // pixel coordinates in the original frame
    int cls_id = -1;
    float score = 0.0f;
    std::string label;          // resolved from the model label table

    float height_px() const;
    float iou(const Detection2D &other) const;
};

struct CameraResult {
    double ts = 0.0;
    std::uint64_t seq = 0;
    std::vector<Detection2D> detections;
    cv::Mat image;              // source frame, kept for visualisation and fusion

    // Highest overlap detection above the threshold, or nullptr.
    const Detection2D *best_match(const cv::Rect2f &rect, float threshold) const;
};

}  // namespace lcf::camera
