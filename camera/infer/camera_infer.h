#pragma once

// Inference layer: letterbox -> engine -> decoded detections.

#include <string>
#include <vector>

#include "camera/config/camera_config.h"
#include "camera/database/camera_frame.h"
#include "camera/database/camera_result.h"
#include "camera/infer/yolo_engine.h"

namespace lcf::camera {

class CameraInfer {
public:
    explicit CameraInfer(const CameraConfig &config);

    bool init(std::string *error);

    // Runs detection on one frame; the result carries the source image and
    // timestamps unchanged so fusion can pair it with the lidar result.
    bool detect(const CameraFrame &frame, CameraResult *result, std::string *error);

private:
    cv::Mat letterbox(const cv::Mat &image, float *scale, int *pad_x, int *pad_y) const;
    void decode(const std::vector<float> &output, const std::vector<int> &dims, float scale,
                int pad_x, int pad_y, const cv::Size &frame_size,
                std::vector<Detection2D> *detections) const;

    CameraConfig config_;
    YoloEngine engine_;
};

}  // namespace lcf::camera
