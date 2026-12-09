#include "camera/database/camera_result.h"

#include <algorithm>

namespace lcf::camera {

float Detection2D::height_px() const { return box.height; }

float Detection2D::iou(const Detection2D &other) const {
    const float x1 = std::max(box.x, other.box.x);
    const float y1 = std::max(box.y, other.box.y);
    const float x2 = std::min(box.x + box.width, other.box.x + other.box.width);
    const float y2 = std::min(box.y + box.height, other.box.y + other.box.height);
    const float inter_w = x2 - x1;
    const float inter_h = y2 - y1;
    if (inter_w <= 0.0f || inter_h <= 0.0f) return 0.0f;
    const float inter = inter_w * inter_h;
    const float uni = box.width * box.height + other.box.width * other.box.height - inter;
    return uni > 0.0f ? inter / uni : 0.0f;
}

const Detection2D *CameraResult::best_match(const cv::Rect2f &rect, float threshold) const {
    const Detection2D *best = nullptr;
    float best_iou = threshold;
    Detection2D probe;
    probe.box = rect;
    for (const auto &detection : detections) {
        const float overlap = detection.iou(probe);
        if (overlap >= best_iou) {
            best_iou = overlap;
            best = &detection;
        }
    }
    return best;
}

}  // namespace lcf::camera
