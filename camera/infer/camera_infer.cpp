#include "camera/infer/camera_infer.h"

#include <algorithm>
#include <cmath>

#include <opencv2/imgproc.hpp>

#include "common/infrastructure/log.h"

namespace lcf::camera {

CameraInfer::CameraInfer(const CameraConfig &config) : config_(config) {}

bool CameraInfer::init(std::string *error) { return engine_.load(config_.engine_path, error); }

cv::Mat CameraInfer::letterbox(const cv::Mat &image, float *scale, int *pad_x, int *pad_y) const {
    const int target_w = engine_.input_width();
    const int target_h = engine_.input_height();
    const float ratio =
        std::min(static_cast<float>(target_w) / static_cast<float>(image.cols),
                 static_cast<float>(target_h) / static_cast<float>(image.rows));

    const int scaled_w = static_cast<int>(std::round(static_cast<float>(image.cols) * ratio));
    const int scaled_h = static_cast<int>(std::round(static_cast<float>(image.rows) * ratio));

    cv::Mat resized;
    cv::resize(image, resized, cv::Size(scaled_w, scaled_h), 0.0, 0.0, cv::INTER_LINEAR);

    cv::Mat canvas(target_h, target_w, CV_8UC3, cv::Scalar(114, 114, 114));
    const int offset_x = (target_w - scaled_w) / 2;
    const int offset_y = (target_h - scaled_h) / 2;
    resized.copyTo(canvas(cv::Rect(offset_x, offset_y, scaled_w, scaled_h)));

    *scale = ratio;
    *pad_x = offset_x;
    *pad_y = offset_y;
    return canvas;
}

void CameraInfer::decode(const std::vector<float> &output, const std::vector<int> &dims,
                         float scale, int pad_x, int pad_y, const cv::Size &frame_size,
                         std::vector<Detection2D> *detections) const {
    detections->clear();
    if (dims.size() != 3) return;

    // YOLOv8 exports either [1, 4+C, N] or [1, N, 4+C]; pick by the attribute axis.
    const int expected_attributes = 4 + static_cast<int>(config_.class_names.size());
    int attributes = 0;
    int cells = 0;
    bool channel_first = true;
    if (dims[1] == expected_attributes) {
        attributes = dims[1];
        cells = dims[2];
    } else if (dims[2] == expected_attributes) {
        attributes = dims[2];
        cells = dims[1];
        channel_first = false;
    } else {
        LOG_ERROR("camera infer: output shape " << dims[1] << "x" << dims[2]
                                               << " does not match " << expected_attributes
                                               << " attributes (4 box + class scores)");
        return;
    }

    const int classes = attributes - 4;
    const auto at = [&](int attribute, int cell) -> float {
        if (channel_first) {
            return output[static_cast<std::size_t>(attribute) * cells + cell];
        }
        return output[static_cast<std::size_t>(cell) * attributes + attribute];
    };

    std::vector<Detection2D> candidates;
    candidates.reserve(static_cast<std::size_t>(cells));

    for (int cell = 0; cell < cells; ++cell) {
        float best_score = 0.0f;
        int best_class = -1;
        for (int cls = 0; cls < classes; ++cls) {
            const float score = at(4 + cls, cell);
            if (score > best_score) {
                best_score = score;
                best_class = cls;
            }
        }
        if (best_score < config_.conf_threshold || best_class < 0) continue;

        const float cx = at(0, cell);
        const float cy = at(1, cell);
        const float width = at(2, cell);
        const float height = at(3, cell);

        Detection2D detection;
        detection.box.x = (cx - width * 0.5f - pad_x) / scale;
        detection.box.y = (cy - height * 0.5f - pad_y) / scale;
        detection.box.width = width / scale;
        detection.box.height = height / scale;
        detection.score = best_score;
        detection.cls_id = best_class;
        detection.label = best_class < static_cast<int>(config_.class_names.size())
                              ? config_.class_names[best_class]
                              : std::string();
        candidates.push_back(detection);
    }

    // Per-class NMS: overlapping boxes of different classes are kept on purpose.
    std::vector<Detection2D> kept;
    for (const auto &candidate : candidates) {
        bool suppress = false;
        for (const auto &accepted : kept) {
            if (accepted.cls_id == candidate.cls_id &&
                candidate.iou(accepted) > config_.nms_threshold) {
                suppress = true;
                break;
            }
        }
        if (!suppress) kept.push_back(candidate);
    }

    std::sort(kept.begin(), kept.end(),
              [](const Detection2D &lhs, const Detection2D &rhs) { return lhs.score > rhs.score; });
    if (static_cast<int>(kept.size()) > config_.max_detections) {
        kept.resize(static_cast<std::size_t>(config_.max_detections));
    }

    for (auto &detection : kept) {
        const float x1 = std::max(detection.box.x, 0.0f);
        const float y1 = std::max(detection.box.y, 0.0f);
        const float x2 = std::min(detection.box.x + detection.box.width,
                                  static_cast<float>(frame_size.width));
        const float y2 = std::min(detection.box.y + detection.box.height,
                                  static_cast<float>(frame_size.height));
        if (x2 - x1 < 2.0f || y2 - y1 < 2.0f) continue;
        detection.box = cv::Rect2f(x1, y1, x2 - x1, y2 - y1);
        detections->push_back(detection);
    }
}

bool CameraInfer::detect(const CameraFrame &frame, CameraResult *result, std::string *error) {
    if (!frame.valid()) {
        if (error != nullptr) *error = "camera infer: invalid frame";
        return false;
    }

    float scale = 1.0f;
    int pad_x = 0;
    int pad_y = 0;
    const cv::Mat canvas = letterbox(frame.image, &scale, &pad_x, &pad_y);

    std::vector<float> output;
    std::vector<int> dims;
    if (!engine_.run(canvas, &output, &dims, error)) return false;

    result->ts = frame.ts;
    result->seq = frame.seq;
    result->image = frame.image;
    decode(output, dims, scale, pad_x, pad_y, frame.image.size(), &result->detections);
    return true;
}

}  // namespace lcf::camera
