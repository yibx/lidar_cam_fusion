#include "fusion/infer/fusion_infer.h"

#include <algorithm>
#include <cmath>

#include "common/infrastructure/log.h"

namespace {

float overlap_ratio(const cv::Rect2f &lhs, const cv::Rect2f &rhs) {
    const float x1 = std::max(lhs.x, rhs.x);
    const float y1 = std::max(lhs.y, rhs.y);
    const float x2 = std::min(lhs.x + lhs.width, rhs.x + rhs.width);
    const float y2 = std::min(lhs.y + lhs.height, rhs.y + rhs.height);
    const float width = x2 - x1;
    const float height = y2 - y1;
    if (width <= 0.0f || height <= 0.0f) return 0.0f;
    const float intersection = width * height;
    const float uni = lhs.width * lhs.height + rhs.width * rhs.height - intersection;
    return uni > 0.0f ? intersection / uni : 0.0f;
}

}  // namespace

namespace lcf::fusion {

FusionInfer::FusionInfer(const FusionConfig &config) : config_(config), projection_(config) {}

bool FusionInfer::init(std::string *error) {
    // Everything needed is already validated by FusionConfig; running the check
    // here again makes a mis-wired config fail at start instead of mid-run.
    return config_.validate(error);
}

void FusionInfer::fill_from_track(const lidar::TrackedObject &track, FusionObject *object) const {
    object->id = track.id;
    object->position = track.center;
    object->size = track.size;
    object->yaw = track.yaw;
    object->distance = config_.distance_from_origin(track.center);
    object->is_static = track.is_static;
}

FusionResult FusionInfer::fuse(const lidar::LidarResult &lidar_result,
                               const camera::CameraResult &camera_result) {
    FusionResult result;
    result.ts = lidar_result.ts;
    result.frame_id = lidar_result.seq;
    result.image = camera_result.image;
    result.objects.reserve(lidar_result.objects.size());

    for (const auto &track : lidar_result.objects) {
        if (!track.valid()) continue;
        FusionObject object;
        fill_from_track(track, &object);

        cv::Rect2f projected;
        if (projection_.project(track, camera_result.image.size(), &projected)) {
            object.rect = projected;
            object.has_rect = true;
            const camera::Detection2D *match =
                camera_result.best_match(projected, config_.iou_threshold);
            if (match != nullptr) {
                object.class_name = match->label;
                object.matched = true;
            }
        }
        result.objects.push_back(object);
    }
    return result;
}

FusionResult FusionInfer::lidar_only(const lidar::LidarResult &lidar_result) {
    FusionResult result;
    result.ts = lidar_result.ts;
    result.frame_id = lidar_result.seq;
    result.objects.reserve(lidar_result.objects.size());

    for (const auto &track : lidar_result.objects) {
        if (!track.valid()) continue;
        FusionObject object;
        fill_from_track(track, &object);
        object.class_name = "object";
        result.objects.push_back(object);
    }
    return result;
}

FusionResult FusionInfer::camera_only(const camera::CameraResult &camera_result) {
    FusionResult result;
    result.ts = camera_result.ts;
    result.frame_id = camera_result.seq;
    result.image = camera_result.image;
    result.objects.reserve(camera_result.detections.size());

    const double focal = config_.camera_matrix(0, 0);
    const double principal_x = config_.camera_matrix(0, 2);

    // Ids are carried over from the previous frame by overlap, so the alarm
    // filter sees one continuous object instead of a new id every frame.
    const std::vector<CameraHint> previous = camera_hints_;
    std::vector<bool> hint_used(previous.size(), false);
    camera_hints_.clear();

    for (const auto &detection : camera_result.detections) {
        const float box_height = detection.height_px();
        if (box_height < 4.0f) continue;

        int id = -1;
        for (std::size_t index = 0; index < previous.size(); ++index) {
            if (hint_used[index]) continue;
            if (overlap_ratio(detection.box, previous[index].box) <= 0.4f) continue;
            hint_used[index] = true;
            id = previous[index].id;
            break;
        }
        if (id < 0) id = next_camera_id_--;
        CameraHint hint;
        hint.box = detection.box;
        hint.id = id;
        camera_hints_.push_back(hint);

        FusionObject object;
        object.id = id;
        object.class_name = detection.label;
        object.rect = detection.box;
        object.has_rect = true;
        object.matched = false;
        object.is_static = false;  // no velocity available from a single camera
        object.size = Eigen::Vector3f(0.6f, 0.6f, config_.mono_known_height);

        // Pinhole estimate: distance = f * known height / observed height.
        const double estimated = focal * config_.mono_known_height / box_height;
        const double bearing =
            std::atan2(static_cast<double>(detection.box.x + detection.box.width * 0.5f) - principal_x,
                       focal);

        object.position = Eigen::Vector3f(static_cast<float>(estimated * std::cos(bearing)),
                                          static_cast<float>(-estimated * std::sin(bearing)), 0.0f);
        object.distance = static_cast<float>(estimated);

        // A box that fills the frame means the estimate is no longer trustworthy,
        // so it is reported as a proximity warning instead of a fake distance.
        const float image_height =
            camera_result.image.empty() ? 0.0f : static_cast<float>(camera_result.image.rows);
        object.proximity_warn =
            image_height > 0.0f && box_height / image_height >= config_.mono_warn_height_ratio;

        if (estimated > config_.mono_max_range && !object.proximity_warn) continue;
        result.objects.push_back(object);
    }
    return result;
}

}  // namespace lcf::fusion
