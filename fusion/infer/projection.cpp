#include "fusion/infer/projection.h"

#include <algorithm>
#include <limits>

namespace lcf::fusion {

Projection::Projection(const FusionConfig &config)
    : camera_matrix_(config.camera_matrix), extrinsic_(config.extrinsic.cast<double>()) {}

bool Projection::project(const lidar::TrackedObject &object, const cv::Size &image_size,
                         cv::Rect2f *rect) const {
    const float half_length = object.size.x() * 0.5f;
    const float half_width = object.size.y() * 0.5f;
    const float half_height = object.size.z() * 0.5f;
    const float cosine = std::cos(object.yaw);
    const float sine = std::sin(object.yaw);

    float min_u = std::numeric_limits<float>::max();
    float min_v = std::numeric_limits<float>::max();
    float max_u = -std::numeric_limits<float>::max();
    float max_v = -std::numeric_limits<float>::max();

    for (int sx = -1; sx <= 1; sx += 2) {
        for (int sy = -1; sy <= 1; sy += 2) {
            for (int sz = -1; sz <= 1; sz += 2) {
                // Corner in the lidar frame, rotated around z by yaw.
                const float local_x = static_cast<float>(sx) * half_length;
                const float local_y = static_cast<float>(sy) * half_width;
                Eigen::Vector4d corner;
                corner << object.center.x() + local_x * cosine - local_y * sine,
                    object.center.y() + local_x * sine + local_y * cosine,
                    object.center.z() + static_cast<float>(sz) * half_height, 1.0;

                const Eigen::Vector4d in_camera = extrinsic_ * corner;
                if (in_camera.z() <= 0.1) return false;  // corner behind the image plane

                const double u = camera_matrix_(0, 0) * in_camera.x() / in_camera.z() +
                                 camera_matrix_(0, 2);
                const double v = camera_matrix_(1, 1) * in_camera.y() / in_camera.z() +
                                 camera_matrix_(1, 2);
                min_u = std::min(min_u, static_cast<float>(u));
                max_u = std::max(max_u, static_cast<float>(u));
                min_v = std::min(min_v, static_cast<float>(v));
                max_v = std::max(max_v, static_cast<float>(v));
            }
        }
    }

    const float clipped_min_u = std::max(min_u, 0.0f);
    const float clipped_min_v = std::max(min_v, 0.0f);
    const float clipped_max_u = std::min(max_u, static_cast<float>(image_size.width));
    const float clipped_max_v = std::min(max_v, static_cast<float>(image_size.height));
    if (clipped_max_u - clipped_min_u < 2.0f || clipped_max_v - clipped_min_v < 2.0f) return false;

    *rect = cv::Rect2f(clipped_min_u, clipped_min_v, clipped_max_u - clipped_min_u,
                       clipped_max_v - clipped_min_v);
    return true;
}

}  // namespace lcf::fusion
