#include "fusion/config/fusion_config.h"

#include <cmath>
#include <vector>

namespace {

bool read_matrix(const nlohmann::json &document, const char *key, std::size_t rows,
                 std::size_t columns, std::vector<double> *values, std::string *error) {
    if (!document.contains(key)) return true;  // defaults stay
    try {
        *values = document.at(key).get<std::vector<double>>();
    } catch (const std::exception &exception) {
        if (error != nullptr) *error = std::string("fusion config: ") + key + ": " + exception.what();
        return false;
    }
    if (values->size() != rows * columns) {
        if (error != nullptr) {
            *error = "fusion config: " + std::string(key) + " needs " + std::to_string(rows * columns) +
                     " values";
        }
        return false;
    }
    return true;
}

}  // namespace

namespace lcf::fusion {

bool FusionConfig::load(const nlohmann::json &document, std::string *error) {
    try {
        time_tolerance = document.value("time_tolerance", time_tolerance);
        iou_threshold = document.value("iou_threshold", iou_threshold);
        alarm_distance = document.value("alarm_distance", alarm_distance);
        alarm_reset_distance = document.value("alarm_reset_distance", alarm_reset_distance);
        alarm_stale_sec = document.value("alarm_stale_sec", alarm_stale_sec);
        mono_known_height = document.value("mono_known_height", mono_known_height);
        mono_max_range = document.value("mono_max_range", mono_max_range);
        mono_warn_height_ratio = document.value("mono_warn_height_ratio", mono_warn_height_ratio);
        warmup_sec = document.value("warmup_sec", warmup_sec);
        sensor_timeout_sec = document.value("sensor_timeout_sec", sensor_timeout_sec);
        show_window = document.value("show_window", show_window);
        draw_bev = document.value("draw_bev", draw_bev);
        save_interval = document.value("save_interval", save_interval);
        save_directory = document.value("save_directory", save_directory);
    } catch (const std::exception &exception) {
        if (error != nullptr) *error = std::string("fusion config: ") + exception.what();
        return false;
    }

    std::vector<double> intrinsics;
    if (!read_matrix(document, "camera_matrix", 3, 3, &intrinsics, error)) return false;
    if (!intrinsics.empty()) {
        for (std::size_t row = 0; row < 3; ++row) {
            for (std::size_t column = 0; column < 3; ++column) {
                camera_matrix(static_cast<Eigen::Index>(row), static_cast<Eigen::Index>(column)) =
                    intrinsics[row * 3 + column];
            }
        }
    }

    std::vector<double> extrinsic_values;
    if (!read_matrix(document, "lidar_to_camera", 4, 4, &extrinsic_values, error)) return false;
    if (!extrinsic_values.empty()) {
        for (std::size_t row = 0; row < 4; ++row) {
            for (std::size_t column = 0; column < 4; ++column) {
                extrinsic(static_cast<Eigen::Index>(row), static_cast<Eigen::Index>(column)) =
                    static_cast<float>(extrinsic_values[row * 4 + column]);
            }
        }
    }
    return true;
}

bool FusionConfig::validate(std::string *error) const {
    const auto fail = [error](const std::string &message) {
        if (error != nullptr) *error = "fusion config: " + message;
        return false;
    };

    if (time_tolerance <= 0.0) return fail("time_tolerance must be positive");
    if (iou_threshold <= 0.0f || iou_threshold > 1.0f) return fail("iou_threshold must be in (0, 1]");
    if (alarm_distance <= 0.0f) return fail("alarm_distance must be positive");
    if (alarm_reset_distance <= alarm_distance)
        return fail("alarm_reset_distance must exceed alarm_distance");
    if (alarm_stale_sec <= 0.0) return fail("alarm_stale_sec must be positive");
    if (mono_known_height <= 0.0f) return fail("mono_known_height must be positive");
    if (mono_warn_height_ratio <= 0.0f || mono_warn_height_ratio > 1.0f)
        return fail("mono_warn_height_ratio must be in (0, 1]");
    if (sensor_timeout_sec <= 0.0) return fail("sensor_timeout_sec must be positive");
    if (camera_matrix(0, 0) <= 0.0 || camera_matrix(1, 1) <= 0.0)
        return fail("camera_matrix needs positive focal lengths");
    if (save_interval < 0) return fail("save_interval must be >= 0");
    return true;
}

float FusionConfig::distance_from_origin(const Eigen::Vector3f &position) const {
    return std::sqrt(position.x() * position.x() + position.y() * position.y());
}

}  // namespace lcf::fusion
