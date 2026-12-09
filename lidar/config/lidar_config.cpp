#include "lidar/config/lidar_config.h"

#include <algorithm>

namespace lcf::lidar {

bool LidarConfig::load(const nlohmann::json &document, std::string *error) {
    try {
        enabled = document.value("enabled", enabled);
        bind_ip = document.value("bind_ip", bind_ip);
        port = document.value("port", port);
        protocol = document.value("protocol", protocol);
        if (document.contains("vertical_angles_deg")) {
            vertical_angles_deg = document.at("vertical_angles_deg").get<std::vector<double>>();
        }
        receive_buffer_bytes = document.value("receive_buffer_bytes", receive_buffer_bytes);
        latency_ms = document.value("latency_ms", latency_ms);
        scan_timeout_sec = document.value("scan_timeout_sec", scan_timeout_sec);
        min_points_per_scan = document.value("min_points_per_scan", min_points_per_scan);
        max_points_per_scan = document.value("max_points_per_scan", max_points_per_scan);
        channel_capacity = document.value("channel_capacity", channel_capacity);

        roi_min_x = document.value("roi_min_x", roi_min_x);
        roi_max_x = document.value("roi_max_x", roi_max_x);
        roi_min_y = document.value("roi_min_y", roi_min_y);
        roi_max_y = document.value("roi_max_y", roi_max_y);
        roi_min_z = document.value("roi_min_z", roi_min_z);
        roi_max_z = document.value("roi_max_z", roi_max_z);

        ground_distance_threshold =
            document.value("ground_distance_threshold", ground_distance_threshold);
        ground_axis_tolerance_deg =
            document.value("ground_axis_tolerance_deg", ground_axis_tolerance_deg);
        ground_max_iterations = document.value("ground_max_iterations", ground_max_iterations);

        voxel_size = document.value("voxel_size", voxel_size);
        enable_outlier_removal = document.value("enable_outlier_removal", enable_outlier_removal);
        outlier_mean_k = document.value("outlier_mean_k", outlier_mean_k);
        outlier_stddev = document.value("outlier_stddev", outlier_stddev);

        cluster_tolerance_min = document.value("cluster_tolerance_min", cluster_tolerance_min);
        cluster_tolerance_max = document.value("cluster_tolerance_max", cluster_tolerance_max);
        cluster_density_reference =
            document.value("cluster_density_reference", cluster_density_reference);
        cluster_min_points = document.value("cluster_min_points", cluster_min_points);
        cluster_max_points = document.value("cluster_max_points", cluster_max_points);
        object_min_height = document.value("object_min_height", object_min_height);
        object_max_height = document.value("object_max_height", object_max_height);

        track_dt_min = document.value("track_dt_min", track_dt_min);
        track_dt_max = document.value("track_dt_max", track_dt_max);
        association_gate = document.value("association_gate", association_gate);
        max_missed_frames = document.value("max_missed_frames", max_missed_frames);
        static_velocity_threshold =
            document.value("static_velocity_threshold", static_velocity_threshold);
    } catch (const std::exception &exception) {
        if (error != nullptr) *error = std::string("lidar config: ") + exception.what();
        return false;
    }

    if (vertical_angles_deg.empty()) {
        // VLP-16 firing order, upper block first.
        vertical_angles_deg = {15.0, -1.0, 13.0, -3.0, 11.0, -5.0, 9.0,  -7.0,
                               7.0,  -9.0, 5.0,  -11.0, 3.0, -13.0, 1.0, -15.0};
    }
    return true;
}

bool LidarConfig::validate(std::string *error) const {
    if (!enabled) return true;
    const auto fail = [error](const std::string &message) {
        if (error != nullptr) *error = "lidar config: " + message;
        return false;
    };

    if (protocol != "velodyne") return fail("only the velodyne protocol is implemented");
    if (vertical_angles_deg.size() != 16) return fail("vertical_angles_deg needs 16 entries");
    if (port <= 0 || port > 65535) return fail("port out of range");
    if (receive_buffer_bytes < 512 * 1024) return fail("receive_buffer_bytes too small");
    if (scan_timeout_sec <= 0.0) return fail("scan_timeout_sec must be positive");
    if (min_points_per_scan <= 0) return fail("min_points_per_scan must be positive");
    if (max_points_per_scan <= min_points_per_scan) return fail("max_points_per_scan <= min");
    if (channel_capacity == 0) return fail("channel_capacity must be >= 1");
    if (roi_max_x <= roi_min_x || roi_max_y <= roi_min_y || roi_max_z <= roi_min_z)
        return fail("invalid ROI bounds");
    if (voxel_size <= 0.0f) return fail("voxel_size must be positive");
    if (cluster_tolerance_min <= 0.0f || cluster_tolerance_max < cluster_tolerance_min)
        return fail("invalid cluster tolerance range");
    if (cluster_density_reference <= 0) return fail("cluster_density_reference must be positive");
    if (cluster_min_points <= 0 || cluster_max_points <= cluster_min_points)
        return fail("invalid cluster size range");
    if (object_max_height <= object_min_height) return fail("invalid object height range");
    if (track_dt_min <= 0.0 || track_dt_max <= track_dt_min) return fail("invalid tracking dt");
    if (association_gate <= 0.0f) return fail("association_gate must be positive");
    if (max_missed_frames < 0) return fail("max_missed_frames must be >= 0");
    return true;
}

}  // namespace lcf::lidar
