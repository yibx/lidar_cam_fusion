#pragma once

// Configuration layer for the lidar chain: transport, protocol table, ROI,
// segmentation, clustering and tracking parameters.

#include <nlohmann/json.hpp>
#include <cstddef>
#include <string>
#include <vector>

namespace lcf::lidar {

struct LidarConfig {
    bool enabled = true;

    // Device / protocol
    std::string bind_ip = "0.0.0.0";
    int port = 2368;
    std::string protocol = "velodyne";
    std::vector<double> vertical_angles_deg;   // one entry per channel (16 for VLP-16)
    int receive_buffer_bytes = 4 * 1024 * 1024;
    double latency_ms = 0.0;                   // mid-scan timestamp offset
    double scan_timeout_sec = 0.12;            // force-close a scan when packets stop
    int min_points_per_scan = 200;
    int max_points_per_scan = 400000;

    // Channel
    std::size_t channel_capacity = 4;

    // ROI in the lidar frame
    float roi_min_x = -2.0f;
    float roi_max_x = 30.0f;
    float roi_min_y = -15.0f;
    float roi_max_y = 15.0f;
    float roi_min_z = -2.0f;
    float roi_max_z = 5.0f;

    // Ground segmentation
    float ground_distance_threshold = 0.15f;
    float ground_axis_tolerance_deg = 15.0f;
    int ground_max_iterations = 100;

    // Downsampling / filtering
    float voxel_size = 0.10f;
    bool enable_outlier_removal = true;
    int outlier_mean_k = 20;
    double outlier_stddev = 1.0;

    // Clustering
    float cluster_tolerance_min = 0.4f;
    float cluster_tolerance_max = 1.0f;
    int cluster_density_reference = 20000;    // points per scan at which tol_min is used
    int cluster_min_points = 8;
    int cluster_max_points = 4000;
    float object_min_height = 0.15f;
    float object_max_height = 3.0f;

    // Tracking
    double track_dt_min = 0.02;
    double track_dt_max = 0.5;
    float association_gate = 2.0f;
    int max_missed_frames = 3;
    float static_velocity_threshold = 0.2f;

    bool load(const nlohmann::json &document, std::string *error);
    bool validate(std::string *error) const;
};

}  // namespace lcf::lidar
