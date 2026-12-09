#include "lidar/infer/cloud_processor.h"

#include <algorithm>
#include <cmath>
#include <limits>

#include "common/infrastructure/log.h"

namespace lcf::lidar {

CloudProcessor::CloudProcessor(const LidarConfig &config) : config_(config) {
    roi_cloud_ = std::make_shared<Cloud>();
    foreground_ = std::make_shared<Cloud>();
    downsampled_ = std::make_shared<Cloud>();
    denoised_ = std::make_shared<Cloud>();
    cluster_input_ = std::make_shared<Cloud>();
}

bool CloudProcessor::init(std::string *error) {
    (void)error;
    tree_ = pcl::search::KdTree<PointT>::Ptr(new pcl::search::KdTree<PointT>());

    segmentation_.setOptimizeCoefficients(true);
    // A perpendicular plane model rejects walls and ramps that a free plane fit
    // would happily explain as "ground".
    segmentation_.setModelType(pcl::SACMODEL_PERPENDICULAR_PLANE);
    segmentation_.setMethodType(pcl::SAC_RANSAC);
    segmentation_.setAxis(Eigen::Vector3f::UnitZ());
    segmentation_.setEpsAngle(config_.ground_axis_tolerance_deg * static_cast<float>(M_PI) / 180.0f);
    segmentation_.setDistanceThreshold(config_.ground_distance_threshold);
    segmentation_.setMaxIterations(config_.ground_max_iterations);

    voxel_.setLeafSize(config_.voxel_size, config_.voxel_size, config_.voxel_size);

    outlier_removal_.setMeanK(config_.outlier_mean_k);
    outlier_removal_.setStddevMulThresh(config_.outlier_stddev);

    clustering_.setMinClusterSize(config_.cluster_min_points);
    clustering_.setMaxClusterSize(config_.cluster_max_points);
    clustering_.setSearchMethod(tree_);
    return true;
}

float CloudProcessor::cluster_tolerance(std::size_t point_count) const {
    // Sparse scans need a wider connectivity radius, dense scans must not merge
    // neighbouring objects.
    const float reference = static_cast<float>(config_.cluster_density_reference);
    const float density = static_cast<float>(point_count) / reference;
    const float scaled = config_.cluster_tolerance_min / std::max(density, 0.05f);
    return std::min(std::max(scaled, config_.cluster_tolerance_min), config_.cluster_tolerance_max);
}

bool CloudProcessor::build_object(const Cloud &cloud, const pcl::PointIndices &indices,
                                  TrackedObject *object) const {
    if (indices.indices.empty()) return false;

    double sum_x = 0.0, sum_y = 0.0, sum_z = 0.0;
    float min_z = std::numeric_limits<float>::max();
    float max_z = -std::numeric_limits<float>::max();
    for (const int index : indices.indices) {
        const PointT &point = cloud.points[static_cast<std::size_t>(index)];
        sum_x += point.x;
        sum_y += point.y;
        sum_z += point.z;
        min_z = std::min(min_z, point.z);
        max_z = std::max(max_z, point.z);
    }
    const double count = static_cast<double>(indices.indices.size());
    const Eigen::Vector3f centroid(static_cast<float>(sum_x / count), static_cast<float>(sum_y / count),
                                   static_cast<float>(sum_z / count));

    // Principal direction in the ground plane gives the yaw; the box extents are
    // measured along that direction instead of an axis-aligned hull.
    double sxx = 0.0, syy = 0.0, sxy = 0.0;
    for (const int index : indices.indices) {
        const PointT &point = cloud.points[static_cast<std::size_t>(index)];
        const double dx = point.x - centroid.x();
        const double dy = point.y - centroid.y();
        sxx += dx * dx;
        syy += dy * dy;
        sxy += dx * dy;
    }
    const double yaw = 0.5 * std::atan2(2.0 * sxy, sxx - syy);

    const double cosine = std::cos(yaw);
    const double sine = std::sin(yaw);
    double half_length = 0.0;
    double half_width = 0.0;
    for (const int index : indices.indices) {
        const PointT &point = cloud.points[static_cast<std::size_t>(index)];
        const double dx = point.x - centroid.x();
        const double dy = point.y - centroid.y();
        half_length = std::max(half_length, std::fabs(dx * cosine + dy * sine));
        half_width = std::max(half_width, std::fabs(-dx * sine + dy * cosine));
    }

    object->id = -1;
    object->center = centroid;
    object->size = Eigen::Vector3f(static_cast<float>(2.0 * half_length),
                                   static_cast<float>(2.0 * half_width),
                                   static_cast<float>(max_z - min_z));
    object->yaw = static_cast<float>(yaw);
    object->point_count = static_cast<int>(indices.indices.size());
    object->velocity.setZero();
    object->is_static = true;
    return object->size.z() >= config_.object_min_height &&
           object->size.z() <= config_.object_max_height;
}

void CloudProcessor::process(const LidarFrame &frame, std::vector<TrackedObject> *detections) {
    detections->clear();
    if (!frame.valid()) return;

    // ROI crop: a plain loop, because a PassThrough filter chain would cost more
    // than the single pass it replaces.
    roi_cloud_->points.clear();
    roi_cloud_->points.reserve(frame.cloud->points.size());
    for (const PointT &point : frame.cloud->points) {
        if (point.x < config_.roi_min_x || point.x > config_.roi_max_x) continue;
        if (point.y < config_.roi_min_y || point.y > config_.roi_max_y) continue;
        if (point.z < config_.roi_min_z || point.z > config_.roi_max_z) continue;
        roi_cloud_->points.push_back(point);
    }
    roi_cloud_->width = static_cast<std::uint32_t>(roi_cloud_->points.size());
    roi_cloud_->height = 1;
    if (roi_cloud_->points.size() < static_cast<std::size_t>(config_.cluster_min_points)) {
        LOG_DEBUG("lidar: roi holds only " << roi_cloud_->points.size() << " point(s)");
        return;
    }

    pcl::PointIndices::Ptr ground_indices(new pcl::PointIndices());
    pcl::ModelCoefficients::Ptr ground_coefficients(new pcl::ModelCoefficients());
    segmentation_.setInputCloud(roi_cloud_);
    segmentation_.segment(*ground_indices, *ground_coefficients);

    foreground_->points.clear();
    extract_.setInputCloud(roi_cloud_);
    extract_.setIndices(ground_indices);
    extract_.setNegative(true);
    extract_.filter(*foreground_);
    foreground_->width = static_cast<std::uint32_t>(foreground_->points.size());
    foreground_->height = 1;
    if (foreground_->points.empty()) return;

    voxel_.setInputCloud(foreground_);
    downsampled_->points.clear();
    voxel_.filter(*downsampled_);
    downsampled_->width = static_cast<std::uint32_t>(downsampled_->points.size());
    downsampled_->height = 1;

    const CloudPtr *input = &downsampled_;
    if (config_.enable_outlier_removal) {
        outlier_removal_.setInputCloud(downsampled_);
        denoised_->points.clear();
        outlier_removal_.filter(*denoised_);
        denoised_->width = static_cast<std::uint32_t>(denoised_->points.size());
        denoised_->height = 1;
        input = &denoised_;
    }

    cluster_input_ = *input;
    if (cluster_input_->points.empty()) return;

    tree_->setInputCloud(cluster_input_);
    clustering_.setClusterTolerance(cluster_tolerance(cluster_input_->points.size()));
    clustering_.setInputCloud(cluster_input_);

    std::vector<pcl::PointIndices> clusters;
    clustering_.extract(clusters);
    if (clusters.empty()) {
        LOG_DEBUG("lidar: no cluster survived segmentation");
        return;
    }

    detections->reserve(clusters.size());
    for (const auto &cluster : clusters) {
        TrackedObject object;
        if (build_object(*cluster_input_, cluster, &object)) detections->push_back(object);
    }
}

}  // namespace lcf::lidar
