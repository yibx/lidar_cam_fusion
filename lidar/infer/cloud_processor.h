#pragma once

// Inference layer: point cloud -> 3D boxes (ROI, ground removal, downsample,
// clustering, oriented bounding box).

#include <string>
#include <vector>

#include <pcl/filters/extract_indices.h>
#include <pcl/filters/statistical_outlier_removal.h>
#include <pcl/filters/voxel_grid.h>
#include <pcl/segmentation/extract_clusters.h>
#include <pcl/segmentation/sac_segmentation.h>
#include <pcl/search/kdtree.h>

#include "lidar/config/lidar_config.h"
#include "lidar/database/lidar_frame.h"
#include "lidar/database/lidar_result.h"

namespace lcf::lidar {

class CloudProcessor {
public:
    explicit CloudProcessor(const LidarConfig &config);

    bool init(std::string *error);

    // Fills *detections with one box per cluster; ids stay at -1 (the tracker
    // owns identity).
    void process(const LidarFrame &frame, std::vector<TrackedObject> *detections);

    const CloudPtr &clustered_cloud() const { return cluster_input_; }

private:
    float cluster_tolerance(std::size_t point_count) const;
    bool build_object(const Cloud &cloud, const pcl::PointIndices &indices,
                      TrackedObject *object) const;

    LidarConfig config_;

    // Scratch buffers are members so a 10 Hz pipeline does not allocate per scan.
    CloudPtr roi_cloud_;
    CloudPtr foreground_;
    CloudPtr downsampled_;
    CloudPtr denoised_;
    CloudPtr cluster_input_;

    pcl::SACSegmentation<PointT> segmentation_;
    pcl::ExtractIndices<PointT> extract_;
    pcl::VoxelGrid<PointT> voxel_;
    pcl::StatisticalOutlierRemoval<PointT> outlier_removal_;
    pcl::EuclideanClusterExtraction<PointT> clustering_;
    pcl::search::KdTree<PointT>::Ptr tree_;
};

}  // namespace lcf::lidar
