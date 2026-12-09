#pragma once

// Data type layer: one complete 360 degree scan as delivered by the device.

#include <cstdint>
#include <memory>

#include <pcl/point_cloud.h>
#include <pcl/point_types.h>

namespace lcf::lidar {

using PointT = pcl::PointXYZ;
using Cloud = pcl::PointCloud<PointT>;
using CloudPtr = Cloud::Ptr;
using CloudConstPtr = Cloud::ConstPtr;
// PCL allocates points through Eigen::aligned_allocator, so any buffer that is
// swapped into a cloud must use exactly this type, not std::vector<PointT>.
using PointVector = Cloud::VectorType;

struct LidarFrame {
    CloudPtr cloud;
    double ts = 0.0;            // mid-scan time on the process monotonic clock
    std::uint64_t seq = 0;

    bool valid() const;
};

using LidarFramePtr = std::shared_ptr<LidarFrame>;

}  // namespace lcf::lidar
