#include "lidar/database/lidar_frame.h"

namespace lcf::lidar {

bool LidarFrame::valid() const { return ts > 0.0 && cloud && !cloud->empty(); }

}  // namespace lcf::lidar
