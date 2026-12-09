#include "lidar/database/lidar_result.h"

#include <cmath>

namespace lcf::lidar {

bool TrackedObject::valid() const {
    return size.x() > 0.0f && size.y() > 0.0f && size.z() > 0.0f && std::isfinite(center.x()) &&
           std::isfinite(center.y()) && std::isfinite(center.z());
}

}  // namespace lcf::lidar
