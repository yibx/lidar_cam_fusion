#include "camera/database/camera_frame.h"

namespace lcf::camera {

bool CameraFrame::valid() const { return ts > 0.0 && !image.empty(); }

}  // namespace lcf::camera
