#pragma once

#include <cstdint>
#include <string>

namespace lcf::common {

// Monotonic clock shared by every producer in the process. Sensor offsets are
// applied per source, so absolute wall-clock time is never needed.
double now_sec();

}  // namespace lcf::common
