#include "common/infrastructure/time_util.h"

#include <chrono>

namespace lcf::common {

double now_sec() {
    const auto now = std::chrono::steady_clock::now().time_since_epoch();
    return std::chrono::duration<double>(now).count();
}

}  // namespace lcf::common
