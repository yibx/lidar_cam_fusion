#include "fusion/database/fusion_types.h"

namespace lcf::fusion {

bool FusionResult::has_image() const { return !image.empty(); }

}  // namespace lcf::fusion
