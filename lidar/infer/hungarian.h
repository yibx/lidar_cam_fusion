#pragma once

// Inference layer: optimal one-to-one assignment between tracks and detections.

#include <utility>
#include <vector>

namespace lcf::lidar {

// Solves the rectangular assignment problem for the given cost matrix and
// returns matched (row, column) pairs, one per column at most and one per row
// at most. Rows are tracks, columns are detections.
std::vector<std::pair<int, int>> solve_assignment(const std::vector<std::vector<double>> &cost);

}  // namespace lcf::lidar
