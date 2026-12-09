#include "lidar/infer/hungarian.h"

#include <algorithm>
#include <limits>

namespace lcf::lidar {

namespace {

// O(n^3) Hungarian algorithm with potentials, valid for rows <= columns.
std::vector<std::pair<int, int>> assign_rows_to_columns(
    const std::vector<std::vector<double>> &cost) {
    const int rows = static_cast<int>(cost.size());
    const int columns = rows > 0 ? static_cast<int>(cost.front().size()) : 0;
    if (rows == 0 || columns == 0) return {};

    const double inf = std::numeric_limits<double>::max() / 4.0;
    std::vector<double> row_potential(rows + 1, 0.0);
    std::vector<double> column_potential(columns + 1, 0.0);
    std::vector<int> matched_row(columns + 1, 0);
    std::vector<int> from_column(columns + 1, 0);
    std::vector<double> min_slack(columns + 1, 0.0);
    std::vector<char> used(columns + 1, 0);

    for (int row = 1; row <= rows; ++row) {
        matched_row[0] = row;
        int current_column = 0;
        std::fill(min_slack.begin(), min_slack.end(), inf);
        std::fill(used.begin(), used.end(), 0);

        do {
            used[current_column] = 1;
            const int current_row = matched_row[current_column];
            int next_column = -1;
            double delta = inf;

            for (int column = 1; column <= columns; ++column) {
                if (used[column]) continue;
                const double reduced = cost[static_cast<std::size_t>(current_row - 1)]
                                           [static_cast<std::size_t>(column - 1)] -
                                       row_potential[static_cast<std::size_t>(current_row)] -
                                       column_potential[static_cast<std::size_t>(column)];
                if (reduced < min_slack[static_cast<std::size_t>(column)]) {
                    min_slack[static_cast<std::size_t>(column)] = reduced;
                    from_column[static_cast<std::size_t>(column)] = current_column;
                }
                if (min_slack[static_cast<std::size_t>(column)] < delta) {
                    delta = min_slack[static_cast<std::size_t>(column)];
                    next_column = column;
                }
            }
            if (next_column < 0) return {};  // infeasible matrix

            for (int column = 0; column <= columns; ++column) {
                if (used[static_cast<std::size_t>(column)]) {
                    row_potential[static_cast<std::size_t>(matched_row[static_cast<std::size_t>(column)])] +=
                        delta;
                    column_potential[static_cast<std::size_t>(column)] -= delta;
                } else {
                    min_slack[static_cast<std::size_t>(column)] -= delta;
                }
            }
            current_column = next_column;
        } while (matched_row[static_cast<std::size_t>(current_column)] != 0);

        do {
            const int previous = from_column[static_cast<std::size_t>(current_column)];
            matched_row[static_cast<std::size_t>(current_column)] =
                matched_row[static_cast<std::size_t>(previous)];
            current_column = previous;
        } while (current_column != 0);
    }

    std::vector<std::pair<int, int>> pairs;
    for (int column = 1; column <= columns; ++column) {
        if (matched_row[static_cast<std::size_t>(column)] == 0) continue;
        pairs.emplace_back(matched_row[static_cast<std::size_t>(column)] - 1, column - 1);
    }
    return pairs;
}

}  // namespace

std::vector<std::pair<int, int>> solve_assignment(const std::vector<std::vector<double>> &cost) {
    if (cost.empty() || cost.front().empty()) return {};

    const std::size_t rows = cost.size();
    const std::size_t columns = cost.front().size();
    if (rows <= columns) return assign_rows_to_columns(cost);

    // The algorithm needs rows <= columns; solve the transposed problem and flip
    // the pairs back.
    std::vector<std::vector<double>> transposed(columns, std::vector<double>(rows, 0.0));
    for (std::size_t row = 0; row < rows; ++row) {
        for (std::size_t column = 0; column < columns; ++column) {
            transposed[column][row] = cost[row][column];
        }
    }

    std::vector<std::pair<int, int>> pairs;
    for (const auto &pair : assign_rows_to_columns(transposed)) {
        pairs.emplace_back(pair.second, pair.first);
    }
    return pairs;
}

}  // namespace lcf::lidar
