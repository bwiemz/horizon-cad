#pragma once

#include <algorithm>
#include <cmath>
#include <cstdint>

namespace hz::math {

/// The cell of a grid of cells @p cell wide that the coordinate @p v is in.
///
/// A coordinate past what 64 bits count, as a file may hold, is in the last cell on its side, and
/// one that is no number is in cell 0: made an integer as it is, the result is undefined. The
/// next cell either way, and how many lie between two, can be counted as well. What a cell holds is
/// measured by whoever looks in it, so points that share one for this reason are not taken for
/// near.
inline std::int64_t gridCell(double v, double cell) {
    constexpr double kReach = 4e18;
    const double at = std::floor(v / cell);
    return std::isnan(at) ? 0 : static_cast<std::int64_t>(std::clamp(at, -kReach, kReach));
}

}  // namespace hz::math
