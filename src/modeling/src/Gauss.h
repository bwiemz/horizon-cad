#pragma once

// Gauss's 8 places. Private to the modeling library.

namespace hz::model::exact {

/// Has @p add take each of Gauss's 8 places between @p from and @p to, with how much it counts:
/// what a function is there, each counting so, sums to its integral, exactly for a polynomial of
/// degree 15 or less.
template <class Add>
void gaussBetween(double from, double to, const Add& add) {
    constexpr double kAt[] = {0.1834346424956498, 0.5255324099163290, 0.7966664774136267,
                              0.9602898564975363};
    constexpr double kCounts[] = {0.3626837833783620, 0.3137066458778873, 0.2223810344533745,
                                  0.1012285362903763};
    const double mid = 0.5 * (from + to), half = 0.5 * (to - from);
    for (int k = 0; k < 4; ++k) {
        for (const double at : {mid - half * kAt[k], mid + half * kAt[k]}) {
            add(at, half * kCounts[k]);
        }
    }
}

}  // namespace hz::model::exact
