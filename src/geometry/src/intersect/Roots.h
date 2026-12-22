#pragma once

// Every root of a function of one parameter that a table of it can show (exact kernel, stage 4):
// where it changes sign from one of its samples to the next, and where it only comes near zero at
// them, which is where two roots lie between two samples.

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <limits>
#include <utility>
#include <vector>

namespace hz::geo::intersect::detail {

/// Halves the stretch from @p lo, where the function is negative as @p below says, to @p hi, where
/// it is not, down to its root.
template <typename Value>
double bisected(const Value& value, double lo, double hi, bool below) {
    for (int k = 0; k < 60; ++k) {
        const double mid = 0.5 * (lo + hi);
        if (mid <= lo || mid >= hi) break;
        ((value(mid) < 0.0) == below ? lo : hi) = mid;
    }
    return 0.5 * (lo + hi);
}

/// Calls @p found at every root of @p value, whose samples at even steps from @p from to @p to are
/// @p at; one of no more than @p zero is a root. Where it is @p closed its two ends are one place.
/// The least it comes to anywhere without being zero is returned, infinite where it is nowhere
/// nearer than beside there.
template <typename Value, typename FoundAt>
double everyRoot(const std::vector<double>& at, double from, double to, bool closed, double zero,
                 const Value& value, const FoundAt& found) {
    const std::size_t n = at.size() - 1;
    const auto place = [&](std::size_t i) {
        return from + (to - from) * static_cast<double>(i) / static_cast<double>(n);
    };
    const auto none = [&](double g) { return std::abs(g) <= zero; };
    double miss = std::numeric_limits<double>::infinity();
    // The least over a stretch that is to the side of @p g at both its ends.
    const auto dip = [&](double f0, double f1, double g) {
        constexpr double kGolden = 0.6180339887498949;
        double lo = f0;
        double hi = f1;
        double x0 = hi - kGolden * (hi - lo);
        double x1 = lo + kGolden * (hi - lo);
        double g0 = value(x0);
        double g1 = value(x1);
        double least = std::abs(g);
        for (int k = 0; k < 40; ++k) {
            for (const auto& [x, gx] : {std::pair{x0, g0}, std::pair{x1, g1}}) {
                if (none(gx)) {
                    found(x);
                    return;
                }
                if ((gx < 0.0) != (g < 0.0)) {
                    found(bisected(value, f0, x, g < 0.0));
                    found(bisected(value, x, f1, gx < 0.0));
                    return;
                }
                least = std::min(least, std::abs(gx));
            }
            if (std::abs(g0) < std::abs(g1)) {
                hi = x1;
                x1 = x0;
                g1 = g0;
                x0 = hi - kGolden * (hi - lo);
                g0 = value(x0);
            } else {
                lo = x0;
                x0 = x1;
                g0 = g1;
                x1 = lo + kGolden * (hi - lo);
                g1 = value(x1);
            }
        }
        miss = std::min(miss, least);
    };
    for (std::size_t i = 0; i <= n; ++i) {
        if (none(at[i])) {
            found(place(i));
            continue;
        }
        if (i < n && !none(at[i + 1]) && (at[i] < 0.0) != (at[i + 1] < 0.0)) {
            found(bisected(value, place(i), place(i + 1), at[i] < 0.0));
        }
        const double before = at[i > 0 ? i - 1 : (closed ? n - 1 : 0)];
        const double after = at[i < n ? i + 1 : (closed ? 1 : n)];
        const auto beyond = [&](double g) {
            return !none(g) && (g < 0.0) == (at[i] < 0.0) && std::abs(at[i]) <= std::abs(g);
        };
        if (!beyond(before) || !beyond(after)) continue;
        // Level all about: it comes no nearer between.
        if (none(before - at[i]) && none(after - at[i])) {
            miss = std::min(miss, std::abs(at[i]));
            continue;
        }
        if (i > 0) dip(place(i - 1), place(i), at[i]);
        if (i < n) dip(place(i), place(i + 1), at[i]);
    }
    return miss;
}

}  // namespace hz::geo::intersect::detail
