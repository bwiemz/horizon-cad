#pragma once

// A span of a B-spline by the Bezier control points of its own polynomial, which halving draws ever
// closer round it: what the searches for the nearest point of a curve and of a surface go by.

#include <cstddef>
#include <vector>

#include "horizon/math/Vec3.h"

namespace hz::geo::bezier {

using math::Vec3;

/// A control point times its weight, and the weight.
struct Weighted {
    Vec3 at;
    double weight;
};

inline Weighted between(const Weighted& a, const Weighted& b, double part) {
    return {a.at * (1.0 - part) + b.at * part, a.weight * (1.0 - part) + b.weight * part};
}

/// The Bezier control points, over the span of @p knots from @p k to k + 1, of the polynomial of
/// @p degree whose control points there are @p points: each a blossom, the span's start taken for
/// as many of its arguments as it is from the last.
inline std::vector<Weighted> bezierOver(const std::vector<double>& knots, std::size_t k,
                                        std::size_t degree, const std::vector<Weighted>& points) {
    std::vector<Weighted> out;
    out.reserve(degree + 1);
    for (std::size_t i = 0; i <= degree; ++i) {
        std::vector<Weighted> d = points;
        for (std::size_t r = 1; r <= degree; ++r) {
            const double x = r <= i ? knots[k + 1] : knots[k];
            for (std::size_t j = degree; j >= r; --j) {
                const double from = knots[k - degree + j];
                const double to = knots[k + 1 + j - r];
                d[j] = between(d[j - 1], d[j], (x - from) / (to - from));
            }
        }
        out.push_back(d[degree]);
    }
    return out;
}

/// The binomial coefficients of @p n.
inline std::vector<double> binomials(std::size_t n) {
    std::vector<double> c(n + 1, 1.0);
    for (std::size_t k = 1; k <= n; ++k) {
        c[k] = c[k - 1] * static_cast<double>(n + 1 - k) / static_cast<double>(k);
    }
    return c;
}

}  // namespace hz::geo::bezier
