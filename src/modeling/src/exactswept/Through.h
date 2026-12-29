#pragma once

// B-splines through points at given heights: along a smooth loft, and along a spline's sweep.

#include <array>
#include <cstddef>
#include <vector>

#include "horizon/math/Vec3.h"

namespace hz::model::exact {

/// A control point with its weight: the point times it, and it.
using Weighted = std::array<double, 4>;

Weighted weighted(const math::Vec3& point, double weight);
math::Vec3 pointOf(const Weighted& at);

/// How a B-spline runs that goes through something at each of some heights: a cubic with no crease
/// anywhere, or, through three, a parabola, and through two a line.
class Through {
public:
    /// At least two @p heights, going up.
    explicit Through(std::vector<double> heights);

    int degree() const { return m_degree; }
    const std::vector<double>& knots() const { return m_knots; }

    /// The control points with which it goes through @p points, one at each height.
    std::vector<Weighted> controls(std::vector<Weighted> points) const;

private:
    std::vector<double> m_heights;
    int m_degree;
    std::vector<double> m_knots;
    /// The basis functions at each height, in a band, solved from the top down.
    std::vector<std::array<double, 7>> m_rows;
};

}  // namespace hz::model::exact
