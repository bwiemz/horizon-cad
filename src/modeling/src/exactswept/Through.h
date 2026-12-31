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

    /// The most that the degree of one is.
    static constexpr int kMostDegree = 5;

    /// One of @p degree, up to that, that has @p knots, clamped, and heights between them that suit
    /// it. The way it sets out and comes in is given as well: controls() takes the second point and
    /// the last but one for control points as they are.
    static Through onKnots(std::vector<double> knots, int degree);

    int degree() const { return m_degree; }
    const std::vector<double>& knots() const { return m_knots; }
    const std::vector<double>& heights() const { return m_heights; }

    /// The control points with which it goes through @p points, one at each height.
    std::vector<Weighted> controls(std::vector<Weighted> points) const;

    /// Which control points count for what it is at a height, and how much: as many from the first
    /// as the degree and one more.
    struct Counts {
        std::size_t first = 0;
        std::array<double, kMostDegree + 1> by{};

        Weighted of(const std::vector<Weighted>& controls) const;
    };
    Counts countsAt(double height) const;

private:
    Through(std::vector<double> heights, int degree, std::vector<double> knots, bool setsOut);

    std::vector<double> m_heights;
    int m_degree;
    std::vector<double> m_knots;
    /// The basis functions at each height, in a band, solved from the top down.
    std::vector<std::array<double, 2 * kMostDegree + 1>> m_rows;
};

}  // namespace hz::model::exact
