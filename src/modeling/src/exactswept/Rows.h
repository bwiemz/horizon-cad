#pragma once

// The parts of a loft's sections that one side goes through, as control points of one kind.

#include <memory>
#include <optional>
#include <vector>

#include "Through.h"
#include "horizon/geometry/curves/NurbsCurve.h"
#include "horizon/math/Vec3.h"

namespace hz::model::exact {

/// A part of a section that is a line, an arc of a circle or of an ellipse up to once round, or a
/// B-spline.
struct Reach {
    math::Vec3 from, to;
    /// Of an arc: its middle and its plane's axes, counter-clockwise about where the loft goes, how
    /// far it is from there along each, and the angles from @c first to @c last, which goes down
    /// where the arc turns the other way.
    bool isRound = false;
    math::Vec3 middle, x, y;
    double radius = 0.0, other = 0.0;
    double first = 0.0, last = 0.0;
    /// Of a B-spline: itself, clamped, its parameter from 0 at @c from to 1 at @c to.
    std::shared_ptr<const geo::NurbsCurve> spline;

    math::Vec3 at(double angle) const;
    bool isStraight() const { return !isRound && !spline; }
};

/// The control points of a row, as those of a clamped B-spline from 0 to 1.
struct Row {
    int degree = 1;
    std::vector<double> knots{0.0, 0.0, 1.0, 1.0};
    std::vector<Weighted> points;
};

/// Each of some parts as control points of one kind, a row for each.
struct Rows {
    int degree = 1;
    std::vector<double> knots;
    std::vector<std::vector<Weighted>> of;
};

/// The rows of @p parts, which run along them exactly. A line beside arcs has their weights, so
/// that what goes with what is even along both. Where a side goes through them that @p isCurved,
/// not straight from each to the next, none if it would have a crease along it that the parts do
/// not.
std::optional<Rows> rowsThrough(const std::vector<Reach>& parts, bool isCurved);

/// @p row on @p knots, which have its own and more.
Row onKnots(const Row& row, const std::vector<double>& knots);

/// @p row with one more degree, as smooth as it is.
Row raised(const Row& row);

}  // namespace hz::model::exact
