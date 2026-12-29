#pragma once

// B-splines through the places of what has no closed form: along a curve, or all over a surface.

#include <functional>
#include <memory>
#include <optional>
#include <vector>

#include "horizon/geometry/curves/NurbsCurve.h"
#include "horizon/geometry/surfaces/NurbsSurface.h"
#include "horizon/geometry/surfaces/Surface.h"
#include "horizon/math/Vec3.h"

namespace hz::model::exact {

/// A parameter at which something goes on less smoothly than elsewhere: with so many derivatives.
struct Bend {
    double at = 0.0;
    int smooth = 0;
};

/// What a B-spline is along one of its parameters: rational, with such weights, or with all of them
/// 1.
struct Spline {
    int degree = 0;
    std::vector<double> knots;
    std::vector<double> weights;
};

/// Where a B-spline's parameter runs from and to, and its bends between.
struct Course {
    double from = 0.0, to = 0.0;
    std::vector<Bend> bends;  ///< in order; those at one place but for rounding are taken for one
    /// Where it goes all round: how many derivatives are the same at its end as at its start.
    std::optional<int> closes;
    /// What it is taken to be first, before any other: what is moved off a B-spline is often one of
    /// the same kind, as a pipe's inner side is, and that has far fewer points.
    std::optional<Spline> like{};
};

/// The most that a fit has of those.
inline constexpr int kSmoothest = 4;

/// The course of the knots @p knots of a B-spline of @p degree, over its domain, of what goes on
/// with @p less fewer derivatives than that does. Where it has none left at a knot, it is taken to
/// have one.
Course courseOfKnots(const std::vector<double>& knots, int degree, int less);

/// The parameters along u, or v, of what is moved off @p surface along its normals: those that are
/// in @p part, which may go past its ends, or all where the surface closes that way.
Course courseOff(const geo::NurbsSurface& surface, bool alongU, const geo::Interval& part);

/// The curve through @p at over @p along, to within @p close all along; null where so many spans
/// are not enough.
std::shared_ptr<const geo::NurbsCurve> curveThrough(const std::function<math::Vec3(double)>& at,
                                                    const Course& along, double close);

/// The surface through @p at over @p overU and @p overV, like what these say where that does, to
/// within @p close all over, and its normal to within @p angle, in radians, wherever @p at gives
/// derivatives of some length; null where so many spans are not enough.
std::shared_ptr<const geo::NurbsSurface> surfaceThrough(
    const std::function<geo::SurfacePoint(double, double)>& at, const Course& overU,
    const Course& overV, double close, double angle);

}  // namespace hz::model::exact
