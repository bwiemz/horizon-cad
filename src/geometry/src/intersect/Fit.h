#pragma once

// Internal to the geometry library: fitting the intersection library's curves (exact kernel,
// stage 4). A curve known by its points and its exact derivatives at them is a cubic between each
// two (Hermite's), joined with one derivative: a B-spline with double knots. Its error falls with
// the fourth power of the step and is local, so a step too long is halved where it is, and nothing
// else moves. A branch and its pcurves share their knots and their parameter.

#include <memory>
#include <string>
#include <vector>

#include "CurveSurface.h"
#include "horizon/geometry/Pcurve.h"
#include "horizon/geometry/curves/Curve3.h"
#include "horizon/geometry/curves/Nurbs2D.h"
#include "horizon/geometry/curves/NurbsCurve.h"
#include "horizon/geometry/intersect/Intersect.h"
#include "horizon/geometry/surfaces/Surface.h"
#include "horizon/math/Vec2.h"
#include "horizon/math/Vec3.h"

namespace hz::geo::intersect::detail {

/// A curve's value and derivative at the parameter t.
template <class V>
struct Knot {
    double t = 0.0;
    V value;
    V slope;
};

/// The cubic between @p a and @p b at the fraction @p f of the way.
template <class V>
V hermite(const Knot<V>& a, const Knot<V>& b, double f) {
    const double h = b.t - a.t;
    const double g = 1.0 - f;
    return a.value * (g * g * (1.0 + 2.0 * f)) + a.slope * (h * f * g * g) +
           b.value * (f * f * (3.0 - 2.0 * f)) - b.slope * (h * f * f * g);
}

/// Its derivative there, by the parameter.
template <class V>
V hermiteSlope(const Knot<V>& a, const Knot<V>& b, double f) {
    const double h = b.t - a.t;
    const double g = 1.0 - f;
    return (b.value - a.value) * (6.0 * f * g / h) + a.slope * (g * (1.0 - 3.0 * f)) +
           b.slope * (f * (3.0 * f - 2.0));
}

/// Gives a knot on a pole (its rate of u, or of v, not a number) the rate that makes the parameter
/// quadratic over the span from @p a to @p b: the rate itself is a quotient of zeros there.
void settlePole(Knot<math::Vec2>& a, Knot<math::Vec2>& b);

/// The cubics through @p knots (two or more, in increasing t) as one curve on their parameters. Two
/// knots at one t, between others, are a corner there: one value, and the slopes before and after.
std::shared_ptr<const NurbsCurve> splineOf(const std::vector<Knot<math::Vec3>>& knots);
std::shared_ptr<const Nurbs2D> splineOf(const std::vector<Knot<math::Vec2>>& knots);

/// The pcurve on the typed surface @p s of the curve @p c over [@p t0, @p t1], in the box's
/// window: the exact 2D curve where it has one, else fitted at the curve's own parameter, within a
/// small part of @p tolerance. Where the curve starts or ends at a pole or an apex its u is the
/// one it leaves or comes in by. What is wrong with it is added to @p problem, @p where naming the
/// curve.
Pcurve fitPcurve(const Surface& s, const Placer& placer, const UvBox& box, const Curve3& c,
                 double t0, double t1, double tolerance, const std::string& where,
                 std::string& problem);

}  // namespace hz::geo::intersect::detail
