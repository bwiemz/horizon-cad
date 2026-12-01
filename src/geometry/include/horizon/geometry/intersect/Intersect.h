#pragma once

// The intersection library (exact kernel, stage 4): surface/surface, curve/surface and
// curve/curve. This header holds the result types every overload returns; each task adds its
// functions below them.

#include <memory>
#include <string>
#include <vector>

#include "horizon/geometry/Frame.h"
#include "horizon/geometry/Pcurve.h"
#include "horizon/geometry/curves/Curve3.h"
#include "horizon/geometry/surfaces/Surface.h"
#include "horizon/math/ModelTolerance.h"
#include "horizon/math/Vec2.h"
#include "horizon/math/Vec3.h"

namespace hz::geo::intersect {

/// A face's parameter bounds on its surface: closed and finite. In a periodic direction the
/// interval may start anywhere and run past the range ("unwrapped"), at most one period wide.
struct UvBox {
    Interval u, v;
};

/// How two things meet.
enum class Contact {
    Crossing,  ///< they pass through each other
    Touching   ///< they meet and part again, or come within the tolerance without crossing
};

/// Switches for the intersection functions.
struct Options {
    /// False: the general path only, never a closed form (for tests that pin the two against
    /// each other).
    bool closedForms = true;
};

/// A point where two surfaces meet and a branch begins, ends or touches.
struct SurfacePoint {
    math::Vec3 point;
    math::Vec2 onA, onB;  ///< its (u, v) on each surface, in that surface's box's window
    Contact contact = Contact::Crossing;
    double tolerance = 0.0;  ///< the farthest it stands from either surface
};

/// One curve where two surfaces meet.
struct Branch {
    /// A typed curve where a closed form gives one, an IntersectionCurve otherwise.
    std::shared_ptr<const Curve3> curve;
    double t0 = 0.0, t1 = 0.0;  ///< inside both boxes, t0 < t1
    Pcurve onA, onB;            ///< in each box's window
    bool closed = false;
    Contact contact = Contact::Crossing;
    double tolerance = 0.0;
    int startPoint = -1, endPoint = -1;  ///< into SurfaceIntersection::points; -1 for none
};

/// A region where two surfaces coincide.
struct Overlap {
    UvBox onA, onB;  ///< the bounds of the shared region
    bool sameSense = true;
};

/// What intersecting two surfaces over their boxes found.
struct SurfaceIntersection {
    std::vector<Branch> branches;
    std::vector<SurfacePoint> points;
    std::vector<Overlap> overlaps;
    /// Empty when the result is complete; otherwise what could not be finished and where. What
    /// was found stays in the other fields.
    std::string problem;
};

/// A point where a curve meets a surface.
struct CurvePoint {
    math::Vec3 point;
    double t = 0.0;
    math::Vec2 uv;
    Contact contact = Contact::Crossing;
    double tolerance = 0.0;
};

/// A stretch of a curve lying on a surface.
struct CurveOnSurface {
    double t0 = 0.0, t1 = 0.0;
    Pcurve pcurve;
    double tolerance = 0.0;
};

/// What intersecting a curve with a surface found.
struct CurveSurfaceIntersection {
    std::vector<CurvePoint> points;
    std::vector<CurveOnSurface> overlaps;
    std::string problem;  ///< as SurfaceIntersection::problem
};

/// A point where two curves meet. The 2D results reuse it with point.z = 0.
struct CurveCurvePoint {
    math::Vec3 point;
    double tA = 0.0, tB = 0.0;
    Contact contact = Contact::Crossing;
    double tolerance = 0.0;
};

/// A stretch two curves share.
struct CurveCurveOverlap {
    Interval onA, onB;
    bool sameDirection = true;
    double tolerance = 0.0;
};

/// What intersecting two curves found.
struct CurveCurveIntersection {
    std::vector<CurveCurvePoint> points;
    std::vector<CurveCurveOverlap> overlaps;
    std::string problem;  ///< as SurfaceIntersection::problem
};

/// A curve with a surface: where it meets it, and where it lies on it.
///
/// @p range is the curve's finite parameter range, @p box the surface's (see UvBox; in a periodic
/// direction its window is the one every (u, v) and pcurve of the result lies in). A non-finite
/// or empty range or box, a box wider than a period, a periodic curve's range wider than its
/// period, or an operand that is not finite gives @c problem and nothing else.
///
/// The points come in increasing t. A point is where the curve crosses the surface, or, by the
/// touching rule of the library (the curve comes within @p tol.linear of the surface without
/// crossing, or crosses and comes back within it: one point, at the extremum of the separation
/// there, or at the centre of the stretch where a contact is too flat to resolve one), touches it.
/// Where the range ends within @p tol.linear of the surface, the curve meets it at its end, a
/// crossing, unless the separation has its extremum inside the range and nearer the surface than
/// the end: then a touching there by the same rule. A whole turn of a closed curve is met across
/// its range's two ends as anywhere else, at the point's own parameter in the range (t0 where it
/// is the seam itself). The curve leaves the band of the tolerance only where the separation
/// passes it by more than its rounding.
/// A curve that stays within @p tol.linear of the surface is an overlap: all along its range, or
/// over a stretch where the separation keeps near its least for more than half of it or wiggles
/// (turns three times or more), the stretch's ends found by bisection on the distance. Contact
/// and overlaps are decided on the surface as far as it extends (a typed surface everywhere, a
/// NURBS surface over its domain), then cut to the box: a point outside it is dropped (with a
/// margin of @p tol.linear over the surface's speed at the box's edges, a point inside it being
/// put on the edge), and an overlap is cut to the box and to a NURBS surface's edge (several
/// pieces where the box's window is unwrapped), each with its pcurve.
///
/// A line, circle or ellipse against a Plane, Cylinder, Cone, Sphere or Torus is solved in closed
/// form (the surface's implicit equation in its frame, substituted into the curve's rational
/// form, its real roots found). Every other pair, and every pair under Options::closedForms =
/// false, takes the general path: curve segments against surface patches by subdivision (each
/// exact by toNurbs), Newton's method on (t, u, v), and the same touching rule. Work is bounded:
/// a ceiling reached sets @c problem and keeps what was found. A torus whose tube reaches its
/// axis is refused, as is a NURBS of degree past 32. Nothing throws.
CurveSurfaceIntersection intersect(const Curve3& c, Interval range,
                                   std::shared_ptr<const Surface> s, const UvBox& box,
                                   const math::ModelTolerance& tol, const Options& options = {});

}  // namespace hz::geo::intersect
