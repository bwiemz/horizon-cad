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

}  // namespace hz::geo::intersect
