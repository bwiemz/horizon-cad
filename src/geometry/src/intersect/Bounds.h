#pragma once

// Internal to the geometry library: a piece of a curve (a segment, over a sub-range of its
// parameter) or of a surface (a patch, over a sub-box of its parameters), made exact as a NURBS by
// toNurbs, with what the general paths of the intersection library subdivide by: the box of its
// control net, which holds it (its weights are positive), and the cone that holds every tangent
// of the segment or every normal of the patch. The derivations of the cones are in Bounds.cpp.

#include <memory>
#include <utility>

#include "horizon/geometry/Frame.h"
#include "horizon/geometry/curves/Curve3.h"
#include "horizon/geometry/curves/NurbsCurve.h"
#include "horizon/geometry/intersect/Intersect.h"
#include "horizon/geometry/surfaces/NurbsSurface.h"
#include "horizon/geometry/surfaces/Surface.h"
#include "horizon/math/BoundingBox.h"
#include "horizon/math/Vec3.h"

namespace hz::geo::intersect::detail {

/// A cone's half-angle that bounds nothing: every direction is in it.
inline constexpr double kWholeSphere = 4.0;

/// A cone of directions: every non-zero vector within @c halfAngle of @c axis (a unit vector). A
/// zero vector has no direction and lies in every cone.
struct DirectionCone {
    math::Vec3 axis{0.0, 0.0, 1.0};
    double halfAngle = kWholeSphere;
    /// Whether it bounds anything useful: a convex cone, narrower than a half-space.
    bool convex() const { return halfAngle < 1.5707963267948966; }
};

/// A piece of a curve over @c range, exactly.
struct Segment {
    const Curve3* curve = nullptr;
    Interval range;
    /// The curve over the range as a rational NURBS (toNurbs); null where it has none, or where
    /// it is not finite.
    std::shared_ptr<NurbsCurve> net;
    /// The box of the net's control points: it holds the segment (the convex hull property, the
    /// weights being positive). Not valid where the net is null.
    math::BoundingBox bounds;
    /// The tangent cone: every derivative C'(t) of the segment lies in it.
    math::Vec3 axis{0.0, 0.0, 1.0};
    double halfAngle = kWholeSphere;
};

/// A piece of a surface over @c box, exactly.
struct Patch {
    const Surface* surface = nullptr;
    UvBox box;
    /// The surface over the box as a rational NURBS (toNurbs); null where it has none, or where it
    /// is not finite.
    std::shared_ptr<NurbsSurface> net;
    /// The box of the net's control points: it holds the patch.
    math::BoundingBox bounds;
    /// The normal cone: every du x dv of the patch lies in it, and so does every a x b with a and
    /// b in the cones that hold its du and its dv (what proves a pair of a segment and a patch
    /// meets at most once: see atMostOneCrossing).
    math::Vec3 axis{0.0, 0.0, 1.0};
    double halfAngle = kWholeSphere;
    double tolerance = 0.0;  ///< that the surface is met with to within
};

/// The segment of @p c over @p range (its own toNurbs).
Segment segmentOf(const Curve3& c, Interval range);
/// The segment of @p parent's curve over @p range, a part of @p parent's: cut from the parent's
/// net where that keeps the curve's own parameter (a NURBS curve, an intersection curve's fit), so
/// that a long curve is not cut from the whole again at each level; from the curve otherwise.
Segment segmentOf(const Segment& parent, Interval range);
/// Where to split @p r in two, of a net of @p degree whose knots are @p knots: at a knot where it
/// may have a corner, and with none left at its middle, but on a knot that is near that. One a
/// rounding away would leave a span of no size, whose control points differ by rounding and say
/// nothing of which way the net runs.
double splitPoint(const Interval& r, const std::vector<double>& knots, int degree);
/// The two halves of @p parent, at the splitPoint of its range: segmentOf each, the net cut once
/// for both where it keeps the curve's parameter (every knot inserted on one buffer, rather than a
/// copy of the net per knot as cutting each half by toNurbs would make).
std::pair<Segment, Segment> halves(const Segment& parent);

/// The patch of @p s over @p box (its own toNurbs), of a surface that is met with to within
/// @p tolerance: a strip of it along an edge of the box that is far narrower than that is left out
/// where its points say nothing of which way it runs.
Patch patchOf(const Surface& s, const UvBox& box, double tolerance);
/// The patch of @p parent's surface over @p box, a part of @p parent's box: cut from the parent's
/// net where that keeps the surface's own parameters (a NURBS surface), from the surface
/// otherwise.
Patch patchOf(const Patch& parent, const UvBox& box);
/// The two parts of @p parent either side of u = @p at, or v (@p alongV), strictly inside its box:
/// patchOf each, the net cut once for both where it keeps the surface's parameters.
std::pair<Patch, Patch> halves(const Patch& parent, bool alongV, double at);

/// The patch's normal cone, from its net (what patchOf stores in it); the whole sphere for a
/// patch with no net.
DirectionCone normalCone(const Patch& p);

/// True when the segment and the patch can meet at most once: no tangent of the one is square to
/// a normal of the other. Then C(t) - S(u, v) is one to one over the pair (see Bounds.cpp).
bool atMostOneCrossing(const Segment& s, const Patch& p);

/// True when the segment and the patch stand more than @p gap apart along the patch's normal
/// axis: the two nets' control points, projected on it, span intervals that far apart. Each
/// piece lies in its control points' hull, so neither comes within @p gap of the other. Where a
/// patch is thin along its normal (a small piece of a smooth surface) this separates a curve that
/// runs a few tolerances off it at a slant, which the boxes along the coordinate axes do not
/// until both pieces are about a tolerance in size.
bool apartAlongNormal(const Segment& s, const Patch& p, double gap);

/// The length of the net's control polygon along u (@p alongV false) or v, the longest of its
/// rows: which way a patch is longer, to split it across that.
double polygonLength(const NurbsSurface& net, bool alongV);

}  // namespace hz::geo::intersect::detail
