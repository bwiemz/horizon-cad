#pragma once

// The intersection library (exact kernel, stage 4): surface/surface, curve/surface and
// curve/curve. This header holds the result types every overload returns; each task adds its
// functions below them.

#include <atomic>
#include <memory>
#include <string>
#include <vector>

#include "horizon/geometry/Frame.h"
#include "horizon/geometry/Pcurve.h"
#include "horizon/geometry/curves/Curve2D.h"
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
    /// Set, on any thread, to stop two surfaces' intersection: it ends soon after with the problem
    /// "cancelled". Surfaces that all but coincide may take it seconds. Null where nothing stops
    /// it.
    const std::atomic<bool>* cancelled = nullptr;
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
    /// How many steps it took, along branches and over pairs of patches: what it cost, the same
    /// every time. None where a closed form gave it.
    std::size_t steps = 0;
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
/// there, or at the centre in space of the stretch where a contact is too flat to resolve one: the
/// same point however the curve is parametrised), touches it.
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

/// Two curves: where they meet, and where they run together.
///
/// @p ra and @p rb are the curves' finite parameter ranges (a periodic curve's at most a period,
/// in a window that may start anywhere: every tA and tB of the result lies in its range's window).
/// A non-finite or empty range, a periodic curve's range wider than its period, a NURBS's range
/// past its domain, a curve with no length over its range (a NURBS whose control points there are
/// one point), or an operand that is not finite gives @c problem and nothing else. (A range of a
/// single parameter of a curve with length is a point, met or not.)
///
/// The points come in increasing tA, then tB. Each is the middle of the two curves' points, its
/// @c tolerance the farthest it stands from either. The meeting is decided along one curve, A, by
/// the separation of its points from the other, B, as far as B extends (a line without end, a
/// whole conic, a NURBS over its domain), then cut to B's range. Which curve walks does not depend
/// on the order they are given in (the higher kind: line, circle, ellipse, NURBS; between two of
/// one kind, by their own numbers), so swapping them swaps tA and tB and changes nothing else:
/// - Curves that lie in one plane (to a thousandth of the tolerance), and every pair in 2D, take
///   the separation in that plane, signed by the side of B it is on, and the library's touching
///   rule: a crossing where it changes sign, and one touching point where A crosses B and comes
///   back within @p tol.linear, or comes within it without crossing (at the extremum of the
///   separation, or at the centre in space of a stretch too flat to resolve one: in 2D, in the
///   plane's own coordinates).
/// - Curves in no common plane are a distance apart, without side: each stretch within the
///   tolerance is one point, a crossing where their tangents at the nearest approach are
///   transversal and a touching where they are tangent there (curvesTangent, in the library's
///   CurveCurve.h, gives the one measure, from the angle, the curvatures and the distance), placed
///   at that nearest approach, or, where it is too flat to place, at the centre of the stretch in
///   space (the middle of its two ends: the same point however the curves are parametrised).
///   Where the curves meet in the stretch, the point is where they meet, or, where they meet
///   twice or more (a dip through and back), at the middle in space of the first and the last.
/// Where a range ends within the tolerance of the other curve the meeting is at its end, a
/// crossing (one side cannot show a touch), unless the curves come nearer inside it: one rule for
/// either curve's range (B's run there decided with B walking). A whole turn of a closed
/// curve is met across its range's two ends as anywhere else, at one parameter; a NURBS whose
/// domain's two ends are one point is taken as closed in the same way.
/// A stretch where the curves stay within @p tol.linear of each other (all along, or where the
/// separation keeps near its least for more than half the stretch, or wiggles) is an overlap, its
/// ends found by bisection on the distance and cut to both ranges, @c sameDirection from the
/// tangents; one no longer than the tolerance is a point. Its ends are where the curves part by
/// the tolerance within both ranges. A closed curve's seam (either curve's, on a whole turn of it)
/// cuts an overlap into two; a piece so cut off no longer than the tolerance joins the other, never
/// a point.
///
/// A line, circle or ellipse against a line, circle or ellipse is solved in closed form (A's
/// rational form substituted into B's equation, in their plane, or into the distance from a line
/// or a circle in space), except two ellipses in no common plane. Every other pair, and every pair
/// under Options::closedForms = false, takes the general path: segments of the two curves by
/// subdivision (each exact by toNurbs), Newton's method on (tA, tB), and the same rule. Work is
/// bounded: a ceiling reached sets @c problem and keeps what was found. Nothing throws.
CurveCurveIntersection intersect(const Curve3& a, Interval ra, const Curve3& b, Interval rb,
                                 const math::ModelTolerance& tol, const Options& options = {});

/// Two curves in a surface's parameters (pcurves, a box's edges): intersect() in the plane, with
/// @p tolerance in the parameters' own units, each point's @c point.z = 0. A Line2D, Circle2D or
/// Arc2D is solved in closed form against another; a Nurbs2D takes the general path. tA and tB are
/// each curve's own parameter (an Arc2D's in [0, 1]). A curve of a kind not known here, or one
/// with no length (a Line2D whose ends are one point, a Circle2D or Arc2D of no radius or no
/// sweep), gives @c problem.
CurveCurveIntersection intersect2d(const Curve2D& a, Interval ra, const Curve2D& b, Interval rb,
                                   double tolerance, const Options& options = {});

/// Two surfaces over their boxes: the curves they meet in, the points they touch or cross at, and
/// where they are one surface. A box is closed and finite, at most a period wide in a periodic
/// direction, where it may start anywhere; every (u, v) given lies in it, in its own window, or
/// past its edge by less than the tolerance.
///
/// Each branch is one curve inside both boxes. It ends at a box's edge, at a seam or a pole it
/// passes (where its (u, v) on that surface jumps), at a corner line of a NURBS surface (a knot
/// repeated as often as its degree), where the next branch begins and no point is given, or at a
/// point where branches cross one another or a curve the surfaces touch along, which @c startPoint
/// and @c endPoint name and it meets exactly; one that comes back to where it started without any
/// of these is closed, once round. A crossing branch runs along n_A x n_B, n = du x dv of each
/// surface (not a face's sense). Its pcurves share its parameter or are the exact 2D form, and its
/// @c tolerance is the farthest it and they were measured to stand from either surface. The points
/// are those where branches cross and those where the surfaces touch and part. A curve that meets a
/// box at one place of its edge only is not given.
///
/// Where the surfaces come within @p tol.linear of one another without crossing, or cross and come
/// back without standing farther apart than that, they touch: at one point (the separation's
/// extremum), or along one curve midway between them, where the separation is level along it. A
/// touching branch has no direction. A stretch of near touching past whose end the surfaces pass
/// through one another is a crossing, unless more than half of it is level.
/// Where they lie within @p tol.linear of one another over an area they are one surface: an
/// overlap for each connected part of the boxes' common region, by its bounds. Such a region that
/// a curve bounds, rather than the boxes' edges, is refused.
///
/// In closed form: a plane with a plane, a cylinder, a cone, a sphere, and a torus square to it or
/// with its axis in it; surfaces of revolution about one axis; two spheres; parallel cylinders;
/// and two of one kind that are one surface. The curves are then a line, a circle, an ellipse, or
/// a parabola's, a hyperbola's or a very long ellipse's exact rational arcs. Every other pair, and
/// every pair under Options::closedForms = false, takes the general path: subdivision until each
/// pair of cells is apart or holds one nearly straight arc or one known contact, then marching on
/// the true surfaces, each branch an IntersectionCurve. The same inputs give the same results in
/// the same order.
///
/// Work is bounded: a ceiling reached sets @c problem and keeps what was found. A torus with no
/// tube, a cylinder or a sphere of negative radius, and a box not finite, empty or wider than a
/// period are refused. Nothing throws.
SurfaceIntersection intersect(std::shared_ptr<const Surface> a, const UvBox& boxA,
                              std::shared_ptr<const Surface> b, const UvBox& boxB,
                              const math::ModelTolerance& tol, const Options& options = {});

}  // namespace hz::geo::intersect
