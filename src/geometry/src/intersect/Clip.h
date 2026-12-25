#pragma once

// Internal to the geometry library: what the closed forms of surface/surface intersection share
// (exact kernel, stage 4). A closed form (PlaneWith.cpp, Coaxial.cpp) finds its curves as they run
// on without end; here they are cut to both faces' boxes and made into branches.
//
// - Carrier: a curve in closed form over its whole parameter, with where it meets a plane, solved
//   exactly. Every edge of a typed surface's box lies in a plane (a cylinder's u edge in a half
//   plane through the axis, a sphere's v edge in a plane across it), so where a carrier crosses a
//   box's edge is the root of a linear or a trigonometric equation, not a search.
// - Cutting. A carrier is cut at its meetings with the planes of all the edges, where it passes a
//   pole or an apex, and at the singular points the closed form names. A piece between two cuts
//   is inside both boxes or outside one, as its middle is. Two pieces inside are one branch unless
//   the cut between them parts them: a box's seam (its parameter jumps a period there), a pole
//   (its u jumps), or a singular point.
// - Finishing. A piece becomes a typed curve (or an exact rational conic) running along
//   n_A x n_B, with its pcurves in the boxes' windows and its measured tolerance.

#include <atomic>
#include <cstddef>
#include <limits>
#include <memory>
#include <string>
#include <vector>

#include "horizon/geometry/curves/Curve3.h"
#include "horizon/geometry/intersect/Intersect.h"
#include "horizon/geometry/surfaces/Surface.h"
#include "horizon/math/ModelTolerance.h"
#include "horizon/math/Vec3.h"

namespace hz::geo::intersect::detail {

/// A configuration this fraction of the tolerance from a special one (a plane from being square to
/// an axis, an axis from being parallel to another) over the boxes is taken as it: the typed curve
/// of the special one is then this much off at most, and its measured tolerance says so.
inline constexpr double kAligned = 0.05;
/// A curve that passes this fraction of the tolerance from a pole or an apex passes through it.
inline constexpr double kPoleReach = 0.5;

/// The rounding in where a curve is from a plane, relative to the coordinates it is worked out
/// from: a curve that passes the plane, or stops short of it, by no more than this where it turns
/// back touches it, and its two meetings with it are one.
inline constexpr double kTouchRounding = 64.0 * std::numeric_limits<double>::epsilon();

/// Whether a separation is within the tolerance, a separation at the tolerance itself being within
/// it whatever its rounding (@p size, the largest coordinate it was computed from): the one
/// comparison the closed forms and the general path decide a touching by.
bool withinTolerance(double separation, const math::ModelTolerance& tol, double size);

/// Two surfaces with their boxes, checked, and the tolerance they are intersected at.
struct Operands {
    std::shared_ptr<const Surface> a, b;
    UvBox boxA, boxB;
    math::ModelTolerance tol;
    const std::atomic<bool>* cancelled = nullptr;  ///< Options::cancelled
};

/// Thrown out of an intersection that Options::cancelled stops.
struct Cancelled {};

/// Counts a step in @p out, or what takes as long as @p many (SurfaceIntersection::steps), and
/// throws Cancelled once @p cancelled says that it is to stop.
inline void countSteps(SurfaceIntersection& out, const std::atomic<bool>* cancelled,
                       std::size_t many = 1) {
    out.steps += many;
    if (cancelled != nullptr && cancelled->load(std::memory_order_relaxed)) throw Cancelled{};
}

/// A piece of a carrier as a curve.
struct Built {
    std::shared_ptr<const Curve3> curve;
    double t0 = 0.0, t1 = 0.0;
};

/// A curve in closed form over its whole parameter s.
class Carrier {
public:
    Carrier() = default;
    virtual ~Carrier() = default;
    Carrier(const Carrier&) = delete;
    Carrier& operator=(const Carrier&) = delete;
    Carrier(Carrier&&) = delete;
    Carrier& operator=(Carrier&&) = delete;

    virtual math::Vec3 evaluate(double s) const = 0;
    /// The direction of the curve at @p s (any length).
    virtual math::Vec3 direction(double s) const = 0;
    /// Appends each s in the carrier's range where it meets the plane through @p o with normal
    /// @p n; none where it lies in it.
    virtual void meetPlane(const math::Vec3& o, const math::Vec3& n,
                           std::vector<double>& out) const = 0;
    /// The s of the curve's nearest point to @p p.
    virtual double nearest(const math::Vec3& p) const = 0;
    /// Its period, or 0 where it does not close: then it runs to infinity at both ends of its
    /// range, beyond any box.
    virtual double period() const = 0;
    /// The piece over [@p s0, @p s1] (at most a period), run backwards when @p reversed.
    virtual Built build(double s0, double s1, bool reversed) const = 0;
    /// Whether the surfaces meet at @p s of it: everywhere, but for a circle run round part of its
    /// turn, which is cut at that part's ends (ClosedForm::meetings).
    virtual bool has(double /*s*/) const { return true; }
};

/// The line through @p o along the unit vector @p d; s is the distance from o.
std::shared_ptr<const Carrier> lineCarrier(const math::Vec3& o, const math::Vec3& d);
/// The circle about @p c in the plane of the orthonormal @p x and @p y.
std::shared_ptr<const Carrier> circleCarrier(const math::Vec3& c, const math::Vec3& x,
                                             const math::Vec3& y, double radius);
/// The same circle where only the part of it no more than the angle @p half from @p x, either way,
/// is on the surfaces.
std::shared_ptr<const Carrier> arcCarrier(const math::Vec3& c, const math::Vec3& x,
                                          const math::Vec3& y, double radius, double half);
/// The ellipse about @p c with semi-axes @p a along @p x and @p b along @p y.
std::shared_ptr<const Carrier> ellipseCarrier(const math::Vec3& c, const math::Vec3& x,
                                              const math::Vec3& y, double a, double b);

/// The s in [0, 2 pi) of a cos s + b sin s + c = 0, @p size the magnitude of its terms: none, one
/// (a double root, to rounding) or two; none where it is all rounding.
void trigonometricRoots(double a, double b, double c, double size, std::vector<double>& out);

/// What a closed form found, before it is cut to the boxes.
struct ClosedForm {
    struct Curve {
        std::shared_ptr<const Carrier> carrier;
        Contact contact = Contact::Crossing;
    };
    struct Point {
        math::Vec3 point;
        Contact contact = Contact::Touching;
    };
    /// Whether the pair has a closed form in its position; false: nothing else is set.
    bool solved = false;
    std::vector<Curve> curves;
    std::vector<Point> points;
    /// Singular points where curves cross: each curve through one is cut there.
    std::vector<math::Vec3> meetings;
    /// The surfaces are one surface: an overlap of the boxes' shared region.
    bool coincident = false;
    std::string problem;
};

/// A plane that holds an edge of a typed surface's box.
struct EdgePlane {
    math::Vec3 o, n;
    /// The surface whose seam in u this is: its window is a whole period and starts here. Null for
    /// any other edge.
    const Surface* seam = nullptr;
    double u = 0.0;  ///< the seam's
    /// The surface whose edge in v this is, where that turns away from the plane: a sphere's or a
    /// torus's. Null for any other edge.
    const Surface* turning = nullptr;
    double v = 0.0;
};

/// The planes that hold the edges of a typed surface's box; none of a NURBS surface's.
void edgePlanes(const Surface& s, const UvBox& box, std::vector<EdgePlane>& out);

/// Cuts @p found to both boxes and adds the branches, points and overlaps to @p out.
void finishClosedForm(const Operands& ops, const ClosedForm& found, SurfaceIntersection& out);

/// The overlaps of two surfaces that coincide wherever both boxes reach: the shared region's
/// connected parts, each with its bounds in both boxes, a part no wider than the tolerance left
/// out. False, and nothing added, where they part from one another inside both boxes: the region is
/// bounded by a curve there, and not by the boxes' edges.
bool addOverlaps(const Operands& ops, SurfaceIntersection& out);
/// What a result says where addOverlaps cannot.
inline constexpr const char* kSharedByCurve =
    "the surfaces coincide over part of the boxes, bounded by a curve";

/// A plane with any typed surface, in closed form where it has one in its position.
ClosedForm planeWith(const Operands& ops);
/// Coaxial surfaces of revolution, two spheres, parallel cylinders, and two of one radius whose
/// axes cross.
ClosedForm coaxial(const Operands& ops);

/// The general path (General.cpp): any two surfaces, by subdivision and marching.
void intersectGeneral(const Operands& ops, SurfaceIntersection& out);

}  // namespace hz::geo::intersect::detail
