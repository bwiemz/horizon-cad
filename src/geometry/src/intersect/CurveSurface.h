#pragma once

// Internal to the geometry library: what the two paths of curve/surface intersection share. The
// closed forms (CurveSurface.cpp) and the general path (CurveSurfaceGeneral.cpp) find different
// nodes along the curve, but they place points in the box, apply the one touching rule
// (TouchingRule.h) to the separation at those nodes, and cut an overlap to the box in the same
// code, so that the two cannot part on what a point, a touching or an overlap is.

#include <limits>
#include <string>
#include <vector>

#include "Nappe.h"
#include "TouchingRule.h"
#include "horizon/geometry/Frame.h"
#include "horizon/geometry/Pcurve.h"
#include "horizon/geometry/curves/Curve3.h"
#include "horizon/geometry/intersect/Intersect.h"
#include "horizon/geometry/surfaces/NurbsSurface.h"
#include "horizon/geometry/surfaces/Surface.h"
#include "horizon/math/ModelTolerance.h"
#include "horizon/math/Vec2.h"
#include "horizon/math/Vec3.h"

namespace hz::geo::intersect::detail {

/// "line", "circle", ... for a problem's text.
const char* curveName(CurveKind k);
/// "plane", "cylinder", ... for a problem's text.
const char* surfaceName(SurfaceKind k);

/// Why the surface cannot be intersected (a typed one's frame and sizes; a torus whose tube reaches
/// its axis is refused); empty where it can. A NURBS surface's net is checked where it is used.
std::string surfaceProblem(const Surface& s);
/// Why the box is not one of the surface's: not finite, empty, or wider than a period in a
/// periodic direction; empty where it is.
std::string boxProblem(const Surface& s, const UvBox& box);

/// The foot of a point beside the next (Placer::foot) where none is known yet: not finite.
inline math::Vec2 noFoot() {
    return {std::numeric_limits<double>::quiet_NaN(), std::numeric_limits<double>::quiet_NaN()};
}

/// How a surface's box is met: the (u, v) of a point in the box's own window, or not at all.
class Placer {
public:
    Placer(const Surface& s, const UvBox& box, double tol);

    /// The point's parameters in the box's window, a point within the margin of an edge put on it.
    bool place(const math::Vec3& p, math::Vec2& out) const;

    /// As place(), from the surface's own parameters @p uv of the point's foot (Surface::invert's):
    /// for a caller that has them already.
    bool placeUv(const math::Vec2& uv, math::Vec2& out) const;

    /// As place(), but with only the rounding of the parameters as margin: where a stretch of a
    /// curve enters or leaves the box, the stretch is cut at the edge itself. @p near, where given,
    /// is as foot()'s.
    bool placeExactly(const math::Vec3& p, math::Vec2& out, const math::Vec2* near = nullptr) const;
    /// The same of a point whose foot() is @p uv.
    bool placeExactly(const math::Vec3& p, const math::Vec2& uv, math::Vec2& out) const;

    /// The surface's own parameters of the nearest point, for one of a run of points along the
    /// surface: on a NURBS surface, projected from @p near, the foot of the point before it, and
    /// searched for over the whole surface only where that does not come within the tolerance
    /// (the search costs a hundred times as much). Without @p near, or on any other surface, raw().
    math::Vec2 foot(const math::Vec3& p, const math::Vec2* near) const;
    /// The same from @p near, the foot of a point close by: where the search from there ends,
    /// whether or not @p p is on the surface. (foot() looks over all of a NURBS surface for one
    /// that is not.)
    math::Vec2 footBeside(const math::Vec3& p, const math::Vec2& near) const;
    /// The work foot() has done on searches of a whole B-spline surface, counted as the halvings
    /// of its parts (NurbsSurface::locate): a search from nowhere in particular is kALook of them.
    long halvings() const { return halvings_; }
    static constexpr int kALook = 32;

    /// The surface's own parameters of the nearest point (in the surface's window, not the box's).
    math::Vec2 raw(const math::Vec3& p) const { return s_.invert(p); }

    /// How fast the surface moves with u at (u, v): zero at a pole or an apex.
    double speedU(const math::Vec2& uv) const;

    /// The rounding in a parameter near the box's edge: what invert() leaves of a value computed
    /// from the point (a few units in the last place, scaled by the size of the bounds).
    static double rounding(const Interval& box);

    /// The margin in each direction at a place: tol / speed.
    math::Vec2 margins(const math::Vec2& uv) const;

    /// The whole periods to add to a parameter @p x (a pcurve's, in the surface's own window) so
    /// that it is in the box's window, given the value @p want the curve has there in the window.
    double shift(double x, double want, const Interval& box, bool periodic, double period,
                 double slack) const;

    /// Whether @p p is beside a NURBS surface past its domain's edge where it does not close: its
    /// nearest point @p uv (the surface's own parameters) on the edge and the offset to it not
    /// along the normal.
    bool besideEdge(const math::Vec3& p, const math::Vec2& uv) const;

    bool periodicU() const { return periodU_; }
    bool periodicV() const { return periodV_; }
    double periodOfU() const { return periodOfU_; }
    double periodOfV() const { return periodOfV_; }

private:
    double margin(double speed) const;
    static bool fit(double x, const Interval& box, bool periodic, double period, double slack,
                    double& out);

    const Surface& s_;
    /// The surface, where it is a NURBS surface.
    const NurbsSurface* nurbs_;
    UvBox box_;
    double tol_;
    bool periodU_ = false, periodV_ = false;
    double periodOfU_ = 0.0, periodOfV_ = 0.0;
    mutable long halvings_ = 0;
};

/// Whether the pcurve lies in the box, to the margin of the box's edges.
bool pcurveInBox(const Pcurve& pc, const Placer& placer, const UvBox& box);
/// The same, @p pc moved by a period into the box where it lies in it so: the place it was put by
/// may have been on a seam, at either of the seam's two sides.
bool bringIntoBox(Pcurve& pc, const Placer& placer, const UvBox& box);

/// The pcurve @p pc of @p c over [@p a, @p b] moved by whole periods into the box's window. What is
/// wrong with it there is added to @p problem, @p where naming the stretch.
Pcurve intoWindow(Pcurve pc, const Placer& placer, const UvBox& box, const Curve3& c, double a,
                  double b, const std::string& where, std::string& problem);

/// The curve, the surface, the box and the output that both paths write to: validation, the
/// separation along the curve, points placed in the box, and overlaps cut to the box with their
/// pcurves; the touching rule over nodes is TouchingRule's.
class Classifier : public TouchingRule {
public:
    Classifier(const Curve3& c, Interval range, const Surface& s, const UvBox& box,
               const math::ModelTolerance& tol, CurveSurfaceIntersection& out);

protected:
    /// The separation of the curve's point at @p t from the surface, signed by the side du x dv
    /// points to; NaN where none can be measured. The closed forms' is Task 1's signedDistance, or
    /// that to the one nappe of a cone the box is on.
    double sd(double t) const override;
    /// The separation's slope along the curve at @p t: its unit tangent on the unit normal at its
    /// nearest point.
    double slope(double t) const override;

    /// The surface: a typed one's frame and sizes;
    /// a NURBS surface's degrees.
    bool validateSurface();
    /// The box: finite, not empty, at most a period wide in a periodic direction.
    bool validateBox();

    /// The surface's own parameters of the curve's point at @p t: where it is placed in the box.
    /// The closed forms' is Surface::invert; the general path's is its measured foot.
    virtual math::Vec2 footOf(double t) const;

    /// The point at @p r.t, placed in the box (dropped outside it), with its measured tolerance.
    void addPoint(const Raw& r) override;

    /// The parameter @p t of a closed curve brought by whole turns to the range's first.
    double inRange(double t) const;

    /// The curve over [a, b] lies on the surface within @p tolerance: its stretches inside the box,
    /// each with its pcurve, cut where a periodic parameter passes the box's edge or the curve
    /// passes a pole.
    void overlap(double a, double b, double tolerance) override;

    const Surface& s_;
    UvBox box_;
    CurveSurfaceIntersection& out_;
    Placer placer_;
    /// What the separation is measured to of a cone whose box is on one nappe of it.
    std::optional<Nappe> nappe_;

private:
    /// Whether the curve is over the box at @p t. @p at: on entry the foot of a point beside it, or
    /// noFoot(); on return this one's.
    bool inBox(double t, math::Vec2& at) const;
    double edge(double outside, double inside) const;
    bool continuousAt(double t, const math::Vec2& ref, math::Vec2& out) const;
    int leftU(const math::Vec2& uv) const;
    int leftV(const math::Vec2& uv) const;
    /// Where the curve over [a, b] meets the planes of a typed surface's box's edges, in order:
    /// crosses them, or comes within the tolerance of one and turns back.
    std::vector<double> edgeMeetings(double a, double b) const;
    /// The stretch [a, b] cut where it passes a tip the surface ends at (a pole of a torus whose
    /// tube reaches its axis), without what follows the surface past one by the tolerance alone.
    std::vector<std::pair<double, double>> cutAtTips(double a, double b) const;
    /// The places along [a, b] an overlap is looked at to be cut: even ones, the @p meetings with
    /// the box's edges, and a place between each two of those.
    static std::vector<double> clipPlaces(double a, double b, const std::vector<double>& meetings);
    void splitStretch(double a, double b, const std::vector<double>& meetings, double tolerance);
    double leastSpeedU(double a, double b) const;
    void addStretch(double a, double b, double tolerance);
};

/// The general path (CurveSurfaceGeneral.cpp): any curve against any surface, by subdivision of
/// curve segments against surface patches, Newton's method, the touching rule and overlaps.
/// @p pairsLeft, where given, is how many pairs of a segment and a patch it may look at, less those
/// it does (a projection onto a B-spline that takes long counts as some); otherwise it has a
/// ceiling of its own.
void intersectGeneral(const Curve3& c, Interval range, const Surface& s, const UvBox& box,
                      const math::ModelTolerance& tol, CurveSurfaceIntersection& out,
                      long* pairsLeft = nullptr);

/// intersect() of a curve and a surface, the general path of it held to @p pairsLeft as above: for
/// a caller that meets a surface with several curves in one piece of work.
CurveSurfaceIntersection intersectWithin(const Curve3& c, Interval range,
                                         std::shared_ptr<const Surface> s, const UvBox& box,
                                         const math::ModelTolerance& tol, const Options& options,
                                         long* pairsLeft);

}  // namespace hz::geo::intersect::detail
