#pragma once

// Internal to the geometry library: what the two paths of curve/curve intersection share. The
// closed forms (CurveCurve.cpp) and the general path (CurveCurveGeneral.cpp) find different nodes
// along the first curve A, but they measure its separation from the second, B, apply the one
// touching rule (TouchingRule.h) at those nodes, and cut a point or an overlap to B's range in
// the same code, so that the two cannot part on what a crossing, a touching or an overlap is.
//
// The separation is decided on B as far as it extends (a line without end, a whole conic, a NURBS
// over its domain), then what is found is cut to B's range, as curve/surface intersection cuts to
// a box. Curves in one plane are a signed distance apart in it; curves in no common plane are a
// distance apart, and a run within the tolerance is one meeting whose contact curvesTangent
// decides.

#include <memory>
#include <string>

#include "TouchingRule.h"
#include "horizon/geometry/Frame.h"
#include "horizon/geometry/curves/Curve3.h"
#include "horizon/geometry/curves/NurbsCurve.h"
#include "horizon/geometry/intersect/Intersect.h"
#include "horizon/math/Mat4.h"
#include "horizon/math/ModelTolerance.h"
#include "horizon/math/Vec3.h"

namespace hz::geo::intersect::detail {

/// Two curves lie in one plane where each lies within this fraction of the tolerance of it over
/// its range: their separation is then taken in the plane and has a side. A thousandth: a point
/// a thousandth of the tolerance off the plane stands farther from the other curve than its
/// in-plane separation says by at most 5e-7 of the tolerance at the band's edge, far inside it.
inline constexpr double kCoplanar = 1e-3;

/// A NURBS (or an intersection curve) whose domain's two ends are one point, as the periodic curve
/// it is: its parameter wraps round its domain, so that a run across its seam is one run and the
/// nearest point of a point near the seam is found on either side of it. Its range() is the
/// domain, its period the domain's width; a range within the domain is a window of it, the whole
/// domain a closed turn. NurbsCurve::periodic() is false (its parametrisation does not wrap), so
/// curve/curve intersection wraps it here.
class ClosedCurve final : public Curve3 {
public:
    explicit ClosedCurve(const Curve3& inner);
    CurveKind kind() const override;
    math::Vec3 evaluate(double t) const override;
    CurveDerivatives derivatives(double t) const override;
    Interval range() const override;
    bool periodic() const override;
    double closestParameter(const math::Vec3& point) const override;
    std::unique_ptr<Curve3> transformed(const math::Mat4& m) const override;
    std::shared_ptr<NurbsCurve> toNurbs(double t0, double t1) const override;
    const Curve3& inner() const { return inner_; }

private:
    double wrap(double t) const;
    const Curve3& inner_;
    Interval domain_;
};

/// Whether @p c is a NURBS or an intersection curve whose domain's ends are one point (to a few
/// units in the last place of their coordinates).
bool closes(const Curve3& c);

/// The plane two curves share, where they lie in one.
struct CommonPlane {
    bool coplanar = false;
    math::Vec3 normal{0.0, 0.0, 1.0};  ///< unit
};

/// Whether @p a over @p ra and @p b over @p rb lie in one plane, to kCoplanar of @p tol, and its
/// normal: B's plane where B is a conic or a planar NURBS, else A's, else the plane of two lines.
CommonPlane commonPlane(const Curve3& a, Interval ra, const Curve3& b, Interval rb, double tol);

/// Whether two curves that meet in space, in no common plane, are tangent there (a touching)
/// rather than passing at an angle (a crossing) (Ruling 26): from the angle @p angle between their
/// tangents at their nearest approach (in [0, pi / 2]), the length @p curvature of the difference
/// of their curvature vectors square to the tangent, and the distance @p distance between them.
/// In a plane, about a crossing at the angle theta the in-plane separation runs
/// Delta(s) = theta s + kappa s^2 / 2: it comes back after the crossing to an extremum
/// theta^2 / (2 kappa) away, and the signed rule makes the two crossings one touching when that is
/// within the tolerance, theta^2 <= 2 kappa tol. Two curves the distance D apart across that
/// plane come back within the tolerance in space when Delta_ext^2 + D^2 <= tol^2. So: a touching
/// when theta^2 <= kTangencyFactor kappa sqrt(tol^2 - D^2), kTangencyFactor = 2; tangent curves
/// (theta = 0) always touch, curves at an angle with no relative curvature (two lines) never.
bool curvesTangent(double angle, double curvature, double distance, double tol);

/// A number for a problem's text, "%g"-style.
std::string number(double x);

/// The first curve (TouchingRule's curve c_ over [t0_, t1_]) against the second (@c b_ over
/// @c rb_): its separation from it, the contact of a meeting in space, and a point or an overlap
/// cut to the second's range.
class Pair : public TouchingRule {
public:
    Pair(const Curve3& a, Interval ra, const Curve3& b, Interval rb,
         const math::ModelTolerance& tol, const CommonPlane& plane, CurveCurveIntersection& out);

    /// The points in increasing (tA, tB), a point found twice (two runs met at one end of B's
    /// range) kept once, and the overlaps in increasing onA.
    void finish();

protected:
    /// The second curve's range (finite, not empty, a periodic curve's at most a period), and both
    /// curves: a typed one's sizes, a NURBS's degree and its range inside its domain. After
    /// validateRange.
    bool validateOperands();

    double sd(double t) const override;
    double slope(double t) const override;
    bool pastEdge(double t) const override;
    bool unsignedSeparation() const override { return !plane_.coplanar; }
    Contact unsignedContact(double t) const override;
    double slopeNoise(double t) const override;
    void addPoint(const Raw& r) override;
    void overlap(double a, double b, double tolerance) override;

    /// B's own parameter of the nearest point of B to A's point at @p t, on B as far as it
    /// extends. The closed forms' (and the general path's for a typed B) is B's own
    /// closestParameter; the general path's for a NURBS is projected from the nearest node's.
    virtual double footOf(double t) const;
    /// The nearest point of B to @p p by Newton's method from @p hint: a local search, held to a
    /// NURBS's domain.
    double projectOnB(const math::Vec3& p, double hint) const;
    /// The separation of A's point at @p t from B's at @p s (its nearest point): in the common
    /// plane, the distance in it signed by the side of B (normal x B'); in space, the distance.
    double separationAt(double t, double s) const;
    /// The separation's slope along A at @p t, from B's nearest point at @p s: A's unit tangent
    /// on the separation's gradient there.
    double slopeAt(double t, double s) const;
    /// Whether @p s is an end of a NURBS's domain (to its rounding): a nearest point there may be
    /// beside the end rather than square to it.
    bool atDomainEnd(double s) const;

    const Curve3& b_;
    Interval rb_;
    CommonPlane plane_;
    CurveCurveIntersection& out_;
    /// B closes on itself with a period (a circle, an ellipse).
    bool bPeriodic_ = false;
    double bPeriod_ = 0.0;
    /// B ends where its domain does (a NURBS, an intersection curve's fit, that does not close).
    bool bBounded_ = false;
    Interval bDomain_;

private:
    /// Where a parameter of B lies against B's range.
    enum class Place { Inside, AtMin, AtMax, PastMin, PastMax };
    /// B's parameter @p s placed in B's range's window: inside it (@p into the parameter there), at
    /// one of its ends to the merging of nodes, or past one (the nearer, round a periodic B).
    Place place(double s, double& into) const;
    /// B's range is a whole turn of a periodic B: its two ends are one point.
    bool bClosedTurn() const;
    /// B's parameter of the nearest point to A's point at @p t, run on past a NURBS's ends along
    /// its end tangents (so that it says how far past an end the point is).
    double along(double t) const;
    /// A's parameter nearest to @p p by Newton's method from @p hint, held to A's range.
    double projectOnA(const math::Vec3& p, double hint) const;
    /// The meeting at B's range's end @p atMax (false: its start) of A near @p hint: a crossing
    /// where the end is within the tolerance of A.
    void meetAtEnd(double hint, bool atMax);
    /// The end of B's range a touching at (tA, tB) inside it meets B at instead, if any (-1 none,
    /// 0 its start, 1 its end): one at tB to the merging of nodes (the range ends at the
    /// tangency), or one the run reaches that stands nearer A than tB does by more than the
    /// rounding (the range ends in a dip through A before it comes back): B's side of
    /// TouchingRule's endRun.
    int endCutting(double tA, double tB) const;
    /// The point (A's at @p tA and B's at @p tB, the middle of the two) with @p contact.
    void emit(double tA, double tB, Contact contact);
    /// B's parameter at @p t of an overlap's stretch, continuous along it (round a periodic B,
    /// the nearest to @p near).
    double alongNear(double t, double near) const;
};

/// The general path (CurveCurveGeneral.cpp): any curve against any curve, by subdivision of the
/// two into segments, Newton's method on (tA, tB), the touching rule and overlaps.
void intersectCurvesGeneral(const Curve3& a, Interval ra, const Curve3& b, Interval rb,
                            const math::ModelTolerance& tol, const CommonPlane& plane,
                            CurveCurveIntersection& out);

}  // namespace hz::geo::intersect::detail
