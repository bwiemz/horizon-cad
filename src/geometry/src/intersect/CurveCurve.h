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

#include <cstddef>
#include <memory>
#include <string>
#include <vector>

#include "ClosedCurve.h"
#include "TouchingRule.h"
#include "horizon/geometry/Frame.h"
#include "horizon/geometry/curves/AnalyticCurves.h"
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

    /// The ranges and the operands (validateRange, validateOperands): false with the problem set.
    bool validate() { return validateRange() && validateOperands(); }

    /// The pair is the caller's two curves the other way round (the walker is the caller's
    /// second): problems name the curves and their parameters in the caller's order.
    void setSwapped(bool swapped) { swapped_ = swapped; }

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
    /// The length of the difference of the two curves' curvature vectors square to A's tangent, at
    /// A's point at @p t and its nearest point on B: what curvesTangent weighs the angle by.
    double relativeCurvature(double t) const;
    void addPoint(const Raw& r) override;
    void overlap(double a, double b, double tolerance) override;
    void overlapAcrossSeam(double from, double to, double tolerance) override;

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

    /// The caller's names: of A's parameter, of the first and the second curve, and "tA = x,
    /// tB = y" of A's and B's parameters.
    std::string tAName() const { return swapped_ ? "tB" : "tA"; }
    std::string firstName() const { return swapped_ ? "second" : "first"; }
    std::string secondName() const { return swapped_ ? "first" : "second"; }
    std::string at(double tA, double tB) const {
        return swapped_ ? "tA = " + number(tB) + ", tB = " + number(tA)
                        : "tA = " + number(tA) + ", tB = " + number(tB);
    }

    const Curve3& b_;
    Interval rb_;
    CommonPlane plane_;
    CurveCurveIntersection& out_;
    bool swapped_ = false;
    /// B closes on itself with a period (a circle, an ellipse).
    bool bPeriodic_ = false;
    double bPeriod_ = 0.0;
    /// B ends where its domain does (a NURBS, an intersection curve's fit, that does not close).
    bool bBounded_ = false;
    Interval bDomain_;
    /// How far on B is where it was: its period, or all of its domain where that ends at the place
    /// it starts at, though B does not run on there. 0 for one that is open.
    double bLap_ = 0.0;
    /// B where it is a part of an ellipse about as thin as the tolerance; its foot is on that part.
    const EllipseCurve* thinB_ = nullptr;

private:
    /// Where a parameter of B lies against B's range.
    enum class Place { Inside, AtMin, AtMax, PastMin, PastMax };
    /// A piece of an overlap's stretch in one window of B's range: A's [ta, tb], B's [w0, w1]
    /// (continuous along the stretch, the window @c shift a whole number of periods off B's
    /// range) and B's own [sa, sb] in its range.
    struct Piece {
        double ta = 0.0, tb = 0.0, w0 = 0.0, w1 = 0.0, shift = 0.0, sa = 0.0, sb = 0.0;
        bool forward = true;      ///< B's parameter rises along A
        bool cutA = false;        ///< ta is where B's range cuts the stretch, not its own end
        bool cutB = false;        ///< and tb
        bool shortPiece = false;  ///< no longer than the tolerance: a point
        bool joinsNext = false;   ///< runs on into the next piece through B's seam (a whole turn)
        bool keep = true;         ///< not joined to another
    };
    /// The pieces of the overlap's stretch [@p a, @p b] in B's range, in increasing ta, appended
    /// to @p pieces; a stretch along B past its range met at the end it comes nearest. False with
    /// the problem set where B's point along it cannot be followed.
    bool piecesOf(double a, double b, std::vector<Piece>& pieces);
    /// The overlaps and points of @p pieces: a piece a seam cuts off no longer than the tolerance
    /// joins the one beside it across the seam, B's (joinsNext) or A's (the pieces before and
    /// after @p seam, the first and the last where it is the count, 0 none).
    void emitPieces(std::vector<Piece>& pieces, std::size_t seam);
    /// One piece: a point where it is no longer than the tolerance, else an overlap, its ends
    /// where B's range cuts it moved in to where A stays within the tolerance of the range, its
    /// tolerance measured.
    void emitPiece(Piece& piece);
    /// The length in space of A over [@p ta, @p tb], along kEndChecks chords.
    double lengthOf(double ta, double tb) const;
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
    /// The place on A at @p p, which is within the tolerance of A somewhere: the one the steps from
    /// @p hint lead to, or the nearest of all where they lead to none.
    double placeOnA(const math::Vec3& p, double hint) const;
    /// The meeting at B's range's end @p atMax (false: its start) of A near @p hint: a crossing
    /// where the end is within the tolerance of A.
    void meetAtEnd(double hint, bool atMax);
    /// Whether the run of a meeting whose point on B is at @p s reaches B's range's end @p e: B's
    /// point there within the tolerance of A, and B within it at kEndChecks places between.
    bool runReaches(double tA, double s, double e) const;
    /// The meeting of a run that reaches the end at B's range's max (@p atMax) or min, decided as
    /// B's own range end (EndOfRange: TouchingRule::endOfRun with B walking), @p inside the
    /// meeting's point on B where it lies inside B's range (NaN where at or past the end), @p
    /// contact the walker's for it (kept where the end does not decide it).
    void handOff(double tA, double inside, bool atMax, Contact contact);
    /// The point (A's at @p tA and B's at @p tB, the middle of the two) with @p contact.
    void emit(double tA, double tB, Contact contact);
    /// B's parameter at @p t of an overlap's stretch, continuous along it (round a periodic B,
    /// the nearest to @p near).
    double alongNear(double t, double near) const;
};

/// The general path (CurveCurveGeneral.cpp): any curve against any curve, by subdivision of the
/// two into segments, Newton's method on (tA, tB), the touching rule and overlaps.
/// @p swapped: the pair is the caller's other way round (Pair::setSwapped).
void intersectCurvesGeneral(const Curve3& a, Interval ra, const Curve3& b, Interval rb,
                            const math::ModelTolerance& tol, const CommonPlane& plane, bool swapped,
                            CurveCurveIntersection& out);

}  // namespace hz::geo::intersect::detail
