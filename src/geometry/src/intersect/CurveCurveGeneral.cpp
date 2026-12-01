// Any curve against any curve: the general path of curve/curve intersection (exact kernel, stage
// 4). It answers every pair the closed forms do not, and every pair under Options::closedForms =
// false, where it must agree with them. Its shape is curve/surface's general path's
// (CurveSurfaceGeneral.cpp), B's segments in the place of the surface's patches.
//
// It decides, as the closed forms do, on B as far as it extends near A (a line as far as A's net
// reaches, a whole conic, a NURBS over its domain), and only then cuts what it found to B's range
// (CurveCurve.h's Pair).
//
// - Subdivide. A segment of A (Bounds.h, exact by toNurbs over its sub-range) and a segment of B
//   are split, the larger first (by their control-net boxes), while they come within the
//   tolerance of each other: their boxes, A's inflated by it, overlap, and along a direction
//   across them (B's normal in their plane; in space, square to both tangent axes, or from B's
//   axis towards A) the two nets' control points are not apart by more than it. A pair is done
//   when the two tangent cones hold no parallel directions (at most one meeting: the map
//   (tA, tB) -> A - B has an invertible averaged Jacobian in their plane), when A's segment lies
//   within the tolerance of B all along its samples (part of a touching or an overlap, decided
//   below), or when both are below the model's resolution. Each curve's segments are kept in a
//   tree, made once however many pairs it is in.
// - Solve. In a pair that meets at most once, Newton's method (Gauss-Newton) on (tA, tB) for the
//   least |A - B| from the pair's centres, held to the pair. A root it converges to inside the
//   pair is the pair's crossing, certified transversal; in space, the nearest approach it
//   converges to is a critical node; an iteration that ends held at the pair's edge within the
//   tolerance is a near miss of its neighbour's root, a sample only. Elsewhere, Newton's method on
//   (tA, tB) for a critical point of |A - B|^2 (the extremum of the separation in the plane, a
//   touching's nearest approach in space), taken only where it converges without being held.
// - Merge and classify. The crossings, the critical points, the samples of lying segments, the
//   ends of the pairs' segments and of the range are the nodes, merged where they are one
//   parameter; between two neighbours within the tolerance a probe looks for the separation
//   leaving the band. TouchingRule::classify then applies the touching rule, the same as the
//   closed forms'.
//
// The separation is measured to a typed B by its own nearest point (as the closed forms measure
// it); to a NURBS B by projecting from a nearby parameter: each node's own, from the pair it was
// found in, and a place between nodes from its nearest node's. A search over the whole curve is
// not trusted for a sign: far from a curve its nearest point can be another branch's.

#include <algorithm>
#include <cmath>
#include <limits>
#include <memory>
#include <string>
#include <utility>
#include <vector>

#include "Bounds.h"
#include "CurveCurve.h"
#include "CurveSurface.h"
#include "horizon/geometry/curves/AnalyticCurves.h"
#include "horizon/geometry/curves/IntersectionCurve.h"
#include "horizon/geometry/curves/NurbsCurve.h"
#include "horizon/geometry/intersect/Intersect.h"

namespace hz::geo::intersect::detail {

namespace {

using math::Vec3;

/// The most pairs of segments the subdivision looks at: the curve/surface general path's ceiling,
/// which a pair of curves (one tree fewer to split) reaches later still. A degree-9 curve of 2000
/// control points zig-zagging across a line ends well inside it (0.23 s in a Debug build). Past
/// it the subdivision stops, keeps what it found, and says so.
constexpr long kMaxPairs = 250000;
/// The most times a segment's range is halved: past 60 halvings a range is below the rounding of
/// any parameter, and a pair still not done there is degenerate.
constexpr int kMaxSegmentDepth = 60;
/// How many more times a pair that meets at most once is split when Newton's method does not
/// settle in it: a pair a 2^-12th the size in each of tA and tB is well inside the basin of
/// Newton's method about its one meeting; one that has not settled by then holds none.
constexpr int kTransversalSplits = 24;
/// The model's resolution, below which segments are not split, is at least this many units in the
/// last place of the operands' coordinates: a tolerance below their rounding is not a size.
constexpr double kResolutionRounding = 64.0 * std::numeric_limits<double>::epsilon();
/// The most Newton iterations from one start.
constexpr int kNewtonIterations = 40;
/// A Newton step this small (relative to 1 + |t|, in each of tA, tB) is rounding: settled.
constexpr double kStepRounding = 4.0 * std::numeric_limits<double>::epsilon();
/// A root of A = B is one where Newton's method settled to this fraction of the tolerance: at a
/// simple root it converges quadratically to the rounding of the points, far below it.
constexpr double kRootResidual = 1e-6;
/// A parameter this close to the end of its pair's range (relative to 1 + its size) is at the
/// end: the rounding of a root found there.
constexpr double kInsideRounding = 1e-12;
/// A critical point's point of B stands no farther from A's than B's nearest point by more than
/// this fraction of the tolerance (and the rounding of the points): one that is farther is a
/// critical point of the distance to another part of B, not the nearest's.
constexpr double kNearestAgreement = 1e-3;
/// A 2 x 2 system whose determinant is below this fraction of the product of its diagonal is
/// singular to rounding.
constexpr double kSingular = 1e-14;
/// Samples of the separation along a segment that show it lies within the tolerance of B (its
/// ends among them).
constexpr int kLyingSamples = 9;
/// A segment is taken to lie along B on its samples only where its tangents keep within this of
/// one direction (an eighth of a turn): a curve that turns more could leave the band between them.
constexpr double kLyingCone = 0.7853981633974483;
/// Places along a segment (widened by its width each way) at which the separation's slope is
/// sampled for its sign changes, the critical points between them then found by bisection.
constexpr int kCriticalSamples = 8;
/// The points of a segment of B (evenly in its range) the nearest of which a projection onto a
/// NURBS B starts from.
constexpr int kFootSamples = 9;
/// A nearest point of B is square to B there: its offset's cosine with B's tangent within this.
/// One that is not lies at a corner of B (a closed curve's seam, a knot of full multiplicity) or
/// at its end, where Newton's method stops and the nearest point may lie on the other side.
constexpr double kSquareFoot = 1e-6;
/// A corner of B beside a foot is looked past (atCorners) where it stands within this many times
/// the foot's distance of the point: a point near the corner, its foot on one arm, may be nearer
/// the other (at a polygon's vertex turning 3.75 degrees, a corner 2.02 times the foot's distance
/// off had the nearer point, 1.12 tolerances against 0.89, past it).
constexpr double kCornerReach = 4.0;
/// A corner further along a foot's own arm than this many times kCornerReach + 1 foot's distances
/// (its parameter's distance times the arm's speed at the foot) is past it without measuring.
constexpr double kCornerMargin = 4.0;
/// An arm of a corner of B (atCorners) is looked along from the corner as far as this many times
/// the corner's distance from the point, over the arm's speed (taken kArmStart of the arm from
/// the corner): its nearest point stands within twice that distance of the corner.
constexpr double kArmReach = 4.0;
/// The fraction of an arm from its corner where its speed is taken: inside the arm, where its own
/// derivatives are (at the corner, a knot, the other arm's are).
constexpr double kArmStart = 1e-3;
/// A line B is searched as far as A comes near it: over the parameters of A's control net's box,
/// widened by this many tolerances.
constexpr double kReachMargin = 2.0;

/// Which t is kept where two nodes are one parameter: an end of the range, then a crossing, then
/// an extremum, then a sample.
constexpr int kRankSample = 0;
constexpr int kRankExtremum = 1;
constexpr int kRankCrossing = 2;
constexpr int kRankEnd = 3;

double largestOf(const math::BoundingBox& b) {
    return std::max({std::abs(b.min().x), std::abs(b.min().y), std::abs(b.min().z),
                     std::abs(b.max().x), std::abs(b.max().y), std::abs(b.max().z)});
}

/// Whether @p x lies farther outside @p r than r's own width.
bool far(double x, const Interval& r) {
    const double w = r.max - r.min;
    return x < r.min - w || x > r.max + w;
}

/// Whether @p x lies strictly inside @p r, clear of its ends by more than the rounding there.
bool inside(double x, const Interval& r) {
    const double margin = kInsideRounding * (1.0 + std::max(std::abs(r.min), std::abs(r.max)));
    return x > r.min + margin && x < r.max - margin;
}

bool settled(double step, double at) {
    return std::abs(step) <= kStepRounding * (1.0 + std::abs(at));
}

/// The NURBS a NURBS or an intersection curve is evaluated as (through a ClosedCurve); null for a
/// typed curve.
const NurbsCurve* nurbsOf(const Curve3& c) {
    if (const auto* closed = dynamic_cast<const ClosedCurve*>(&c)) return nurbsOf(closed->inner());
    if (c.kind() == CurveKind::Nurbs) return dynamic_cast<const NurbsCurve*>(&c);
    if (c.kind() == CurveKind::Intersection) {
        const auto* ic = dynamic_cast<const IntersectionCurve*>(&c);
        return ic != nullptr ? ic->fit().get() : nullptr;
    }
    return nullptr;
}

/// The parameter of @p c in [lo, hi] nearest @p p by Newton's method on (C - p) . C' from
/// @p hint, held to [lo, hi], each step that does not bring the point nearer halved.
double nearestOn(const Curve3& c, const Vec3& p, double hint, double lo, double hi) {
    double t = std::clamp(hint, lo, hi);
    const auto dist2 = [&](double x) { return (c.evaluate(x) - p).lengthSquared(); };
    double best = dist2(t);
    for (int k = 0; k < kNewtonIterations && std::isfinite(best); ++k) {
        const CurveDerivatives d = c.derivatives(t);
        const Vec3 off = d.point - p;
        const double speed2 = d.d1.lengthSquared();
        double df = speed2 + off.dot(d.d2);
        if (!(df > 0.0)) df = speed2;
        if (!(df > 0.0)) break;
        double step = -off.dot(d.d1) / df;
        double next = std::clamp(t + step, lo, hi);
        double there = dist2(next);
        for (int h = 0; h < kNewtonIterations && !(there <= best); ++h) {
            step *= 0.5;
            next = std::clamp(t + step, lo, hi);
            there = dist2(next);
        }
        if (!(there <= best)) break;
        const bool done = settled(next - t, t);
        t = next;
        best = there;
        if (done) break;
    }
    return t;
}

struct SegNode {
    Segment seg;
    int depth = 0;
    int child[2] = {-1, -1};
    /// Whether the segment (of A) lies within the tolerance along its samples: -1 not yet known.
    int lying = -1;
    /// The segment of B it was last measured against (on a NURBS B), -1 none.
    int lyingWith = -1;
    bool ends = false;      ///< its ends are nodes
    bool samples = false;   ///< a lying segment's samples are nodes
    bool extremum = false;  ///< Newton's method has looked for a critical point near it
    /// A lying segment's samples' nearest points on a NURBS B.
    std::vector<double> feet;
};

/// A node found by the subdivision, before it is measured.
struct Found {
    double t = 0.0;
    int rank = kRankSample;
    bool critical = false;
    bool crossing = false;
    bool transversal = false;
    bool lying = false;
    double residual = std::numeric_limits<double>::infinity();  ///< a crossing's |A - B|
    /// Where on a NURBS B its separation is measured from (its own nearest point's parameter).
    bool hasFoot = false;
    double foot = 0.0;
};

/// What Newton's method for the least |A - B| found in a pair.
enum class Meeting {
    Found,     ///< converged inside the pair
    NearMiss,  ///< held at the pair's edge within the tolerance: a neighbour's
    None
};

/// The separation at a place, with the nearest point of B it was measured to.
struct Measured {
    double value = 0.0;
    double foot = 0.0;
};

class General : public Pair {
public:
    General(const Curve3& a, Interval ra, const Curve3& b, Interval rb,
            const math::ModelTolerance& tol, const CommonPlane& plane, CurveCurveIntersection& out)
        : Pair(a, ra, b, rb, tol, plane, out), nurbsB_(nurbsOf(b)), cornersB_(cornersOf()) {}

    void run() {
        if (!validateRange() || !validateOperands()) return;
        if (!(t1_ > t0_)) {
            // A single parameter: the point is on B or it is not.
            Node only;
            only.t = t0_;
            only.value = sd(t0_);
            classify({only}, true);
            return;
        }
        SegNode rootA;
        rootA.seg = segmentOf(c_, {t0_, t1_});
        if (!rootA.seg.net) {
            fail("the " + firstName() + " curve, a " + curveName(c_.kind()) +
                 ", has no NURBS form over its range, or it is not finite");
            return;
        }
        const Interval reach = searchRange(rootA.seg.bounds);
        SegNode rootB;
        if (reach.max > reach.min) rootB.seg = segmentOf(b_, reach);
        if (!rootB.seg.net) {
            fail("the " + secondName() + " curve, a " + curveName(b_.kind()) +
                 ", has no NURBS form where the first comes near it, or it is not finite");
            return;
        }
        if (!std::isfinite(rootA.seg.bounds.diagonal()) ||
            !std::isfinite(rootB.seg.bounds.diagonal())) {
            fail("a curve, where the other comes near it, is too large to measure");
            return;
        }
        resolution_ =
            std::max(tol_.linear, kResolutionRounding * std::max(largestOf(rootA.seg.bounds),
                                                                 largestOf(rootB.seg.bounds)));
        segsA_.push_back(std::move(rootA));
        segsB_.push_back(std::move(rootB));
        subdivide();
        classify(nodes(), true);
    }

private:
    /// Where B is searched: as far as it extends near A, whatever its range (what is found is cut
    /// to the range afterwards). A conic's whole period, a NURBS's domain; a line's parameters as
    /// far as A's control net reaches (an affine function of the point, so the box's corners bound
    /// it), widened by the tolerance.
    Interval searchRange(const math::BoundingBox& box) const {
        if (b_.kind() != CurveKind::Line) return b_.range();
        const auto& line = static_cast<const LineCurve&>(b_);
        const Vec3 gradient = line.direction() * (1.0 / line.scale());
        double lo = std::numeric_limits<double>::infinity();
        double hi = -lo;
        for (unsigned k = 0; k < 8U; ++k) {
            const Vec3 corner{(k & 1U) != 0U ? box.max().x : box.min().x,
                              (k & 2U) != 0U ? box.max().y : box.min().y,
                              (k & 4U) != 0U ? box.max().z : box.min().z};
            const double x = (corner - line.origin()).dot(gradient);
            lo = std::min(lo, x);
            hi = std::max(hi, x);
        }
        const double widen =
            kReachMargin * tol_.linear * gradient.length() + 1e-9 * (1.0 + hi - lo);
        return {lo - widen, hi + widen};
    }

    // --- the separation --------------------------------------------------------------------

    /// cornersB_'s: a NURBS B's knots inside its domain of full multiplicity (its degree or
    /// more), and a closed B's seam.
    std::vector<double> cornersOf() const {
        std::vector<double> corners;
        if (nurbsB_ == nullptr) return corners;
        if (bPeriodic_) corners.push_back(bDomain_.min);
        const std::vector<double>& knots = nurbsB_->knots();
        const auto degree = static_cast<std::size_t>(std::max(nurbsB_->degree(), 1));
        for (std::size_t i = 0; i < knots.size();) {
            std::size_t j = i;
            while (j < knots.size() && knots[j] == knots[i]) ++j;
            if (j - i >= degree && knots[i] > bDomain_.min && knots[i] < bDomain_.max) {
                corners.push_back(knots[i]);
            }
            i = j;
        }
        return corners;
    }

    /// The @p k th corner of B in increasing parameter (cornersB_), round a closed B a period on
    /// for each turn; on an open B, its domain's ends before the first and after the last.
    double cornerAt(long k) const {
        const auto m = static_cast<long>(cornersB_.size());
        if (bPeriodic_ && bPeriod_ > 0.0) {
            const long turn = k >= 0 ? k / m : -((-k + m - 1) / m);
            return cornersB_[static_cast<std::size_t>(k - turn * m)] +
                   bPeriod_ * static_cast<double>(turn);
        }
        if (k < 0) return bDomain_.min;
        if (k >= m) return bDomain_.max;
        return cornersB_[static_cast<std::size_t>(k)];
    }

    /// B's nearest point to @p p, from its foot @p s, made sure of at B's corners (cornersB_): a
    /// corner beside s within kCornerReach times s's distance of @p p may have a nearer point on
    /// its other arm than s (Newton's method stops at a corner, or descends on the arm it starts
    /// on). Each such corner, and the nearest point of each of its two arms about it (golden
    /// section, then Newton's method held to the arm: nearestBetween), are tried, and the nearest
    /// kept. @p known: B's derivatives at s, where the caller has them. @p cornered: the foot is
    /// at a corner, where it need not be square to B.
    double atCorners(const Vec3& p, double s, bool* cornered = nullptr,
                     const CurveDerivatives* known = nullptr) const {
        if (cornered != nullptr) *cornered = false;
        if (cornersB_.empty() || !std::isfinite(s)) return s;
        const auto distance = [&](double x) {
            const double d = (b_.evaluate(x) - p).length();
            return std::isfinite(d) ? d : std::numeric_limits<double>::infinity();
        };
        const CurveDerivatives at = known != nullptr ? *known : b_.derivatives(s);
        const double d0 = (at.point - p).length();
        const double speed = at.d1.length();
        if (!std::isfinite(d0)) return s;
        // The corners at or below s and above it.
        const auto m = static_cast<long>(cornersB_.size());
        long below = 0;
        if (bPeriodic_ && bPeriod_ > 0.0) {
            const double turns = std::floor((s - bDomain_.min) / bPeriod_);
            const double base = s - bPeriod_ * turns;
            const long index = static_cast<long>(
                std::upper_bound(cornersB_.begin(), cornersB_.end(), base) - cornersB_.begin());
            below = index - 1 + m * static_cast<long>(turns);
        } else {
            below = static_cast<long>(std::upper_bound(cornersB_.begin(), cornersB_.end(), s) -
                                      cornersB_.begin()) -
                    1;
        }
        const bool closedB = bPeriodic_ && bPeriod_ > 0.0;
        double best = s;
        double bestD = d0;
        const double rounding = kNodeMerge * (1.0 + std::abs(s));
        const double reach =
            kResolutionRounding * (1.0 + std::max({std::abs(p.x), std::abs(p.y), std::abs(p.z)}));
        for (const long k : {below, below + 1}) {
            if (!closedB && (k < 0 || k >= m)) continue;
            const double c = cornerAt(k);
            // Along s's own arm the corner stands about |c - s| times its speed from B's point at
            // s: one that far past kCornerReach times d0 (by a margin for the arm's turning and
            // its speed changing) is not measured.
            if (std::isfinite(speed) &&
                std::abs(c - s) * speed > kCornerMargin * (kCornerReach + 1.0) * d0 + reach) {
                continue;
            }
            const double dc = distance(c);
            if (!(dc <= kCornerReach * d0 + reach)) continue;
            if (std::abs(c - s) <= rounding && cornered != nullptr) *cornered = true;
            if (dc < bestD) {
                best = c;
                bestD = dc;
                if (cornered != nullptr) *cornered = true;
            }
            for (const double end : {cornerAt(k - 1), cornerAt(k + 1)}) {
                // The arm's points within twice the corner's distance of it in space: about the
                // corner, a parameter range of 4 dc over the arm's speed there (Newton's method
                // from inside the arm steps onto the corner, where the other arm's derivatives
                // are taken, and stops: golden section, then Newton's method held to it).
                const double inside = c + (end - c) * kArmStart;
                const double armSpeed = b_.derivatives(inside).d1.length();
                double reachOnArm = std::abs(end - c);
                if (armSpeed > 0.0 && std::isfinite(armSpeed)) {
                    reachOnArm = std::min(reachOnArm, kArmReach * dc / armSpeed);
                }
                const double far = c + (end > c ? reachOnArm : -reachOnArm);
                const double lo = std::min(c, far);
                const double hi = std::max(c, far);
                if (!(hi > lo)) continue;
                const double x = nearestBetween(p, lo, hi);
                const double dx = distance(x);
                if (dx < bestD) {
                    best = x;
                    bestD = dx;
                    if (cornered != nullptr) {
                        *cornered = std::abs(x - c) <= kNodeMerge * (1.0 + std::abs(c));
                    }
                }
            }
        }
        return best;
    }

    /// The separation of A's point at @p t, a NURBS B's measured from @p hint (made sure of at
    /// B's corners).
    Measured separation(double t, double hint) const {
        Measured m;
        if (nurbsB_ == nullptr) {
            m.foot = Pair::footOf(t);
        } else {
            const Vec3 p = c_.evaluate(t);
            m.foot = atCorners(p, projectOnB(p, hint));
        }
        m.value = separationAt(t, m.foot);
        return m;
    }

    /// The feet of the nodes either side of @p t, to measure a NURBS B's separation there from:
    /// the nearer node's first, the other's second (one node's twice, at the ends). A t past a
    /// closed turn's end (a run across its seam) is the point a period round.
    std::pair<double, double> hintsFor(double t) const {
        if (closedTurn()) {
            if (t < t0_) t += period();
            if (t > t1_) t -= period();
        }
        if (feet_.empty()) {
            const double s = b_.closestParameter(c_.evaluate(t));
            return {s, s};
        }
        const auto after = std::lower_bound(
            feet_.begin(), feet_.end(), t,
            [](const std::pair<double, double>& f, double x) { return f.first < x; });
        if (after == feet_.end()) return {feet_.back().second, feet_.back().second};
        if (after == feet_.begin()) return {after->second, after->second};
        const auto before = after - 1;
        if (t - before->first <= after->first - t) return {before->second, after->second};
        return {after->second, before->second};
    }

    /// A NURBS B's nearest point to A's point at @p t, projected from the nearer node's foot of
    /// @p hints and made sure of (trustedFoot).
    double footFrom(double t, std::pair<double, double> hints) const {
        const Vec3 p = c_.evaluate(t);
        return trustedFoot(p, projectOnB(p, hints.first), hints);
    }

    /// B's nearest point to @p p from a foot @p s (projected, or stored by the subdivision), made
    /// sure of before it is used, whatever it came from (Ruling 29: every foot validated). First
    /// at B's corners (atCorners). Then against the feet @p hints of the nodes either side: B's
    /// nearest point moves along B as A's moves along A, so between two nodes it lies between
    /// their feet (round a closed B, along the shorter way) unless it jumps between them, and it
    /// is square to B (kSquareFoot) unless it is at a corner. Where it is not both, B's nearest
    /// point between the two feet is found too (nearestBetween, made sure of at the corners), and
    /// the nearer kept. (Across a closed curve's seam, or a knot of full multiplicity, a foot can
    /// lie on a corner's far arm from the point, or at the corner, square to B and between the
    /// feet: 1.08 to 1.2 tolerances, and up to 0.11, off along a loop within 0.9 of a tolerance of
    /// B; Newton's method from the other foot, or from B's points between, steps over the corner
    /// to it too.)
    double trustedFoot(const Vec3& p, double s, std::pair<double, double> hints) const {
        if (!std::isfinite(s)) return s;
        bool cornered = false;
        CurveDerivatives d = b_.derivatives(s);
        const double from = s;
        s = atCorners(p, s, &cornered, &d);
        if (hints.second == hints.first || !std::isfinite(hints.first) ||
            !std::isfinite(hints.second)) {
            return s;
        }
        // Square to B to kSquareFoot, or to the rounding of the points' difference along B where
        // the two are as near as that: the point's coordinates', and B's own at s, its parameter's
        // rounding times its speed (a cosine read off a difference of 6e-11, on a polygon's side
        // of speed 3274, carries 1e-3).
        if (s != from) d = b_.derivatives(s);
        const Vec3 off = d.point - p;
        const double speed = d.d1.length();
        const double alongRounding =
            kResolutionRounding * (1.0 + std::max({std::abs(p.x), std::abs(p.y), std::abs(p.z)}) +
                                   (1.0 + std::abs(s)) * speed);
        const bool square = cornered || std::abs(off.dot(d.d1)) <=
                                            (kSquareFoot * off.length() + alongRounding) * speed;
        double other = hints.second;
        double at = s;
        if (bPeriodic_ && bPeriod_ > 0.0) {
            other += bPeriod_ * std::round((hints.first - other) / bPeriod_);
            at += bPeriod_ * std::round((hints.first - at) / bPeriod_);
        }
        const double lo = std::min(hints.first, other);
        const double hi = std::max(hints.first, other);
        const double slack = kNodeMerge * (1.0 + std::abs(lo) + std::abs(hi));
        if (square && at >= lo - slack && at <= hi + slack) return s;
        const double again = atCorners(p, nearestBetween(p, lo, hi));
        const auto apartFrom = [&](double x) {
            const double dist = (b_.evaluate(x) - p).length();
            return std::isfinite(dist) ? dist : std::numeric_limits<double>::infinity();
        };
        return apartFrom(again) < apartFrom(s) ? again : s;
    }

    /// B's nearest point to @p p in [lo, hi]: golden section on the distance (unimodal between
    /// two neighbouring nodes' feet, across a corner of B too, where Newton's method can step
    /// over it), then Newton's method held to [lo, hi].
    double nearestBetween(const Vec3& p, double lo, double hi) const {
        const auto dist2 = [&](double x) { return (b_.evaluate(x) - p).lengthSquared(); };
        const double golden = 0.5 * (std::sqrt(5.0) - 1.0);
        double a = lo;
        double b = hi;
        double x1 = b - golden * (b - a);
        double x2 = a + golden * (b - a);
        double f1 = dist2(x1);
        double f2 = dist2(x2);
        for (int k = 0; k < kBisectionRounds && x2 > x1; ++k) {
            if (f1 <= f2) {
                b = x2;
                x2 = x1;
                f2 = f1;
                x1 = b - golden * (b - a);
                f1 = dist2(x1);
            } else {
                a = x1;
                x1 = x2;
                f1 = f2;
                x2 = a + golden * (b - a);
                f2 = dist2(x2);
            }
        }
        return nearestOn(b_, p, 0.5 * (a + b), lo, hi);
    }

    /// The nearest point of B's segment's few points to @p p, projected onto B.
    double footNear(const Vec3& p, const Interval& range) const {
        double best = std::numeric_limits<double>::infinity();
        double start = 0.5 * (range.min + range.max);
        for (int i = 0; i < kFootSamples; ++i) {
            const double s = range.min + (range.max - range.min) * (i + 0.5) / kFootSamples;
            const double d = (b_.evaluate(s) - p).lengthSquared();
            if (d < best) {
                best = d;
                start = s;
            }
        }
        return projectOnB(p, start);
    }

    /// How far A's point at @p t stands from B's at @p s.
    double apart(double t, double s) const {
        const double d = (c_.evaluate(t) - b_.evaluate(s)).length();
        return std::isfinite(d) ? d : std::numeric_limits<double>::infinity();
    }

    /// The distance from @p p to B's nearest point about B's segment @p bi: projected from the
    /// nearest of a few points of the segment widened by its width either way (in B's domain).
    double nearestAbout(const Vec3& p, int bi) const {
        const Interval r = segsB_[static_cast<std::size_t>(bi)].seg.range;
        const double w = r.max - r.min;
        Interval around{r.min - w, r.max + w};
        if (bBounded_) {
            around = {std::max(around.min, bDomain_.min), std::min(around.max, bDomain_.max)};
        }
        return (b_.evaluate(footNear(p, around)) - p).length();
    }

    double footOf(double t) const override {
        if (nurbsB_ == nullptr) return Pair::footOf(t);
        return footFrom(t, hintsFor(t));
    }

    // --- subdivision -----------------------------------------------------------------------

    /// Whether the two nets' control points, projected on @p dir (a unit vector), span intervals
    /// more than @p gap apart: then the segments, each in its net's hull, are.
    static bool apartAlong(const Segment& a, const Segment& b, const Vec3& dir, double gap) {
        double alo = std::numeric_limits<double>::infinity();
        double ahi = -alo;
        double blo = alo;
        double bhi = -alo;
        for (const Vec3& q : a.net->controlPoints()) {
            alo = std::min(alo, q.dot(dir));
            ahi = std::max(ahi, q.dot(dir));
        }
        for (const Vec3& q : b.net->controlPoints()) {
            blo = std::min(blo, q.dot(dir));
            bhi = std::max(bhi, q.dot(dir));
        }
        if (!std::isfinite(alo) || !std::isfinite(ahi) || !std::isfinite(blo) ||
            !std::isfinite(bhi)) {
            return false;
        }
        const double rounding = kResolutionRounding * std::max({std::abs(alo), std::abs(ahi),
                                                                std::abs(blo), std::abs(bhi), 1.0});
        return alo > bhi + gap + rounding || ahi < blo - gap - rounding;
    }

    bool near(const Segment& a, const Segment& b) const {
        const Vec3 grow{tol_.linear, tol_.linear, tol_.linear};
        const math::BoundingBox inflated(a.bounds.min() - grow, a.bounds.max() + grow);
        if (!inflated.intersects(b.bounds)) return false;
        // Across the two: where curves run a few tolerances apart at a slant, the boxes along the
        // coordinate axes overlap until both are about a tolerance in size.
        const auto unit = [](const Vec3& v, Vec3& out) {
            const double l = v.length();
            if (!(l > 0.0) || !std::isfinite(l)) return false;
            out = v * (1.0 / l);
            return true;
        };
        Vec3 dir;
        const bool convexA = a.halfAngle < 1.5707963267948966;
        const bool convexB = b.halfAngle < 1.5707963267948966;
        if (plane_.coplanar) {
            if (convexB && unit(plane_.normal.cross(b.axis), dir) &&
                apartAlong(a, b, dir, tol_.linear)) {
                return false;
            }
            if (convexA && unit(plane_.normal.cross(a.axis), dir) &&
                apartAlong(a, b, dir, tol_.linear)) {
                return false;
            }
            return true;
        }
        if (convexA && convexB && unit(a.axis.cross(b.axis), dir) &&
            apartAlong(a, b, dir, tol_.linear)) {
            return false;
        }
        if (convexB) {
            const Vec3 off = a.bounds.center() - b.bounds.center();
            if (unit(off - b.axis * off.dot(b.axis), dir) && apartAlong(a, b, dir, tol_.linear)) {
                return false;
            }
        }
        return true;
    }

    /// True when no tangent of the one segment is parallel to a tangent of the other: in their
    /// plane they cross at most once (the averaged Jacobian [A', -B'] of two solutions has columns
    /// in the two cones, never parallel, so it is invertible), and in space they have one nearest
    /// approach at most where they come within the tolerance.
    static bool atMostOneMeeting(const Segment& a, const Segment& b) {
        if (!a.net || !b.net) return false;
        const double spread = a.halfAngle + b.halfAngle;
        if (!(spread < 1.5707963267948966)) return false;
        return std::abs(a.axis.dot(b.axis)) < std::cos(spread);
    }

    static bool splittable(const Interval& r, int depth) {
        const double mid = 0.5 * (r.min + r.max);
        return depth < kMaxSegmentDepth && mid > r.min && mid < r.max;
    }

    static int child(std::vector<SegNode>& tree, int i, int k) {
        if (tree[static_cast<std::size_t>(i)].child[0] < 0) {
            std::pair<Segment, Segment> two = halves(tree[static_cast<std::size_t>(i)].seg);
            SegNode a;
            SegNode b;
            a.seg = std::move(two.first);
            b.seg = std::move(two.second);
            a.depth = b.depth = tree[static_cast<std::size_t>(i)].depth + 1;
            tree.push_back(std::move(a));
            tree[static_cast<std::size_t>(i)].child[0] = static_cast<int>(tree.size()) - 1;
            tree.push_back(std::move(b));
            tree[static_cast<std::size_t>(i)].child[1] = static_cast<int>(tree.size()) - 1;
        }
        return tree[static_cast<std::size_t>(i)].child[k];
    }

    struct Task {
        int a = 0;
        int b = 0;
        int sinceTransversal = 0;
    };

    void subdivide() {
        std::vector<Task> stack{Task{}};
        long pairs = 0;
        bool brokenPiece = false;
        bool tooDeep = false;
        while (!stack.empty()) {
            const Task task = stack.back();
            stack.pop_back();
            const auto ai = static_cast<std::size_t>(task.a);
            const auto bi = static_cast<std::size_t>(task.b);
            if (++pairs > kMaxPairs) {
                addProblem(problem_, "the subdivision reached its ceiling of " +
                                         std::to_string(kMaxPairs) + " pairs at " + tAName() +
                                         " = " + number(segsA_[ai].seg.range.min) +
                                         "; what it found before is kept, the rest of the curves "
                                         "is not searched");
                break;
            }
            if (!segsA_[ai].seg.net || !segsB_[bi].seg.net) {
                if (!brokenPiece) {
                    addProblem(problem_, "a piece of a curve near " + tAName() + " = " +
                                             number(segsA_[ai].seg.range.min) +
                                             " could not be made exact; it is not searched");
                }
                brokenPiece = true;
                continue;
            }
            if (!near(segsA_[ai].seg, segsB_[bi].seg)) continue;

            int since = 0;
            if (atMostOneMeeting(segsA_[ai].seg, segsB_[bi].seg)) {
                const Meeting found = solveMeeting(task.a, task.b, true);
                record(task.a, task.b, false);
                if (found != Meeting::None) continue;
                if (lying(task.a, task.b)) {
                    record(task.a, task.b, true);
                    continue;
                }
                if (task.sinceTransversal >= kTransversalSplits) continue;
                since = task.sinceTransversal + 1;
            } else if (lying(task.a, task.b)) {
                record(task.a, task.b, true);
                continue;
            }
            const Segment& sa = segsA_[ai].seg;
            const Segment& sb = segsB_[bi].seg;
            const double sizeA = sa.bounds.diagonal();
            const double sizeB = sb.bounds.diagonal();
            const bool canA = sizeA > resolution_ && splittable(sa.range, segsA_[ai].depth);
            const bool canB = sizeB > resolution_ && splittable(sb.range, segsB_[bi].depth);
            if (!canA && !canB) {
                const bool resolved = sizeA <= resolution_ && sizeB <= resolution_;
                if (!resolved && !tooDeep &&
                    (segsA_[ai].depth >= kMaxSegmentDepth ||
                     segsB_[bi].depth >= kMaxSegmentDepth)) {
                    addProblem(problem_, "the subdivision reached its depth ceiling near " +
                                             tAName() + " = " + number(sa.range.min));
                    tooDeep = true;
                }
                solveMeeting(task.a, task.b, false);
                record(task.a, task.b, true);
                continue;
            }
            if (canA && (sizeA >= sizeB || !canB)) {
                const int second = child(segsA_, task.a, 1);
                const int first = child(segsA_, task.a, 0);
                stack.push_back({second, task.b, since});
                stack.push_back({first, task.b, since});
            } else {
                const int second = child(segsB_, task.b, 1);
                const int first = child(segsB_, task.b, 0);
                stack.push_back({task.a, second, since});
                stack.push_back({task.a, first, since});
            }
        }
    }

    /// Whether A's segment lies within the tolerance of B along its samples (measured, on a NURBS
    /// B, from the segment of B it is paired with, each from the one before).
    bool lying(int ai, int bi) {
        SegNode& node = segsA_[static_cast<std::size_t>(ai)];
        // Measured on a NURBS B from the paired segment of B: one that is beside the segment of A
        // rather than under it reads it apart, so a segment found apart is measured again with
        // another segment of B.
        if (node.lying == 1 || (node.lying == 0 && (nurbsB_ == nullptr || node.lyingWith == bi))) {
            return node.lying == 1;
        }
        node.lyingWith = bi;
        const Segment& seg = node.seg;
        std::vector<double> feet;
        bool all = seg.halfAngle < kLyingCone;
        double hint = 0.0;
        for (int k = 0; all && k < kLyingSamples; ++k) {
            const double t =
                seg.range.min + (seg.range.max - seg.range.min) * k / (kLyingSamples - 1);
            if (nurbsB_ != nullptr && k == 0) {
                hint = footNear(c_.evaluate(t), segsB_[static_cast<std::size_t>(bi)].seg.range);
            }
            const Measured m = separation(t, hint);
            hint = m.foot;
            feet.push_back(m.foot);
            all = std::abs(m.value) <= tol_.linear;
        }
        node.lying = all ? 1 : 0;
        if (all) node.feet = std::move(feet);
        return all;
    }

    /// A finished segment of A's nodes: its ends, a lying segment's samples, and (with
    /// @p extremum, for a pair where tangents may be parallel) the critical point near it. Each
    /// once, however many pairs the segment finishes in; on a NURBS B each measured from B's
    /// segment @p bi.
    void record(int ai, int bi, bool extremum) {
        SegNode& node = segsA_[static_cast<std::size_t>(ai)];
        const Interval r = node.seg.range;
        const Interval rb = segsB_[static_cast<std::size_t>(bi)].seg.range;
        if (!node.ends) {
            node.ends = true;
            for (const double t : {r.min, r.max}) {
                Found f;
                f.t = t;
                if (nurbsB_ != nullptr) {
                    f.hasFoot = true;
                    f.foot = footNear(c_.evaluate(t), rb);
                }
                found_.push_back(f);
            }
        }
        if (node.lying == 1 && !node.samples) {
            node.samples = true;
            for (int k = 0; k < kLyingSamples; ++k) {
                Found f;
                f.t = r.min + (r.max - r.min) * k / (kLyingSamples - 1);
                f.lying = true;
                if (nurbsB_ != nullptr && k < static_cast<int>(node.feet.size())) {
                    f.hasFoot = true;
                    f.foot = node.feet[static_cast<std::size_t>(k)];
                }
                found_.push_back(f);
            }
        }
        if (extremum && !node.extremum) {
            node.extremum = true;
            solveCritical(ai, bi);
        }
        // Where B ends (a NURBS's domain), A may come within the tolerance of it only about its end
        // point, over a stretch no node finds: A's nearest point to it is one.
        if (bBounded_) {
            for (const double d : {bDomain_.min, bDomain_.max}) {
                if (d < rb.min || d > rb.max) continue;
                const Vec3 q = b_.evaluate(d);
                const double t = nearestOn(c_, q, 0.5 * (r.min + r.max), r.min, r.max);
                if (!std::isfinite(t) || !((c_.evaluate(t) - q).length() <= tol_.linear)) continue;
                Found f;
                f.t = t;
                f.rank = kRankExtremum;
                f.critical = true;
                f.hasFoot = true;
                f.foot = d;
                found_.push_back(f);
            }
        }
    }

    // --- Newton ----------------------------------------------------------------------------

    /// Gauss-Newton on (tA, tB) for the least |A - B| from the pair's centres, held to the pair.
    /// One it converges to without being held is a meeting node: in their plane a root (with
    /// @p transversal, certified the pair's only one), in space a nearest approach; one held at the
    /// pair's edge within the tolerance is a sample (a near miss of a meeting beyond the edge).
    Meeting solveMeeting(int ai, int bi, bool transversal) {
        const Interval ra = segsA_[static_cast<std::size_t>(ai)].seg.range;
        const Interval rb = segsB_[static_cast<std::size_t>(bi)].seg.range;
        double ta = 0.5 * (ra.min + ra.max);
        double tb = 0.5 * (rb.min + rb.max);
        double bestA = ta;
        double bestB = tb;
        double best = std::numeric_limits<double>::infinity();
        bool converged = false;
        bool held = false;
        for (int k = 0; k < kNewtonIterations; ++k) {
            const CurveDerivatives da = c_.derivatives(ta);
            const CurveDerivatives db = b_.derivatives(tb);
            const Vec3 r = da.point - db.point;
            const double residual = r.length();
            if (!std::isfinite(residual)) break;
            if (residual < best) {
                best = residual;
                bestA = ta;
                bestB = tb;
            }
            if (residual == 0.0) {
                converged = true;
                held = false;
                break;
            }
            // (J^T J) step = -J^T r, J = [A', -B'].
            const double a11 = da.d1.dot(da.d1);
            const double a12 = -da.d1.dot(db.d1);
            const double a22 = db.d1.dot(db.d1);
            const double g1 = da.d1.dot(r);
            const double g2 = -db.d1.dot(r);
            const double det = a11 * a22 - a12 * a12;
            if (!std::isfinite(det) || !(det > kSingular * a11 * a22)) break;
            const double stepA = (-g1 * a22 + g2 * a12) / det;
            const double stepB = (-a11 * g2 + a12 * g1) / det;
            if (far(ta + stepA, ra) || far(tb + stepB, rb)) break;
            const double na = std::clamp(ta + stepA, ra.min, ra.max);
            const double nb = std::clamp(tb + stepB, rb.min, rb.max);
            held = na != ta + stepA || nb != tb + stepB;
            const bool done = settled(na - ta, ta) && settled(nb - tb, tb);
            ta = na;
            tb = nb;
            if (done) {
                converged = !held;
                break;
            }
        }
        if (!(best <= tol_.linear)) return Meeting::None;
        Found f;
        f.t = bestA;
        f.hasFoot = true;
        f.foot = bestB;
        if (converged) {
            if (plane_.coplanar && best <= kRootResidual * tol_.linear) {
                f.rank = kRankCrossing;
                f.crossing = true;
                // The cones prove the curves cross only inside the pair: a root at a segment's end
                // may be at a corner of a curve, which the pair's cones see from one side only.
                f.transversal = transversal && inside(bestA, ra) && inside(bestB, rb);
                f.residual = best;
            } else if (!plane_.coplanar) {
                // In space, the nearest approach: where a run's meeting is.
                f.rank = kRankExtremum;
                f.critical = true;
                f.residual = best;
            }
            found_.push_back(f);
            return Meeting::Found;
        }
        found_.push_back(f);  // near the other curve here: a sample
        return Meeting::NearMiss;
    }

    /// The separation's slope along A at @p t (Pair::slope's), B's nearest point projected from
    /// @p hint on a NURBS B (and set there for the next).
    double slopeWith(double t, double& hint) const {
        if (nurbsB_ == nullptr) return slope(t);
        const double s = projectOnB(c_.evaluate(t), hint);
        hint = s;
        return slopeAt(t, s);
    }

    /// The critical points of the separation along A near its segment @p ai (over the segment
    /// widened by its width each way, in A's range): where the separation's slope changes sign
    /// between kCriticalSamples places, found by bisection on it. In their plane, with A off B,
    /// the slope is A's unit tangent on B's normal at A's nearest point: zero where A' is parallel
    /// to B' there, the extremum of the separation (a touching's); in space it is zero at the
    /// distance's nearest approaches and at the far point between two. Each must be where B's
    /// point is A's nearest (not a critical point of the distance to another part of B). A 1D
    /// search: Newton's method on (tA, tB) for a critical point of |A - B|^2 overshoots near a
    /// tangency, where the system's least eigenvalue is only the tolerance times the curvature.
    void solveCritical(int ai, int bi) {
        const Interval r = segsA_[static_cast<std::size_t>(ai)].seg.range;
        const double w = r.max - r.min;
        const double lo = std::max(t0_, r.min - w);
        const double hi = std::min(t1_, r.max + w);
        if (!(hi > lo)) return;
        double hint = nurbsB_ != nullptr ? footNear(c_.evaluate(lo),
                                                    segsB_[static_cast<std::size_t>(bi)].seg.range)
                                         : 0.0;
        std::vector<double> ts(kCriticalSamples + 1);
        std::vector<double> slopes(kCriticalSamples + 1);
        std::vector<double> hints(kCriticalSamples + 1);
        for (int k = 0; k <= kCriticalSamples; ++k) {
            const auto i = static_cast<std::size_t>(k);
            ts[i] = k == kCriticalSamples ? hi : lo + (hi - lo) * k / kCriticalSamples;
            slopes[i] = slopeWith(ts[i], hint);
            hints[i] = hint;
        }
        for (std::size_t i = 0; i + 1 < ts.size(); ++i) {
            if (!std::isfinite(slopes[i]) || !std::isfinite(slopes[i + 1]) ||
                (slopes[i] < 0.0) == (slopes[i + 1] < 0.0)) {
                continue;
            }
            double a = ts[i];
            double b = ts[i + 1];
            double fa = slopes[i];
            double h = hints[i];
            for (int k = 0; k < kBisectionRounds; ++k) {
                const double mid = 0.5 * (a + b);
                if (mid <= a || mid >= b) break;
                double hm = h;
                const double fm = slopeWith(mid, hm);
                if (!std::isfinite(fm)) break;
                if ((fm < 0.0) == (fa < 0.0)) {
                    a = mid;
                    fa = fm;
                    h = hm;
                } else {
                    b = mid;
                }
            }
            addCritical(0.5 * (a + b), h, bi);
        }
    }

    /// A critical point at @p t (B's nearest point projected from @p hint on a NURBS B) as a node,
    /// where B's point is A's nearest.
    void addCritical(double t, double hint, int bi) {
        const Measured m = separation(t, hint);
        if (!std::isfinite(m.value)) return;
        const Vec3 p = c_.evaluate(t);
        const double distance = (p - b_.evaluate(m.foot)).length();
        if (nurbsB_ != nullptr) {
            // A projection from a far hint can settle on a critical point of the distance to
            // another part of B: B's point must be as near as B's nearest about the pair's segment
            // of B and its neighbours (not a search over the whole curve, which on a curve of many
            // wiggles settles on the wrong one).
            const double global = nearestAbout(p, bi);
            const double rounding = kResolutionRounding *
                                    (1.0 + std::max({std::abs(p.x), std::abs(p.y), std::abs(p.z)}));
            if (!(distance <= global + kNearestAgreement * tol_.linear + rounding)) return;
        }
        Found f;
        f.t = t;
        f.hasFoot = true;
        f.foot = m.foot;
        if (plane_.coplanar && distance <= kRootResidual * tol_.linear) {
            f.rank = kRankCrossing;  // a root the slope's sign change was at: a crossing
            f.crossing = true;
            f.residual = distance;
        } else {
            f.rank = kRankExtremum;
            f.critical = true;
        }
        found_.push_back(f);
    }

    // --- the nodes -------------------------------------------------------------------------

    /// The nodes in increasing t, measured, merged, and with a deep node between every two
    /// neighbours within the tolerance where the separation leaves it between them.
    std::vector<Node> nodes() {
        Found start;
        start.t = t0_;
        start.rank = kRankEnd;
        start.critical = true;
        Found end = start;
        end.t = t1_;
        std::vector<Found> all;
        all.reserve(found_.size() + 2);
        all.push_back(start);
        for (const Found& f : found_) {
            if (f.t >= t0_ && f.t <= t1_) all.push_back(f);
        }
        all.push_back(end);
        std::stable_sort(all.begin(), all.end(), [](const Found& a, const Found& b) {
            if (a.t != b.t) return a.t < b.t;
            return a.rank > b.rank;
        });
        // One parameter, one node: the flags of both, the t (and nearest point) of the higher
        // rank.
        std::vector<Found> merged;
        for (const Found& f : all) {
            if (!merged.empty() &&
                std::abs(f.t - merged.back().t) <= kNodeMerge * (1.0 + std::abs(merged.back().t))) {
                Found& m = merged.back();
                if (f.rank > m.rank || (!m.hasFoot && f.hasFoot)) {
                    if (f.rank > m.rank) {
                        m.t = f.t;
                        m.rank = f.rank;
                    }
                    if (f.hasFoot) {
                        m.hasFoot = true;
                        m.foot = f.foot;
                    }
                }
                m.critical = m.critical || f.critical;
                m.crossing = m.crossing || f.crossing;
                m.transversal = m.transversal || f.transversal;
                m.lying = m.lying || f.lying;
                m.residual = std::min(m.residual, f.residual);
                continue;
            }
            merged.push_back(f);
        }
        // Two roots found within the tolerance of each other are one, the better kept.
        std::vector<Found> kept;
        for (const Found& f : merged) {
            if (f.crossing && f.rank == kRankCrossing && !kept.empty() && kept.back().crossing &&
                kept.back().rank == kRankCrossing &&
                (c_.evaluate(f.t) - c_.evaluate(kept.back().t)).length() <= tol_.linear) {
                Found& k = kept.back();
                if (f.residual < k.residual) {
                    k.t = f.t;
                    k.residual = f.residual;
                    k.foot = f.foot;
                }
                k.critical = k.critical || f.critical;
                k.transversal = k.transversal || f.transversal;
                k.lying = k.lying || f.lying;
                continue;
            }
            kept.push_back(f);
        }
        // On a NURBS B each node is measured from its own nearest point where it has one, the
        // others from their nearest node's.
        if (nurbsB_ != nullptr) {
            for (const Found& f : kept) {
                if (f.hasFoot) feet_.emplace_back(f.t, f.foot);
            }
        }
        // Every foot is made sure of before it measures a node (trustedFoot): a stored one, from
        // the pair that finished the node, as a projected one, against its neighbours' feet.
        std::vector<Measured> measured(kept.size());
        for (std::size_t i = 0; i < kept.size(); ++i) {
            const Found& f = kept[i];
            if (nurbsB_ == nullptr) {
                measured[i] = separation(f.t, f.foot);
                continue;
            }
            const Vec3 p = c_.evaluate(f.t);
            const std::pair<double, double> hints = hintsFor(f.t);
            const double from = f.hasFoot ? f.foot : projectOnB(p, hints.first);
            std::pair<double, double> around = hints;
            if (i > 0 && i + 1 < kept.size() && kept[i - 1].hasFoot && kept[i + 1].hasFoot) {
                around = {kept[i - 1].foot, kept[i + 1].foot};
            }
            measured[i].foot = trustedFoot(p, from, around);
            measured[i].value = separationAt(f.t, measured[i].foot);
        }
        if (nurbsB_ != nullptr && kept.size() > 1) {
            // Never trust a far foot: a node's nearest point came from the first pair that
            // finished it, whose segment of B may be beside the curve rather than under it (a
            // node of a curve within half a tolerance of B read 0.7 apart). Each is projected
            // again from its neighbours' feet, forwards then back, and the nearest point of B
            // kept: within a run the neighbours' feet are a hair away. A closed turn's first and
            // last nodes are one point, each the other's neighbour's neighbour across the seam:
            // the sweeps start there with the node beyond it (a foot taken from the seam's other
            // side may lie beyond a corner of B).
            const auto nearer = [&](std::size_t i, double hint) {
                const Measured m = separation(kept[i].t, hint);
                if (apart(kept[i].t, m.foot) < apart(kept[i].t, measured[i].foot)) measured[i] = m;
            };
            const std::size_t n = kept.size();
            const bool wrapped = closedTurn() && n > 2;
            if (wrapped) nearer(0, measured[n - 2].foot);
            for (std::size_t i = 1; i < n; ++i) nearer(i, measured[i - 1].foot);
            if (wrapped) nearer(n - 1, measured[1].foot);
            for (std::size_t i = n; i-- > 1;) nearer(i - 1, measured[i].foot);
        }
        std::vector<Node> out;
        out.reserve(kept.size());
        std::vector<std::pair<double, double>> measuredFeet;
        for (std::size_t i = 0; i < kept.size(); ++i) {
            const Found& f = kept[i];
            Node n;
            n.t = f.t;
            n.value = measured[i].value;
            n.critical = f.critical;
            n.crossing = f.crossing;
            n.transversal = f.transversal;
            n.lying = f.lying;
            out.push_back(n);
            if (nurbsB_ != nullptr) measuredFeet.emplace_back(f.t, measured[i].foot);
        }
        if (nurbsB_ != nullptr) feet_ = std::move(measuredFeet);
        // Between two neighbours within the tolerance, a probe for the separation leaving it.
        std::vector<Node> probed;
        probed.reserve(out.size());
        for (std::size_t i = 0; i < out.size(); ++i) {
            if (i > 0 && std::abs(out[i - 1].value) <= tol_.linear &&
                std::abs(out[i].value) <= tol_.linear) {
                Node deep;
                if (probe(out[i - 1].t, out[i].t, deep)) probed.push_back(deep);
            }
            probed.push_back(out[i]);
        }
        return probed;
    }

    /// B's NURBS, where B is one (or an intersection curve's fit): its separation is projected
    /// from hints.
    const NurbsCurve* nurbsB_;
    /// A NURBS B's corners, in increasing parameter: its knots inside its domain of multiplicity
    /// its degree or more (where it may turn sharply), and a closed B's seam (its domain's start).
    std::vector<double> cornersB_;
    /// The model's resolution: the tolerance, or the operands' rounding where that is larger.
    double resolution_ = 0.0;
    std::vector<SegNode> segsA_;
    std::vector<SegNode> segsB_;
    std::vector<Found> found_;
    /// A NURBS B's measured nearest points of the nodes, in increasing t.
    std::vector<std::pair<double, double>> feet_;
};

}  // namespace

void intersectCurvesGeneral(const Curve3& a, Interval ra, const Curve3& b, Interval rb,
                            const math::ModelTolerance& tol, const CommonPlane& plane, bool swapped,
                            CurveCurveIntersection& out) {
    General general(a, ra, b, rb, tol, plane, out);
    general.setSwapped(swapped);
    general.run();
    general.finish();
}

}  // namespace hz::geo::intersect::detail
