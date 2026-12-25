// Any curve against any surface: the general path of curve/surface intersection (exact kernel,
// stage 4). It answers every pair the closed forms do not, and every pair under
// Options::closedForms = false, where it must agree with them.
//
// It decides, as the closed forms do, on the surface as far as it extends near the curve (a typed
// surface everywhere, a NURBS surface over its domain), and only then cuts what it found to the
// box: a point placed in it, an overlap cut at its edges.
//
// - Subdivide. A segment of the curve (Bounds.h, exact by toNurbs over its sub-range) and a patch
//   of the surface (exact over its sub-box) are split, the larger first (by their control-net
//   boxes), while they come within the tolerance of each other: their boxes, the segment's
//   inflated by it, overlap, and along the patch's normal axis the two nets' control points are
//   not apart by more than it (apartAlongNormal: a curve a few tolerances off a surface at a slant
//   is seen to be clear of it long before the boxes are). A pair is done when the segment's
//   tangent cone and the patch's normal cone show it meets at most once (atMostOneCrossing), when
//   the segment lies within the tolerance of the surface all along its samples (it is part of a
//   touching or an overlap, decided below), or when both are below the model's resolution.
//   Segments and patches are kept in two trees, each made once however many pairs it is in.
// - Solve. In a pair that meets at most once, Newton's method on (t, u, v) for C(t) = S(u, v)
//   from the pair's centre, held to the pair. A root it converges to inside the pair is the pair's
//   crossing, certified transversal; an iteration that ends held at the pair's edge within the
//   tolerance is a near miss of its neighbour's root, a sample only; one that does not settle
//   splits the pair again. Elsewhere, Newton's method on (t, u, v) for an extremum of the
//   separation: (u, v) the foot of C(t) on the surface and C'(t) square to the normal there,
//   taken only where it converges without being held.
// - Merge and classify. The crossings, the extrema, the samples of lying segments, the ends of the
//   pairs' segments and the ends of the range are the nodes, merged where they are one parameter;
//   between two neighbours within the tolerance a probe looks for the separation leaving the band
//   (a deep node between them). Classifier::classify then applies the touching rule: a run of
//   nodes within the tolerance is one crossing or one touching point (at its extremum), or an
//   overlap. A run's sides are read near the surface, just outside where it leaves the band.
// - Overlaps. Nodes all within the tolerance are an overlap of the whole range; a run whose
//   separation is flat is an overlap of the stretch about it, its ends found by bisection on the
//   distance. Each is cut to the box (and to a NURBS surface's edge) by the closed forms' code,
//   with its pcurve.
//
// The separation is the signed distance for a typed surface. For a NURBS surface it is the
// distance to a nearest point found by projecting from a nearby (u, v), signed by the normal
// there: each node's own (u, v) from the pair it was found in (a root's, an extremum's, or the
// nearest of a few points of its patch), and a place between nodes from its nearest node's. A
// search over the whole surface (NurbsSurface::locate) is not trusted for a sign: for a point a
// radius or more off a closed surface it can settle on the far side.

#include <algorithm>
#include <cmath>
#include <limits>
#include <memory>
#include <string>
#include <utility>
#include <vector>

#include "Bounds.h"
#include "ClosedCurve.h"
#include "CurveSurface.h"
#include "horizon/geometry/curves/AnalyticCurves.h"
#include "horizon/geometry/curves/IntersectionCurve.h"
#include "horizon/geometry/curves/NurbsCurve.h"
#include "horizon/geometry/intersect/Intersect.h"
#include "horizon/geometry/surfaces/AnalyticSurfaces.h"
#include "horizon/geometry/surfaces/NurbsSurface.h"
#include "horizon/geometry/surfaces/SignedDistance.h"

namespace hz::geo::intersect::detail {

namespace {

using math::Vec2;
using math::Vec3;

/// The most pairs of a segment and a patch the subdivision looks at, for a call of its own (a
/// surface's box edges share fewer: General.cpp). A curve that crosses a
/// surface n times takes some 20 to 80 n pairs (a degree-9 curve of 2000 control points zig-zagging
/// through a plane, 1995 times, takes 36 455 against a typed plane and 151 541 against a NURBS
/// plane patch); past this the subdivision stops, keeps what it found, and says so. It bounds the
/// work: about 2 s in a Debug build, a tenth of that optimised.
constexpr long kMaxPairs = 250000;
/// The most times a segment's range is halved, and a patch's box (in u and v together). Halving
/// a range 60 times takes it below the rounding of any parameter, and a box twice that in its two
/// directions: a pair that is still not done there is degenerate.
constexpr int kMaxSegmentDepth = 60;
constexpr int kMaxPatchDepth = 120;
/// How many more times a pair that meets at most once is split when Newton's method does not
/// settle in it. Its map C(t) - S(u, v) is one to one, so a crossing it holds is the only one, and
/// a pair a 2^-8th of the size in each of t, u and v (24 halvings) is well inside the basin of
/// Newton's method about it: one that has not settled by then holds none.
constexpr int kTransversalSplits = 24;
/// The model's resolution, below which pieces are not split, is at least this many units in the
/// last place of the operands' coordinates: a tolerance below their rounding is not a size.
constexpr double kResolutionRounding = 64.0 * std::numeric_limits<double>::epsilon();
/// The most Newton iterations from one start. From a pair's centre the iteration settles in a few
/// where the pair holds a crossing; one that has not settled by this is split again or given up.
constexpr int kNewtonIterations = 40;
/// A Newton step this small (relative to 1 + |x|, in each of t, u, v) is rounding: settled.
constexpr double kStepRounding = 4.0 * std::numeric_limits<double>::epsilon();
/// A root of C = S is one where Newton's method settled to this fraction of the tolerance: at a
/// simple root it converges quadratically to the rounding of the points, far below it.
constexpr double kRootResidual = 1e-6;
/// A parameter this close to the end of its pair's range (relative to 1 + its size) is at the
/// end: the rounding of a root found there.
constexpr double kInsideRounding = 1e-12;
/// Newton's method for an extremum has settled where its step moves the points by no more than
/// this fraction of the tolerance: the extremum is then known far inside it.
constexpr double kExtremumSettle = 1e-4;
/// An extremum's nearest point stands no farther from the curve than the surface's nearest point
/// by more than this fraction of the tolerance (and the rounding of the points): a critical point
/// of the distance that is farther is not the nearest point's (the far side of a tube, a saddle).
constexpr double kNearestAgreement = 1e-3;
/// A 3 x 3 system whose determinant is below this fraction of the product of its columns'
/// lengths is singular to rounding.
constexpr double kSingular = 1e-14;
/// Samples of the separation along a segment that show it lies within the tolerance of the
/// surface (its ends among them).
constexpr int kLyingSamples = 9;
/// A segment is taken to lie along the surface on its samples only where its tangents keep within
/// this of one direction (an eighth of a turn): a curve that turns more could leave the band
/// between them.
constexpr double kLyingCone = 0.7853981633974483;
/// The grid of points of a patch (along u and along v) the nearest of which a projection onto a
/// NURBS surface starts from.
constexpr int kFootGrid = 5;
/// A place where one parameter over its whole range moves the point by less than this part of what
/// the other does is beside a pole.
constexpr double kBesidePole = 1e-2;
/// There a projection stopped short where the point stands aside of it by more than this part of
/// the surface's size.
constexpr double kStoppedShort = 1e-10;
/// A projection takes a few steps; beside a needle's tip it creeps along for all it may. Every so
/// many of one's steps are counted as a pair of the subdivision's, and so many halvings of the
/// surface's parts in a search of the whole of it.
constexpr int kMostSteps = 100;
constexpr int kStepsAPair = 16;
constexpr long kHalvingsAPair = 2;
/// Once the subdivision is done the curve's runs are looked at with what it left of its ceiling,
/// and this many pairs' work at least. Past that a projection takes this many steps.
constexpr long kLeastForRuns = 5000;
constexpr int kStepsWhenSpent = 8;
/// The highest degree taken: a NURBS's work per evaluation grows as its degree squared, and past
/// this an input is hostile rather than a part's.
constexpr int kMaxDegree = 32;
/// How far past a NURBS's domain (relative to its width) a range or box may run: the rounding of
/// bounds computed from it.
constexpr double kDomainSlack = 1e-9;
/// A typed surface that runs on without end is searched as far as the curve comes near it: over
/// the parameters of its control net's box, widened by this many tolerances (a point of the
/// surface within the tolerance of the curve has its parameters within it of the curve's).
constexpr double kReachMargin = 2.0;

bool finite(const Vec3& v) {
    return std::isfinite(v.x) && std::isfinite(v.y) && std::isfinite(v.z);
}

/// x solving [a b c] x = r (a, b, c the columns), by Cramer's rule; false where the matrix is
/// singular to rounding or the solution is not finite.
bool solveColumns(const Vec3& a, const Vec3& b, const Vec3& c, const Vec3& r, Vec3& x) {
    const double det = a.dot(b.cross(c));
    const double scale = a.length() * b.length() * c.length();
    if (!std::isfinite(det) || !(std::abs(det) > kSingular * scale)) return false;
    x = {r.dot(b.cross(c)) / det, a.dot(r.cross(c)) / det, a.dot(b.cross(r)) / det};
    return finite(x);
}

double clampTo(double x, double lo, double hi) {
    return std::min(std::max(x, lo), hi);
}

/// Whether @p x lies farther outside @p r than r's own width.
bool far(double x, const Interval& r) {
    const double w = r.max - r.min;
    return x < r.min - w || x > r.max + w;
}

/// Whether @p x lies strictly inside @p r, clear of its ends by more than the rounding of a
/// parameter there.
bool inside(double x, const Interval& r) {
    const double margin = kInsideRounding * (1.0 + std::max(std::abs(r.min), std::abs(r.max)));
    return x > r.min + margin && x < r.max - margin;
}

bool settled(double step, double at) {
    return std::abs(step) <= kStepRounding * (1.0 + std::abs(at));
}

struct SegNode {
    Segment seg;
    int depth = 0;
    int child[2] = {-1, -1};
    /// Whether the segment lies within the tolerance along its samples: -1 not yet known.
    int lying = -1;
    bool ends = false;      ///< its ends are nodes
    bool samples = false;   ///< a lying segment's samples are nodes
    bool extremum = false;  ///< Newton's method has looked for an extremum near it
    /// A lying segment's samples' nearest points on a NURBS surface.
    std::vector<Vec2> feet;
};

struct PatchNode {
    Patch patch;
    int depth = 0;
    int child[2] = {-1, -1};
    bool alongV = false;      ///< it is split across v (its longer way), not u
    bool splittable = false;  ///< its box can be halved that way
};

/// Which t is kept where two nodes are one parameter: an end of the range, then a crossing, then
/// an extremum, then a sample.
constexpr int kRankSample = 0;
constexpr int kRankExtremum = 1;
constexpr int kRankCrossing = 2;
constexpr int kRankEnd = 3;

/// A node found by the subdivision, before it is measured.
struct Found {
    double t = 0.0;
    int rank = kRankSample;
    bool critical = false;
    bool crossing = false;
    bool transversal = false;
    bool lying = false;
    double residual = std::numeric_limits<double>::infinity();  ///< a crossing's |C - S|
    /// Where on a NURBS surface its separation is measured from (its own nearest point's (u, v)).
    bool hasFoot = false;
    Vec2 foot;
};

/// What Newton's method for C = S found in a pair.
enum class Root {
    Found,     ///< a root, converged inside the pair
    NearMiss,  ///< held at the pair's edge within the tolerance: a neighbour's root
    None
};

/// The separation at a place, with the nearest point it was measured to.
struct Measured {
    double value = 0.0;
    Vec2 foot;
};

class General : public Classifier {
public:
    General(const Curve3& c, Interval range, const Surface& s, const UvBox& box,
            const math::ModelTolerance& tol, CurveSurfaceIntersection& out, long& pairsLeft)
        : Classifier(c, range, s, box, tol, out),
          nurbs_(s.kind() == SurfaceKind::Nurbs ? dynamic_cast<const NurbsSurface*>(&s) : nullptr),
          pairsLeft_(pairsLeft) {}

    void run() {
        if (!validateRange() || !validateSurface() || !validateBox() || !validateOperands()) {
            return;
        }
        if (!(t1_ > t0_)) {
            // A single parameter: the point is on the surface or it is not.
            Node only;
            only.t = t0_;
            only.value = sd(t0_);
            classify({only}, true);
            return;
        }
        SegNode root;
        root.seg = segmentOf(c_, {t0_, t1_});
        if (!root.seg.net) {
            fail(std::string("the ") + curveName(c_.kind()) +
                 " has no NURBS form over its range, or it is not finite");
            return;
        }
        domain_ = searchDomain(root.seg.bounds);
        if (nappe_ && domain_.v.max <= domain_.v.min) return;  // nowhere near the one that counts
        PatchNode top = patchNode(patchOf(s_, domain_, tol_.linear), 0);
        if (!top.patch.net) {
            fail(std::string("the ") + surfaceName(s_.kind()) +
                 " has no NURBS form where the curve comes near it, or it is not finite");
            return;
        }
        // A piece whose box cannot be measured (coordinates near the largest double, or a
        // tolerance that widens the search past it) bounds nothing.
        if (!std::isfinite(root.seg.bounds.diagonal()) ||
            !std::isfinite(top.patch.bounds.diagonal())) {
            fail("the curve or the surface where it comes near is too large to measure");
            return;
        }
        const auto largest = [](const math::BoundingBox& b) {
            return std::max({std::abs(b.min().x), std::abs(b.min().y), std::abs(b.min().z),
                             std::abs(b.max().x), std::abs(b.max().y), std::abs(b.max().z)});
        };
        resolution_ = std::max(
            tol_.linear,
            kResolutionRounding * std::max(largest(root.seg.bounds), largest(top.patch.bounds)));
        segs_.push_back(std::move(root));
        patches_.push_back(std::move(top));
        subdivide();
        least_ = std::min(0L, pairsLeft_ - kLeastForRuns);
        classify(nodes(), true);
        if (pairsLeft_ < least_) {
            addProblem(out_.problem,
                       "the search for the surface's nearest points reached its ceiling; where the "
                       "curve runs beside the surface is roughly told");
        }
    }

private:
    // --- validation ------------------------------------------------------------------------

    bool validateOperands() {
        // A closed NURBS is checked as the NURBS it wraps (its type is cast by its kind below),
        // its range within its domain.
        const Curve3& curve = unwrapped(c_);
        switch (curve.kind()) {
            case CurveKind::Line: {
                const auto& line = static_cast<const LineCurve&>(curve);
                if (!finite(line.origin()) || !finite(line.direction()) ||
                    !std::isfinite(line.scale()) || line.scale() == 0.0) {
                    return fail("the line is not finite or has no scale");
                }
                break;
            }
            case CurveKind::Circle: {
                const auto& circle = static_cast<const CircleCurve&>(curve);
                if (!(circle.radius() > 0.0) || !std::isfinite(circle.radius())) {
                    return fail("the circle is not finite or has no radius");
                }
                break;
            }
            case CurveKind::Ellipse: {
                const auto& ellipse = static_cast<const EllipseCurve&>(curve);
                if (!(ellipse.majorRadius() > 0.0) || !(ellipse.minorRadius() > 0.0) ||
                    !std::isfinite(ellipse.majorRadius()) ||
                    !std::isfinite(ellipse.minorRadius())) {
                    return fail("the ellipse is not finite or has no radius");
                }
                break;
            }
            case CurveKind::Nurbs:
            case CurveKind::Intersection: {
                const NurbsCurve* fit =
                    curve.kind() == CurveKind::Nurbs
                        ? dynamic_cast<const NurbsCurve*>(&curve)
                        : static_cast<const IntersectionCurve&>(curve).fit().get();
                if (fit == nullptr) return fail("the curve's kind names a type it is not");
                if (fit->degree() > kMaxDegree) {
                    return fail("the curve's degree " + std::to_string(fit->degree()) +
                                " is past the general path's ceiling of " +
                                std::to_string(kMaxDegree));
                }
                break;
            }
        }
        if (!curve.periodic()) {
            const Interval natural = curve.range();
            const double slack = std::isfinite(natural.max - natural.min)
                                     ? kDomainSlack * (natural.max - natural.min)
                                     : 0.0;
            if (t0_ < natural.min - slack || t1_ > natural.max + slack) {
                return fail("the range runs past the curve's domain");
            }
        }
        if (s_.kind() == SurfaceKind::Nurbs) {
            if (nurbs_ == nullptr) return fail("the surface's kind names a type it is not");
            if (nurbs_->degreeU() > kMaxDegree || nurbs_->degreeV() > kMaxDegree) {
                return fail("the surface's degree is past the general path's ceiling of " +
                            std::to_string(kMaxDegree));
            }
            const auto inside = [](const Interval& b, const Interval& d, bool closed) {
                if (closed) return true;  // a box may run past the seam of a closed direction
                const double slack = kDomainSlack * (d.max - d.min);
                return b.min >= d.min - slack && b.max <= d.max + slack;
            };
            if (!inside(box_.u, s_.uRange(), s_.periodicU()) ||
                !inside(box_.v, s_.vRange(), s_.periodicV())) {
                return fail("the box runs past the surface's domain");
            }
        }
        return true;
    }

    /// Where the surface is searched: as far as it extends near the curve, whatever the box (what
    /// is found is cut to the box afterwards). A periodic direction's whole period, a NURBS
    /// surface's domain and a sphere's latitudes as they are; a plane's u and v, and a cylinder's
    /// or cone's height, as far as the curve's control net reaches (each an affine function of the
    /// point, so the net's box's corners bound it), widened by the tolerance, and of a cone no
    /// farther than the apex where one nappe counts.
    UvBox searchDomain(const math::BoundingBox& curveBox) const {
        UvBox d{s_.uRange(), s_.vRange()};
        const double reachTol = kReachMargin * tol_.linear;
        // The range of the affine function (p - origin) . gradient over the box's corners,
        // widened.
        const auto reach = [&](const Vec3& origin, const Vec3& gradient) {
            double lo = std::numeric_limits<double>::infinity();
            double hi = -lo;
            for (unsigned k = 0; k < 8U; ++k) {
                const Vec3 corner{(k & 1U) != 0U ? curveBox.max().x : curveBox.min().x,
                                  (k & 2U) != 0U ? curveBox.max().y : curveBox.min().y,
                                  (k & 4U) != 0U ? curveBox.max().z : curveBox.min().z};
                const double x = (corner - origin).dot(gradient);
                lo = std::min(lo, x);
                hi = std::max(hi, x);
            }
            const double widen = reachTol * gradient.length() + 1e-9 * (1.0 + hi - lo);
            return Interval{lo - widen, hi + widen};
        };
        switch (s_.kind()) {
            case SurfaceKind::Plane: {
                const auto& plane = static_cast<const Plane&>(s_);
                const Frame& f = plane.frame();
                d.u = reach(f.origin, f.x * (1.0 / plane.scale()));
                d.v = reach(f.origin, f.y * (1.0 / plane.scale()));
                break;
            }
            case SurfaceKind::Cylinder: {
                const auto& cyl = static_cast<const Cylinder&>(s_);
                d.v = reach(cyl.frame().origin, cyl.frame().z * (1.0 / cyl.axialScale()));
                break;
            }
            case SurfaceKind::Cone: {
                const auto& cone = static_cast<const Cone&>(s_);
                d.v = reach(cone.frame().origin, cone.frame().z * (1.0 / cone.axialScale()));
                if (nappe_) d.v = nappe_->within(d.v);
                break;
            }
            case SurfaceKind::Sphere:
            case SurfaceKind::Torus:
            case SurfaceKind::Nurbs:
                break;
        }
        return d;
    }

    // --- the separation --------------------------------------------------------------------

    /// The signed distance of @p p from a typed surface, or from the one nappe of a cone that
    /// counts; NaN where it has none.
    double typedDistance(const Vec3& p) const {
        if (nappe_) return nappe_->distance(p);
        const auto d = signedDistance(s_, p);
        return d ? *d : std::numeric_limits<double>::quiet_NaN();
    }

    /// The separation of the curve's point at @p t, a NURBS surface's measured from @p hint.
    Measured separation(double t, const Vec2& hint) const {
        Measured m;
        const Vec3 p = c_.evaluate(t);
        if (!finite(p)) {
            m.value = std::numeric_limits<double>::quiet_NaN();
            return m;
        }
        if (nurbs_ == nullptr) {
            m.value = typedDistance(p);
            return m;
        }
        m.foot = projected(p, hint);
        if (!std::isfinite(m.foot.x) || !std::isfinite(m.foot.y)) {
            m.value = std::numeric_limits<double>::quiet_NaN();
            return m;
        }
        const SurfaceDerivatives at = s_.derivatives(m.foot.x, m.foot.y);
        const Vec3 off = p - at.point;
        const double distance = off.length();
        const Vec3 n = at.du.cross(at.dv);
        m.value = n.length() > 0.0 && off.dot(n) < 0.0 ? -distance : distance;
        return m;
    }

    /// The (u, v) to measure a NURBS surface's separation at @p t from: its nearest node's. A t
    /// past a closed turn's end (a run across its seam) is the point a period round.
    Vec2 hintFor(double t) const {
        if (closedTurn()) {
            if (t < t0_) t += period();
            if (t > t1_) t -= period();
        }
        if (feet_.empty()) {
            const auto uv = nurbs_->locate(c_.evaluate(t));
            return {uv.first, uv.second};
        }
        const auto after = std::lower_bound(
            feet_.begin(), feet_.end(), t,
            [](const std::pair<double, Vec2>& f, double x) { return f.first < x; });
        if (after == feet_.end()) return feet_.back().second;
        if (after == feet_.begin()) return after->second;
        const auto before = after - 1;
        return t - before->first <= after->first - t ? before->second : after->second;
    }

    /// The (u, v) of the patch's nearest point of a few to @p p, projected onto the surface.
    Vec2 footNear(const Vec3& p, const UvBox& box) const {
        double best = std::numeric_limits<double>::infinity();
        Vec2 start{0.5 * (box.u.min + box.u.max), 0.5 * (box.v.min + box.v.max)};
        for (int i = 0; i < kFootGrid; ++i) {
            for (int j = 0; j < kFootGrid; ++j) {
                const double u = box.u.min + (box.u.max - box.u.min) * (i + 0.5) / kFootGrid;
                const double v = box.v.min + (box.v.max - box.v.min) * (j + 0.5) / kFootGrid;
                const double d = (s_.evaluate(u, v) - p).lengthSquared();
                if (d < best) {
                    best = d;
                    start = {u, v};
                }
            }
        }
        return projected(p, start);
    }

    /// The (u, v) of the NURBS's point nearest @p p, searched for from @p near.
    Vec2 projected(const Vec3& p, const Vec2& near) const {
        const bool spent = pairsLeft_ < least_;
        int steps = spent ? kStepsWhenSpent : kMostSteps;
        const auto uv = nurbs_->project(p, near.x, near.y, nullptr, &steps);
        pairsLeft_ -= steps / kStepsAPair;
        const Vec2 found{uv.first, uv.second};
        if (!std::isfinite(found.x) || !std::isfinite(found.y)) return found;
        const SurfaceDerivatives d = s_.derivatives(found.x, found.y);
        const double alongU = d.du.length() * (s_.uRange().max - s_.uRange().min);
        const double alongV = d.dv.length() * (s_.vRange().max - s_.vRange().min);
        if (spent || std::min(alongU, alongV) > kBesidePole * std::max(alongU, alongV)) {
            return found;
        }
        // Beside a pole the search cannot turn, and may have stopped short: from everywhere, then,
        // unless what is left is square to the surface.
        const Vec3 left = p - d.point;
        const Vec3 n = d.du.cross(d.dv);
        const double most = kStoppedShort * std::max(alongU, alongV);
        if (left.length() <= most ||
            (n.length() > 0.0 && (left - n * (left.dot(n) / n.dot(n))).length() <= most)) {
            return found;
        }
        int halvings = NurbsSurface::kMostHalvings;
        const auto best = nurbs_->locate(p, uv, &halvings);
        pairsLeft_ -= 1 + halvings / kHalvingsAPair;
        const Vec2 anywhere{best.first, best.second};
        if (!std::isfinite(anywhere.x) || !std::isfinite(anywhere.y)) return found;
        const double off = (s_.evaluate(anywhere.x, anywhere.y) - p).length();
        return off < (d.point - p).length() ? anywhere : found;
    }

    double sd(double t) const override {
        if (nurbs_ == nullptr) return separation(t, {}).value;
        return separation(t, hintFor(t)).value;
    }

    /// Counts the work of its searches; past the ceiling an overlap is not looked at.
    void overlap(double a, double b, double tolerance) override {
        if (pairsLeft_ < least_) return;
        const long before = placer_.halvings();
        Classifier::overlap(a, b, tolerance);
        pairsLeft_ -= (placer_.halvings() - before) / kHalvingsAPair;
    }

    Vec2 footOf(double t) const override {
        if (nurbs_ == nullptr) return Classifier::footOf(t);
        return separation(t, hintFor(t)).foot;
    }

    bool pastEdge(double t) const override {
        if (nurbs_ == nullptr) return false;
        const Measured m = separation(t, hintFor(t));
        return std::abs(m.value) > tol_.linear && placer_.besideEdge(c_.evaluate(t), m.foot);
    }

    // --- subdivision -----------------------------------------------------------------------

    bool near(const Segment& seg, const Patch& patch) const {
        const Vec3 grow{tol_.linear, tol_.linear, tol_.linear};
        const math::BoundingBox inflated(seg.bounds.min() - grow, seg.bounds.max() + grow);
        return inflated.intersects(patch.bounds) && !apartAlongNormal(seg, patch, tol_.linear);
    }

    static bool splittable(const Interval& r, int depth, int ceiling) {
        const double mid = 0.5 * (r.min + r.max);
        return depth < ceiling && mid > r.min && mid < r.max;
    }

    int segChild(int i, int k) {
        if (segs_[i].child[0] < 0) {
            std::pair<Segment, Segment> two = halves(segs_[i].seg);
            SegNode a;
            SegNode b;
            a.seg = std::move(two.first);
            b.seg = std::move(two.second);
            a.depth = b.depth = segs_[i].depth + 1;
            segs_.push_back(std::move(a));
            segs_[i].child[0] = static_cast<int>(segs_.size()) - 1;
            segs_.push_back(std::move(b));
            segs_[i].child[1] = static_cast<int>(segs_.size()) - 1;
        }
        return segs_[i].child[k];
    }

    /// A patch node, with the direction it is split across: its longer, by the length of its
    /// control polygon.
    static PatchNode patchNode(Patch patch, int depth) {
        PatchNode n;
        n.patch = std::move(patch);
        n.depth = depth;
        if (n.patch.net) {
            n.alongV = polygonLength(*n.patch.net, true) > polygonLength(*n.patch.net, false);
            n.splittable =
                splittable(n.alongV ? n.patch.box.v : n.patch.box.u, depth, kMaxPatchDepth);
        }
        return n;
    }

    int patchChild(int i, int k) {
        if (patches_[i].child[0] < 0) {
            const Patch& p = patches_[i].patch;
            const bool alongV = patches_[i].alongV;
            const Interval& r = alongV ? p.box.v : p.box.u;
            const double at = alongV ? splitPoint(r, p.net->knotsV(), p.net->degreeV())
                                     : splitPoint(r, p.net->knotsU(), p.net->degreeU());
            std::pair<Patch, Patch> cut = halves(p, alongV, at);
            PatchNode a = patchNode(std::move(cut.first), patches_[i].depth + 1);
            PatchNode b = patchNode(std::move(cut.second), patches_[i].depth + 1);
            patches_.push_back(std::move(a));
            patches_[i].child[0] = static_cast<int>(patches_.size()) - 1;
            patches_.push_back(std::move(b));
            patches_[i].child[1] = static_cast<int>(patches_.size()) - 1;
        }
        return patches_[i].child[k];
    }

    /// A pair of a segment and a patch, and how many times it has been split since it was first
    /// found to meet at most once.
    struct Task {
        int seg = 0;
        int patch = 0;
        int sinceTransversal = 0;
    };

    void subdivide() {
        std::vector<Task> stack{Task{}};
        const long most = std::max(0L, pairsLeft_);
        bool brokenPiece = false;
        bool tooDeep = false;
        while (!stack.empty()) {
            const Task task = stack.back();
            stack.pop_back();
            if (--pairsLeft_ < 0) {
                addProblem(out_.problem,
                           "the subdivision reached its ceiling of " + std::to_string(most) +
                               " pairs at t = " + std::to_string(segs_[task.seg].seg.range.min) +
                               "; what it found before is kept, the rest of the curve is not "
                               "searched");
                break;
            }
            const int si = task.seg;
            const int pi = task.patch;
            if (!segs_[si].seg.net || !patches_[pi].patch.net) {
                if (!brokenPiece) {
                    addProblem(
                        out_.problem,
                        "a piece of the curve near t = " + std::to_string(segs_[si].seg.range.min) +
                            " or of the surface could not be made exact; it is not searched");
                }
                brokenPiece = true;
                continue;
            }
            if (!near(segs_[si].seg, patches_[pi].patch)) continue;

            int since = 0;
            if (atMostOneCrossing(segs_[si].seg, patches_[pi].patch)) {
                // No tangent square to a normal: no extremum of the separation here either.
                const Root found = solveCrossing(si, pi, true);
                record(si, pi, false);
                if (found != Root::None) continue;
                // Newton's method did not settle in a pair that holds one crossing at most. Where
                // the segment lies within the tolerance all along (beside a crossing at a grazing
                // angle, the curve stays in the band for tol / angle), the touching rule decides
                // its stretch from its samples; else look closer, unless it has looked closer
                // enough.
                if (lying(si, pi)) {
                    record(si, pi, true);
                    continue;
                }
                if (task.sinceTransversal >= kTransversalSplits) continue;
                since = task.sinceTransversal + 1;
            } else if (lying(si, pi)) {
                record(si, pi, true);
                continue;
            }
            const Segment& seg = segs_[si].seg;
            const Patch& patch = patches_[pi].patch;
            const double segSize = seg.bounds.diagonal();
            const double patchSize = patch.bounds.diagonal();
            // A piece below the model's resolution is not split again; the other one is, until
            // both are.
            const bool canSeg =
                segSize > resolution_ && splittable(seg.range, segs_[si].depth, kMaxSegmentDepth);
            const bool canPatch = patchSize > resolution_ && patches_[pi].splittable;
            const bool resolved = segSize <= resolution_ && patchSize <= resolution_;
            if (!canSeg && !canPatch) {
                // Below the model's resolution: whatever meets here is found from here.
                if (!resolved && !tooDeep &&
                    (segs_[si].depth >= kMaxSegmentDepth || patches_[pi].depth >= kMaxPatchDepth)) {
                    addProblem(out_.problem, "the subdivision reached its depth ceiling near t = " +
                                                 std::to_string(seg.range.min));
                    tooDeep = true;
                }
                solveCrossing(si, pi, false);
                record(si, pi, true);
                continue;
            }
            if (canSeg && (segSize >= patchSize || !canPatch)) {
                const int b = segChild(si, 1);
                const int a = segChild(si, 0);
                stack.push_back({b, pi, since});
                stack.push_back({a, pi, since});
            } else {
                const int b = patchChild(pi, 1);
                const int a = patchChild(pi, 0);
                stack.push_back({si, b, since});
                stack.push_back({si, a, since});
            }
        }
    }

    /// Whether the segment lies within the tolerance of the surface along its samples (measured,
    /// on a NURBS surface, from the patch it is paired with, each from the one before).
    bool lying(int si, int pi) {
        if (segs_[si].lying >= 0) return segs_[si].lying == 1;
        const Segment& seg = segs_[si].seg;
        std::vector<Vec2> feet;
        bool all = seg.halfAngle < kLyingCone;
        Vec2 hint;
        for (int k = 0; all && k < kLyingSamples; ++k) {
            const double t =
                seg.range.min + (seg.range.max - seg.range.min) * k / (kLyingSamples - 1);
            if (nurbs_ != nullptr && k == 0)
                hint = footNear(c_.evaluate(t), patches_[pi].patch.box);
            const Measured m = separation(t, hint);
            hint = m.foot;
            feet.push_back(m.foot);
            all = std::abs(m.value) <= tol_.linear;
        }
        segs_[si].lying = all ? 1 : 0;
        if (all) segs_[si].feet = std::move(feet);
        return all;
    }

    /// A finished segment's nodes: its ends, a lying segment's samples, and (with @p extremum,
    /// for a pair where a tangent may be square to a normal) the extremum of the separation near
    /// it. Each once, however many pairs the segment finishes in; on a NURBS surface each measured
    /// from the patch @p pi.
    void record(int si, int pi, bool extremum) {
        const Interval r = segs_[si].seg.range;
        if (!segs_[si].ends) {
            segs_[si].ends = true;
            for (const double t : {r.min, r.max}) {
                Found f;
                f.t = t;
                if (nurbs_ != nullptr) {
                    f.hasFoot = true;
                    f.foot = footNear(c_.evaluate(t), patches_[pi].patch.box);
                }
                found_.push_back(f);
            }
        }
        if (segs_[si].lying == 1 && !segs_[si].samples) {
            segs_[si].samples = true;
            for (int k = 0; k < kLyingSamples; ++k) {
                Found f;
                f.t = r.min + (r.max - r.min) * k / (kLyingSamples - 1);
                f.lying = true;
                if (nurbs_ != nullptr && k < static_cast<int>(segs_[si].feet.size())) {
                    f.hasFoot = true;
                    f.foot = segs_[si].feet[static_cast<std::size_t>(k)];
                }
                found_.push_back(f);
            }
        }
        if (extremum && !segs_[si].extremum) {
            segs_[si].extremum = true;
            solveExtremum(si, pi);
        }
    }

    // --- Newton ----------------------------------------------------------------------------

    /// Newton's method for C(t) = S(u, v) from the pair's centre, held to the pair. A root it
    /// converges to without being held is a crossing node (@p transversal: the pair's cones show
    /// it is the pair's only one); an iteration held at the pair's edge within the tolerance is a
    /// sample (a near miss of a root beyond the edge).
    Root solveCrossing(int si, int pi, bool transversal) {
        const Interval tr = segs_[si].seg.range;
        const UvBox box = patches_[pi].patch.box;
        double t = 0.5 * (tr.min + tr.max);
        double u = 0.5 * (box.u.min + box.u.max);
        double v = 0.5 * (box.v.min + box.v.max);
        double bestT = t;
        Vec2 bestUv{u, v};
        double best = std::numeric_limits<double>::infinity();
        bool converged = false;
        for (int k = 0; k < kNewtonIterations; ++k) {
            const CurveDerivatives cd = c_.derivatives(t);
            const SurfaceDerivatives at = s_.derivatives(u, v);
            const Vec3 f = cd.point - at.point;
            const double residual = f.length();
            if (!std::isfinite(residual)) break;
            if (residual < best) {
                best = residual;
                bestT = t;
                bestUv = {u, v};
            }
            if (residual == 0.0) {
                converged = true;
                break;
            }
            Vec3 step;
            if (!solveColumns(cd.d1, at.du * -1.0, at.dv * -1.0, f * -1.0, step)) break;
            // A step that leaves the pair by more than its own size heads for a crossing elsewhere
            // (or for none): this pair's, if it has one, is found from closer.
            if (far(t + step.x, tr) || far(u + step.y, box.u) || far(v + step.z, box.v)) break;
            const double nt = clampTo(t + step.x, tr.min, tr.max);
            const double nu = clampTo(u + step.y, box.u.min, box.u.max);
            const double nv = clampTo(v + step.z, box.v.min, box.v.max);
            const bool held = nt != t + step.x || nu != u + step.y || nv != v + step.z;
            const bool done = settled(nt - t, t) && settled(nu - u, u) && settled(nv - v, v);
            t = nt;
            u = nu;
            v = nv;
            if (done) {
                converged = !held;
                break;
            }
        }
        if (!(best <= tol_.linear)) return Root::None;
        Found f;
        f.t = bestT;
        f.hasFoot = true;
        f.foot = bestUv;
        if (converged && best <= kRootResidual * tol_.linear) {
            f.rank = kRankCrossing;
            f.crossing = true;
            // The cones prove the curve passes through only inside the pair: a root at the end of
            // the segment or the edge of the patch may be at a corner of the curve (a knot where
            // it is only continuous) or a crease of the surface, which the pair's cones see from
            // one side only, and where the curve may touch and not pass through.
            f.transversal = transversal && inside(bestT, tr) && inside(bestUv.x, box.u) &&
                            inside(bestUv.y, box.v);
            f.residual = best;
            found_.push_back(f);
            return Root::Found;
        }
        found_.push_back(f);  // near the surface here: a sample
        return Root::NearMiss;
    }

    /// Newton's method for an extremum of the separation near the segment: (u, v) the foot of
    /// C(t), (C - S) . du = (C - S) . dv = 0, and C'(t) square to the normal, C' . (du x dv) = 0.
    /// From the segment's middle and its point's foot on the patch @p pi; taken only where it
    /// converges without being held to the segment's neighbourhood or a NURBS surface's domain.
    void solveExtremum(int si, int pi) {
        const Interval r = segs_[si].seg.range;
        const double w = r.max - r.min;
        const double lo = std::max(t0_, r.min - w);
        const double hi = std::min(t1_, r.max + w);
        double t = 0.5 * (r.min + r.max);
        const Vec2 foot = nurbs_ != nullptr ? footNear(c_.evaluate(t), patches_[pi].patch.box)
                                            : s_.invert(c_.evaluate(t));
        double u = foot.x;
        double v = foot.y;
        if (!std::isfinite(u) || !std::isfinite(v)) return;
        const Interval ur = s_.uRange();
        const Interval vr = s_.vRange();
        bool done = false;
        bool held = false;
        for (int k = 0; k < kNewtonIterations && !done; ++k) {
            const CurveDerivatives cd = c_.derivatives(t);
            const SurfaceDerivatives at = s_.derivatives(u, v);
            const Vec3 d = cd.point - at.point;
            const Vec3 n = at.du.cross(at.dv);
            const Vec3 g{d.dot(at.du), d.dot(at.dv), cd.d1.dot(n)};
            if (!finite(g)) return;
            // The columns of the Jacobian: the partial derivatives of g by t, u and v.
            const Vec3 byT{cd.d1.dot(at.du), cd.d1.dot(at.dv), cd.d2.dot(n)};
            const Vec3 byU{-at.du.dot(at.du) + d.dot(at.duu), -at.du.dot(at.dv) + d.dot(at.duv),
                           cd.d1.dot(at.duu.cross(at.dv) + at.du.cross(at.duv))};
            const Vec3 byV{-at.dv.dot(at.du) + d.dot(at.duv), -at.dv.dot(at.dv) + d.dot(at.dvv),
                           cd.d1.dot(at.duv.cross(at.dv) + at.du.cross(at.dvv))};
            Vec3 step;
            if (!solveColumns(byT, byU, byV, g * -1.0, step)) return;
            const double nt = clampTo(t + step.x, lo, hi);
            double nu = u + step.y;
            double nv = v + step.z;
            // A NURBS surface is evaluated held to its domain where it does not close: so is the
            // search.
            if (nurbs_ != nullptr && !s_.periodicU()) nu = clampTo(nu, ur.min, ur.max);
            if (nurbs_ != nullptr && !s_.periodicV()) nv = clampTo(nv, vr.min, vr.max);
            if (!std::isfinite(nu) || !std::isfinite(nv)) return;
            held = nt != t + step.x || nu != u + step.y || nv != v + step.z;
            // Settled where the step is rounding, or where it moves the curve's point and the
            // foot by no more than a small part of the tolerance: near a flat extremum (the
            // separation's second derivative small) the system is ill-conditioned and its steps
            // stall at the rounding it amplifies, well short of the rounding of the parameters.
            const double moved = std::abs(nt - t) * cd.d1.length() +
                                 std::abs(nu - u) * at.du.length() +
                                 std::abs(nv - v) * at.dv.length();
            done = (settled(nt - t, t) && settled(nu - u, u) && settled(nv - v, v)) ||
                   moved <= kExtremumSettle * tol_.linear;
            t = nt;
            u = nu;
            v = nv;
        }
        if (!done || held) return;  // not an extremum: one held at a bound is that bound
        // An extremum of the separation is where the curve's nearest point of the surface is the
        // foot: Newton's method may have settled on a critical point of the distance to another
        // part of the surface (the far side of a tube, a saddle). Its foot must be no farther from
        // the curve than the surface's nearest point. Where on the surface it lies is not asked:
        // a pair's patch need not hold its segment's nearest point (the subdivision pairs a
        // segment with every patch it comes near), and an extremum whose foot lies a few patches'
        // widths beside its pair's is as much the extremum (dropping one lost a touching in a run
        // the range ends in, which was then met at the range's end).
        Vec2 settledAt{u, v};
        roundToPatch(settledAt, patches_[pi].patch.box);
        const Vec3 p = c_.evaluate(t);
        const double distance = (p - s_.evaluate(settledAt.x, settledAt.y)).length();
        double nearest = 0.0;
        if (nurbs_ == nullptr) {
            nearest = std::abs(typedDistance(p));
            if (!std::isfinite(nearest)) return;
        } else {
            const Vec2 other = footNear(p, patches_[pi].patch.box);
            nearest = (p - s_.evaluate(other.x, other.y)).length();
        }
        const double rounding =
            kResolutionRounding * (1.0 + std::max({std::abs(p.x), std::abs(p.y), std::abs(p.z)}));
        if (!(distance <= nearest + kNearestAgreement * tol_.linear + rounding)) return;
        Found f;
        f.t = t;
        f.rank = kRankExtremum;
        f.critical = true;
        f.hasFoot = true;
        f.foot = settledAt;
        found_.push_back(f);
    }

    /// The surface parameters @p uv taken round a periodic direction to the period about the
    /// patch's box: the foot where the patch would put it.
    void roundToPatch(Vec2& uv, const UvBox& box) const {
        const auto bring = [](double& x, const Interval& b, bool periodic, double period) {
            const double centre = 0.5 * (b.min + b.max);
            if (periodic && period > 0.0) x += period * std::round((centre - x) / period);
        };
        bring(uv.x, box.u, s_.periodicU(), s_.uRange().max - s_.uRange().min);
        bring(uv.y, box.v, s_.periodicV(), s_.vRange().max - s_.vRange().min);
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
            if (f.t >= t0_ && f.t <= t1_) all.push_back(f);  // at an end, it merges with it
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

        // On a NURBS surface each node is measured from its own nearest point where it has one,
        // the others from their nearest node's.
        if (nurbs_ != nullptr) {
            for (const Found& f : kept) {
                if (f.hasFoot) feet_.emplace_back(f.t, f.foot);
            }
        }
        std::vector<Node> out;
        out.reserve(kept.size());
        std::vector<std::pair<double, Vec2>> measuredFeet;
        for (const Found& f : kept) {
            Node n;
            n.t = f.t;
            const Measured m = nurbs_ == nullptr
                                   ? separation(f.t, {})
                                   : separation(f.t, f.hasFoot ? f.foot : hintFor(f.t));
            n.value = m.value;
            n.critical = f.critical;
            n.crossing = f.crossing;
            n.transversal = f.transversal;
            n.lying = f.lying;
            out.push_back(n);
            if (nurbs_ != nullptr) measuredFeet.emplace_back(f.t, m.foot);
        }
        if (nurbs_ != nullptr) feet_ = std::move(measuredFeet);
        // Between two neighbours within the tolerance, a probe for the separation leaving it (a
        // place past it by no more than its rounding is in the band only at a run's edge: see
        // inBand).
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

    const NurbsSurface* nurbs_;
    /// How many more pairs the subdivision may look at; the caller's. A long projection counts too.
    long& pairsLeft_;
    /// Below this many pairs left, its work is cut short.
    long least_ = 0;
    /// Where the surface is searched: as far as it extends near the curve (searchDomain).
    UvBox domain_;
    /// The model's resolution: the tolerance, or the operands' rounding where that is larger.
    double resolution_ = 0.0;
    std::vector<SegNode> segs_;
    std::vector<PatchNode> patches_;
    std::vector<Found> found_;
    /// A NURBS surface's measured nearest points of the nodes, in increasing t.
    std::vector<std::pair<double, Vec2>> feet_;
};

}  // namespace

void intersectGeneral(const Curve3& c, Interval range, const Surface& s, const UvBox& box,
                      const math::ModelTolerance& tol, CurveSurfaceIntersection& out,
                      long* pairsLeft) {
    long own = kMaxPairs;
    General(c, range, s, box, tol, out, pairsLeft != nullptr ? *pairsLeft : own).run();
}

}  // namespace hz::geo::intersect::detail
