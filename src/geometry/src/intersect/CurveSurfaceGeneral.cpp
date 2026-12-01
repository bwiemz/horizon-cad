// Any curve against any surface: the general path of curve/surface intersection (exact kernel,
// stage 4). It answers every pair the closed forms do not, and every pair under
// Options::closedForms = false, where it must agree with them.
//
// - Subdivide. A segment of the curve (Bounds.h, exact by toNurbs over its sub-range) and a patch
//   of the surface (exact over its sub-box) are split, the larger first (by their control-net
//   boxes), while their boxes, the segment's inflated by the tolerance, overlap. A pair is done
//   when the segment's tangent cone and the patch's normal cone show it meets at most once
//   (atMostOneCrossing), when the segment lies within the tolerance of the surface all along its
//   samples (it is part of a touching or an overlap, decided below), or when both are below the
//   model's resolution. Segments and patches are kept in two trees, each made once however many
//   pairs it is in.
// - Solve. In a pair that meets at most once, Newton's method on (t, u, v) for C(t) = S(u, v)
//   from the pair's centre, held to the pair; where it does not settle, the pair is split again.
//   Elsewhere, Newton's method on (t, u, v) for an extremum of the separation: (u, v) the foot of
//   C(t) on the surface and C'(t) square to the normal there.
// - Merge and classify. The crossings, the extrema, the samples of lying segments, the ends of the
//   pairs' segments and the ends of the range are the nodes, merged where they are one parameter;
//   between two neighbours within the tolerance a probe looks for the separation leaving the band
//   (a deep node between them). Classifier::classify, the closed forms' own code, then applies the
//   touching rule: a run of nodes within the tolerance is one crossing or one touching point (at
//   its extremum), or an overlap.
// - Overlaps. Nodes all within the tolerance are an overlap of the whole range; a run whose
//   separation is flat is an overlap of the stretch about it, its ends found by bisection on the
//   distance. Each is cut to the box by the closed forms' code, with its pcurve.
//
// The separation is the signed distance for a typed surface; for a NURBS surface, the distance to
// its nearest point (NurbsSurface::locate), signed by the normal there. Where the nearest point is
// beside the box (outside it, past the margin), the curve is not near the face there: the
// separation is taken as at least twice the tolerance, keeping its sign, so that the touching rule
// is decided over the box alone, and a sign change outside it (a crossing beside the box) is no
// point of it.

#include <algorithm>
#include <cmath>
#include <limits>
#include <memory>
#include <string>
#include <utility>
#include <vector>

#include "Bounds.h"
#include "CurveSurface.h"
#include "horizon/geometry/curves/AnalyticCurves.h"
#include "horizon/geometry/curves/IntersectionCurve.h"
#include "horizon/geometry/curves/NurbsCurve.h"
#include "horizon/geometry/intersect/Intersect.h"
#include "horizon/geometry/surfaces/NurbsSurface.h"
#include "horizon/geometry/surfaces/SignedDistance.h"

namespace hz::geo::intersect::detail {

namespace {

using math::Vec2;
using math::Vec3;

/// The most pairs of a segment and a patch the subdivision looks at. A curve that crosses a
/// surface n times takes some 75 n pairs (a degree-9 curve of 2000 control points zig-zagging
/// through a plane, 1995 times, takes 151 541); past this the subdivision stops, keeps what it
/// found, and says so. It bounds the work: about 0.6 s in a Debug build, a tenth of that
/// optimised.
constexpr long kMaxPairs = 250000;
/// The most times a segment's range is halved, and a patch's box (in u and v together). Halving
/// a range 60 times takes it below the rounding of any parameter, and a box twice that in its two
/// directions: a pair that is still not done there is degenerate.
constexpr int kMaxSegmentDepth = 60;
constexpr int kMaxPatchDepth = 120;
/// How many more times a pair that meets at most once is split when Newton's method does not
/// settle in it. Its map C(t) - S(u, v) is one to one, so a crossing it holds is the only one, and
/// a pair a 2^-8th of the size in each of t, u and v (24 halvings) is well inside the basin of
/// Newton's method about it: one that has not settled by then holds none. Without this a pair
/// whose distance is the tolerance itself to rounding (the curve entering the band at a slant)
/// would be split to the model's resolution in t and in (u, v), for nothing.
constexpr int kTransversalSplits = 24;
/// The model's resolution, below which pieces are not split, is at least this many units in the
/// last place of the operands' coordinates: a tolerance below their rounding is not a size.
constexpr double kResolutionRounding = 64.0 * std::numeric_limits<double>::epsilon();
/// The most Newton iterations from one start. From a pair's centre the iteration settles in a few
/// where the pair holds a crossing; one that has not settled by this is split again or given up.
constexpr int kNewtonIterations = 40;
/// A Newton step this small (relative to 1 + |x|, in each of t, u, v) is rounding: settled.
constexpr double kStepRounding = 4.0 * std::numeric_limits<double>::epsilon();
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
/// Samples, then rounds of golden section, with which a probe looks for the separation leaving
/// the tolerance between two neighbouring nodes within it.
constexpr int kProbeSamples = 3;
constexpr int kProbeRounds = 40;
/// The separation where the curve's nearest point of the surface is beside the box: at least this
/// many tolerances, keeping its sign (deep: not near the face).
constexpr double kBeside = 2.0;
/// A NURBS surface's nearest point is at its edge, beside it, where the distance to it is not
/// along the normal to this fraction.
constexpr double kAlongNormal = 1e-6;
/// The highest degree taken: a NURBS's work per evaluation grows as its degree squared, and past
/// this an input is hostile rather than a part's.
constexpr int kMaxDegree = 32;
/// How far past a NURBS's domain (relative to its width) a range or box may run: the rounding of
/// bounds computed from it.
constexpr double kDomainSlack = 1e-9;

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
    bool lying = false;
    double residual = std::numeric_limits<double>::infinity();  ///< a crossing's |C - S|
};

class General : public Classifier {
public:
    General(const Curve3& c, Interval range, const Surface& s, const UvBox& box,
            const math::ModelTolerance& tol, CurveSurfaceIntersection& out)
        : Classifier(c, range, s, box, tol, out),
          nurbs_(s.kind() == SurfaceKind::Nurbs ? dynamic_cast<const NurbsSurface*>(&s) : nullptr) {
    }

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
        PatchNode top = patchNode(patchOf(s_, box_), 0);
        if (!top.patch.net) {
            fail(std::string("the ") + surfaceName(s_.kind()) +
                 " has no NURBS form over the box, or it is not finite");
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
        classify(nodes(), true);
    }

private:
    // --- validation ------------------------------------------------------------------------

    bool validateOperands() {
        switch (c_.kind()) {
            case CurveKind::Line: {
                const auto& line = static_cast<const LineCurve&>(c_);
                if (!finite(line.origin()) || !finite(line.direction()) ||
                    !std::isfinite(line.scale()) || line.scale() == 0.0) {
                    return fail("the line is not finite or has no scale");
                }
                break;
            }
            case CurveKind::Circle: {
                const auto& circle = static_cast<const CircleCurve&>(c_);
                if (!(circle.radius() > 0.0) || !std::isfinite(circle.radius())) {
                    return fail("the circle is not finite or has no radius");
                }
                break;
            }
            case CurveKind::Ellipse: {
                const auto& ellipse = static_cast<const EllipseCurve&>(c_);
                if (!(ellipse.majorRadius() > 0.0) || !(ellipse.minorRadius() > 0.0) ||
                    !std::isfinite(ellipse.majorRadius()) ||
                    !std::isfinite(ellipse.minorRadius())) {
                    return fail("the ellipse is not finite or has no radius");
                }
                break;
            }
            case CurveKind::Nurbs:
            case CurveKind::Intersection: {
                const NurbsCurve* fit = c_.kind() == CurveKind::Nurbs
                                            ? dynamic_cast<const NurbsCurve*>(&c_)
                                            : static_cast<const IntersectionCurve&>(c_).fit().get();
                if (fit == nullptr) return fail("the curve's kind names a type it is not");
                if (fit->degree() > kMaxDegree) {
                    return fail("the curve's degree " + std::to_string(fit->degree()) +
                                " is past the general path's ceiling of " +
                                std::to_string(kMaxDegree));
                }
                break;
            }
        }
        if (!c_.periodic()) {
            const Interval natural = c_.range();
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

    // --- the separation --------------------------------------------------------------------

    double sd(double t) const override {
        const Vec3 p = c_.evaluate(t);
        if (!finite(p)) return std::numeric_limits<double>::quiet_NaN();
        double d = 0.0;
        Vec2 uv;
        bool beside = false;
        if (nurbs_ != nullptr) {
            uv = s_.invert(p);
            if (!std::isfinite(uv.x) || !std::isfinite(uv.y)) {
                return std::numeric_limits<double>::quiet_NaN();
            }
            const SurfaceDerivatives at = s_.derivatives(uv.x, uv.y);
            const Vec3 off = p - at.point;
            const double distance = off.length();
            const Vec3 n = at.du.cross(at.dv);
            const double nl = n.length();
            if (nl > 0.0) {
                const double along = off.dot(n) / nl;
                d = along < 0.0 ? -distance : distance;
                // The nearest point at the surface's edge, the curve beside it.
                beside =
                    distance > tol_.linear && std::abs(along) < distance * (1.0 - kAlongNormal);
            } else {
                d = distance;  // a degenerate point of the surface: no side to give
            }
        } else {
            const auto signedD = signedDistance(s_, p);
            if (!signedD) return std::numeric_limits<double>::quiet_NaN();
            d = *signedD;
            uv = s_.invert(p);
        }
        Vec2 placed;
        if (beside || !placer_.placeUv(uv, placed)) {
            return (d < 0.0 ? -1.0 : 1.0) * std::max(std::abs(d), kBeside * tol_.linear);
        }
        return d;
    }

    // --- subdivision -----------------------------------------------------------------------

    bool near(const Segment& seg, const Patch& patch) const {
        const Vec3 grow{tol_.linear, tol_.linear, tol_.linear};
        const math::BoundingBox inflated(seg.bounds.min() - grow, seg.bounds.max() + grow);
        return inflated.intersects(patch.bounds);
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
    PatchNode patchNode(Patch patch, int depth) const {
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
            UvBox lo = p.box;
            UvBox hi = p.box;
            if (alongV) {
                const double mid = 0.5 * (p.box.v.min + p.box.v.max);
                lo.v.max = mid;
                hi.v.min = mid;
            } else {
                const double mid = 0.5 * (p.box.u.min + p.box.u.max);
                lo.u.max = mid;
                hi.u.min = mid;
            }
            PatchNode a = patchNode(patchOf(p, lo), patches_[i].depth + 1);
            PatchNode b = patchNode(patchOf(p, hi), patches_[i].depth + 1);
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
        long pairs = 0;
        bool brokenPiece = false;
        bool tooDeep = false;
        while (!stack.empty()) {
            const Task task = stack.back();
            stack.pop_back();
            if (++pairs > kMaxPairs) {
                addProblem(out_.problem,
                           "the subdivision reached its ceiling of " + std::to_string(kMaxPairs) +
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
                const bool solved = solveCrossing(si, pi);
                record(si, false);
                if (solved) continue;
                // Newton's method did not settle in a pair that holds one crossing at most: look
                // closer, unless it has looked closer enough.
                if (task.sinceTransversal >= kTransversalSplits) continue;
                since = task.sinceTransversal + 1;
            } else if (lying(si)) {
                record(si, true);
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
                solveCrossing(si, pi);
                record(si, true);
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

    /// Whether the segment lies within the tolerance of the surface along its samples.
    bool lying(int si) {
        if (segs_[si].lying >= 0) return segs_[si].lying == 1;
        const Segment& seg = segs_[si].seg;
        bool all = seg.halfAngle < kLyingCone;
        for (int k = 0; all && k < kLyingSamples; ++k) {
            const double t =
                seg.range.min + (seg.range.max - seg.range.min) * k / (kLyingSamples - 1);
            all = std::abs(sd(t)) <= tol_.linear;
        }
        segs_[si].lying = all ? 1 : 0;
        return all;
    }

    /// A finished segment's nodes: its ends, a lying segment's samples, and (with @p extremum,
    /// for a pair where a tangent may be square to a normal) the extremum of the separation near
    /// it. Each once, however many pairs the segment finishes in.
    void record(int si, bool extremum) {
        SegNode& node = segs_[si];
        const Interval r = node.seg.range;
        if (!node.ends) {
            node.ends = true;
            Found a;
            a.t = r.min;
            found_.push_back(a);
            Found b;
            b.t = r.max;
            found_.push_back(b);
        }
        if (node.lying == 1 && !node.samples) {
            node.samples = true;
            for (int k = 0; k < kLyingSamples; ++k) {
                Found f;
                f.t = r.min + (r.max - r.min) * k / (kLyingSamples - 1);
                f.lying = true;
                found_.push_back(f);
            }
        }
        if (extremum && !node.extremum) {
            node.extremum = true;
            solveExtremum(si);
        }
    }

    // --- Newton ----------------------------------------------------------------------------

    /// Newton's method for C(t) = S(u, v) from the pair's centre, held to the pair. A result
    /// within the tolerance of both is a crossing node.
    bool solveCrossing(int si, int pi) {
        const Interval tr = segs_[si].seg.range;
        const UvBox box = patches_[pi].patch.box;
        double t = 0.5 * (tr.min + tr.max);
        double u = 0.5 * (box.u.min + box.u.max);
        double v = 0.5 * (box.v.min + box.v.max);
        double bestT = t;
        double best = std::numeric_limits<double>::infinity();
        for (int k = 0; k < kNewtonIterations; ++k) {
            const CurveDerivatives cd = c_.derivatives(t);
            const SurfaceDerivatives at = s_.derivatives(u, v);
            const Vec3 f = cd.point - at.point;
            const double residual = f.length();
            if (!std::isfinite(residual)) break;
            if (residual < best) {
                best = residual;
                bestT = t;
            }
            if (residual == 0.0) break;
            Vec3 step;
            if (!solveColumns(cd.d1, at.du * -1.0, at.dv * -1.0, f * -1.0, step)) break;
            // A step that leaves the pair by more than its own size heads for a crossing elsewhere
            // (or for none): this pair's, if it has one, is found from closer.
            if (far(t + step.x, tr) || far(u + step.y, box.u) || far(v + step.z, box.v)) break;
            const double nt = clampTo(t + step.x, tr.min, tr.max);
            const double nu = clampTo(u + step.y, box.u.min, box.u.max);
            const double nv = clampTo(v + step.z, box.v.min, box.v.max);
            const bool done =
                settled(nt - t, t) && settled(nu - u, u) && settled(nv - v, v) && k > 0;
            t = nt;
            u = nu;
            v = nv;
            if (done) break;
        }
        if (!(best <= tol_.linear)) return false;
        Found f;
        f.t = bestT;
        f.rank = kRankCrossing;
        f.crossing = true;
        f.residual = best;
        found_.push_back(f);
        return true;
    }

    /// Newton's method for an extremum of the separation near the segment: (u, v) the foot of
    /// C(t), (C - S) . du = (C - S) . dv = 0, and C'(t) square to the normal, C' . (du x dv) = 0.
    /// From the segment's middle and its point's foot.
    void solveExtremum(int si) {
        const Interval r = segs_[si].seg.range;
        const double w = r.max - r.min;
        const double lo = std::max(t0_, r.min - w);
        const double hi = std::min(t1_, r.max + w);
        double t = 0.5 * (r.min + r.max);
        const Vec2 foot = s_.invert(c_.evaluate(t));
        double u = foot.x;
        double v = foot.y;
        if (!std::isfinite(u) || !std::isfinite(v)) return;
        const Interval ur = s_.uRange();
        const Interval vr = s_.vRange();
        bool done = false;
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
            double nt = clampTo(t + step.x, lo, hi);
            double nu = u + step.y;
            double nv = v + step.z;
            // A NURBS surface is evaluated held to its domain where it does not close: so is the
            // search.
            if (nurbs_ != nullptr && !s_.periodicU()) nu = clampTo(nu, ur.min, ur.max);
            if (nurbs_ != nullptr && !s_.periodicV()) nv = clampTo(nv, vr.min, vr.max);
            if (!std::isfinite(nu) || !std::isfinite(nv)) return;
            done = settled(nt - t, t) && settled(nu - u, u) && settled(nv - v, v);
            t = nt;
            u = nu;
            v = nv;
        }
        if (!done) return;
        Found f;
        f.t = t;
        f.rank = kRankExtremum;
        f.critical = true;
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
            if (f.t >= t0_ && f.t <= t1_) all.push_back(f);  // at an end, it merges with it
        }
        all.push_back(end);
        std::stable_sort(all.begin(), all.end(), [](const Found& a, const Found& b) {
            if (a.t != b.t) return a.t < b.t;
            return a.rank > b.rank;
        });
        // One parameter, one node: the flags of both, the t of the higher rank.
        std::vector<Found> merged;
        for (const Found& f : all) {
            if (!merged.empty() &&
                std::abs(f.t - merged.back().t) <= kNodeMerge * (1.0 + std::abs(merged.back().t))) {
                Found& m = merged.back();
                if (f.rank > m.rank) {
                    m.t = f.t;
                    m.rank = f.rank;
                }
                m.critical = m.critical || f.critical;
                m.crossing = m.crossing || f.crossing;
                m.lying = m.lying || f.lying;
                m.residual = std::min(m.residual, f.residual);
                continue;
            }
            merged.push_back(f);
        }
        // Two crossings found within the tolerance of each other are one, the better kept.
        std::vector<Found> kept;
        for (const Found& f : merged) {
            if (f.crossing && f.rank == kRankCrossing && !kept.empty() && kept.back().crossing &&
                kept.back().rank == kRankCrossing &&
                (c_.evaluate(f.t) - c_.evaluate(kept.back().t)).length() <= tol_.linear) {
                Found& k = kept.back();
                if (f.residual < k.residual) {
                    k.t = f.t;
                    k.residual = f.residual;
                }
                k.critical = k.critical || f.critical;
                k.lying = k.lying || f.lying;
                continue;
            }
            kept.push_back(f);
        }

        std::vector<Node> out;
        out.reserve(kept.size());
        for (const Found& f : kept) {
            Node n;
            n.t = f.t;
            n.value = sd(f.t);
            n.critical = f.critical;
            n.crossing = f.crossing;
            n.lying = f.lying;
            out.push_back(n);
        }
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

    /// Looks for a place between @p a and @p b where |separation| passes the tolerance: a few
    /// samples, then golden section about the farthest. True with that place as a (non-critical)
    /// node.
    bool probe(double a, double b, Node& deep) const {
        if (!(b - a > kNodeMerge * (1.0 + std::abs(a)))) return false;
        const auto deepAt = [&](double t, double v) {
            deep.t = t;
            deep.value = v;
            deep.critical = false;
            deep.crossing = false;
            return true;
        };
        double best = -1.0;
        int bestK = 0;
        for (int k = 1; k <= kProbeSamples; ++k) {
            const double t = a + (b - a) * k / (kProbeSamples + 1);
            const double v = sd(t);
            if (!std::isfinite(v)) return false;
            if (std::abs(v) > tol_.linear) return deepAt(t, v);
            if (std::abs(v) > best) {
                best = std::abs(v);
                bestK = k;
            }
        }
        // Golden section for the largest |separation| in the bracket about the best sample.
        const double golden = 0.5 * (std::sqrt(5.0) - 1.0);
        double lo = a + (b - a) * (bestK - 1) / (kProbeSamples + 1);
        double hi = a + (b - a) * (bestK + 1) / (kProbeSamples + 1);
        double x1 = hi - golden * (hi - lo);
        double x2 = lo + golden * (hi - lo);
        double f1 = std::abs(sd(x1));
        double f2 = std::abs(sd(x2));
        for (int k = 0; k < kProbeRounds; ++k) {
            if (f1 > tol_.linear) return deepAt(x1, sd(x1));
            if (f2 > tol_.linear) return deepAt(x2, sd(x2));
            if (!(x2 > x1)) break;
            if (f1 >= f2) {
                hi = x2;
                x2 = x1;
                f2 = f1;
                x1 = hi - golden * (hi - lo);
                f1 = std::abs(sd(x1));
            } else {
                lo = x1;
                x1 = x2;
                f1 = f2;
                x2 = lo + golden * (hi - lo);
                f2 = std::abs(sd(x2));
            }
            if (!std::isfinite(f1) || !std::isfinite(f2)) return false;
        }
        return false;
    }

    const NurbsSurface* nurbs_;
    /// The model's resolution: the tolerance, or the operands' rounding where that is larger.
    double resolution_ = 0.0;
    std::vector<SegNode> segs_;
    std::vector<PatchNode> patches_;
    std::vector<Found> found_;
};

}  // namespace

void intersectGeneral(const Curve3& c, Interval range, const Surface& s, const UvBox& box,
                      const math::ModelTolerance& tol, CurveSurfaceIntersection& out) {
    General(c, range, s, box, tol, out).run();
}

}  // namespace hz::geo::intersect::detail
