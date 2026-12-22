// Segments and patches made exact by toNurbs, with their control-net boxes and their tangent and
// normal cones (exact kernel, stage 4).
//
// The cones, and why they hold.
//
// A rational B-spline curve with positive weights w_i, C = sum w_i P_i N_i / sum w_i N_i, has the
// derivative (the quotient rule, the terms paired off)
//
//     C' = (1 / w^2) sum_{i > j} w_i w_j (N_i' N_j - N_i N_j') (P_i - P_j),
//
// and N_i' N_j - N_i N_j' >= 0 for i > j: it is the limit of a 2 x 2 minor of the B-spline
// collocation matrix, which is totally positive. So C' is a combination with non-negative
// coefficients of the differences P_i - P_j (i > j), each of which is a sum of consecutive
// differences P_{k+1} - P_k: every tangent of the segment lies in the cone of its net's
// consecutive differences, whatever the weights (they set its length only). That cone is the
// segment's tangent cone.
//
// A patch S = sum w_ij P_ij N_i(u) M_j(v) / sum w_ij N_i M_j is, at each v, a rational curve in u
// with weights W_i = sum_j w_ij M_j and control points Q_i = sum_j l_ij P_ij, l_ij = w_ij M_j / W_i
// (sum_j l_ij = 1). By the above, du lies in the cone of the Q_{i+1} - Q_i. Write
//
//     Q_{i+1} - Q_i = sum_j l_{i+1,j} (P_{i+1,j} - P_ij) + sum_j (l_{i+1,j} - l_ij) (P_ij - c_i)
//
// for any point c_i (the second sum's coefficients add to zero). The first term is a convex
// combination of the net's u-differences: it lies in their cone (axis a, half-angle alpha), and
// its component along a is at least m, the least such component of a u-difference. The second
// is the weights' spread: with r_j = w_{i+1,j} / w_ij and s_i = max_j r_j / min_j r_j, each
// l_{i+1,j} / l_ij lies in [1 / s_i, s_i], so |l_{i+1,j} - l_ij| <= (s_i - 1) l_ij and the second
// term is at most e_i = (s_i - 1) R_i, R_i the largest |P_ij - c_i| of the row. Where every
// e_i < m, du lies within alpha + asin(max e_i / m) of a: that is the u-cone, inflated for the
// weights' spread (no inflation for weights that are a product of a u and a v factor, as every
// analytic surface's toNurbs gives: then each s_i is 1). The v-cone likewise.
//
// With du within alpha of a and dv within beta of b (unit vectors du^ = a + da, dv^ = b + db,
// |da| <= 2 sin(alpha / 2), |db| <= 2 sin(beta / 2)), du^ x dv^ differs from a x b by at most
// eps = |da| + |db| + |da| |db|; where eps < |a x b| its direction is within asin(eps / |a x b|)
// of a x b. That is the patch's normal cone: it holds the direction of du x dv at every point of
// the patch, and of a x b for any a in the u-cone and b in the v-cone.
//
// Why a pair of a segment and a patch whose cones show no tangent square to a normal meets at most
// once: for two solutions x1 = (t1, u1, v1) and x2 of F(t, u, v) = C(t) - S(u, v) = 0 in the
// pair's box, 0 = F(x2) - F(x1) = J (x2 - x1), J the average of F's Jacobian [C', -du, -dv] along
// the segment from x1 to x2 (the box is convex). Its columns are averages of members of the
// tangent cone, the u-cone and the v-cone, each convex, so they lie in them; its determinant is
// c . (a x b) with c in the tangent cone and a x b in the normal cone, never zero when no
// direction of the one is square to one of the other. So J is not singular and x2 = x1.
//
// Every cone is widened by the rounding of the differences it is made from (a difference of two
// points carries a few units in the last place of their coordinates): a net too small to have a
// direction gets none.

#include "Bounds.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <exception>
#include <limits>
#include <memory>
#include <utility>
#include <vector>

namespace hz::geo::intersect::detail {

namespace {

using math::Vec3;

/// Half of pi: a cone at least this wide holds a half-space and bounds nothing convex.
constexpr double kHalfPi = 1.5707963267948966;
/// The rounding in a difference of two control points, in units of the larger coordinate: a few
/// units in the last place of each.
constexpr double kDifferenceRounding = 8.0 * std::numeric_limits<double>::epsilon();
/// Two weights' quotients that differ by no more than this are the same: the rounding of a
/// product of factors (an analytic surface's weights are a u factor times a v factor, and
/// w_{i+1,j} / w_ij then differs between columns by the rounding of the products only).
constexpr double kWeightRounding = 1e-12;

bool finite(const Vec3& v) {
    return std::isfinite(v.x) && std::isfinite(v.y) && std::isfinite(v.z);
}

double largestCoordinate(const Vec3& v) {
    return std::max({std::abs(v.x), std::abs(v.y), std::abs(v.z)});
}

/// The angle between two non-zero vectors, accurately at every size.
double angleBetween(const Vec3& a, const Vec3& b) {
    return std::atan2(a.cross(b).length(), a.dot(b));
}

/// Collects differences of control points and gives the cone that holds them all, each widened
/// by its rounding.
class ConeBuilder {
public:
    void add(const Vec3& from, const Vec3& to) {
        const Vec3 d = to - from;
        const double len = d.length();
        const double rounding =
            kDifferenceRounding * std::max(largestCoordinate(from), largestCoordinate(to));
        if (!std::isfinite(len)) {
            bad_ = true;
            return;
        }
        if (len == 0.0) {
            // A zero difference (a pole's degenerate edge) has no direction and lies in every
            // cone; it only makes the least component along the axis zero.
            zeros_ = true;
            return;
        }
        if (len <= rounding) {
            bad_ = true;  // a difference that is only rounding could point anywhere
            return;
        }
        diffs_.push_back(d);
        slack_.push_back(std::asin(std::min(1.0, rounding / len)));
        sum_ += d * (1.0 / len);
    }

    DirectionCone cone() const {
        DirectionCone c;
        if (bad_ || diffs_.empty()) return c;  // no direction: bounds nothing
        const double len = sum_.length();
        if (!(len > 0.0) || !std::isfinite(len)) return c;
        c.axis = sum_ * (1.0 / len);
        double half = 0.0;
        for (std::size_t i = 0; i < diffs_.size(); ++i) {
            half = std::max(half, angleBetween(diffs_[i], c.axis) + slack_[i]);
        }
        c.halfAngle = half;
        return c;
    }

    /// The least component along @p axis of the differences, zero ones included (a zero one makes
    /// the least zero).
    double leastAlong(const Vec3& axis) const {
        double least = std::numeric_limits<double>::infinity();
        for (const Vec3& d : diffs_) least = std::min(least, d.dot(axis));
        return zeros_ ? std::min(least, 0.0) : least;
    }

private:
    std::vector<Vec3> diffs_;
    std::vector<double> slack_;
    Vec3 sum_{0.0, 0.0, 0.0};
    bool bad_ = false;
    bool zeros_ = false;
};

/// The widening of the u-cone (@p alongV false) or the v-cone for the weights' spread: the largest
/// (s_i - 1) R_i over the rows (Bounds.cpp's header).
double weightSpread(const NurbsSurface& net, bool alongV) {
    const auto& pts = net.controlPoints();
    const auto& ws = net.weights();
    const std::size_t nu = pts.size();
    const std::size_t nv = nu > 0 ? pts[0].size() : 0;
    const std::size_t rows = alongV ? nv : nu;  // the index that steps
    const std::size_t across = alongV ? nu : nv;
    const auto point = [&](std::size_t step, std::size_t k) {
        return alongV ? pts[k][step] : pts[step][k];
    };
    const auto weight = [&](std::size_t step, std::size_t k) {
        return alongV ? ws[k][step] : ws[step][k];
    };
    double spread = 0.0;
    for (std::size_t i = 0; i + 1 < rows; ++i) {
        double lo = std::numeric_limits<double>::infinity();
        double hi = 0.0;
        for (std::size_t k = 0; k < across; ++k) {
            const double r = weight(i + 1, k) / weight(i, k);
            lo = std::min(lo, r);
            hi = std::max(hi, r);
        }
        const double s = hi / lo;
        if (!std::isfinite(s)) return std::numeric_limits<double>::infinity();
        if (s - 1.0 <= kWeightRounding) continue;
        math::BoundingBox row;
        for (std::size_t k = 0; k < across; ++k) row.expand(point(i, k));
        const Vec3 c = row.center();
        double radius = 0.0;
        for (std::size_t k = 0; k < across; ++k) {
            radius = std::max(radius, (point(i, k) - c).length());
        }
        spread = std::max(spread, (s - 1.0) * radius);
    }
    return spread;
}

/// The cone of du (@p alongV false) or dv over the patch, widened for the weights' spread.
DirectionCone derivativeCone(const NurbsSurface& net, bool alongV) {
    const auto& pts = net.controlPoints();
    ConeBuilder b;
    const std::size_t nu = pts.size();
    const std::size_t nv = nu > 0 ? pts[0].size() : 0;
    const std::size_t rows = alongV ? nu : nv;
    const std::size_t steps = alongV ? nv : nu;
    const auto point = [&](std::size_t row, std::size_t k) {
        return alongV ? pts[row][k] : pts[k][row];
    };
    for (std::size_t row = 0; row < rows; ++row) {
        // An edge the surface collapses to a point (a sphere's pole) in a general position leaves
        // rounding between its points: the row is one point, with no direction to bound.
        bool collapsed = true;
        for (std::size_t k = 0; k + 1 < steps && collapsed; ++k) {
            const Vec3& p = point(row, k);
            const Vec3& q = point(row, k + 1);
            collapsed = (q - p).length() <=
                        kDifferenceRounding * std::max(largestCoordinate(p), largestCoordinate(q));
        }
        for (std::size_t k = 0; k + 1 < steps; ++k) {
            b.add(point(row, k), collapsed ? point(row, k) : point(row, k + 1));
        }
    }
    DirectionCone c = b.cone();
    if (!c.convex()) return {};
    const double e = weightSpread(net, alongV);
    if (e > 0.0) {
        const double m = b.leastAlong(c.axis);
        if (!(e < m)) return {};
        c.halfAngle += std::asin(e / m);
        if (!c.convex()) return {};
    }
    return c;
}

bool netFinite(const NurbsCurve& net) {
    for (const Vec3& p : net.controlPoints()) {
        if (!finite(p)) return false;
    }
    for (const double w : net.weights()) {
        if (!std::isfinite(w) || !(w > 0.0)) return false;
    }
    return true;
}

bool netFinite(const NurbsSurface& net) {
    for (const auto& row : net.controlPoints()) {
        for (const Vec3& p : row) {
            if (!finite(p)) return false;
        }
    }
    for (const auto& row : net.weights()) {
        for (const double w : row) {
            if (!std::isfinite(w) || !(w > 0.0)) return false;
        }
    }
    return true;
}

void finish(Segment& s) {
    if (!s.net || !netFinite(*s.net)) {
        s.net = nullptr;
        return;
    }
    const auto& pts = s.net->controlPoints();
    ConeBuilder b;
    for (std::size_t i = 0; i < pts.size(); ++i) {
        s.bounds.expand(pts[i]);
        if (i + 1 < pts.size()) b.add(pts[i], pts[i + 1]);
    }
    const DirectionCone c = b.cone();
    s.axis = c.axis;
    s.halfAngle = c.halfAngle;
}

void finish(Patch& p) {
    if (!p.net || !netFinite(*p.net)) {
        p.net = nullptr;
        return;
    }
    for (const auto& row : p.net->controlPoints()) {
        for (const Vec3& q : row) p.bounds.expand(q);
    }
    const DirectionCone c = normalCone(p);
    p.axis = c.axis;
    p.halfAngle = c.halfAngle;
}

/// Whether a part of the curve cut from its net keeps the curve's own parameter.
bool keepsParameter(const Curve3& c) {
    return c.kind() == CurveKind::Nurbs || c.kind() == CurveKind::Intersection;
}

using Homogeneous = std::array<double, 4>;

/// The halves of a clamped NURBS curve cut at @p at, strictly inside its domain: @p at inserted
/// until it is a knot of the degree's multiplicity (Boehm's algorithm in homogeneous coordinates,
/// NurbsCurve::insertKnot's, each insertion on the one buffer), the control point before its run
/// of knots the curve's point there, shared by the two. False where @p at is a knot of more than
/// the degree's multiplicity already, or a half cannot be made.
bool splitNet(const NurbsCurve& c, double at, std::shared_ptr<NurbsCurve>& lo,
              std::shared_ptr<NurbsCurve>& hi) {
    const int p = c.degree();
    if (!(at > c.tMin() && at < c.tMax())) return false;
    std::vector<double> u = c.knots();
    std::vector<Homogeneous> pw;
    pw.reserve(c.controlPointCount() + p);
    for (int i = 0; i < c.controlPointCount(); ++i) {
        const Vec3& q = c.controlPoints()[static_cast<std::size_t>(i)];
        const double w = c.weights()[static_cast<std::size_t>(i)];
        pw.push_back({q.x * w, q.y * w, q.z * w, w});
    }
    const auto multiplicity = [&] { return static_cast<int>(std::count(u.begin(), u.end(), at)); };
    if (multiplicity() > p) return false;
    std::vector<Homogeneous> affected(static_cast<std::size_t>(p));
    for (int r = multiplicity(); r < p; ++r) {
        // knots[k] <= at < knots[k + 1]
        const int k = static_cast<int>(std::upper_bound(u.begin(), u.end(), at) - u.begin()) - 1;
        for (int i = k - p + 1; i <= k; ++i) {
            const double denom =
                u[static_cast<std::size_t>(i + p)] - u[static_cast<std::size_t>(i)];
            const double alpha = denom > 0.0 ? (at - u[static_cast<std::size_t>(i)]) / denom : 0.0;
            const Homogeneous& a = pw[static_cast<std::size_t>(i - 1)];
            const Homogeneous& b = pw[static_cast<std::size_t>(i)];
            Homogeneous& q = affected[static_cast<std::size_t>(i - (k - p + 1))];
            for (int m = 0; m < 4; ++m) q[m] = (1.0 - alpha) * a[m] + alpha * b[m];
        }
        pw.insert(pw.begin() + k, Homogeneous{});  // the tail moves on by one
        for (int i = k - p + 1; i <= k; ++i) {
            pw[static_cast<std::size_t>(i)] = affected[static_cast<std::size_t>(i - (k - p + 1))];
        }
        u.insert(u.begin() + k + 1, at);
    }
    const int first = static_cast<int>(std::lower_bound(u.begin(), u.end(), at) - u.begin());
    const auto make = [&](int from, int to, std::vector<double> knots) {
        std::vector<Vec3> points;
        std::vector<double> weights;
        for (int i = from; i <= to; ++i) {
            const Homogeneous& q = pw[static_cast<std::size_t>(i)];
            points.push_back({q[0] / q[3], q[1] / q[3], q[2] / q[3]});
            weights.push_back(q[3]);
        }
        return std::make_shared<NurbsCurve>(std::move(points), std::move(weights), std::move(knots),
                                            p);
    };
    std::vector<double> loKnots(u.begin(), u.begin() + first + p);
    loKnots.push_back(at);
    std::vector<double> hiKnots{at};
    hiKnots.insert(hiKnots.end(), u.begin() + first, u.end());
    try {
        lo = make(0, first - 1, std::move(loKnots));
        hi = make(first - 1, static_cast<int>(pw.size()) - 1, std::move(hiKnots));
    } catch (const std::exception&) {
        return false;  // a half the constructor refuses (a weight rounded to nothing)
    }
    return true;
}

}  // namespace

Segment segmentOf(const Curve3& c, Interval range) {
    Segment s;
    s.curve = &c;
    s.range = range;
    try {
        s.net = c.toNurbs(range.min, range.max);
    } catch (const std::exception&) {
        s.net = nullptr;  // a range toNurbs refuses: the caller says so
    }
    finish(s);
    return s;
}

Segment segmentOf(const Segment& parent, Interval range) {
    if (parent.curve == nullptr) return {};
    if (!parent.net || !keepsParameter(*parent.curve)) return segmentOf(*parent.curve, range);
    Segment s;
    s.curve = parent.curve;
    s.range = range;
    try {
        s.net = parent.net->toNurbs(range.min, range.max);
    } catch (const std::exception&) {
        s.net = nullptr;
    }
    finish(s);
    return s;
}

std::pair<Segment, Segment> halves(const Segment& parent) {
    const double mid = 0.5 * (parent.range.min + parent.range.max);
    const Interval left{parent.range.min, mid};
    const Interval right{mid, parent.range.max};
    if (parent.curve != nullptr && parent.net && keepsParameter(*parent.curve)) {
        Segment a;
        Segment b;
        if (splitNet(*parent.net, mid, a.net, b.net)) {
            a.curve = b.curve = parent.curve;
            a.range = left;
            b.range = right;
            finish(a);
            finish(b);
            return {std::move(a), std::move(b)};
        }
    }
    return {segmentOf(parent, left), segmentOf(parent, right)};
}

Patch patchOf(const Surface& s, const UvBox& box) {
    Patch p;
    p.surface = &s;
    p.box = box;
    try {
        p.net = s.toNurbs(box.u.min, box.u.max, box.v.min, box.v.max);
    } catch (const std::exception&) {
        p.net = nullptr;  // a box toNurbs refuses: the caller says so
    }
    finish(p);
    return p;
}

Patch patchOf(const Patch& parent, const UvBox& box) {
    if (parent.surface == nullptr) return {};
    if (!parent.net || parent.surface->kind() != SurfaceKind::Nurbs) {
        return patchOf(*parent.surface, box);
    }
    Patch p;
    p.surface = parent.surface;
    p.box = box;
    try {
        p.net = parent.net->toNurbs(box.u.min, box.u.max, box.v.min, box.v.max);
    } catch (const std::exception&) {
        p.net = nullptr;
    }
    finish(p);
    return p;
}

DirectionCone normalCone(const Patch& p) {
    DirectionCone whole;
    if (!p.net) return whole;
    const DirectionCone u = derivativeCone(*p.net, false);
    const DirectionCone v = derivativeCone(*p.net, true);
    if (!u.convex() || !v.convex()) return whole;
    const Vec3 n = u.axis.cross(v.axis);
    const double s = n.length();
    const double da = 2.0 * std::sin(0.5 * u.halfAngle);
    const double db = 2.0 * std::sin(0.5 * v.halfAngle);
    const double eps = da + db + da * db;
    if (!(eps < s)) return whole;
    DirectionCone c;
    c.axis = n * (1.0 / s);
    c.halfAngle = std::asin(eps / s);
    return c;
}

bool atMostOneCrossing(const Segment& s, const Patch& p) {
    if (!s.net || !p.net) return false;
    const double spread = s.halfAngle + p.halfAngle;
    if (!(spread < kHalfPi)) return false;
    // Every angle between a tangent and a normal lies within `spread` of the axes' angle: none is
    // square when the axes' cosine is beyond the sine of the spread.
    return std::abs(s.axis.dot(p.axis)) > std::sin(spread);
}

bool apartAlongNormal(const Segment& s, const Patch& p, double gap) {
    if (!s.net || !p.net) return false;
    const auto& pts = p.net->controlPoints();
    if (pts.empty() || pts.front().empty()) return false;
    // The normal cone's axis where it bounds the normals; otherwise the net's corners' diagonals
    // crossed (any direction separates as well as any other: only how well differs).
    Vec3 axis = p.axis;
    if (!(p.halfAngle < kHalfPi)) {
        const Vec3 d1 = pts.back().back() - pts.front().front();
        const Vec3 d2 = pts.back().front() - pts.front().back();
        axis = d1.cross(d2);
        const double len = axis.length();
        if (!(len > 0.0) || !std::isfinite(len)) return false;
        axis = axis * (1.0 / len);
    }
    double lo = std::numeric_limits<double>::infinity();
    double hi = -lo;
    for (const auto& row : pts) {
        for (const Vec3& q : row) {
            lo = std::min(lo, q.dot(axis));
            hi = std::max(hi, q.dot(axis));
        }
    }
    double slo = std::numeric_limits<double>::infinity();
    double shi = -slo;
    for (const Vec3& q : s.net->controlPoints()) {
        slo = std::min(slo, q.dot(axis));
        shi = std::max(shi, q.dot(axis));
    }
    if (!std::isfinite(lo) || !std::isfinite(hi) || !std::isfinite(slo) || !std::isfinite(shi)) {
        return false;
    }
    // Apart by the gap and the rounding of the projections.
    const double rounding = kDifferenceRounding * std::max({std::abs(lo), std::abs(hi),
                                                            std::abs(slo), std::abs(shi), 1.0});
    return slo > hi + gap + rounding || shi < lo - gap - rounding;
}

double polygonLength(const NurbsSurface& net, bool alongV) {
    const auto& pts = net.controlPoints();
    const std::size_t nu = pts.size();
    const std::size_t nv = nu > 0 ? pts[0].size() : 0;
    double longest = 0.0;
    const std::size_t lines = alongV ? nu : nv;
    const std::size_t steps = alongV ? nv : nu;
    for (std::size_t k = 0; k < lines; ++k) {
        double length = 0.0;
        for (std::size_t i = 0; i + 1 < steps; ++i) {
            const Vec3& a = alongV ? pts[k][i] : pts[i][k];
            const Vec3& b = alongV ? pts[k][i + 1] : pts[i + 1][k];
            length += (b - a).length();
        }
        longest = std::max(longest, length);
    }
    return longest;
}

}  // namespace hz::geo::intersect::detail
