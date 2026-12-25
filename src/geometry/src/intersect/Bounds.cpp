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
/// How near the middle of a range, in its length, a knot takes the split: no piece is then left
/// with a span much shorter than itself but where a box starts beside a knot.
constexpr double kNearKnot = 1e-2;
/// A net's first or last span is none where its points are no farther apart than this many times
/// the rounding in a difference of them: a box's edge meant to lie on a knot, and beside it by what
/// the place it was found from was off. The way such a span runs is rounding's in the third digit.
constexpr double kNoSpan = 1e3;
/// Nor is one dropped that is longer than this part of the tolerance, which far from the origin the
/// rounding is not small beside.
constexpr double kNoSpanOfTolerance = 1e-2;
/// A span is looked at for that where it is no longer than this, of all of its net.
constexpr double kShortSpan = 1e-3;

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

/// A net in homogeneous coordinates, cut along one of its directions: rows of @p across points, one
/// row for each control point along the cut direction (a curve's are of one point).
struct CutNet {
    std::vector<Homogeneous> rows;
    std::size_t across = 1;
    std::vector<double> knots;
    /// Where the run of the cut's own knot starts. The row before it is the net's at the cut,
    /// shared by the two halves.
    std::size_t first = 0;

    std::vector<double> lowKnots(int p, double at) const {
        std::vector<double> u(knots.begin(),
                              knots.begin() + static_cast<std::ptrdiff_t>(first) + p);
        u.push_back(at);
        return u;
    }
    std::vector<double> highKnots(double at) const {
        std::vector<double> u{at};
        u.insert(u.end(), knots.begin() + static_cast<std::ptrdiff_t>(first), knots.end());
        return u;
    }
    std::size_t count() const { return rows.size() / across; }
};

/// @p net with @p at, strictly inside its domain, made a knot of the degree's multiplicity (Boehm's
/// algorithm, NurbsCurve::insertKnot's, each insertion on the one buffer). False where @p at is a
/// knot of more than that already.
bool cut(CutNet& net, int p, double at) {
    std::vector<double>& u = net.knots;
    const std::size_t m = net.across;
    const auto multiplicity = static_cast<int>(std::count(u.begin(), u.end(), at));
    if (multiplicity > p) return false;
    std::vector<Homogeneous> affected(static_cast<std::size_t>(p) * m);
    for (int r = multiplicity; r < p; ++r) {
        // knots[k] <= at < knots[k + 1]
        const int k = static_cast<int>(std::upper_bound(u.begin(), u.end(), at) - u.begin()) - 1;
        const std::size_t from = static_cast<std::size_t>(k) + 1 - static_cast<std::size_t>(p);
        for (int i = k - p + 1; i <= k; ++i) {
            const auto row = static_cast<std::size_t>(i);
            const double denom = u[row + static_cast<std::size_t>(p)] - u[row];
            const double alpha = denom > 0.0 ? (at - u[row]) / denom : 0.0;
            for (std::size_t j = 0; j < m; ++j) {
                const Homogeneous& a = net.rows[(row - 1) * m + j];
                const Homogeneous& b = net.rows[row * m + j];
                Homogeneous& q = affected[(row - from) * m + j];
                for (std::size_t c = 0; c < 4; ++c) q[c] = (1.0 - alpha) * a[c] + alpha * b[c];
            }
        }
        // The tail moves on by one row.
        const auto tail =
            net.rows.begin() + static_cast<std::ptrdiff_t>(k) * static_cast<std::ptrdiff_t>(m);
        net.rows.insert(tail, m, Homogeneous{});
        std::copy(affected.begin(), affected.end(),
                  net.rows.begin() + static_cast<std::ptrdiff_t>(from * m));
        u.insert(u.begin() + k + 1, at);
    }
    net.first = static_cast<std::size_t>(std::lower_bound(u.begin(), u.end(), at) - u.begin());
    return true;
}

/// The halves of a clamped NURBS curve cut at @p at. False where @p at is not strictly inside its
/// domain, or a half cannot be made.
bool splitNet(const NurbsCurve& c, double at, std::shared_ptr<NurbsCurve>& lo,
              std::shared_ptr<NurbsCurve>& hi) {
    const int p = c.degree();
    if (!(at > c.tMin() && at < c.tMax())) return false;
    CutNet net;
    net.knots = c.knots();
    net.rows.reserve(static_cast<std::size_t>(c.controlPointCount()) + static_cast<std::size_t>(p));
    for (int i = 0; i < c.controlPointCount(); ++i) {
        const Vec3& q = c.controlPoints()[static_cast<std::size_t>(i)];
        const double w = c.weights()[static_cast<std::size_t>(i)];
        net.rows.push_back({q.x * w, q.y * w, q.z * w, w});
    }
    if (!cut(net, p, at)) return false;
    const auto make = [&](std::size_t from, std::size_t to, std::vector<double> knots) {
        std::vector<Vec3> points;
        std::vector<double> weights;
        for (std::size_t i = from; i < to; ++i) {
            const Homogeneous& q = net.rows[i];
            points.push_back({q[0] / q[3], q[1] / q[3], q[2] / q[3]});
            weights.push_back(q[3]);
        }
        return std::make_shared<NurbsCurve>(std::move(points), std::move(weights), std::move(knots),
                                            p);
    };
    try {
        lo = make(0, net.first, net.lowKnots(p, at));
        hi = make(net.first - 1, net.count(), net.highKnots(at));
    } catch (const std::exception&) {
        return false;  // a half the constructor refuses (a weight rounded to nothing)
    }
    return true;
}

/// The halves of a clamped NURBS surface cut at u = @p at, or v (@p alongV), as a curve's.
bool splitNet(const NurbsSurface& s, bool alongV, double at, std::shared_ptr<NurbsSurface>& lo,
              std::shared_ptr<NurbsSurface>& hi) {
    const int p = alongV ? s.degreeV() : s.degreeU();
    if (alongV ? !(at > s.vMin() && at < s.vMax()) : !(at > s.uMin() && at < s.uMax()))
        return false;
    const auto countU = static_cast<std::size_t>(s.controlPointCountU());
    const auto countV = static_cast<std::size_t>(s.controlPointCountV());
    const std::size_t along = alongV ? countV : countU;
    CutNet net;
    net.across = alongV ? countU : countV;
    net.knots = alongV ? s.knotsV() : s.knotsU();
    net.rows.reserve((along + static_cast<std::size_t>(p)) * net.across);
    for (std::size_t i = 0; i < along; ++i) {
        for (std::size_t j = 0; j < net.across; ++j) {
            const Vec3& q = alongV ? s.controlPoints()[j][i] : s.controlPoints()[i][j];
            const double w = alongV ? s.weights()[j][i] : s.weights()[i][j];
            net.rows.push_back({q.x * w, q.y * w, q.z * w, w});
        }
    }
    if (!cut(net, p, at)) return false;
    const auto make = [&](std::size_t from, std::size_t to, std::vector<double> knots) {
        const std::size_t rows = alongV ? net.across : to - from;
        const std::size_t columns = alongV ? to - from : net.across;
        std::vector<std::vector<Vec3>> points(rows, std::vector<Vec3>(columns));
        std::vector<std::vector<double>> weights(rows, std::vector<double>(columns));
        for (std::size_t i = from; i < to; ++i) {
            for (std::size_t j = 0; j < net.across; ++j) {
                const Homogeneous& q = net.rows[i * net.across + j];
                const std::size_t row = alongV ? j : i - from;
                const std::size_t column = alongV ? i - from : j;
                points[row][column] = {q[0] / q[3], q[1] / q[3], q[2] / q[3]};
                weights[row][column] = q[3];
            }
        }
        std::vector<double> knotsU = s.knotsU();
        std::vector<double> knotsV = s.knotsV();
        (alongV ? knotsV : knotsU) = std::move(knots);
        return std::make_shared<NurbsSurface>(std::move(points), std::move(weights),
                                              std::move(knotsU), std::move(knotsV), s.degreeU(),
                                              s.degreeV());
    };
    try {
        lo = make(0, net.first, net.lowKnots(p, at));
        hi = make(net.first - 1, net.count(), net.highKnots(at));
    } catch (const std::exception&) {
        return false;
    }
    return true;
}

/// The largest coordinate of a point of @p net.
double largestCoordinate(const NurbsSurface& net) {
    double largest = 0.0;
    for (const auto& row : net.controlPoints()) {
        for (const Vec3& p : row) largest = std::max(largest, largestCoordinate(p));
    }
    return largest;
}

/// @p net without a span of no size at either end. What is left out is far smaller than the
/// @p tolerance, and its control points, that near one another, would say the net runs any way at
/// all.
std::shared_ptr<NurbsSurface> withoutSlivers(std::shared_ptr<NurbsSurface> net, double tolerance) {
    const double none = std::min(kNoSpan * kDifferenceRounding * largestCoordinate(*net),
                                 kNoSpanOfTolerance * tolerance);
    std::shared_ptr<NurbsSurface> lo;
    std::shared_ptr<NurbsSurface> hi;
    for (const bool alongV : {false, true}) {
        for (const bool atEnd : {false, true}) {
            const std::vector<double>& knots = alongV ? net->knotsV() : net->knotsU();
            const Interval r =
                alongV ? Interval{net->vMin(), net->vMax()} : Interval{net->uMin(), net->uMax()};
            const double at = atEnd ? *(std::lower_bound(knots.begin(), knots.end(), r.max) - 1)
                                    : *std::upper_bound(knots.begin(), knots.end(), r.min);
            const double span = atEnd ? r.max - at : at - r.min;
            if (!(at > r.min && at < r.max && span <= kShortSpan * (r.max - r.min))) continue;
            if (!splitNet(*net, alongV, at, lo, hi)) continue;
            if (polygonLength(atEnd ? *hi : *lo, alongV) <= none) net = atEnd ? lo : hi;
        }
    }
    return net;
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

double splitPoint(const Interval& r, const std::vector<double>& knots, int degree) {
    const double mid = 0.5 * (r.min + r.max);
    // A knot as often as the degree is may be a corner, and no part of one that holds it narrows
    // the net's directions: at the one nearest the middle, first. One beside an end waits until
    // the part it is in is as small.
    const double beside = kNearKnot * (r.max - r.min);
    const auto last = std::lower_bound(knots.begin(), knots.end(), r.max - beside);
    double corner = std::numeric_limits<double>::infinity();
    for (auto k = std::upper_bound(knots.begin(), knots.end(), r.min + beside); k < last;) {
        const auto next = std::upper_bound(k, knots.end(), *k);
        if (next - k >= degree && std::abs(*k - mid) < std::abs(corner - mid)) corner = *k;
        k = next;
    }
    if (std::isfinite(corner)) return corner;
    const auto above = std::lower_bound(knots.begin(), knots.end(), mid);
    double best = mid;
    double least = beside;
    for (const auto& k : {above, above == knots.begin() ? above : above - 1}) {
        if (k == knots.end() || !(std::abs(*k - mid) <= least)) continue;
        least = std::abs(*k - mid);
        best = *k;
    }
    return best;
}

std::pair<Segment, Segment> halves(const Segment& parent) {
    const bool keeps = parent.curve != nullptr && parent.net && keepsParameter(*parent.curve);
    const double mid = keeps ? splitPoint(parent.range, parent.net->knots(), parent.net->degree())
                             : 0.5 * (parent.range.min + parent.range.max);
    const Interval left{parent.range.min, mid};
    const Interval right{mid, parent.range.max};
    if (keeps) {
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

Patch patchOf(const Surface& s, const UvBox& box, double tolerance) {
    Patch p;
    p.surface = &s;
    p.box = box;
    p.tolerance = tolerance;
    try {
        p.net = withoutSlivers(s.toNurbs(box.u.min, box.u.max, box.v.min, box.v.max), tolerance);
    } catch (const std::exception&) {
        p.net = nullptr;  // a box toNurbs refuses: the caller says so
    }
    finish(p);
    return p;
}

Patch patchOf(const Patch& parent, const UvBox& box) {
    if (parent.surface == nullptr) return {};
    if (!parent.net || parent.surface->kind() != SurfaceKind::Nurbs) {
        return patchOf(*parent.surface, box, parent.tolerance);
    }
    Patch p;
    p.surface = parent.surface;
    p.box = box;
    p.tolerance = parent.tolerance;
    try {
        p.net = parent.net->toNurbs(box.u.min, box.u.max, box.v.min, box.v.max);
    } catch (const std::exception&) {
        p.net = nullptr;
    }
    finish(p);
    return p;
}

std::pair<Patch, Patch> halves(const Patch& parent, bool alongV, double at) {
    UvBox low = parent.box;
    UvBox high = parent.box;
    (alongV ? low.v : low.u).max = at;
    (alongV ? high.v : high.u).min = at;
    if (parent.surface != nullptr && parent.net && parent.surface->kind() == SurfaceKind::Nurbs) {
        Patch a;
        Patch b;
        if (splitNet(*parent.net, alongV, at, a.net, b.net)) {
            a.surface = b.surface = parent.surface;
            a.tolerance = b.tolerance = parent.tolerance;
            a.box = low;
            b.box = high;
            finish(a);
            finish(b);
            return {std::move(a), std::move(b)};
        }
    }
    return {patchOf(parent, low), patchOf(parent, high)};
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
