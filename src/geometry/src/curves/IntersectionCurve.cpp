#include "horizon/geometry/curves/IntersectionCurve.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <limits>
#include <stdexcept>
#include <utility>
#include <vector>

#include "horizon/geometry/curves/Nurbs2D.h"

namespace hz::geo {

namespace {

/// Newton's method for refined() is quadratic from a start within the fit's tolerance of the
/// curve, which is at most a handful of steps; this is a ceiling, not a count to expect. A curve
/// where the surfaces are nearly tangent converges slowly and is cut here: the best point
/// reached is returned, which is what the caller's tolerance() check is for.
constexpr int kRefineMaxIterations = 20;

/// The gap between the two surfaces' points (and the offset along the fit's direction) is
/// converged when it is this many units in the last place of the points' distance from the
/// origin: below that, rounding in the surfaces' own evaluation decides the answer, not the step.
constexpr double kRefineRoundingUnits = 8.0;

/// A pivot below this fraction of the largest entry of the step's matrix is rounding's, not a
/// direction: the surfaces are tangent, or at a pole, and the step is undefined.
constexpr double kSingularPivot = 1e-13;

/// How many turns of the curve beside a point closestParameter() looks into: the nearest knots of
/// each. A curve on a surface comes back beside itself a few times at most.
constexpr size_t kClosestStarts = 4;

/// Newton's method, or halving where it leaves the bracket, ends in fewer: a ceiling.
constexpr int kClosestMaxIterations = 60;

/// A step this small a part of the bracket is rounding's.
constexpr double kClosestStep = 1e-15;

/// The cosine of the greatest turn (a hundredth of a radian) between the ends of two fits that
/// are parts of one curve: far more than what a fit's direction is off by at its end.
constexpr double kSameWay = 0.99995;

using Matrix4 = std::array<std::array<double, 5>, 4>;  // 4 rows of [J | rhs]

/// Solves the 4 x 4 system in place by Gaussian elimination with partial pivoting; false when it
/// is singular (to kSingularPivot) or the answer is not finite.
bool solve(Matrix4& m, std::array<double, 4>& x) {
    double largest = 0.0;
    for (const auto& row : m) {
        for (int c = 0; c < 4; ++c)
            largest = std::max(largest, std::abs(row[static_cast<size_t>(c)]));
    }
    if (!(largest > 0.0) || !std::isfinite(largest)) return false;
    for (size_t col = 0; col < 4; ++col) {
        size_t pivot = col;
        for (size_t r = col + 1; r < 4; ++r) {
            if (std::abs(m[r][col]) > std::abs(m[pivot][col])) pivot = r;
        }
        if (!(std::abs(m[pivot][col]) > kSingularPivot * largest)) return false;
        std::swap(m[col], m[pivot]);
        for (size_t r = col + 1; r < 4; ++r) {
            const double f = m[r][col] / m[col][col];
            for (size_t c = col; c < 5; ++c) m[r][c] -= f * m[col][c];
        }
    }
    for (size_t i = 4; i-- > 0;) {
        double sum = m[i][4];
        for (size_t c = i + 1; c < 4; ++c) sum -= m[i][c] * x[c];
        x[i] = sum / m[i][i];
        if (!std::isfinite(x[i])) return false;
    }
    return true;
}

/// The control points, weights and knots of a spline.
template <typename Point>
struct Spline {
    std::vector<Point> points;
    std::vector<double> weights;
    std::vector<double> knots;
};

/// @p first and then @p second, clamped splines of one @p degree, with @p second's parameters
/// moved on by @p on: the one's last control point is the other's first, or with @p breaks both
/// are kept, and it jumps from the one to the other.
template <typename Point>
Spline<Point> endToEnd(Spline<Point> first, const Spline<Point>& second, int degree, double on,
                       bool breaks = false) {
    const auto p = static_cast<std::ptrdiff_t>(degree);
    const std::ptrdiff_t shared = breaks ? 0 : 1;
    first.points.insert(first.points.end(), second.points.begin() + shared, second.points.end());
    first.weights.insert(first.weights.end(), second.weights.begin() + shared,
                         second.weights.end());
    if (!breaks) first.knots.pop_back();
    for (auto k = second.knots.begin() + p + 1; k != second.knots.end(); ++k) {
        first.knots.push_back(*k + on);
    }
    return first;
}

/// Whether @p c is a clamped spline whose weights are one, as the library's fits are.
bool isPlain(const NurbsCurve& c) {
    const std::vector<double>& k = c.knots();
    const auto p = static_cast<std::ptrdiff_t>(c.degree());
    return std::all_of(c.weights().begin(), c.weights().end(), [](double w) { return w == 1.0; }) &&
           std::all_of(k.begin(), k.begin() + p + 1, [&](double x) { return x == k.front(); }) &&
           std::all_of(k.end() - p - 1, k.end(), [&](double x) { return x == k.back(); });
}

/// The part of @p curve that a stretch from @p from to @p to is, run the way the stretch does: with
/// its parameters where it runs the way the curve does, and with each one's negative where not.
/// @p pointOf gives the spline's points from the curve's.
template <typename Point, typename PointOf>
Spline<Point> along(const NurbsCurve& curve, double from, double to, const PointOf& pointOf) {
    const NurbsCurve part = curve.segment(from, to);
    Spline<Point> s{{}, part.weights(), part.knots()};
    s.points.reserve(part.controlPoints().size());
    for (const math::Vec3& q : part.controlPoints()) s.points.push_back(pointOf(q));
    if (to < from) {
        std::reverse(s.points.begin(), s.points.end());
        std::reverse(s.weights.begin(), s.weights.end());
        std::reverse(s.knots.begin(), s.knots.end());
        for (double& k : s.knots) k = -k;
    }
    return s;
}

/// Whether the course @p second on @p surface, a clamped spline of @p degree, would leave its curve
/// by more than @p within were its first control point moved by @p by: through a pole the angle
/// round it is another on either side. The point's share of the first span is looked at, which is
/// (1 - s)^degree of the way along it.
bool isPulledOff(const Surface& surface, const Spline<math::Vec2>& second, const math::Vec2& by,
                 int degree, double within) {
    if (by.x == 0.0 && by.y == 0.0) return false;
    const Nurbs2D course(second.points, second.weights, second.knots, degree);
    const double from = second.knots.front();
    const double span = second.knots[static_cast<size_t>(degree) + 1] - from;
    constexpr int kLooks = 8;
    for (int i = 1; i < kLooks; ++i) {
        const double s = static_cast<double>(i) / kLooks;
        const math::Vec2 at = course.evaluate(from + s * span);
        const math::Vec2 moved = at + by * std::pow(1.0 - s, degree);
        const math::Vec3 off = surface.evaluate(moved.x, moved.y) - surface.evaluate(at.x, at.y);
        if (!(off.length() <= within)) return true;
    }
    return false;
}

/// The course on @p surface of two stretches, that of @p one's curve on @p first and that of
/// @p two's on @p second, which is moved by whole periods to where the first ends. It breaks there
/// where one that ran on would leave the curve by more than @p within. Null where they cannot be
/// put end to end.
std::shared_ptr<const Nurbs2D> courseEndToEnd(const Surface& surface, const Curve2D& first,
                                              const IntersectionStretch& one, const Curve2D& second,
                                              const IntersectionStretch& two, int degree, double on,
                                              double within) {
    const auto* a = dynamic_cast<const Nurbs2D*>(&first);
    const auto* b = dynamic_cast<const Nurbs2D*>(&second);
    if (a == nullptr || b == nullptr || a->curve().degree() != degree ||
        b->curve().degree() != degree || !isPlain(a->curve()) || !isPlain(b->curve())) {
        return nullptr;
    }
    const auto turns = [](bool periodic, const Interval& range, double x, double onto) {
        const double period = range.max - range.min;
        return periodic ? std::round((onto - x) / period) * period : 0.0;
    };
    const auto flat = [](const math::Vec3& q) { return math::Vec2(q.x, q.y); };
    Spline<math::Vec2> all = along<math::Vec2>(a->curve(), one.from, one.to, flat);
    Spline<math::Vec2> rest = along<math::Vec2>(b->curve(), two.from, two.to, flat);
    // Each one's own end: at a break the curve's value is the point after it.
    const math::Vec2 end = all.points.back();
    const math::Vec2 start = rest.points.front();
    const math::Vec2 moved{turns(surface.periodicU(), surface.uRange(), start.x, end.x),
                           turns(surface.periodicV(), surface.vRange(), start.y, end.y)};
    for (math::Vec2& q : rest.points) q = q + moved;
    const bool breaks = isPulledOff(surface, rest, end - rest.points.front(), degree, within);
    all = endToEnd(std::move(all), rest, degree, on, breaks);
    return std::make_shared<Nurbs2D>(std::move(all.points), std::move(all.weights),
                                     std::move(all.knots), degree);
}

}  // namespace

IntersectionCurve::IntersectionCurve(std::shared_ptr<const Surface> a,
                                     std::shared_ptr<const Surface> b,
                                     std::shared_ptr<const NurbsCurve> fit,
                                     std::shared_ptr<const Curve2D> onA,
                                     std::shared_ptr<const Curve2D> onB, double tolerance)
    : a_(std::move(a)),
      b_(std::move(b)),
      fit_(std::move(fit)),
      onA_(std::move(onA)),
      onB_(std::move(onB)),
      tolerance_(tolerance) {
    if (!a_ || !b_ || !fit_ || !onA_ || !onB_) {
        throw std::invalid_argument(
            "IntersectionCurve needs both surfaces, the fit and both pcurves");
    }
    const Interval r = fit_->range();
    for (const double t : fit_->knots()) {
        if (t < r.min || t > r.max || (!knots_.empty() && t <= knots_.back().first)) continue;
        knots_.emplace_back(t, fit_->evaluate(t));
    }
}

math::Vec3 IntersectionCurve::refined(double t) const {
    const Interval r = fit_->range();
    t = std::clamp(t, r.min, r.max);
    const CurveDerivatives f = fit_->derivatives(t);
    const math::Vec3 q = f.point;
    const double speed = f.d1.length();
    if (!(speed > 0.0) || !std::isfinite(speed)) return q;
    const math::Vec3 dir = f.d1 / speed;

    const math::Vec2 startA = onA_->evaluate(t);
    const math::Vec2 startB = onB_->evaluate(t);
    std::array<double, 4> x = {startA.x, startA.y, startB.x, startB.y};

    double bestResidual = std::numeric_limits<double>::infinity();
    math::Vec3 best = q;
    // One more evaluation than steps: the last step's result is measured too.
    for (int iter = 0; iter <= kRefineMaxIterations; ++iter) {
        const SurfaceDerivatives da = a_->derivatives(x[0], x[1]);
        const SurfaceDerivatives db = b_->derivatives(x[2], x[3]);
        const math::Vec3 gap = da.point - db.point;
        const double along = dir.dot(da.point - q);
        const double residual = std::hypot(gap.length(), along);
        if (!std::isfinite(residual)) break;
        if (residual < bestResidual) {
            bestResidual = residual;
            best = (da.point + db.point) * 0.5;
        } else {
            break;  // Newton's method has stopped improving: the best point so far stands.
        }
        const double reach = std::max({1.0, da.point.length(), q.length()});
        if (residual <= kRefineRoundingUnits * std::numeric_limits<double>::epsilon() * reach) {
            break;
        }
        if (iter == kRefineMaxIterations) break;

        // J dx = -F, with F = (A - B, dir . (A - q)) and x = (uA, vA, uB, vB).
        Matrix4 m{};
        const math::Vec3 cols[4] = {da.du, da.dv, db.du * -1.0, db.dv * -1.0};
        const math::Vec3 rhs = gap * -1.0;
        for (size_t c = 0; c < 4; ++c) {
            m[0][c] = cols[c].x;
            m[1][c] = cols[c].y;
            m[2][c] = cols[c].z;
        }
        m[3][0] = dir.dot(da.du);
        m[3][1] = dir.dot(da.dv);
        m[0][4] = rhs.x;
        m[1][4] = rhs.y;
        m[2][4] = rhs.z;
        m[3][4] = -along;
        std::array<double, 4> dx{};
        if (!solve(m, dx)) break;
        for (size_t c = 0; c < 4; ++c) x[c] += dx[c];
    }
    return best;
}

CurveKind IntersectionCurve::kind() const {
    return CurveKind::Intersection;
}

math::Vec3 IntersectionCurve::evaluate(double t) const {
    return fit_->evaluate(t);
}

CurveDerivatives IntersectionCurve::derivatives(double t) const {
    return fit_->derivatives(t);
}

Interval IntersectionCurve::range() const {
    return fit_->range();
}

bool IntersectionCurve::periodic() const {
    return false;
}

double IntersectionCurve::closestParameter(const math::Vec3& point) const {
    // The knots nearer the point than both their neighbours, the nearest kClosestStarts of them:
    // each has the curve's nearest point in one of the two spans beside it, or none does.
    std::array<std::pair<double, size_t>, kClosestStarts> starts;
    starts.fill({std::numeric_limits<double>::infinity(), 0});
    const auto away = [&](size_t i) { return (knots_[i].second - point).lengthSquared(); };
    double before = std::numeric_limits<double>::infinity();
    double here = away(0);
    for (size_t i = 0; i < knots_.size(); ++i) {
        const double after =
            i + 1 < knots_.size() ? away(i + 1) : std::numeric_limits<double>::infinity();
        if (here <= before && here <= after && here < starts.back().first) {
            starts.back() = {here, i};
            std::sort(starts.begin(), starts.end());
        }
        before = here;
        here = after;
    }
    double best = knots_[starts.front().second].first;
    double nearest = starts.front().first;
    for (const auto& [distance, i] : starts) {
        if (!std::isfinite(distance)) break;
        const double t = nearestBetween(point, knots_[i > 0 ? i - 1 : i].first, knots_[i].first,
                                        knots_[std::min(i + 1, knots_.size() - 1)].first);
        const double d = (fit_->evaluate(t) - point).lengthSquared();
        if (d < nearest) {
            nearest = d;
            best = t;
        }
    }
    return best;
}

double IntersectionCurve::nearestBetween(const math::Vec3& point, double lo, double t,
                                         double hi) const {
    // The zero of (C(t) - P) . C'(t) in [lo, hi], where it falls before the nearest point and
    // rises after it: Newton's method, held between the last two places it was seen on either side.
    for (int i = 0; i < kClosestMaxIterations; ++i) {
        const CurveDerivatives d = fit_->derivatives(t);
        const math::Vec3 off = d.point - point;
        const double slope = off.dot(d.d1);
        if (slope > 0.0) {
            hi = t;
        } else if (slope < 0.0) {
            lo = t;
        } else if (d.d1.lengthSquared() > 0.0) {
            return t;
        }
        const double bend = d.d1.dot(d.d1) + off.dot(d.d2);
        double next = t - slope / bend;
        if (!(bend > 0.0) || !(next > lo) || !(next < hi)) next = 0.5 * (lo + hi);
        if (!(next > lo) || !(next < hi) || next == t) return t;
        const double step = std::abs(next - t);
        t = next;
        if (step <= kClosestStep * (hi - lo) + std::numeric_limits<double>::epsilon() * std::abs(t))
            return t;
    }
    return t;
}

std::unique_ptr<Curve3> IntersectionCurve::transformed(const math::Mat4& m) const {
    std::unique_ptr<Curve3> movedFit = fit_->transformed(m);
    if (dynamic_cast<NurbsCurve*>(movedFit.get()) == nullptr) {
        throw std::logic_error("NurbsCurve::transformed gave a curve that is not a NurbsCurve");
    }
    std::shared_ptr<const NurbsCurve> fit(static_cast<NurbsCurve*>(movedFit.release()));
    return std::make_unique<IntersectionCurve>(std::shared_ptr<const Surface>(a_->transformed(m)),
                                               std::shared_ptr<const Surface>(b_->transformed(m)),
                                               std::move(fit), onA_, onB_,
                                               tolerance_ * Frame::scaleOf(m));
}

std::shared_ptr<NurbsCurve> IntersectionCurve::toNurbs(double t0, double t1) const {
    return fit_->toNurbs(t0, t1);
}

std::shared_ptr<const IntersectionCurve> IntersectionCurve::onSurfaces(
    std::shared_ptr<const Surface> a, std::shared_ptr<const Surface> b) const {
    return std::make_shared<IntersectionCurve>(std::move(a), std::move(b), fit_, onA_, onB_,
                                               tolerance_);
}

std::shared_ptr<const IntersectionCurve> joined(const IntersectionStretch& first,
                                                const IntersectionStretch& second,
                                                double tolerance) {
    const IntersectionCurve& a = *first.curve;
    const IntersectionCurve& b = *second.curve;
    const bool swapped = a.surfaceA() != b.surfaceA();
    if (a.surfaceA() != (swapped ? b.surfaceB() : b.surfaceA()) ||
        a.surfaceB() != (swapped ? b.surfaceA() : b.surfaceB())) {
        return nullptr;
    }
    const NurbsCurve& one = *a.fit();
    const NurbsCurve& two = *b.fit();
    const int degree = one.degree();
    if (two.degree() != degree || !isPlain(one) || !isPlain(two)) return nullptr;
    const auto within = [](const NurbsCurve& c, const IntersectionStretch& s) {
        return std::min(s.from, s.to) >= c.tMin() && std::max(s.from, s.to) <= c.tMax();
    };
    if (first.from == first.to || second.from == second.to || !within(one, first) ||
        !within(two, second)) {
        return nullptr;
    }
    const double wayOne = first.to > first.from ? 1.0 : -1.0;
    const double wayTwo = second.to > second.from ? 1.0 : -1.0;
    const double gap = (one.evaluate(first.to) - two.evaluate(second.from)).length();
    if (!(gap <= tolerance)) return nullptr;
    const math::Vec3 before = one.derivative(first.to) * wayOne;
    const math::Vec3 after = two.derivative(second.from) * wayTwo;
    if (!(before.dot(after) > kSameWay * before.length() * after.length())) return nullptr;
    const double on = wayOne * first.to - wayTwo * second.from;
    auto onA = courseEndToEnd(*a.surfaceA(), *a.pcurveA(), first,
                              swapped ? *b.pcurveB() : *b.pcurveA(), second, degree, on, tolerance);
    auto onB = courseEndToEnd(*a.surfaceB(), *a.pcurveB(), first,
                              swapped ? *b.pcurveA() : *b.pcurveB(), second, degree, on, tolerance);
    if (onA == nullptr || onB == nullptr) return nullptr;
    const auto same = [](const math::Vec3& q) { return q; };
    Spline<math::Vec3> all =
        endToEnd(along<math::Vec3>(one, first.from, first.to, same),
                 along<math::Vec3>(two, second.from, second.to, same), degree, on);
    // Where it closes its ends are one point: two fits' are only near one another, and a curve is
    // taken for a closed one by them.
    double closing = (all.points.back() - all.points.front()).length();
    const bool closes =
        closing <= tolerance && (one.evaluate(first.to) - all.points.front()).length() > tolerance;
    if (closes) {
        all.points.back() = all.points.front();
    } else {
        closing = 0.0;
    }
    auto fit = std::make_shared<NurbsCurve>(std::move(all.points), std::move(all.weights),
                                            std::move(all.knots), degree);
    return std::make_shared<IntersectionCurve>(
        a.surfaceA(), a.surfaceB(), std::move(fit), std::move(onA), std::move(onB),
        std::max(a.tolerance(), b.tolerance()) + gap + closing);
}

}  // namespace hz::geo
