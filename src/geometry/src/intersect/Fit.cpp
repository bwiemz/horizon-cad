// Fitting by cubics through exact points and derivatives (exact kernel, stage 4). See Fit.h.

#include "Fit.h"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <functional>
#include <limits>
#include <memory>
#include <numbers>
#include <optional>
#include <string>
#include <utility>
#include <vector>

#include "Clip.h"
#include "TouchingRule.h"
#include "horizon/geometry/surfaces/AnalyticSurfaces.h"
#include "horizon/geometry/surfaces/SignedDistance.h"

namespace hz::geo::intersect::detail {

namespace {

using math::Vec2;
using math::Vec3;

/// A fitted pcurve keeps to this fraction of the tolerance: what is left is the curve's own.
constexpr double kPcurveShare = 0.05;
/// An exact form stands no farther from the curve than the curve from the surface by more than
/// this fraction of the tolerance; one that does is a form of another curve within it (a parallel
/// for a small ellipse about an apex).
constexpr double kExactShare = 0.01;
/// A pcurve's first cubics each turn or run this many to the curve, and the most it may take.
constexpr int kFirstSpans = 8;
constexpr std::size_t kMostKnots = 4096;
/// A span is halved this many times at most: past it the parameter's rounding is reached.
constexpr int kMaxHalvings = 48;
/// The step along a curve's tangent from a pole that gives the u it leaves by, in the pole's reach.
constexpr double kPoleStep = 1e3;
/// A step of a periodic parameter under this fraction of its period is the way it went.
constexpr double kSureStep = 0.25;
/// Where in a span a fit is measured, its middle (where a cubic's error peaks) first.
constexpr double kMeasureAt[] = {0.5, 0.25, 0.75};
/// Places where a curve's stand-off from its surface is measured.
constexpr int kStandOffSamples = 16;

template <class V>
void control(const std::vector<Knot<V>>& k, std::vector<V>& points, std::vector<double>& knots) {
    points.reserve(2 * k.size());
    knots.reserve(2 * k.size() + 4);
    points.push_back(k.front().value);
    knots.assign(4, k.front().t);
    for (std::size_t i = 1; i < k.size(); ++i) {
        if (k[i].t == k[i - 1].t) {
            points.push_back(k[i].value);
            knots.push_back(k[i].t);
            continue;
        }
        const double third = (k[i].t - k[i - 1].t) / 3.0;
        points.push_back(k[i - 1].value + k[i - 1].slope * third);
        points.push_back(k[i].value - k[i].slope * third);
        const std::size_t times = i + 1 < k.size() ? 2 : 4;
        knots.insert(knots.end(), times, k[i].t);
    }
    points.push_back(k.back().value);
}

/// A curve's course in the parameters of a typed surface, at the curve's own parameter.
class Course {
public:
    /// @p pole: nearer an axis than this, a point is on the pole or the apex there.
    Course(const Surface& s, const Placer& placer, const Curve3& c, double pole)
        : s_(s), placer_(placer), c_(c), pole_(pole) {}

    /// The knot at @p t: the (u, v) of the curve's point, brought to the period of @p near, and
    /// their rates. @p inward, at an end of the curve on a pole, is +1 where the curve goes on to
    /// larger t and -1 to smaller, and 0 between its ends.
    Knot<Vec2> at(double t, const Vec2& near, int inward) const {
        const CurveDerivatives d = c_.derivatives(t);
        Knot<Vec2> k;
        k.t = t;
        Vec2 uv = s_.invert(d.point);
        SurfaceDerivatives at = s_.derivatives(uv.x, uv.y);
        if (inward != 0 && slow(at)) {
            // On a pole u is the one the curve leaves or comes in by: that of a step along its
            // tangent, long enough that where in the pole's reach the curve passes does not turn
            // it.
            const double speed = std::max(d.d1.length(), 1e-300);
            uv.x = s_.invert(d.point + d.d1 * (inward * kPoleStep * pole_ / speed)).x;
            at = s_.derivatives(uv.x, uv.y);
        }
        k.value = bring(uv, near);
        const double uu = at.du.dot(at.du);
        const double vv = at.dv.dot(at.dv);
        k.slope = {slow(at) ? std::numeric_limits<double>::quiet_NaN() : d.d1.dot(at.du) / uu,
                   vv > 0.0 ? d.d1.dot(at.dv) / vv : 0.0};
        return k;
    }

    /// The distance between the curve's point and the surface's under the cubic of a and b at the
    /// fraction @p f.
    double off(const Knot<Vec2>& a, const Knot<Vec2>& b, double f) const {
        const Vec2 uv = hermite(a, b, f);
        return (s_.evaluate(uv.x, uv.y) - c_.evaluate(a.t + (b.t - a.t) * f)).length();
    }

    /// Adds to @p knots the one at @p t, and those between that are needed to be sure of its
    /// period: beside a pole a parameter may turn most of a period in a short step, so each step
    /// taken is seen to be under a quarter of one on either side of its middle.
    void follow(std::vector<Knot<Vec2>>& knots, double t, int inward, int depth) const {
        const Knot<Vec2> from = knots.back();
        const double tm = 0.5 * (from.t + t);
        const Knot<Vec2> middle = at(tm, from.value, 0);
        const Knot<Vec2> to = at(t, middle.value, inward);
        if (depth < kMaxHalvings &&
            !(sure(from.value, middle.value) && sure(middle.value, to.value))) {
            follow(knots, tm, 0, depth + 1);
            follow(knots, t, inward, depth + 1);
            return;
        }
        knots.push_back(to);
    }

private:
    bool sure(const Vec2& a, const Vec2& b) const {
        return (!placer_.periodicU() || std::abs(a.x - b.x) <= kSureStep * placer_.periodOfU()) &&
               (!placer_.periodicV() || std::abs(a.y - b.y) <= kSureStep * placer_.periodOfV());
    }
    /// Whether the surface hardly moves with u there: |du| is the distance from the axis.
    bool slow(const SurfaceDerivatives& d) const { return d.du.length() <= pole_; }
    Vec2 bring(Vec2 uv, const Vec2& near) const {
        if (placer_.periodicU()) {
            uv.x += placer_.periodOfU() * std::round((near.x - uv.x) / placer_.periodOfU());
        }
        if (placer_.periodicV()) {
            uv.y += placer_.periodOfV() * std::round((near.y - uv.y) / placer_.periodOfV());
        }
        return uv;
    }

    const Surface& s_;
    const Placer& placer_;
    const Curve3& c_;
    double pole_;
};

/// How far the curve stands from the typed surface, sampled.
double standOffOf(const Surface& s, const Curve3& c, double t0, double t1) {
    std::vector<double> at;
    std::vector<double> gaps;
    double reach = 0.0;
    const auto off = [&](const Vec3& p) {
        const auto d = signedDistance(s, p);
        return d ? std::abs(*d) : std::numeric_limits<double>::infinity();
    };
    const auto gap = [&](double t) { return off(c.evaluate(t)); };
    for (int i = 0; i <= kStandOffSamples; ++i) {
        const double t = i == kStandOffSamples ? t1 : t0 + (t1 - t0) * i / kStandOffSamples;
        at.push_back(t);
        const Vec3 p = c.evaluate(t);
        gaps.push_back(off(p));
        reach = std::max(reach, p.length());
    }
    return peakOfGap(at, gaps, gap, 16.0 * std::numeric_limits<double>::epsilon() * (1.0 + reach),
                     0.0);
}

}  // namespace

void settlePole(Knot<Vec2>& a, Knot<Vec2>& b) {
    const auto settle = [&](double from, double to, double& ra, double& rb) {
        const double mean = (to - from) / (b.t - a.t);
        if (std::isnan(ra)) ra = std::isnan(rb) ? mean : 2.0 * mean - rb;
        if (std::isnan(rb)) rb = 2.0 * mean - ra;
    };
    settle(a.value.x, b.value.x, a.slope.x, b.slope.x);
    settle(a.value.y, b.value.y, a.slope.y, b.slope.y);
}

std::shared_ptr<const NurbsCurve> splineOf(const std::vector<Knot<Vec3>>& knots) {
    std::vector<Vec3> points;
    std::vector<double> u;
    control(knots, points, u);
    std::vector<double> weights(points.size(), 1.0);
    return std::make_shared<NurbsCurve>(std::move(points), std::move(weights), std::move(u), 3);
}

std::shared_ptr<const Nurbs2D> splineOf(const std::vector<Knot<Vec2>>& knots) {
    std::vector<Vec2> points;
    std::vector<double> u;
    control(knots, points, u);
    std::vector<double> weights(points.size(), 1.0);
    return std::make_shared<Nurbs2D>(std::move(points), std::move(weights), std::move(u), 3);
}

Pcurve fitPcurve(const Surface& s, const Placer& placer, const UvBox& box, const Curve3& c,
                 double t0, double t1, double tolerance, const std::string& where,
                 std::string& problem) {
    const double standOff = standOffOf(s, c, t0, t1);
    if (std::optional<Pcurve> exact = exactPcurveOn(s, c, t0, t1, tolerance);
        exact && exact->deviation <= standOff + kExactShare * tolerance) {
        exact->standOff = std::min(standOff, exact->deviation);
        Pcurve pc = intoWindow(*std::move(exact), placer, box, c, t0, t1, where, problem);
        return pc;
    }
    // From the curve's middle out to both ends.
    const double pole = kPoleReach * tolerance;
    const Course course(s, placer, c, pole);
    const double mid = 0.5 * (t0 + t1);
    Vec2 start;
    if (!placer.place(c.evaluate(mid), start)) start = s.invert(c.evaluate(mid));
    std::vector<Knot<Vec2>> knots;
    const int half = kFirstSpans / 2;
    std::vector<Knot<Vec2>> back{course.at(mid, start, 0)};
    for (int i = 1; i <= half; ++i) {
        course.follow(back, i == half ? t0 : mid - (mid - t0) * i / half, i == half ? 1 : 0, 0);
    }
    knots.assign(back.rbegin(), back.rend());
    for (int i = 1; i <= half; ++i) {
        course.follow(knots, i == half ? t1 : mid + (t1 - mid) * i / half, i == half ? -1 : 0, 0);
    }
    const double allowed =
        std::max(kPcurveShare * tolerance, 1e-15 * (1.0 + c.evaluate(mid).length()));
    // Beside a pole the curve passes within its reach, and the pcurve through it.
    const auto slack = [&](double t) {
        const Vec2 uv = s.invert(c.evaluate(t));
        return s.derivatives(uv.x, uv.y).du.length() <= 2.0 * pole ? 2.0 * pole : 0.0;
    };
    const double atStart = slack(t0);
    const double atEnd = slack(t1);
    double worst = 0.0;
    std::vector<Knot<Vec2>> done{knots.front()};
    // Each span is halved until its cubic keeps to the curve; the halves are looked at in order.
    std::vector<std::pair<Knot<Vec2>, int>> ahead;
    for (std::size_t i = knots.size() - 1; i >= 1; --i) ahead.emplace_back(knots[i], 0);
    bool full = false;
    while (!ahead.empty()) {
        Knot<Vec2>& a = done.back();
        std::pair<Knot<Vec2>, int>& next = ahead.back();
        Knot<Vec2> from = a;
        settlePole(from, next.first);
        full = full || done.size() + ahead.size() >= kMostKnots;
        const double more =
            std::max(done.size() == 1 ? atStart : 0.0, ahead.size() == 1 ? atEnd : 0.0);
        // What is let pass beside a pole is not let past the tolerance.
        const auto keeps = [&](double off) {
            return off - standOff <= allowed ||
                   (off - standOff <= allowed + more && off <= tolerance);
        };
        const bool last = next.second >= kMaxHalvings || full;
        double off = 0.0;
        for (const double f : kMeasureAt) {
            off = std::max(off, course.off(from, next.first, f));
            if (!keeps(off) && !last) break;  // halved whatever the rest of it does
        }
        if (keeps(off) || last) {
            worst = std::max(worst, off);
            a = from;
            done.push_back(next.first);
            ahead.pop_back();
            continue;
        }
        const int depth = next.second + 1;
        next.second = depth;
        // Its period is the one midway: a step is under half of one (follow()). (The cubic's own
        // middle may be turns off, beside a pole.)
        const Vec2 between = (a.value + next.first.value) * 0.5;
        // A pole's rate is settled again over the shorter span.
        if (done.size() == 1) {
            const Knot<Vec2> again = course.at(a.t, a.value, 1);
            a.slope = again.slope;
        }
        if (ahead.size() == 1)
            next.first.slope = course.at(next.first.t, next.first.value, -1).slope;
        ahead.emplace_back(course.at(0.5 * (a.t + next.first.t), between, 0), depth);
    }
    Pcurve pc;
    pc.curve = splineOf(done);
    pc.start = t0;
    pc.end = t1;
    pc.standOff = standOff;
    pc.deviation = std::max(worst, standOff);
    if (!(pc.deviation <= tolerance * (1.0 + 1e-6) + allowed)) {
        pc.problem = "the pcurve strays " + std::to_string(pc.deviation) + " from the curve";
        addProblem(problem, where + ": " + pc.problem);
    }
    if (!bringIntoBox(pc, placer, box)) addProblem(problem, where + ": its pcurve leaves the box");
    return pc;
}

}  // namespace hz::geo::intersect::detail
