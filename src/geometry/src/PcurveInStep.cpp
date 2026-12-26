// Laying a pcurve out by its curve's own parameter. See pcurveInStep in Pcurve.h.

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <limits>
#include <memory>
#include <optional>
#include <utility>
#include <vector>

#include "horizon/geometry/Pcurve.h"
#include "intersect/Fit.h"

namespace hz::geo {

namespace {

using intersect::detail::hermite;
using intersect::detail::Knot;
using math::Vec2;
using math::Vec3;

/// The even places the two are followed to and compared at, and of those the cubics start between.
constexpr int kPlaces = 64;
constexpr int kFirstSpans = 8;
constexpr double kGolden = 0.6180339887498949;
/// A span is halved this many times at most, and the cubics are this many.
constexpr int kMaxHalvings = 40;
constexpr std::size_t kMostSpans = 4096;
/// A step to a place that is farther from where its start's rate says than this fraction of its
/// length is made in halves.
constexpr double kSureStep = 0.25;
/// A step in (u, v) longer than this fraction of the surface's range is no small correction, but
/// the turning of a u that means nothing, at a pole.
constexpr double kPoleTurn = 0.01;
/// Newton's steps to a place, and the last one's length as a fraction of the pcurve's range.
constexpr int kNewtonSteps = 30;
constexpr double kLastStep = 1e-12;
/// Its last step to the curve, as a part of the tolerance.
constexpr double kLastPart = 1e-3;

/// Where the pcurve is beside the curve's point at t: there its own parameter is s. And where the
/// course is to be there.
struct Foot {
    double t = 0.0;
    double s = 0.0;
    double rate = 0.0;  ///< ds/dt
    Knot<Vec2> place;
};

class Walk {
public:
    /// @p byCurve: the course is to be where the surface is nearest the curve, the pcurve only
    /// showing the way; else on the pcurve itself.
    Walk(const Surface& surface, const Pcurve& along, const Curve3& curve, double tolerance,
         bool byCurve)
        : surface_(surface),
          along_(along),
          curve_(curve),
          byCurve_(byCurve),
          low_(std::min(along.start, along.end)),
          high_(std::max(along.start, along.end)),
          tolerance_(tolerance) {}

    /// The place beside the curve's point at @p t nearest @p guess, or at @p end where that is
    /// known. Nothing where the pcurve stands still there, or none is found.
    std::optional<Foot> at(double t, double guess, const double* end = nullptr) const {
        const CurveDerivatives d = curve_.derivatives(t);
        double s = end != nullptr ? *end : std::clamp(guess, low_, high_);
        for (int i = 0; i < kNewtonSteps; ++i) {
            const Vec2 uv = along_.curve->evaluate(s);
            const Vec2 slope = along_.curve->derivative(s);
            const SurfaceDerivatives on = surface_.derivatives(uv.x, uv.y);
            const Vec3 way = on.du * slope.x + on.dv * slope.y;
            const double square = way.dot(way);
            if (!(square > 0.0)) return std::nullopt;
            const double next =
                end != nullptr
                    ? s
                    : std::clamp(s + (d.point - on.point).dot(way) / square, low_, high_);
            const bool there = std::abs(next - s) <= kLastStep * (high_ - low_);
            s = next;
            if (there) {
                const double rate = d.d1.dot(way) / square;
                if (!std::isfinite(rate)) return std::nullopt;
                Foot foot{t, s, rate, {t, uv, slope * rate}};
                if (byCurve_) toCurve(d, foot.place);
                return foot;
            }
        }
        return std::nullopt;
    }

    /// The place at @p t from the one at @p from, a step away or, where the way bends, several.
    std::optional<Foot> onward(const Foot& from, double t, int halvings = 0) const {
        const double guess = from.s + from.rate * (t - from.t);
        const std::optional<Foot> to = at(t, guess);
        if (to && std::abs(to->s - guess) <= kSureStep * std::abs(guess - from.s)) return to;
        if (halvings == kMaxHalvings) return std::nullopt;
        const std::optional<Foot> middle = onward(from, 0.5 * (from.t + t), halvings + 1);
        return middle ? onward(*middle, t, halvings + 1) : std::nullopt;
    }

    /// The place the part @p f of the way from @p a to @p b.
    std::optional<Foot> between(const Foot& a, const Foot& b, double f) const {
        return at(a.t + f * (b.t - a.t),
                  hermite(Knot<double>{a.t, a.s, a.rate}, Knot<double>{b.t, b.s, b.rate}, f));
    }

    Vec3 on(const Vec2& uv) const { return surface_.evaluate(uv.x, uv.y); }
    Vec3 on(double s) const { return on(along_.curve->evaluate(s)); }

    /// Adds to @p knots the cubics from @p a, its last, to @p b that keep to the pcurve, and to
    /// @p worst how far they stray. False where they cannot.
    bool lay(const Foot& a, const Foot& b, std::vector<Knot<Vec2>>& knots, double& worst,
             int halvings = 0) const {
        const Knot<Vec2>& from = a.place;
        const Knot<Vec2>& to = b.place;
        const std::optional<Foot> middle = between(a, b, 0.5);
        if (!middle) return false;
        const auto strayAt = [&](double f, const Foot& foot) {
            return (on(hermite(from, to, f)) - on(foot.place.value)).length();
        };
        double strays = strayAt(0.5, *middle);
        for (const double f : {0.25, 0.75}) {
            const std::optional<Foot> foot = between(a, b, f);
            if (!foot) return false;
            strays = std::max(strays, strayAt(f, *foot));
        }
        if (strays <= tolerance_) {
            worst = std::max(worst, strays);
            knots.push_back(to);
            return knots.size() <= kMostSpans;
        }
        return halvings < kMaxHalvings && lay(a, *middle, knots, worst, halvings + 1) &&
               lay(*middle, b, knots, worst, halvings + 1);
    }

private:
    /// Moves @p place, beside the curve's point and rate @p d, to where the surface is nearest that
    /// point. As it is where that is no small step: at a pole.
    void toCurve(const CurveDerivatives& d, Knot<Vec2>& place) const {
        const Interval us = surface_.uRange();
        const Interval vs = surface_.vRange();
        // A B-spline surface ends at its range, but where it closes: past its join a course goes
        // on.
        const bool bounded = surface_.kind() == SurfaceKind::Nurbs;
        const bool endsU = bounded && !surface_.periodicU();
        const bool endsV = bounded && !surface_.periodicV();
        const double away = (d.point - on(place.value)).length();
        Vec2 uv = place.value;
        for (int i = 0; i < kNewtonSteps; ++i) {
            const SurfaceDerivatives here = surface_.derivatives(uv.x, uv.y);
            const double uu = here.du.dot(here.du);
            const double uv2 = here.du.dot(here.dv);
            const double vv = here.dv.dot(here.dv);
            const double det = uu * vv - uv2 * uv2;
            if (!(det > 0.0)) return;
            const auto solve = [&](const Vec3& by) {
                const double u = here.du.dot(by);
                const double v = here.dv.dot(by);
                return Vec2((u * vv - v * uv2) / det, (v * uu - u * uv2) / det);
            };
            Vec2 next = uv + solve(d.point - here.point);
            if (endsU) next.x = std::clamp(next.x, us.min, us.max);
            if (endsV) next.y = std::clamp(next.y, vs.min, vs.max);
            const Vec2 moved = next - place.value;
            if (!(std::abs(moved.x) <= kPoleTurn * (us.max - us.min) &&
                  std::abs(moved.y) <= kPoleTurn * (vs.max - vs.min))) {
                return;
            }
            const double step = (here.du * (next.x - uv.x) + here.dv * (next.y - uv.y)).length();
            uv = next;
            if (step <= kLastPart * tolerance_) {
                // Nearest, it is no farther off than the pcurve is.
                if (!((d.point - on(uv)).length() <= away + tolerance_)) return;
                place.value = uv;
                place.slope = solve(d.d1);
                // As the surface bends under a point off it, the place beside it moves the faster
                // or the slower.
                const Vec3 off = d.point - here.point;
                const double bentU = uu - here.duu.dot(off);
                const double bentUV = uv2 - here.duv.dot(off);
                const double bentV = vv - here.dvv.dot(off);
                const double bent = bentU * bentV - bentUV * bentUV;
                if (bent > 0.0) {
                    const double u = here.du.dot(d.d1);
                    const double v = here.dv.dot(d.d1);
                    place.slope =
                        Vec2((u * bentV - v * bentUV) / bent, (v * bentU - u * bentUV) / bent);
                }
                return;
            }
        }
    }

    const Surface& surface_;
    const Pcurve& along_;
    const Curve3& curve_;
    bool byCurve_;
    double low_, high_;
    double tolerance_;
};

/// pcurveInStep, by @p walk.
Pcurve inStep(const Walk& walk, const Pcurve& along, double t0, double t1, double tolerance) {
    Pcurve none;
    none.deviation = none.standOff = std::numeric_limits<double>::infinity();
    // From the smaller t to the larger.
    std::array<std::pair<double, double>, 2> ends = {std::pair{t0, along.start},
                                                     std::pair{t1, along.end}};
    if (t1 < t0) std::swap(ends[0], ends[1]);
    const auto [low, atLow] = ends[0];
    const auto [high, atHigh] = ends[1];

    std::vector<Foot> feet;
    double apart = 0.0;  // how far from being in step it is as given
    const std::optional<Foot> first = walk.at(low, atLow, &atLow);
    if (first) feet.push_back(*first);
    for (int i = 1; first && i <= kPlaces; ++i) {
        const double f = static_cast<double>(i) / kPlaces;
        const double t = i < kPlaces ? low + f * (high - low) : high;
        std::optional<Foot> foot = walk.onward(feet.back(), t);
        if (foot && i == kPlaces) {
            // It is to come to its end there, and not to a place on the way.
            const Vec3 at = walk.on(foot->s);
            const bool came = (at - walk.on(atHigh)).length() <=
                              tolerance + 0.5 * (at - walk.on(feet.back().s)).length();
            foot = came ? walk.at(high, atHigh, &atHigh) : std::nullopt;
        }
        if (!foot) break;
        // At a place between the two as well, a different part of the way each time: a fit to even
        // places is right at each of them.
        const std::optional<Foot> between =
            walk.between(feet.back(), *foot, std::fmod(i * kGolden, 1.0));
        if (!between) break;
        for (const Foot& at : {*between, *foot}) {
            const double s = atLow + (at.t - low) / (high - low) * (atHigh - atLow);
            apart = std::max(apart, (walk.on(s) - walk.on(at.place.value)).length());
        }
        feet.push_back(*foot);
    }
    if (feet.size() != kPlaces + 1) {
        none.problem = "it cannot be followed along its curve";
        return none;
    }
    Pcurve laid = along;
    laid.deviation = laid.standOff = apart;
    if (apart <= tolerance) return laid;

    std::vector<Knot<Vec2>> knots = {feet.front().place};
    double worst = 0.0;
    constexpr int kSpan = kPlaces / kFirstSpans;
    for (std::size_t i = 0; i < kPlaces; i += kSpan) {
        if (!walk.lay(feet[i], feet[i + kSpan], knots, worst)) {
            none.problem = "no cubics lay it out by its curve's parameter";
            return none;
        }
    }
    laid.curve = intersect::detail::splineOf(knots);
    laid.start = t0;
    laid.end = t1;
    laid.deviation = laid.standOff = worst;
    return laid;
}

}  // namespace

Pcurve pcurveInStep(const Surface& surface, const Pcurve& along, const Curve3& curve, double t0,
                    double t1, double tolerance) {
    if (along.curve == nullptr || !std::isfinite(t0) || !std::isfinite(t1) || t0 == t1 ||
        along.start == along.end) {
        Pcurve none;
        none.deviation = none.standOff = std::numeric_limits<double>::infinity();
        none.problem = "it has no length";
        return none;
    }
    Pcurve laid = inStep(Walk(surface, along, curve, tolerance, true), along, t0, t1, tolerance);
    if (laid.curve != nullptr) return laid;
    // Beside a pole the curve, off it by no more than its tolerance, can turn where the course goes
    // straight in.
    return inStep(Walk(surface, along, curve, tolerance, false), along, t0, t1, tolerance);
}

}  // namespace hz::geo
