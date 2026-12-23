// An intersection curve moved by a matrix that is no similarity (IntersectionCurve::stretched).
//
// A typed surface has no typed form there: it becomes the B-spline it is over the curve's course,
// which any affine matrix moves exactly. Between its corners a B-spline's parameters are not the
// typed surface's (a circle's rational arcs run at their own pace), so the course is found again
// on it, at the fit's own parameter: by cubics through the feet of the fit's points and their
// rates there, each halved until it keeps to the fit.

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <limits>
#include <memory>
#include <stdexcept>
#include <utility>
#include <vector>

#include "../intersect/Fit.h"
#include "horizon/geometry/curves/Curve2D.h"
#include "horizon/geometry/curves/IntersectionCurve.h"
#include "horizon/geometry/curves/NurbsCurve.h"
#include "horizon/geometry/surfaces/AnalyticSurfaces.h"
#include "horizon/geometry/surfaces/NurbsSurface.h"
#include "horizon/math/BoundingBox.h"
#include "horizon/math/Mat4.h"
#include "horizon/math/Vec2.h"
#include "horizon/math/Vec3.h"

namespace hz::geo {

namespace {

using intersect::detail::hermite;
using intersect::detail::Knot;
using math::Vec2;
using math::Vec3;

/// A course found again keeps to this part of the curve's tolerance, or to rounding.
constexpr double kCourseShare = 0.05;
constexpr double kRounding = 1e-12;  // of the curve's size
/// The most knots a course may take, and how often one of its spans may be halved.
constexpr std::size_t kMostKnots = 4096;
constexpr int kMostHalvings = 20;
/// Where in a span the course is measured.
constexpr double kMeasureAt[] = {0.5, 0.25, 0.75};
/// A direction the surface moves in by less than this part of the other is a pole's.
constexpr double kAtPole = 1e-9;

/// The surface moved, and the curve's course on it.
struct Moved {
    std::shared_ptr<const Surface> surface;
    std::shared_ptr<const Curve2D> course;
};

/// The span a B-spline is made over for parameters from @p lo to @p hi of a surface: a margin
/// beside them, at most a whole @p period where it closes, and within its @p range where not.
Interval spanOver(double lo, double hi, double period, const Interval& range) {
    constexpr double kMargin = 0.1;
    const double width = hi - lo;
    if (period > 0.0) {
        if (width >= period * (1.0 - 1e-9)) return {lo, lo + period};
        const double margin =
            std::min(kMargin * std::max(width, 0.01 * period), 0.5 * (period - width));
        return {lo - margin, hi + margin};
    }
    const double margin = width > 0.0 ? kMargin * width : 1.0;
    return {std::max(lo - margin, range.min), std::min(hi + margin, range.max)};
}

/// The B-spline @p s is over the course @p on of a curve over @p t. Throws where it has none.
std::shared_ptr<const NurbsSurface> splineOver(const Surface& s, const Curve2D& on,
                                               const Interval& t) {
    constexpr int kSamples = 256;
    Vec2 lo(std::numeric_limits<double>::infinity(), std::numeric_limits<double>::infinity());
    Vec2 hi = lo * -1.0;
    for (int i = 0; i <= kSamples; ++i) {
        const Vec2 uv = on.evaluate(t.min + (t.max - t.min) * i / kSamples);
        lo = {std::min(lo.x, uv.x), std::min(lo.y, uv.y)};
        hi = {std::max(hi.x, uv.x), std::max(hi.y, uv.y)};
    }
    const auto periodOf = [](bool periodic, const Interval& r) {
        return periodic ? r.max - r.min : 0.0;
    };
    const Interval u = spanOver(lo.x, hi.x, periodOf(s.periodicU(), s.uRange()), s.uRange());
    Interval v = spanOver(lo.y, hi.y, periodOf(s.periodicV(), s.vRange()), s.vRange());
    if (const auto* cone = dynamic_cast<const Cone*>(&s)) {
        // A cone's stops at its apex: past it, it would fold through onto the other half.
        const double slope = cone->axialScale() * std::tan(cone->halfAngle());
        if (slope != 0.0) {
            const double apex = -cone->radius() / slope;
            if (0.5 * (lo.y + hi.y) > apex) {
                v.min = std::max(v.min, apex);
            } else {
                v.max = std::min(v.max, apex);
            }
        }
    }
    return s.toNurbs(u.min, u.max, v.min, v.max);
}

/// The course of @p fit on @p s, which its course @p was on the typed surface it was made from is
/// near, at the fit's own parameter. Null where it cannot be followed to within @p tolerance.
std::shared_ptr<const Curve2D> courseOn(const NurbsSurface& s, const Curve2D& was,
                                        const NurbsCurve& fit, double tolerance) {
    const double allowed = std::max(
        kCourseShare * tolerance, kRounding * [&] {
            math::BoundingBox box;
            for (const Vec3& p : fit.controlPoints()) box.expand(p);
            return (box.max() - box.min()).length() + box.max().length();
        }());
    const auto bring = [](double x, double near, const Interval& range, bool periodic) {
        const double period = range.max - range.min;
        return periodic ? x + period * std::round((near - x) / period) : x;
    };
    const auto at = [&](double t) {
        const CurveDerivatives c = fit.derivatives(t);
        const Vec2 near = was.evaluate(t);
        const auto [u, v] = s.project(c.point, near.x, near.y);
        const SurfacePoint here = s.evaluateWithDerivatives(u, v);
        const double uu = here.du.dot(here.du);
        const double uv = here.du.dot(here.dv);
        const double vv = here.dv.dot(here.dv);
        const double alongU = c.d1.dot(here.du);
        const double alongV = c.d1.dot(here.dv);
        const double det = uu * vv - uv * uv;
        Knot<Vec2> k;
        k.t = t;
        k.value = {bring(u, near.x, s.uRange(), s.periodicU()),
                   bring(v, near.y, s.vRange(), s.periodicV())};
        if (det > kAtPole * kAtPole * uu * vv && uu > kAtPole * kAtPole * vv) {
            k.slope = {(vv * alongU - uv * alongV) / det, (uu * alongV - uv * alongU) / det};
        } else {
            // Round a pole u has no rate of its own (settlePole).
            k.slope = {std::numeric_limits<double>::quiet_NaN(), vv > 0.0 ? alongV / vv : 0.0};
        }
        return k;
    };
    const auto off = [&](const Knot<Vec2>& a, const Knot<Vec2>& b) {
        double most = 0.0;
        for (const double f : kMeasureAt) {
            const Vec2 uv = hermite(a, b, f);
            const Vec3 c = fit.evaluate(a.t + (b.t - a.t) * f);
            const Vec3 on = s.evaluate(uv.x, uv.y);
            const auto [u, v] = s.project(c, uv.x, uv.y);
            most = std::max(most, (on - s.evaluate(u, v)).length());
        }
        return most;
    };
    std::vector<Knot<Vec2>> done;
    std::vector<std::pair<Knot<Vec2>, int>> ahead;
    const Interval range = fit.range();
    for (auto k = fit.knots().rbegin(); k != fit.knots().rend(); ++k) {
        if (*k < range.min || *k > range.max) continue;
        if (ahead.empty() || *k < ahead.back().first.t) ahead.emplace_back(at(*k), 0);
    }
    done.push_back(ahead.back().first);
    ahead.pop_back();
    while (!ahead.empty()) {
        Knot<Vec2> from = done.back();
        Knot<Vec2> to = ahead.back().first;
        const int halved = ahead.back().second;
        intersect::detail::settlePole(from, to);
        const double strays = off(from, to);
        if (strays <= allowed) {
            done.back() = from;
            done.push_back(to);
            ahead.pop_back();
            continue;
        }
        if (halved == kMostHalvings || done.size() + ahead.size() >= kMostKnots ||
            !std::isfinite(strays)) {
            return nullptr;
        }
        ahead.back().second = halved + 1;
        ahead.emplace_back(at(0.5 * (from.t + to.t)), halved + 1);
    }
    return intersect::detail::splineOf(done);
}

/// @p s moved by @p m, and the course @p on of the curve @p moved is moved from, on it.
Moved move(const std::shared_ptr<const Surface>& s, const std::shared_ptr<const Curve2D>& on,
           const NurbsCurve& moved, const math::Mat4& m, double tolerance) {
    if (s->kind() == SurfaceKind::Nurbs) {
        return {std::shared_ptr<const Surface>(s->transformed(m)), on};
    }
    const std::unique_ptr<Surface> there = splineOver(*s, *on, moved.range())->transformed(m);
    const auto surface = std::make_shared<NurbsSurface>(dynamic_cast<const NurbsSurface&>(*there));
    return {surface, courseOn(*surface, *on, moved, tolerance)};
}

}  // namespace

std::shared_ptr<const IntersectionCurve> IntersectionCurve::stretched(const math::Mat4& m,
                                                                      double most) const {
    const double tolerance = tolerance_ * most;
    try {
        const std::unique_ptr<Curve3> there = fit_->transformed(m);
        const auto fit = std::make_shared<NurbsCurve>(dynamic_cast<const NurbsCurve&>(*there));
        Moved a = move(a_, onA_, *fit, m, tolerance);
        Moved b = move(b_, onB_, *fit, m, tolerance);
        if (a.course == nullptr || b.course == nullptr) return nullptr;
        return std::make_shared<IntersectionCurve>(std::move(a.surface), std::move(b.surface), fit,
                                                   std::move(a.course), std::move(b.course),
                                                   tolerance);
    } catch (const std::invalid_argument&) {
        return nullptr;  // a surface with no B-spline over the course
    }
}

}  // namespace hz::geo
