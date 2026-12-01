// A NURBS curve whose ends meet, as a periodic curve (ClosedCurve.h).

#include "ClosedCurve.h"

#include <algorithm>
#include <cmath>
#include <limits>
#include <memory>

namespace hz::geo::intersect::detail {

namespace {

/// A NURBS's two ends are one point within this many units in the last place of their
/// coordinates: the rounding of evaluating the two ends of a closed net (a circle's toNurbs).
constexpr double kClosedRounding = 64.0 * std::numeric_limits<double>::epsilon();

}  // namespace

ClosedCurve::ClosedCurve(const Curve3& inner) : inner_(inner), domain_(inner.range()) {}

CurveKind ClosedCurve::kind() const {
    return inner_.kind();
}

math::Vec3 ClosedCurve::evaluate(double t) const {
    return inner_.evaluate(wrap(t));
}

CurveDerivatives ClosedCurve::derivatives(double t) const {
    return inner_.derivatives(wrap(t));
}

Interval ClosedCurve::range() const {
    return domain_;
}

bool ClosedCurve::periodic() const {
    return true;
}

double ClosedCurve::closestParameter(const math::Vec3& point) const {
    return inner_.closestParameter(point);
}

std::unique_ptr<Curve3> ClosedCurve::transformed(const math::Mat4& m) const {
    return inner_.transformed(m);
}

std::shared_ptr<NurbsCurve> ClosedCurve::toNurbs(double t0, double t1) const {
    return inner_.toNurbs(t0, t1);
}

double ClosedCurve::wrap(double t) const {
    if (t >= domain_.min && t <= domain_.max) return t;
    const double period = domain_.max - domain_.min;
    return domain_.min + std::fmod(std::fmod(t - domain_.min, period) + period, period);
}

const Curve3& unwrapped(const Curve3& c) {
    if (const auto* closed = dynamic_cast<const ClosedCurve*>(&c)) return closed->inner();
    return c;
}

bool closes(const Curve3& c) {
    if (c.periodic() || (c.kind() != CurveKind::Nurbs && c.kind() != CurveKind::Intersection)) {
        return false;
    }
    const Interval d = c.range();
    if (!std::isfinite(d.min) || !std::isfinite(d.max) || !(d.max > d.min)) return false;
    const math::Vec3 first = c.evaluate(d.min);
    const math::Vec3 last = c.evaluate(d.max);
    const double scale = 1.0 + std::max({std::abs(first.x), std::abs(first.y), std::abs(first.z),
                                         std::abs(last.x), std::abs(last.y), std::abs(last.z)});
    return (first - last).length() <= kClosedRounding * scale;
}

}  // namespace hz::geo::intersect::detail
