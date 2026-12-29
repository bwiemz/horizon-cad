#include "Meets.h"

#include <algorithm>
#include <cmath>

#include "../ProfileCurves.h"
#include "../exactblend/Through.h"
#include "../exactboolean/Places.h"
#include "Winding.h"

namespace hz::model::exact {

using math::Vec2;
using math::Vec3;

namespace {

Vec2 leftOf(const Vec2& way) {
    return {-way.y, way.x};
}

}  // namespace

Vec2 Going::beside(double left) const {
    return at + leftOf(way) * left;
}

Going goingAt(const PathCurve& curve, double along) {
    Going going;
    if (curve.kind != PathCurve::Kind::Spline) {
        going.at = curve.at(along);
        going.way = curve.way(along);
    }
    switch (curve.kind) {
        case PathCurve::Kind::Line:
            going.speed = curve.from.distanceTo(curve.to);
            break;
        case PathCurve::Kind::Arc:
            going.speed = curve.radius * std::abs(curve.turn);
            going.bend = (curve.turn > 0.0 ? 1.0 : -1.0) / curve.radius;
            break;
        case PathCurve::Kind::Spline: {
            const Jet jet = jetAt(curve, along);
            going.at = jet.at;
            going.speed = jet.d1.length();
            if (!(going.speed > 0.0)) break;
            going.way = jet.d1 / going.speed;
            going.bend = jet.d1.cross(jet.d2) / (going.speed * going.speed * going.speed);
            break;
        }
    }
    return going;
}

InsideOf::InsideOf(const PathCurve* before, const PathCurve* after, const Vec2& lean, double near)
    : m_before(before),
      m_after(after),
      m_lean(lean),
      m_near(near),
      m_corner(after != nullptr ? goingAt(*after, 0.0) : goingAt(*before, 1.0)) {}

void InsideOf::refuse() const {
    throw Refusal{"the path turns too sharply at " + describePoint(m_corner.at) +
                  " for the curve beside it"};
}

bool InsideOf::find(const Vec2& p, Halt& halt) const {
    constexpr int kMost = 20;
    double last = 1.0;
    for (int i = 0; i < kMost; ++i) {
        double by = 0.0;
        if (m_before != nullptr && m_after != nullptr) {
            const Going one = goingAt(*m_before, 1.0 - halt.before);
            const Going other = goingAt(*m_after, halt.after);
            const Vec2 off = one.beside(p.x) - other.beside(p.x);
            // Less of the one goes back along it; more of the other goes on.
            const Vec2 a = one.goes(p.x) * -1.0, b = other.goes(p.x) * -1.0;
            const double area = a.cross(b);
            if (area == 0.0) return false;
            const double before = -off.cross(b) / area, after = -a.cross(off) / area;
            halt.before += before;
            halt.after += after;
            halt.at = (one.beside(p.x) + other.beside(p.x)) * 0.5;
            by = std::max(std::abs(before), std::abs(after));
        } else {
            double& part = m_after != nullptr ? halt.after : halt.before;
            const double way = m_after != nullptr ? 1.0 : -1.0;
            const Going here =
                m_after != nullptr ? goingAt(*m_after, part) : goingAt(*m_before, 1.0 - part);
            halt.at = here.beside(p.x);
            const Vec2 past = m_corner.way - leftOf(m_corner.way) * m_lean.x;
            const double off = past.dot(halt.at - m_corner.at) - m_lean.y * p.y;
            const double goes = past.dot(here.goes(p.x)) * way;
            if (goes == 0.0) return false;
            by = off / goes;
            part -= by;
            by = std::abs(by);
        }
        if (!std::isfinite(by) || by > 0.25) return false;
        // Where the two ways hardly turn from one another, rounding moves the place along both by
        // that much more: it is found once it comes no nearer.
        if (by < 1e-15 || (by < 1e-8 && by >= 0.5 * last)) return true;
        last = by;
    }
    return false;
}

Halt InsideOf::stopOf(const Vec2& p) const {
    // From the path itself, which stops at the corner, on out to the place.
    // Neither way is gone back along, but by as much as a place beside the corner may be past it.
    const auto isOn = [&](const PathCurve* way, double by) {
        return way == nullptr || by * way->length() > -2.0 * m_near;
    };
    const auto isPast = [](const PathCurve* way, double by) {
        return way != nullptr && way->kind != PathCurve::Kind::Line && by > 1.0;
    };
    Halt halt;
    halt.at = m_corner.at;
    double at = 0.0, step = 0.125;
    while (at < 1.0) {
        const double to = std::min(1.0, at + step);
        Halt next = halt;
        if (at > 0.0) {
            next.before *= to / at;
            next.after *= to / at;
        }
        if (find(p * to, next) && isOn(m_before, next.before) && isOn(m_after, next.after)) {
            // A line may go on for longer at its other end: that is seen once both are known.
            if (isPast(m_before, next.before) || isPast(m_after, next.after)) refuse();
            halt = next;
            at = to;
            step = std::min(2.0 * step, 0.25);
            continue;
        }
        step *= 0.5;
        if (step < 1e-4) refuse();
    }
    halt.before = std::max(halt.before, 0.0);
    halt.after = std::max(halt.after, 0.0);
    return halt;
}

std::shared_ptr<const geo::NurbsCurve> InsideOf::curveOf(const std::function<Vec2(double)>& p,
                                                         double from, double to,
                                                         double close) const {
    return curveThrough(
        [&](double along) {
            const Vec2 place = p(along);
            const Vec2 at = stopOf(place).at;
            return Vec3{at.x, at.y, place.y};
        },
        {from, to, {}, std::nullopt}, close);
}

}  // namespace hz::model::exact
