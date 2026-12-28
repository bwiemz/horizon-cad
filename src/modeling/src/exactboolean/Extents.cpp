#include "Extents.h"

#include <algorithm>
#include <cmath>
#include <initializer_list>
#include <limits>
#include <memory>
#include <numbers>
#include <typeinfo>
#include <utility>

#include "horizon/geometry/curves/AnalyticCurves.h"
#include "horizon/geometry/curves/Arc2D.h"
#include "horizon/geometry/curves/Circle2D.h"
#include "horizon/geometry/curves/IntersectionCurve.h"
#include "horizon/geometry/curves/Line2D.h"
#include "horizon/geometry/curves/Nurbs2D.h"

namespace hz::model::exact {

using math::BoundingBox;
using math::Vec2;
using math::Vec3;

namespace {

constexpr double kTurn = 2.0 * std::numbers::pi;

/// How many times a stretch of a B-spline is halved for its box at most.
constexpr int kMaxHalvings = 40;

/// Calls @p f with each angle of @p at + k pi that lies between @p t0 and @p t1.
template <typename F>
void eachExtreme(double at, double t0, double t1, const F& f) {
    const double lo = std::min(t0, t1);
    const double hi = std::min(std::max(t0, t1), lo + kTurn);  // once round meets them all
    if (!std::isfinite(at) || !std::isfinite(lo)) return;
    const double half = 0.5 * kTurn;
    const double first = at + std::ceil((lo - at) / half) * half;
    // Counted: an angle may be so large that a half turn more is lost in it.
    for (int k = 0; k <= 2; ++k) {
        const double t = first + k * half;
        if (t <= hi) f(t);
    }
}

/// @p box grown by @p by along each axis.
BoundingBox grownBy(const BoundingBox& box, const Vec3& by) {
    return {box.min() - by, box.max() + by};
}

BoundingBox hullOf(const geo::NurbsCurve& c) {
    BoundingBox box;
    for (const Vec3& p : c.controlPoints()) box.expand(p);
    return box;
}

/// Grows @p box to hold @p c, which it may already hold a part of: halved where its control
/// points reach out of the box by more than @p slack along an axis, until they do not or it cannot
/// be halved.
void addSpline(const geo::NurbsCurve& c, const Vec3& slack, int halvings, BoundingBox& box) {
    const double t0 = c.tMin();
    const double t1 = c.tMax();
    box.expand(c.evaluate(t0));
    box.expand(c.evaluate(t1));
    const BoundingBox hull = hullOf(c);
    if (grownBy(box, slack).contains(hull)) return;
    const double middle = 0.5 * (t0 + t1);
    if (halvings == 0 || !(middle > t0 && middle < t1)) {
        box.expand(hull);
        return;
    }
    addSpline(c.segment(t0, middle), slack, halvings - 1, box);
    addSpline(c.segment(middle, t1), slack, halvings - 1, box);
}

/// The box of @p c between two of its parameters. @p slackFor gives how much too large it may be
/// along each axis, for the box of its control points.
template <typename F>
BoundingBox splineBounds(const geo::NurbsCurve& c, double t0, double t1, const F& slackFor) {
    const double lo = std::clamp(std::min(t0, t1), c.tMin(), c.tMax());
    const double hi = std::clamp(std::max(t0, t1), c.tMin(), c.tMax());
    BoundingBox box;
    box.expand(c.evaluate(lo));
    box.expand(c.evaluate(hi));
    if (!(hi > lo)) return box;
    const geo::NurbsCurve part = c.segment(lo, hi);
    const BoundingBox hull = hullOf(part);
    const Vec3 slack = slackFor(hull);
    if (!isFinite(slack)) {
        box.expand(hull);
        return box;
    }
    addSpline(part, slack, kMaxHalvings, box);
    return grownBy(box, slack);
}

/// The box of a B-spline in space, where one length is as long along every axis.
BoundingBox splineBounds(const geo::NurbsCurve& c, double t0, double t1, double slack) {
    return splineBounds(c, t0, t1, [slack](const BoundingBox& hull) {
        const double by = slack * hull.diagonal();
        return Vec3(by, by, by);
    });
}

/// The box of centre + cos t @p x + sin t @p y.
BoundingBox conicBounds(const geo::Curve3& curve, const Vec3& x, const Vec3& y, double t0,
                        double t1) {
    BoundingBox box;
    box.expand(curve.evaluate(t0));
    box.expand(curve.evaluate(t1));
    const auto extreme = [&](double t) { box.expand(curve.evaluate(t)); };
    eachExtreme(std::atan2(y.x, x.x), t0, t1, extreme);
    eachExtreme(std::atan2(y.y, x.y), t0, t1, extreme);
    eachExtreme(std::atan2(y.z, x.z), t0, t1, extreme);
    return box;
}

const BoundingBox kNoBox;

}  // namespace

void ParameterBox::add(const Vec2& p) {
    min = {std::min(min.x, p.x), std::min(min.y, p.y)};
    max = {std::max(max.x, p.x), std::max(max.y, p.y)};
}

void ParameterBox::add(const ParameterBox& other) {
    if (other.min.x > other.max.x || other.min.y > other.max.y) return;
    add(other.min);
    add(other.max);
}

BoundingBox grown(const BoundingBox& box, double by) {
    if (!box.isValid()) return box;
    const Vec3 all(by, by, by);
    return {box.min() - all, box.max() + all};
}

bool isFinite(const Vec3& p) {
    return std::isfinite(p.x) && std::isfinite(p.y) && std::isfinite(p.z);
}

bool isFinite(const BoundingBox& box) {
    return box.isValid() && isFinite(box.min()) && isFinite(box.max()) &&
           std::isfinite(box.diagonal());
}

BoundingBox curveBounds(const geo::Curve3& curve, double t0, double t1, double slack) {
    // A box takes no notice of a coordinate that is not a number, so the ends are looked at.
    if (!std::isfinite(t0) || !std::isfinite(t1) || !isFinite(curve.evaluate(t0)) ||
        !isFinite(curve.evaluate(t1))) {
        return kNoBox;
    }
    BoundingBox box;
    switch (curve.kind()) {
        case geo::CurveKind::Line:
            box.expand(curve.evaluate(t0));
            box.expand(curve.evaluate(t1));
            break;
        case geo::CurveKind::Circle:
            if (const auto* circle = dynamic_cast<const geo::CircleCurve*>(&curve)) {
                box = conicBounds(curve, circle->frame().x, circle->frame().y, t0, t1);
            }
            break;
        case geo::CurveKind::Ellipse:
            if (const auto* ellipse = dynamic_cast<const geo::EllipseCurve*>(&curve)) {
                box = conicBounds(curve, ellipse->frame().x * ellipse->majorRadius(),
                                  ellipse->frame().y * ellipse->minorRadius(), t0, t1);
            }
            break;
        case geo::CurveKind::Nurbs:
            if (const auto* spline = dynamic_cast<const geo::NurbsCurve*>(&curve)) {
                box = splineBounds(*spline, t0, t1, slack);
            }
            break;
        case geo::CurveKind::Intersection:
            if (const auto* section = dynamic_cast<const geo::IntersectionCurve*>(&curve)) {
                box = splineBounds(*section->fit(), t0, t1, slack);
            }
            break;
    }
    return isFinite(box) ? box : kNoBox;
}

void addStretch(ParameterBox& box, const geo::Curve2D& curve, double t0, double t1,
                const Vec2& shift, double slack) {
    if (typeid(curve) == typeid(geo::Line2D))
        return;  // its ends are all there is, and most are one
    if (const auto* spline = dynamic_cast<const geo::Nurbs2D*>(&curve)) {
        // Along each axis by itself: one may be an angle and the other a length of thousands.
        const BoundingBox flat = splineBounds(
            spline->curve(), t0, t1,
            [&](const BoundingBox& hull) { return (hull.max() - hull.min()) * slack; });
        if (flat.isValid()) {
            box.add(Vec2(flat.min().x, flat.min().y) + shift);
            box.add(Vec2(flat.max().x, flat.max().y) + shift);
        }
        return;
    }
    const auto extreme = [&](double t) { box.add(curve.evaluate(t) + shift); };
    if (dynamic_cast<const geo::Circle2D*>(&curve) != nullptr) {
        eachExtreme(0.0, t0, t1, extreme);
        eachExtreme(0.25 * kTurn, t0, t1, extreme);
    } else if (const auto* arc = dynamic_cast<const geo::Arc2D*>(&curve)) {
        // Its angle runs evenly from the first of its angles to the second.
        const double from = arc->startAngle();
        const double sweep = arc->endAngle() - from;
        if (sweep == 0.0) return;
        const auto atAngle = [&](double angle) { extreme((angle - from) / sweep); };
        eachExtreme(0.0, from + t0 * sweep, from + t1 * sweep, atAngle);
        eachExtreme(0.25 * kTurn, from + t0 * sweep, from + t1 * sweep, atAngle);
    } else if (dynamic_cast<const geo::Line2D*>(&curve) == nullptr) {
        // A kind not known here bounds nothing it can prove.
        constexpr double kEverywhere = std::numeric_limits<double>::infinity();
        box.add({-kEverywhere, -kEverywhere});
        box.add({kEverywhere, kEverywhere});
    }
}

}  // namespace hz::model::exact
