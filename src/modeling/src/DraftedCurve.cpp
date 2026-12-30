#include "horizon/modeling/DraftedCurve.h"

#include <algorithm>
#include <cmath>
#include <utility>
#include <vector>

#include "horizon/drafting/DraftArc.h"
#include "horizon/drafting/DraftCircle.h"
#include "horizon/drafting/DraftEllipse.h"
#include "horizon/drafting/DraftLine.h"
#include "horizon/drafting/DraftPolyline.h"
#include "horizon/drafting/DraftSpline.h"
#include "horizon/geometry/curves/AnalyticCurves.h"
#include "horizon/geometry/curves/NurbsCurve.h"
#include "horizon/math/Constants.h"
#include "horizon/math/MathUtils.h"
#include "horizon/math/Vec2.h"
#include "horizon/math/Vec3.h"

namespace hz::model {

using math::Vec2;
using math::Vec3;

namespace {

/// A turn, but for what rounding takes off it.
constexpr double kOnceRound = math::kTwoPi * (1.0 - 1e-12);

Vec2 flatOf(const Vec3& p) {
    return {p.x, p.y};
}

/// Whether @p frame's angles go counter-clockwise.
bool isCounterClockwise(const geo::Frame& frame) {
    return frame.x.x * frame.y.y - frame.x.y * frame.y.x > 0.0;
}

double angleOf(const Vec3& way) {
    return std::atan2(way.y, way.x);
}

std::shared_ptr<draft::DraftEntity> draftedCircle(const geo::CircleCurve& circle, double t0,
                                                  double t1) {
    const geo::Frame& frame = circle.frame();
    const Vec2 centre = flatOf(frame.origin);
    if (t1 - t0 >= kOnceRound) {
        return std::make_shared<draft::DraftCircle>(centre, circle.radius());
    }
    const double zero = angleOf(frame.x);
    const double from = isCounterClockwise(frame) ? zero + t0 : zero - t1;
    return std::make_shared<draft::DraftArc>(centre, circle.radius(), math::normalizeAngle(from),
                                             math::normalizeAngle(from + (t1 - t0)));
}

std::shared_ptr<draft::DraftEntity> draftedEllipse(const geo::EllipseCurve& ellipse, double t0,
                                                   double t1) {
    const geo::Frame& frame = ellipse.frame();
    // Its angle from the longer axis, counter-clockwise.
    double from = isCounterClockwise(frame) ? t0 : -t1;
    double axis = angleOf(frame.x);
    double major = ellipse.majorRadius();
    double minor = ellipse.minorRadius();
    if (major < minor) {
        std::swap(major, minor);
        axis += math::kHalfPi;
        from -= math::kHalfPi;
    }
    auto drawn = std::make_shared<draft::DraftEllipse>(flatOf(frame.origin), major, minor, axis);
    if (t1 - t0 < kOnceRound) drawn->setPart(from, t1 - t0);
    return drawn;
}

/// Short lines along @p curve, which no drawn spline can be: one of a very high degree, or in two
/// pieces that meet.
std::shared_ptr<draft::DraftEntity> draftedInLines(const geo::NurbsCurve& curve) {
    double size = 0.0;
    for (const Vec3& p : curve.controlPoints()) {
        size = std::max(size, (p - curve.controlPoints().front()).length());
    }
    std::vector<Vec2> points;
    for (const Vec3& p : curve.tessellate(1e-5 * size)) points.push_back(flatOf(p));
    return points.size() < 2 ? nullptr : std::make_shared<draft::DraftPolyline>(points, false);
}

std::shared_ptr<draft::DraftEntity> draftedSpline(const geo::NurbsCurve& curve) {
    std::vector<Vec2> points;
    points.reserve(curve.controlPoints().size());
    for (const Vec3& p : curve.controlPoints()) points.push_back(flatOf(p));
    const std::vector<double>& weights = curve.weights();
    const bool isRational =
        std::any_of(weights.begin(), weights.end(), [&](double w) { return w != weights.front(); });
    auto made = draft::DraftSpline::onKnots(points, isRational ? weights : std::vector<double>{},
                                            curve.degree(), curve.knots());
    if (made) return made;
    return draftedInLines(curve);
}

}  // namespace

std::shared_ptr<draft::DraftEntity> draftedCurve(const geo::Curve3& flat, double t0, double t1) {
    switch (flat.kind()) {
        case geo::CurveKind::Line:
            return std::make_shared<draft::DraftLine>(flatOf(flat.evaluate(t0)),
                                                      flatOf(flat.evaluate(t1)));
        case geo::CurveKind::Circle:
            return draftedCircle(static_cast<const geo::CircleCurve&>(flat), t0, t1);
        case geo::CurveKind::Ellipse:
            return draftedEllipse(static_cast<const geo::EllipseCurve&>(flat), t0, t1);
        case geo::CurveKind::Nurbs:
        case geo::CurveKind::Intersection:
            break;
    }
    const auto spline = flat.toNurbs(t0, t1);
    return spline ? draftedSpline(*spline) : nullptr;
}

}  // namespace hz::model
