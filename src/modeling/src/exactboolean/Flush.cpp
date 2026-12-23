#include "Flush.h"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <vector>

#include "Probe.h"
#include "horizon/geometry/curves/NurbsCurve.h"
#include "horizon/geometry/surfaces/NurbsSurface.h"
#include "horizon/math/Vec2.h"
#include "horizon/math/Vec3.h"

namespace hz::model::exact {

using math::Vec2;
using math::Vec3;

namespace {

/// Places looked at across a face each way, and along an edge.
constexpr int kAcross = 8;
constexpr int kAlong = 16;

/// The most that are looked at each way across a B-spline surface.
constexpr int kMostAcross = 64;

/// How much more than once round its curve an edge may seem to run by rounding.
constexpr double kOnceRound = 1e-9;

/// How many places each way tell a surface's shape: more than its degree in each of its spans.
int placesAcross(const geo::Surface& surface, bool alongU) {
    const auto* spline = dynamic_cast<const geo::NurbsSurface*>(&surface);
    if (spline == nullptr) return kAcross;
    const std::vector<double>& knots = alongU ? spline->knotsU() : spline->knotsV();
    int spans = 0;
    for (std::size_t i = 0; i + 1 < knots.size(); ++i) spans += knots[i + 1] > knots[i] ? 1 : 0;
    return std::max(kAcross, spans * ((alongU ? spline->degreeU() : spline->degreeV()) + 2));
}

bool isAnalytic(const geo::Surface& surface) {
    return surface.kind() != geo::SurfaceKind::Nurbs;
}

/// @p run as a spline that starts where it does and runs its way; null where it is none.
std::shared_ptr<const geo::NurbsCurve> splineOver(const Run& run) {
    const auto arc = run.curve->toNurbs(std::min(run.from, run.to), std::max(run.from, run.to));
    if (arc == nullptr || run.from < run.to) return arc;
    std::vector<Vec3> points(arc->controlPoints().rbegin(), arc->controlPoints().rend());
    std::vector<double> weights(arc->weights().rbegin(), arc->weights().rend());
    std::vector<double> knots;
    const double ends = arc->knots().front() + arc->knots().back();
    for (auto k = arc->knots().rbegin(); k != arc->knots().rend(); ++k) knots.push_back(ends - *k);
    return std::make_shared<geo::NurbsCurve>(std::move(points), std::move(weights),
                                             std::move(knots), arc->degree());
}

/// @p one and then @p two, two pieces of a hyperbola or a parabola, which are quadratic splines
/// that end where they end: one spline with a knot where they meet. Nothing where they do not go on
/// there in the same direction with the same curvature, to within @p reach over the shorter.
std::optional<Run> joinedConics(const Run& one, const Run& two, double reach) {
    for (const Run* run : {&one, &two}) {
        const auto* spline = dynamic_cast<const geo::NurbsCurve*>(run->curve.get());
        if (spline == nullptr || spline->degree() != 2) return std::nullopt;
    }
    const auto a = splineOver(one);
    const auto b = splineOver(two);
    if (a == nullptr || b == nullptr || a->degree() != 2 || b->degree() != 2) return std::nullopt;
    const geo::CurveDerivatives end = a->derivatives(a->tMax());
    const geo::CurveDerivatives start = b->derivatives(b->tMin());
    const double speed = end.d1.length();
    const double other = start.d1.length();
    if (!(speed > 0.0) || !(other > 0.0) || !((end.point - start.point).length() <= reach)) {
        return std::nullopt;
    }
    const auto bend = [](const geo::CurveDerivatives& d, double rate) {
        const Vec3 way = d.d1 / rate;
        return (d.d2 - way * d.d2.dot(way)) / (rate * rate);
    };
    const double length = std::min((a->evaluate(a->tMin()) - end.point).length(),
                                   (b->evaluate(b->tMax()) - start.point).length());
    const double turned = (end.d1 / speed - start.d1 / other).length() * length;
    const double bent = (bend(end, speed) - bend(start, other)).length() * length * length / 2.0;
    if (!(turned <= reach) || !(bent <= reach)) return std::nullopt;
    std::vector<Vec3> points = a->controlPoints();
    std::vector<double> weights = a->weights();
    std::vector<double> knots(a->knots().begin(), a->knots().end() - 1);
    // Run at one speed through the knot.
    const double pace = other / speed;
    const double scale = weights.back() / b->weights().front();
    for (std::size_t i = 1; i < b->controlPoints().size(); ++i) {
        points.push_back(b->controlPoints()[i]);
        weights.push_back(b->weights()[i] * scale);
    }
    for (std::size_t k = 3; k < b->knots().size(); ++k) {
        knots.push_back(a->tMax() + (b->knots()[k] - b->tMin()) * pace);
    }
    Run run;
    run.curve = std::make_shared<geo::NurbsCurve>(std::move(points), std::move(weights),
                                                  std::move(knots), 2);
    run.from = run.curve->range().min;
    run.to = run.curve->range().max;
    run.tolerance = (end.point - start.point).length();
    return run;
}

}  // namespace

bool liesOn(const FaceDomain& face, const geo::Surface& surface, double reach) {
    const geo::Surface& own = *face.face->exactSurface;
    if (&own == &surface) return true;
    if (isAnalytic(own) && isAnalytic(surface) && own.kind() != surface.kind()) return false;
    const auto stands = [&](const Vec2& uv) {
        const Vec3 p = own.evaluate(uv.x, uv.y);
        const Vec2 foot = surface.invert(p);
        return (surface.evaluate(foot.x, foot.y) - p).length() <= reach;
    };
    for (const topo::LoopPolygon& loop : face.loops) {
        for (const topo::LoopSegment& chord : loop) {
            if (!stands(chord.a)) return false;
        }
    }
    const int across = std::max(placesAcross(own, true), placesAcross(surface, true));
    const int up = std::max(placesAcross(own, false), placesAcross(surface, false));
    if (across > kMostAcross || up > kMostAcross) return false;
    const geo::intersect::UvBox& box = face.box;
    for (int i = 0; i < across; ++i) {
        for (int j = 0; j < up; ++j) {
            const Vec2 uv(box.u.min + (box.u.max - box.u.min) * (i + 0.5) / across,
                          box.v.min + (box.v.max - box.v.min) * (j + 0.5) / up);
            if (pointInFace(face, uv, reach) != Where::Outside && !stands(uv)) return false;
        }
    }
    return true;
}

std::optional<Run> goesOn(const Run& one, const Run& two, double reach) {
    // Along the curve of @p along, which has @p other before or after it.
    const auto onCurveOf = [&](const Run& along, const Run& other,
                               bool after) -> std::optional<Run> {
        const geo::Curve3& curve = *along.curve;
        const geo::CurveKind kind = curve.kind();
        if (kind != geo::CurveKind::Line && kind != geo::CurveKind::Circle &&
            kind != geo::CurveKind::Ellipse) {
            return std::nullopt;
        }
        const geo::Interval range = curve.range();
        const double period = curve.periodic() ? range.max - range.min : 0.0;
        const double way = along.to > along.from ? 1.0 : -1.0;
        Run run = along;
        // From the end the two share, outward.
        double t = after ? along.to : along.from;
        const double outward = after ? way : -way;
        for (int i = 1; i <= kAlong; ++i) {
            const double part = static_cast<double>(i) / kAlong;
            const Vec3 p = other.curve->evaluate(after ? other.from + (other.to - other.from) * part
                                                       : other.to + (other.from - other.to) * part);
            double next = curve.closestParameter(p);
            if (period > 0.0) next = t + std::remainder(next - t, period);
            const double off = (curve.evaluate(next) - p).length();
            if (!(off <= reach) || !((next - t) * outward > 0.0)) return std::nullopt;
            run.tolerance = std::max(run.tolerance, off);
            t = next;
        }
        (after ? run.to : run.from) = t;
        if (period > 0.0) {
            const double turns = std::abs(run.to - run.from) / period;
            if (turns > 1.0 + kOnceRound) return std::nullopt;
            // Once round is the period to the last digit.
            if (turns > 1.0 - kOnceRound) run.to = run.from + way * period;
        }
        return run;
    };
    if (auto run = onCurveOf(one, two, true)) return run;
    if (auto run = onCurveOf(two, one, false)) return run;
    return joinedConics(one, two, reach);
}

}  // namespace hz::model::exact
