#include "Flush.h"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <vector>

#include "Probe.h"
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
    return onCurveOf(two, one, false);
}

}  // namespace hz::model::exact
