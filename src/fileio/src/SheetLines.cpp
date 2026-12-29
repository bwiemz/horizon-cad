#include "SheetLines.h"

#include <algorithm>
#include <cmath>
#include <utility>

#include "horizon/drafting/DraftArc.h"
#include "horizon/drafting/DraftCircle.h"
#include "horizon/drafting/DraftEllipse.h"
#include "horizon/drafting/DraftLine.h"
#include "horizon/drafting/DraftSpline.h"
#include "horizon/geometry/curves/AnalyticCurves.h"
#include "horizon/geometry/curves/Curve3.h"
#include "horizon/geometry/curves/NurbsCurve.h"
#include "horizon/math/Constants.h"
#include "horizon/math/Mat4.h"
#include "horizon/math/MathUtils.h"
#include "horizon/math/Vec3.h"
#include "horizon/modeling/DrawingProjection.h"
#include "horizon/modeling/DrawingView.h"
#include "horizon/modeling/Naming.h"

namespace hz::io::sheet {

using math::Vec2;
using math::Vec3;

namespace {

Vec2 flat(const Vec3& p) {
    return {p.x, p.y};
}

/// Whether @p frame's angles go counter-clockwise on the sheet.
bool isCounterClockwise(const geo::Frame& frame) {
    return frame.x.x * frame.y.y - frame.x.y * frame.y.x > 0.0;
}

double angleOf(const Vec3& way) {
    return std::atan2(way.y, way.x);
}

std::shared_ptr<draft::DraftEntity> arcOf(const geo::CircleCurve& circle, double t0, double t1) {
    const geo::Frame& frame = circle.frame();
    const bool isOnward = isCounterClockwise(frame);
    const double zero = angleOf(frame.x);
    const double from = isOnward ? zero + t0 : zero - t1;
    return std::make_shared<draft::DraftArc>(flat(frame.origin), circle.radius(),
                                             math::normalizeAngle(from),
                                             math::normalizeAngle(from + (t1 - t0)));
}

std::shared_ptr<draft::DraftEntity> ellipseOf(const geo::EllipseCurve& ellipse, double t0,
                                              double t1) {
    const geo::Frame& frame = ellipse.frame();
    // Its angle from the longer axis, counter-clockwise.
    const bool isOnward = isCounterClockwise(frame);
    double from = isOnward ? t0 : -t1;
    double axis = angleOf(frame.x);
    double major = ellipse.majorRadius();
    double minor = ellipse.minorRadius();
    if (major < minor) {
        std::swap(major, minor);
        axis += math::kHalfPi;
        from -= math::kHalfPi;
    }
    auto drawn = std::make_shared<draft::DraftEllipse>(flat(frame.origin), major, minor, axis);
    if (t1 - t0 < math::kTwoPi * (1.0 - 1e-12)) drawn->setPart(from, t1 - t0);
    return drawn;
}

std::shared_ptr<draft::DraftEntity> splineOf(const geo::NurbsCurve& curve) {
    std::vector<Vec2> points;
    points.reserve(curve.controlPoints().size());
    for (const Vec3& p : curve.controlPoints()) points.push_back(flat(p));
    const std::vector<double>& weights = curve.weights();
    const bool isRational =
        std::any_of(weights.begin(), weights.end(), [&](double w) { return w != weights.front(); });
    return draft::DraftSpline::onKnots(points, isRational ? weights : std::vector<double>{},
                                       curve.degree(), curve.knots());
}

}  // namespace

std::shared_ptr<draft::DraftEntity> drafted(const model::DrawingView& view,
                                            const model::ProjectedEdge& line) {
    const auto straight = [&] {
        return std::make_shared<draft::DraftLine>(view.toSheet(line.a), view.toSheet(line.b));
    };
    if (!line.curve) return straight();
    const Vec2 low = view.boundsMin;
    const math::Mat4 toSheet = math::Mat4::translation({view.placement.x, view.placement.y, 0.0}) *
                               math::Mat4::scale(view.scale) *
                               math::Mat4::translation({-low.x, -low.y, 0.0});
    const auto curve = line.curve->transformed(toSheet);
    if (const auto* circle = dynamic_cast<const geo::CircleCurve*>(curve.get())) {
        if (const auto round = line.round(); round && round->whole) {
            return std::make_shared<draft::DraftCircle>(flat(circle->frame().origin),
                                                        circle->radius());
        }
        return arcOf(*circle, line.t0, line.t1);
    }
    if (const auto* ellipse = dynamic_cast<const geo::EllipseCurve*>(curve.get())) {
        return ellipseOf(*ellipse, line.t0, line.t1);
    }
    const auto spline = curve->toNurbs(line.t0, line.t1);
    std::shared_ptr<draft::DraftEntity> drawn = spline ? splineOf(*spline) : nullptr;
    return drawn ? drawn : straight();
}

std::string edgeKey(const std::string& tag) {
    return model::withoutPiece(model::logicalEdge(tag));
}

std::vector<const model::ProjectedEdge*> linesOf(const model::DrawingView& view,
                                                 const std::string& key) {
    std::vector<const model::ProjectedEdge*> lines;
    for (const model::ProjectedEdge& line : view.edges) {
        if (edgeKey(line.sourceEdge.tag()) == key) lines.push_back(&line);
    }
    return lines;
}

std::optional<Anchor> meets(const model::DrawingView& view,
                            const std::vector<const model::ProjectedEdge*>& lines,
                            const Vec2& from) {
    if (lines.empty()) return std::nullopt;
    const auto round = lines.front()->round();
    const bool isRound =
        round && std::all_of(lines.begin(), lines.end(), [&](const model::ProjectedEdge* line) {
            const auto other = line->round();
            return other && (other->centre - round->centre).length() <= 1e-6 * round->radius &&
                   std::abs(other->radius - round->radius) <= 1e-6 * round->radius;
        });
    if (isRound) {
        const Vec2 there = round->centre + from * round->radius;
        const bool isThere =
            std::any_of(lines.begin(), lines.end(), [&](const model::ProjectedEdge* line) {
                return line->distanceTo(there) <= 1e-6 * round->radius;
            });
        if (isThere) return Anchor{view.toSheet(there), from};
        const auto* longest = *std::max_element(
            lines.begin(), lines.end(),
            [](const auto* a, const auto* b) { return a->length() < b->length(); });
        const Vec2 middle = longest->at(0.5);
        return Anchor{view.toSheet(middle), (middle - round->centre).normalized()};
    }
    constexpr int kPlaces = 256;
    Vec2 best = lines.front()->at(0.0);
    for (const model::ProjectedEdge* line : lines) {
        for (int i = 0; i <= kPlaces; ++i) {
            const Vec2 place = line->at(static_cast<double>(i) / kPlaces);
            if ((place - best).dot(from) > 0.0) best = place;
        }
    }
    return Anchor{view.toSheet(best), from};
}

}  // namespace hz::io::sheet
