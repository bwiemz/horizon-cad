#include "SheetLines.h"

#include <algorithm>
#include <cmath>
#include <utility>

#include "horizon/drafting/DraftLine.h"
#include "horizon/geometry/curves/Curve3.h"
#include "horizon/math/Mat4.h"
#include "horizon/math/Vec3.h"
#include "horizon/modeling/DraftedCurve.h"
#include "horizon/modeling/DrawingProjection.h"
#include "horizon/modeling/DrawingView.h"
#include "horizon/modeling/Naming.h"

namespace hz::io::sheet {

using math::Vec2;
using math::Vec3;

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
    auto drawn = model::draftedCurve(*line.curve->transformed(toSheet), line.t0, line.t1);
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
