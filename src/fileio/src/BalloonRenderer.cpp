#include "horizon/fileio/BalloonRenderer.h"

#include <cmath>
#include <string>

#include "horizon/drafting/DraftCircle.h"
#include "horizon/drafting/DraftLeader.h"
#include "horizon/drafting/DraftText.h"
#include "horizon/modeling/DrawingBalloon.h"
#include "horizon/modeling/DrawingView.h"

namespace hz::io {

std::vector<std::shared_ptr<draft::DraftEntity>> BalloonRenderer::render(
    const model::DrawingView& view, const model::DrawingBalloon& balloon) {
    // The leader points at the middle of the edge the view shows of its feature.
    const model::ProjectedEdge* edge = view.lineOf(balloon.feature);
    if (edge == nullptr) return {};
    const math::Vec2 tip = view.toSheet(edge->at(0.5));

    const math::Vec2 circleCenter(tip.x + balloon.offset.x, tip.y + balloon.offset.y);

    // Leader runs from the edge midpoint (arrow tip) to the circle boundary.
    const double dx = circleCenter.x - tip.x;
    const double dy = circleCenter.y - tip.y;
    const double dist = std::sqrt(dx * dx + dy * dy);
    math::Vec2 leaderEnd = circleCenter;
    if (dist > balloon.radius && dist > 1e-12) {
        leaderEnd = math::Vec2(circleCenter.x - dx / dist * balloon.radius,
                               circleCenter.y - dy / dist * balloon.radius);
    }

    std::vector<std::shared_ptr<draft::DraftEntity>> out;
    out.push_back(std::make_shared<draft::DraftLeader>(std::vector<math::Vec2>{tip, leaderEnd},
                                                       std::string{}));
    out.push_back(std::make_shared<draft::DraftCircle>(circleCenter, balloon.radius));

    auto number = std::make_shared<draft::DraftText>(circleCenter, std::to_string(balloon.item),
                                                     balloon.radius);
    number->setAlignment(draft::TextAlignment::Center);
    out.push_back(std::move(number));

    return out;
}

}  // namespace hz::io
