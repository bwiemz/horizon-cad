#pragma once

// The lines of a view as the sheet shows them, and the places on them that dimensions, callouts
// and tolerances are drawn from.

#include <memory>
#include <optional>
#include <string>
#include <vector>

#include "horizon/math/Vec2.h"

namespace hz::draft {
class DraftEntity;
}  // namespace hz::draft

namespace hz::model {
struct DrawingView;
struct ProjectedEdge;
}  // namespace hz::model

namespace hz::io::sheet {

/// @p line of @p view on the sheet, as what it is: a line, a circle or an arc, an ellipse or a part
/// of one, or a spline on its own knots.
std::shared_ptr<draft::DraftEntity> drafted(const model::DrawingView& view,
                                            const model::ProjectedEdge& line);

/// The name a dimension or a tolerance gives an edge of which @p tag is the whole or a part.
std::string edgeKey(const std::string& tag);

/// The lines @p view shows an edge as, by its edgeKey.
std::vector<const model::ProjectedEdge*> linesOf(const model::DrawingView& view,
                                                 const std::string& key);

/// A place on the sheet and a unit vector out from it.
struct Anchor {
    math::Vec2 at;
    math::Vec2 out;
};

/// Where a leader that comes to @p lines from @p from (a unit vector) meets them, and which way it
/// goes on from there: the place of a circle on that side of its centre, away from it; for an arc
/// that does not have it, the middle of the arc; for anything else its place farthest that way.
/// None for no lines.
std::optional<Anchor> meets(const model::DrawingView& view,
                            const std::vector<const model::ProjectedEdge*>& lines,
                            const math::Vec2& from);

}  // namespace hz::io::sheet
