#pragma once

// The curves a sketch's shape is made of, for a profile and for a path. Private to the modeling
// library.

#include <memory>
#include <string>
#include <vector>

#include "horizon/drafting/DraftEntity.h"
#include "horizon/math/Vec2.h"
#include "horizon/modeling/ProfileValidator.h"

namespace hz::model {

/// Curves, each with the name of where it came from: "e<id>" for a sketch entity used as it is,
/// "e<id>.<k>" for side k of a rectangle or polyline (which is read as its line segments, made anew
/// each time, so their own ids mean nothing, and the source's must be used).
struct Curves {
    std::vector<std::shared_ptr<draft::DraftEntity>> curves;
    std::vector<std::string> sources;
};

/// @p entities without the notes on the sketch (text, dimensions, leaders, hatches) and its
/// construction geometry: the shape that is drawn.
std::vector<std::shared_ptr<draft::DraftEntity>> shapeOf(
    const std::vector<std::shared_ptr<draft::DraftEntity>>& entities);

/// Rectangles and polylines as the line segments they are drawn with; every other entity as
/// itself, but construction geometry, which is left out.
Curves asCurves(const std::vector<std::shared_ptr<draft::DraftEntity>>& entities);

/// @p curves, of a profile, with each spline in parts between its corners (exact::profilePartsOf):
/// a DraftSpline on knots of its own that has none, or a line. An ellipse is as it was. Refuses
/// (exact::Refusal, Places.h) one that sweeps no face, saying why.
Curves smoothCurves(const Curves& curves);

/// Whether @p entity is an ellipse or a spline.
bool isFreeCurve(const draft::DraftEntity& entity);

/// Whether an ellipse or a spline is among the curves of @p loop: no faceted construction before
/// the exact one was made of such, for its facets and their names to be like.
bool hasFreeCurve(const ProfileValidationResult& loop);

/// What kind of entity this is, for a message about one that cannot be used.
const char* kindOf(const draft::DraftEntity& entity);

/// "(3, 4.5)": a point for a message, as a user would read it off the grid.
std::string describePoint(const math::Vec2& p);

}  // namespace hz::model
