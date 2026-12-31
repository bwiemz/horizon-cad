#pragma once

// A sweep's path: the curves of a sketch as one chain, read whole or not at all.

#include <memory>
#include <string>
#include <vector>

#include "horizon/drafting/DraftEntity.h"
#include "horizon/geometry/curves/NurbsCurve.h"
#include "horizon/math/Vec2.h"

namespace hz::model::exact {

/// One curve of a path, in the (x, y) of its sketch, as the path runs along it: from 0 to 1.
struct PathCurve {
    enum class Kind { Line, Arc, Spline };
    Kind kind = Kind::Line;
    /// "e<id>", or "e<id>.<k>" for a side of a rectangle or a polyline (ProfileCurves.h).
    std::string source;
    math::Vec2 from, to;
    /// Of an arc: its circle, the angle that it starts at, and how far it goes on from there,
    /// which is below 0 where it runs clockwise.
    math::Vec2 middle;
    double radius = 0.0, first = 0.0, turn = 0.0;
    /// Of a spline, flat in z, and the parameters of it where the path starts on it and leaves it.
    std::shared_ptr<const geo::NurbsCurve> spline;
    double enters = 0.0, leaves = 1.0;

    /// Where it is, and which way it runs there: of length 1, or none where it has no way.
    math::Vec2 at(double along) const;
    math::Vec2 way(double along) const;
    double length() const;

    /// The same run the other way.
    PathCurve back() const;
};

struct Path {
    std::vector<PathCurve> curves;  ///< each starts where the one before it ends
    bool isClosed = false;          ///< whether the first starts where the last ends
};

/// How far apart two ends in a sketch may be that are one place.
inline constexpr double kSketchJoin = 1e-6;

/// The path that @p entities draw: lines, arcs, polylines and splines, in whatever order and
/// direction they are, or a circle, an ellipse or a rectangle. Notes and construction geometry are
/// passed over. An open one runs from either end.
///
/// Refuses (Refusal, Places.h), with the place, a gap wider than kSketchJoin, a branch, a second
/// path beside the first, and an entity of another kind. Where ends miss each other by less, both
/// curves are drawn to the middle between them.
Path readPath(const std::vector<std::shared_ptr<draft::DraftEntity>>& entities);

/// How a path is spoken of where it is refused: "the path", and "a sweep follows".
struct PathWords {
    std::string path, follows;
};

/// The same of entities that may draw several paths beside one another: each of them, the open ones
/// first, in the order that they are drawn in.
std::vector<Path> readPaths(const std::vector<std::shared_ptr<draft::DraftEntity>>& entities,
                            const PathWords& words);

}  // namespace hz::model::exact
