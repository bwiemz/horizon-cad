#pragma once

// Where a ball's poles are (stage 5, Task 7): away from the edges on it, in a result, and from the
// other solid, in an operand. Nothing about a ball says where they are to be.

#include <functional>
#include <memory>
#include <vector>

#include "Operand.h"
#include "horizon/geometry/surfaces/AnalyticSurfaces.h"
#include "horizon/math/ModelTolerance.h"
#include "horizon/math/Vec3.h"
#include "horizon/topology/Solid.h"

namespace hz::model::exact {

/// An edge of a face on a ball.
struct BallEdge {
    std::vector<math::Vec3> points;  ///< along it, close enough that a line between two follows it
    /// Whether it runs round the ball's own poles at one height, which is a straight line in (u, v)
    /// however near one it is.
    bool parallel = false;
};

/// Whether @p course runs round a ball at one height between @p from and @p to: straight, along u.
bool isParallel(const geo::Curve2D& course, double from, double to);

/// Points along @p curve from @p from to @p to, as close as a BallEdge's are to be.
std::vector<math::Vec3> pointsAlong(const geo::Curve3& curve, double from, double to);

/// The surface of @p ball in a frame whose poles are away from every one of @p edges, and as far
/// from anything else as @p clearance says (in the model's units; it is asked of points on the
/// ball), turned from its own; nothing where its own will do: no edge comes within a tenth of a
/// radian of a pole but those that run round it at one height, nor anything else.
///
/// The frame is one of 49 that turn with the ball: the first whose poles are a fifth of a radian
/// from all of them, or where none is, the first of those farthest from them.
std::shared_ptr<const geo::Surface> clearOfPoles(
    const geo::Sphere& ball, const std::vector<BallEdge>& edges,
    const std::function<double(const math::Vec3&)>& clearance = {});

/// @p solid again, but with each of its balls that has a pole within a tenth of a radian of a face
/// of @p other in a frame whose poles are clear of that solid and of its own edges. Everything
/// keeps its name but the balls' seams, which are laid anew. Null where there is no such ball, or
/// one cannot be turned.
std::unique_ptr<topo::Solid> withPolesClear(const Operand& solid, const Operand& other,
                                            const math::ModelTolerance& tolerance);

}  // namespace hz::model::exact
