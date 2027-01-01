#pragma once

// The faces between a stretch of one section and that of the next, and of all that follow.

#include <memory>
#include <optional>
#include <vector>

#include "Rows.h"
#include "Through.h"
#include "horizon/geometry/surfaces/Surface.h"
#include "horizon/math/ModelTolerance.h"

namespace hz::model::exact {

/// How near to a plane, a cylinder, a cone or a sphere a side is that is one, of the tolerance.
constexpr double kSameKind = 0.01;

struct SweptSide {
    std::shared_ptr<const geo::Surface> surface;
    bool reversed = false;
};

/// How the control points of a B-spline count along one of its parameters.
struct Along {
    std::vector<double> knots;
    int degree = 1;
};

/// The control points of a side: a column for each place along its parts, each going from the first
/// part to the last, and how those places count.
struct SideNet {
    std::vector<std::vector<Weighted>> columns;
    Along round;
};

/// Those of the side that goes through @p parts, one for each height of @p through, as it does.
/// None where it would have a crease along it that the parts do not.
std::optional<SideNet> netThrough(const std::vector<Reach>& parts, const Through& through);

/// That side: a plane, a cylinder or a cone where it is within a hundredth of @p tolerance of one,
/// and else a B-spline whose u runs along the parts from 0 to 1, and whose v is the height. It
/// faces out where the parts go round what is inside counter-clockwise, seen from where they go.
/// Null where a weight of it would be none, or where there is no net of it.
std::optional<SweptSide> sideThrough(const std::vector<Reach>& parts, const Through& through,
                                     const math::ModelTolerance& tolerance);

/// The plane that all of @p net lies in, to within @p tolerance, facing as a side does: a column of
/// control points for each place along its parts, each going from the first part to the last. Null
/// where there is none.
std::shared_ptr<const geo::Surface> flatThrough(const std::vector<std::vector<Weighted>>& net,
                                                double tolerance);

/// The B-spline of @p net, whose u runs along its parts on @p round, and whose v is the height on
/// @p up. Null where one of its weights is none.
std::shared_ptr<const geo::Surface> surfaceOn(const std::vector<std::vector<Weighted>>& net,
                                              Along round, Along up);

}  // namespace hz::model::exact
