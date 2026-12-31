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

struct SweptSide {
    std::shared_ptr<const geo::Surface> surface;
    bool reversed = false;
};

/// The side that goes through @p parts, one for each height of @p through, as it does: a plane, a
/// cylinder or a cone where it is within a hundredth of @p tolerance of one, and else a B-spline
/// whose u runs along the parts from 0 to 1, and whose v is the height. It faces out where the
/// parts go round what is inside counter-clockwise, seen from where they go. Null where a weight
/// of it would be none, or where it would have a crease along it that the parts do not.
std::optional<SweptSide> sideThrough(const std::vector<Reach>& parts, const Through& through,
                                     const math::ModelTolerance& tolerance);

/// The plane that all of @p net lies in, to within @p tolerance, facing as a side does: a column of
/// control points for each place along its parts, each going from the first part to the last. Null
/// where there is none.
std::shared_ptr<const geo::Surface> flatThrough(const std::vector<std::vector<Weighted>>& net,
                                                double tolerance);

/// The B-spline of @p net, whose u runs along its parts on @p knots, and whose v is the height as
/// @p through has it. Null where one of its weights is none.
std::shared_ptr<const geo::Surface> surfaceOn(const std::vector<std::vector<Weighted>>& net,
                                              std::vector<double> knots, int degree,
                                              const Through& through);

}  // namespace hz::model::exact
