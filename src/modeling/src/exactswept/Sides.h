#pragma once

// The faces between a stretch of one section and that of the next, and of all that follow.

#include <memory>
#include <optional>
#include <vector>

#include "Through.h"
#include "horizon/geometry/surfaces/Surface.h"
#include "horizon/math/ModelTolerance.h"
#include "horizon/math/Vec3.h"

namespace hz::model::exact {

/// A part of a section that is a line, or an arc up to once round.
struct Reach {
    math::Vec3 from, to;
    /// Of an arc: its middle and its plane's axes, counter-clockwise about where the loft goes, and
    /// the angles from @c first to @c last, which goes down where the arc turns the other way.
    bool isRound = false;
    math::Vec3 middle, x, y;
    double radius = 0.0;
    double first = 0.0, last = 0.0;

    math::Vec3 at(double angle) const;
};

struct SweptSide {
    std::shared_ptr<const geo::Surface> surface;
    bool reversed = false;
};

/// The side that goes through @p parts, one for each height of @p through, as it does: a plane, a
/// cylinder or a cone where it is within a hundredth of @p tolerance of one, and else a B-spline
/// whose u runs along the parts from 0 to 1, and whose v is the height. It faces out where the
/// parts go round what is inside counter-clockwise, seen from where they go. Null where a weight
/// of it would be none.
std::optional<SweptSide> sideThrough(const std::vector<Reach>& parts, const Through& through,
                                     const math::ModelTolerance& tolerance);

}  // namespace hz::model::exact
