#pragma once

// A sweep's path as its profile follows it: from where the profile is, and in its order.

#include <cstddef>
#include <vector>

#include "Path.h"
#include "Strands.h"
#include "horizon/drafting/SketchPlane.h"
#include "horizon/math/Vec2.h"
#include "horizon/math/Vec3.h"

namespace hz::model::exact {

struct Route {
    std::vector<PathCurve> legs;
    bool isClosed = false;
    draft::SketchPlane plane;
    Station start;  ///< where the profile is on it

    std::size_t joints() const { return legs.size() + (isClosed ? 0 : 1); }
    /// The place on the path at @p at, which goes there the way @p way.
    Station stationAt(const math::Vec2& at, const math::Vec2& way) const;
    Station stationOn(std::size_t leg, double along) const;
    /// How far the path turns to its left from the leg before joint @p joint to that after it; 0 at
    /// the ends of an open one.
    double turnAt(std::size_t joint) const;
    double length() const;
};

/// @p path, on @p plane, as a profile on @p profile whose middle is @p middle follows it.
///
/// The profile is where the path goes through its plane nearest to the middle, or ends on it; an
/// open path whose end nearer to the middle stops short of the plane goes on to it straight, by a
/// leg of its own, `<first>/before`, where that is no line. From an end it runs to the other, and
/// from a place between them both ways. Refused where it does not come to the plane, or runs along
/// it there.
Route routeOf(Path path, const draft::SketchPlane& plane, const draft::SketchPlane& profile,
              const math::Vec3& middle);

/// Makes one leg of two that run on in one line or round one circle, where the profile, which
/// reaches @p reach from the path, does not tell them apart by more than @p near.
void joinLegs(Route& route, double reach, double near);

}  // namespace hz::model::exact
