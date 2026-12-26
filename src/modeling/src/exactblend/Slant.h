#pragma once

// A draft's sides: what stands along the pull, and where it goes when it is made to lean.

#include <memory>

#include "../exactboolean/Operand.h"
#include "Offset.h"
#include "horizon/geometry/surfaces/Surface.h"
#include "horizon/math/ModelTolerance.h"
#include "horizon/math/Vec3.h"

namespace hz::model::exact {

/// How sides are made to lean. In each plane across the pull a side goes out by @c rate times as
/// much as that is above the neutral plane: the part's outline there moved out by one distance all
/// round. So sides that go over into one another smoothly do so still, and a round one along the
/// pull is a cone.
struct Slant {
    math::Vec3 pull;     ///< a unit vector
    math::Vec3 neutral;  ///< a place in the plane across it in which nothing moves
    double rate = 0.0;   ///< the tangent of the angle, more than 0 to go out above that plane

    double heightOf(const math::Vec3& p) const { return (p - neutral).dot(pull); }
    /// Where the place @p p of a side goes whose way out there is @p out.
    math::Vec3 moved(const math::Vec3& p, const math::Vec3& out) const;
};

/// Whether @p face is a side: it faces no more than 30 degrees up or down the pull anywhere.
bool isSide(const FaceDomain& face, const Slant& slant, const math::ModelTolerance& tolerance);

/// What @p surface becomes, on which there are sides in @p box, facing the other way than it does
/// where @p reversed; it faces the way it did. A plane stays one, and so does a cylinder or a cone
/// along the pull, as a cone. Anything else is a B-spline with the parameters it had, fitted well
/// within @p tolerance, and by @p room past the sides where it goes on so far.
Offset leaning(const std::shared_ptr<const geo::Surface>& surface, bool reversed,
               const geo::intersect::UvBox& box, const Slant& slant, double room,
               const math::ModelTolerance& tolerance);

}  // namespace hz::model::exact
