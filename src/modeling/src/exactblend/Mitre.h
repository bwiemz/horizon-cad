#pragma once

// Where two bands that meet at a mitre cross, from the one end of that to the other.

#include <optional>

#include "Body.h"
#include "horizon/geometry/surfaces/Surface.h"
#include "horizon/math/ModelTolerance.h"
#include "horizon/math/Vec3.h"

namespace hz::model::exact {

/// What is asked of a mitre that is traced and not searched for.
enum class Traced {
    NearlyOne,  ///< only where the two are nearly one surface all along it: a search is lost there
    Closely,    ///< as close to where they cross as a search has it
    AtAll,      ///< to within the tolerance
};

/// The curve along which @p one and @p other cross from @p from to @p to, which are on both, found
/// place by place in the planes square to the way between the two; nothing where it does not run on
/// that way all along, or is not what is asked of it, or not on both to within the tolerance.
///
/// Two bands touch the face they share where they cross on it, and so one another. Where the crease
/// between them has only begun, they are one surface to within the tolerance for much farther along
/// than their crossing is long: what is asked of that is then where they cross as nearly as can be
/// told, and that it goes straight on where it cannot.
std::optional<Stretch> mitreBetween(const geo::Surface& one, const geo::Surface& other,
                                    const math::Vec3& from, const math::Vec3& to, Traced how,
                                    const math::ModelTolerance& tolerance);

}  // namespace hz::model::exact
