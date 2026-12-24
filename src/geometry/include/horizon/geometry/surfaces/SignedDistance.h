#pragma once

#include <optional>

#include "horizon/geometry/surfaces/Surface.h"
#include "horizon/math/Vec3.h"

namespace hz::geo {

/// The true distance from @p p to the whole typed surface @p s (every point of it, over the full
/// parameter range, not a face's patch), signed: positive on the side du x dv points to, as
/// Surface::normal does, negative on the other. A Plane, Cylinder, Cone, Sphere or Torus is
/// measured exactly in closed form; the sign follows the surface's frame (a mirrored frame turns
/// it) and scales. A cone counts both nappes; a point on a cone's axis, equally far from both,
/// takes the side of the first.
///
/// A torus whose tube reaches its axis is the part of the tube on one side of it (see Torus).
///
/// Nullopt where no distance is given: a NURBS surface (no closed form), a torus with no tube, or a
/// point or surface that is not finite.
std::optional<double> signedDistance(const Surface& s, const math::Vec3& p);

}  // namespace hz::geo
