#pragma once

#include <array>

#include "horizon/math/Vec3.h"
#include "horizon/modeling/MassProperties.h"

namespace hz::model::detail {

/// What mass properties are made from, over a closed boundary:
/// the ten volume integrals {1, x, y, z, x², y², z², xy, yz, zx} before their
/// constant factors (Eberly, "Polyhedral Mass Properties (Revisited)"), and
/// the surface area.
struct Measures {
    std::array<double, 10> sums{};
    double area = 0.0;
    /// The point the sums' coordinates are taken from: 0 unless a measure is made about a point
    /// near its solid, where the moments of a part far from the origin keep their precision.
    math::Vec3 origin;

    /// Add a boundary triangle's volume terms (its winding gives their sign).
    void addVolume(const math::Vec3& p0, const math::Vec3& p1, const math::Vec3& p2);
};

/// The mass properties the measures give, at @p density; the sums' sign is
/// normalised so the volume is positive. The centre of mass is the measures' origin plus the
/// centre they give.
MassProperties finish(const Measures& measures, double density);

}  // namespace hz::model::detail
