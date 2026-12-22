#pragma once

// Internal to the geometry library: the section of a cylinder or a cone by a plane, and an open
// conic (a parabola, a hyperbola's branch, an ellipse too long to be built about its centre) as a
// curve in closed form and as an exact rational NURBS over any piece of it.

#include <memory>

#include "Clip.h"
#include "horizon/geometry/Frame.h"
#include "horizon/math/Vec3.h"

namespace hz::geo::intersect::detail {

/// A cylinder or cone about @c frame's axis whose radius at the height z is radius + slope * z
/// (signed: past the apex the generator is on the other side of the axis), cut by the plane
/// through @c planePoint with the unit normal @c planeNormal.
struct ConicSection {
    math::Vec3 origin;       ///< on the axis, z = 0
    math::Vec3 axis;         ///< unit
    double radius = 0.0;     ///< at z = 0
    double slope = 0.0;      ///< the radius's change per unit height; 0 for a cylinder
    math::Vec3 planePoint;   ///< on the plane
    math::Vec3 planeNormal;  ///< unit

    /// The plane's normal's components: @c across along @c e, the direction square to the axis it
    /// leans to, and @c along the axis.
    math::Vec3 e, y;  ///< e, and axis x e
    double across = 0.0, along = 0.0;
    /// The signed distance of the axis's point z = 0 from the plane.
    double offset = 0.0;

    /// The section with its derived members set. The plane must not be square to the axis to
    /// rounding (then @c e is any direction across it, and @c across 0).
    static ConicSection of(const math::Vec3& origin, const math::Vec3& axis, double radius,
                           double slope, const math::Vec3& planePoint,
                           const math::Vec3& planeNormal);

    /// How fast the plane's distance changes along the generator on @c e's side (@p side +1) or
    /// opposite (-1), per unit height: 0 where the plane is parallel to it.
    double leaning(double side) const { return along + side * slope * across; }
    /// The plane's distance from that generator's point at the height @p z.
    double distanceAt(double side, double z) const {
        return offset + side * radius * across + z * leaning(side);
    }
    /// 1 - e^2 of the conic: positive for an ellipse, 0 for a parabola, negative for a hyperbola.
    double shape() const { return leaning(1.0) * leaning(-1.0); }
    /// The height where the plane meets that generator (infinite where it is parallel to it).
    double vertexHeight(double side) const {
        return -(offset + side * radius * across) / leaning(side);
    }
    /// The generator's point on side @p side at the height @p z.
    math::Vec3 generatorPoint(double side, double z) const {
        return origin + axis * z + e * (side * (radius + slope * z));
    }
};

/// The conic with its vertex at @p vertex, opening along the unit @p inward, @p y the unit
/// direction across it in its plane, @p p the radius of curvature at its vertex and @p shape
/// 1 - e^2: y^2 = 2 p x - shape x^2. The branch through the vertex of a parabola (shape 0) or a
/// hyperbola (negative); of an ellipse, the half on its vertex's side. Its parameter is y. Each
/// piece builds an exact rational NURBS of degree 2.
std::shared_ptr<const Carrier> conicCarrier(const math::Vec3& vertex, const math::Vec3& inward,
                                            const math::Vec3& y, double p, double shape);

}  // namespace hz::geo::intersect::detail
