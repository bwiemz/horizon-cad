#include "horizon/geometry/surfaces/SignedDistance.h"

#include <cmath>

#include "horizon/geometry/surfaces/AnalyticSurfaces.h"

namespace hz::geo {

namespace {

/// +1 for a right-handed frame, -1 for a mirrored one: a mirror turns du x dv the other way.
double handedness(const Frame& f) {
    return f.x.cross(f.y).dot(f.z) < 0.0 ? -1.0 : 1.0;
}

double signOf(double x) {
    return x < 0.0 ? -1.0 : 1.0;
}

/// The distance of @p p from the frame's axis and its height along it, from the origin.
struct Meridian {
    double radial;
    double height;
};

Meridian meridianOf(const Frame& f, const math::Vec3& p) {
    const math::Vec3 d = p - f.origin;
    return {std::hypot(d.dot(f.x), d.dot(f.y)), d.dot(f.z)};
}

double planeDistance(const Plane& s, const math::Vec3& p) {
    const Frame& f = s.frame();
    // du x dv = scale^2 (x cross y): the plane's side is the frame's, not the scale's.
    const math::Vec3 n = f.x.cross(f.y);
    return (p - f.origin).dot(n) / n.length();
}

double cylinderDistance(const Cylinder& s, const math::Vec3& p) {
    // du x dv = r s (u-tangent cross z) = r s radial for a right-handed frame; the surface is at
    // r radial, so the normal is the outward one times sign(s), turned by a mirrored frame.
    const double side = handedness(s.frame()) * signOf(s.axialScale());
    return side * (meridianOf(s.frame(), p).radial - std::abs(s.radius()));
}

double coneDistance(const Cone& s, const math::Vec3& p) {
    // The meridian half-plane holds both nappes as the generator line q = r + w t (w the height,
    // t = tan a) and its mirror in q = 0: the distance to the whole cone is the nearer one's, the
    // one at the radius |r + w t| on this side of the axis. (Compared by their distances the two
    // tie on the axis itself, and past the apex the first is on the other side.)
    // Positive is away from the axis on either nappe, which is where du x dv points (it is
    // s rho (e - t z), and rho changes sign through the apex with the radial direction e).
    const Meridian m = meridianOf(s.frame(), p);
    const double t = std::tan(s.halfAngle());
    const double d = (m.radial - std::abs(s.radius() + m.height * t)) / std::sqrt(1.0 + t * t);
    return handedness(s.frame()) * signOf(s.axialScale()) * d;
}

double sphereDistance(const Sphere& s, const math::Vec3& p) {
    // du x dv points along (p - centre) for r > 0 in a right-handed frame, as normal() says.
    return handedness(s.frame()) * signOf(s.radius()) *
           ((p - s.frame().origin).length() - std::abs(s.radius()));
}

double torusDistance(const Torus& s, const math::Vec3& p) {
    const Meridian m = meridianOf(s.frame(), p);
    // The tube's centre circle is at radial distance R in every meridian plane: the nearest
    // point of the torus is r from it, along the line to the point. No point is nearer in the
    // opposite half-plane, which is this one's mirror in the axis.
    const double side = handedness(s.frame());
    const double across = m.radial - s.majorRadius();
    if (s.reachesAxis() && std::abs(std::atan2(m.height, across)) > s.poleAngle()) {
        // Nearest a pole, where the circle ends: within an apple, past the tip of a lemon.
        const double pole =
            std::sqrt((s.minorRadius() - s.majorRadius()) * (s.minorRadius() + s.majorRadius()));
        const double d = std::hypot(m.radial, std::abs(m.height) - pole);
        return s.majorRadius() < 0.0 ? side * d : -side * d;
    }
    return side * (std::hypot(across, m.height) - s.minorRadius());
}

}  // namespace

std::optional<double> signedDistance(const Surface& s, const math::Vec3& p) {
    if (!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z)) return std::nullopt;
    double d = 0.0;
    switch (s.kind()) {
        case SurfaceKind::Plane:
            d = planeDistance(static_cast<const Plane&>(s), p);
            break;
        case SurfaceKind::Cylinder:
            d = cylinderDistance(static_cast<const Cylinder&>(s), p);
            break;
        case SurfaceKind::Cone:
            d = coneDistance(static_cast<const Cone&>(s), p);
            break;
        case SurfaceKind::Sphere:
            d = sphereDistance(static_cast<const Sphere&>(s), p);
            break;
        case SurfaceKind::Torus: {
            const auto& torus = static_cast<const Torus&>(s);
            if (!(torus.minorRadius() > 0.0) || !(torus.majorRadius() > -torus.minorRadius())) {
                return std::nullopt;
            }
            d = torusDistance(torus, p);
            break;
        }
        case SurfaceKind::Nurbs:
            return std::nullopt;
    }
    if (!std::isfinite(d)) return std::nullopt;
    return d;
}

}  // namespace hz::geo
