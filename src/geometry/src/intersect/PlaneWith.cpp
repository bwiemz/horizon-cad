// A plane with any typed surface, in closed form (exact kernel, stage 4).
//
// The plane is taken in the other surface's frame: its normal's lean from the axis and its
// distance from the frame's origin give the curve, and the touching rule (surfaces that cross and
// come back without standing more than the tolerance apart between touch there) is decided from
// the same numbers. A plane a small fraction of the tolerance (kAligned) from a special position
// over the boxes (square to an axis, parallel to it) is taken in it.

#include <algorithm>
#include <cmath>
#include <memory>
#include <numbers>
#include <utility>

#include "Clip.h"
#include "Conic.h"
#include "horizon/geometry/surfaces/AnalyticSurfaces.h"

namespace hz::geo::intersect::detail {

namespace {

using math::Vec3;

/// A cone's ellipse whose major semi-axis is more than this many times its box's size is taken
/// from its vertex as an open conic (Conic.h), not about its far centre: at this size a point of
/// it computed from the centre is still exact to 1e-11 of the part.
constexpr double kLargestEllipse = 1e4;

double largest(const Vec3& v) {
    return std::max({std::abs(v.x), std::abs(v.y), std::abs(v.z)});
}

/// The plane as its point and unit normal.
struct Flat {
    Vec3 point, normal;
    explicit Flat(const Plane& p) : point(p.frame().origin) {
        const Vec3 n = p.frame().x.cross(p.frame().y);
        normal = n / n.length();
    }
    double distance(const Vec3& q) const { return (q - point).dot(normal); }
};

/// Whether every corner of @p p's box is within the tolerance of @p other: a plane's distance
/// from a plane is greatest at a corner.
bool lies(const Plane& p, const UvBox& box, const Flat& other, const math::ModelTolerance& tol) {
    for (const double u : {box.u.min, box.u.max}) {
        for (const double v : {box.v.min, box.v.max}) {
            const Vec3 q = p.evaluate(u, v);
            if (!withinTolerance(other.distance(q), tol, largest(q))) return false;
        }
    }
    return true;
}

ClosedForm withPlane(const Operands& ops) {
    ClosedForm f;
    f.solved = true;
    const auto& a = static_cast<const Plane&>(*ops.a);
    const auto& b = static_cast<const Plane&>(*ops.b);
    const Flat fa(a);
    const Flat fb(b);
    if (lies(a, ops.boxA, fb, ops.tol) || lies(b, ops.boxB, fa, ops.tol)) {
        f.coincident = true;
        return f;
    }
    const Vec3 d = fa.normal.cross(fb.normal);
    const double sine = d.length();
    // Parallel to rounding, and not one plane over either box: they do not meet in it.
    if (!(sine > 1e-15)) return f;
    // The line's point nearest the middle of A's box (not the origin: far from the boxes a
    // shallow crossing's line is found less exactly).
    const Vec3 mid = a.evaluate(0.5 * (ops.boxA.u.min + ops.boxA.u.max),
                                0.5 * (ops.boxA.v.min + ops.boxA.v.max));
    const double ha = -fa.distance(mid);
    const double hb = -fb.distance(mid);
    const Vec3 o = mid + (fb.normal.cross(d) * ha + d.cross(fa.normal) * hb) / (sine * sine);
    f.curves.push_back({lineCarrier(o, d / sine), Contact::Crossing});
    return f;
}

/// The heights the box of a cylinder or a cone spans, from its frame's origin along its axis.
Interval heights(const Interval& v, double axialScale) {
    const double a = v.min * axialScale;
    const double b = v.max * axialScale;
    return {std::min(a, b), std::max(a, b)};
}

/// The touching generator on side @p side of the section: midway between the plane and the
/// surface at both ends of the box.
ClosedForm::Curve touchingGenerator(const ConicSection& s, double side, const Interval& z) {
    const Vec3 p =
        s.generatorPoint(side, z.min) - s.planeNormal * (0.5 * s.distanceAt(side, z.min));
    const Vec3 q =
        s.generatorPoint(side, z.max) - s.planeNormal * (0.5 * s.distanceAt(side, z.max));
    const Vec3 d = q - p;
    return {lineCarrier(p, d / d.length()), Contact::Touching};
}

/// A plane with a cylinder (@p slope 0) or a cone about @p frame's axis.
ClosedForm withRound(const Operands& ops, const Plane& plane, const Frame& frame, double radius,
                     double slope, const Interval& z) {
    ClosedForm f;
    f.solved = true;
    const math::ModelTolerance& tol = ops.tol;
    const Flat flat(plane);
    const ConicSection s =
        ConicSection::of(frame.origin, frame.z, radius, slope, flat.point, flat.normal);
    const double height = z.max - z.min;
    const double widest =
        std::max(std::abs(radius + slope * z.min), std::abs(radius + slope * z.max));
    const double size = std::max({largest(frame.origin), std::abs(z.min), std::abs(z.max), widest});

    // Within the tolerance of a generator from end to end of the box: it touches there.
    if (height > 2.0 * tol.linear && s.across > 0.0) {
        for (const double side : {1.0, -1.0}) {
            if (withinTolerance(s.distanceAt(side, z.min), tol, size) &&
                withinTolerance(s.distanceAt(side, z.max), tol, size)) {
                f.curves.push_back(touchingGenerator(s, side, z));
                return f;
            }
        }
    }

    if (slope == 0.0) {
        // Leaning so little from a cylinder's axis that each side of the section is straight over
        // the box, to a small fraction of the tolerance: two lines, through the section's points at
        // the box's ends. (A longer ellipse than these allow, over the box, is built about its
        // centre: at most some 1e8 times the part's size away, exact to a part in 1e8 of it.)
        const double r = radius;
        const auto cosine = [&](double at) { return -(s.offset + at * s.along) / (r * s.across); };
        const double c0 = s.across > 0.0 ? cosine(z.min) : 2.0;
        const double c1 = s.across > 0.0 ? cosine(z.max) : -2.0;
        if ((c0 >= 1.0 && c1 >= 1.0) || (c0 <= -1.0 && c1 <= -1.0)) return f;  // clear of it
        if (std::abs(c0) < 1.0 && std::abs(c1) < 1.0) {
            const auto at = [&](double height0, double c, double side) {
                return s.origin + s.axis * height0 + s.e * (r * c) +
                       s.y * (side * r * std::sqrt((1.0 - c) * (1.0 + c)));
            };
            const double zm = 0.5 * (z.min + z.max);
            const Vec3 sag =
                (at(z.min, c0, 1.0) + at(z.max, c1, 1.0)) * 0.5 - at(zm, cosine(zm), 1.0);
            if (sag.length() <= kAligned * tol.linear) {
                for (const double side : {1.0, -1.0}) {
                    const Vec3 p = at(z.min, c0, side);
                    const Vec3 d = at(z.max, c1, side) - p;
                    f.curves.push_back({lineCarrier(p, d / d.length()), Contact::Crossing});
                }
                return f;
            }
        }
    }

    if (slope != 0.0) {
        const double apexHeight = -radius / slope;
        const Vec3 apex = s.origin + s.axis * apexHeight;
        const double off = s.offset + apexHeight * s.along;
        if (s.shape() > 0.0) {
            // The plane passes the cone by at its apex: within the tolerance of it, the small
            // ellipse about it (if there is one) stands no farther from the plane than the apex.
            if (withinTolerance(off, tol, size)) {
                f.points.push_back({apex - s.planeNormal * (0.5 * off), Contact::Touching});
                return f;
            }
        } else {
            // A hyperbola whose vertices are within the tolerance of each other is two
            // generators crossing at the apex.
            double apart = 0.0;
            const double lean = s.leaning(1.0);
            const double other = s.leaning(-1.0);
            if (lean != 0.0 && other != 0.0) {
                const Vec3 v1 = s.generatorPoint(1.0, s.vertexHeight(1.0));
                const Vec3 v2 = s.generatorPoint(-1.0, s.vertexHeight(-1.0));
                apart = (v1 - v2).length();
            } else {
                // Parallel to a generator, and not within the tolerance of it over the box: a
                // parabola, or that generator where it passes through the apex.
                apart = std::abs(off) <= kAligned * tol.linear ? 0.0 : 2.0 * tol.linear;
            }
            if (apart <= tol.linear) {
                const double cosine = std::clamp(-s.along / (slope * s.across), -1.0, 1.0);
                const double sine = std::sqrt((1.0 - cosine) * (1.0 + cosine));
                f.meetings.push_back(apex);
                for (const double side : {1.0, -1.0}) {
                    if (side < 0.0 && !(sine > 0.0)) break;
                    const Vec3 d = s.axis + (s.e * cosine + s.y * (side * sine)) * slope;
                    f.curves.push_back({lineCarrier(apex, d / d.length()), Contact::Crossing});
                }
                if (f.curves.size() < 2) f.meetings.clear();
                return f;
            }
        }
    }

    if (s.across * widest <= kAligned * tol.linear) {
        // Square to the axis: a circle.
        const double at = -s.offset / s.along;
        const double r = std::abs(radius + slope * at);
        if (r > 0.0) {
            f.curves.push_back(
                {circleCarrier(s.origin + s.axis * at, frame.x, frame.y, r), Contact::Crossing});
        }
        return f;
    }

    if (s.shape() > 0.0) {
        const Vec3 v1 = s.generatorPoint(1.0, s.vertexHeight(1.0));
        const Vec3 v2 = s.generatorPoint(-1.0, s.vertexHeight(-1.0));
        const Vec3 along = v1 - v2;
        const double a = 0.5 * along.length();
        if (slope == 0.0 || a <= kLargestEllipse * std::max(widest, height)) {
            const Vec3 centre = (v1 + v2) * 0.5;
            const double b = a * std::sqrt(s.shape());
            f.curves.push_back(
                {ellipseCarrier(centre, along / (2.0 * a), s.y, a, b), Contact::Crossing});
            return f;
        }
    }
    // An open conic about each vertex the box can reach: on its nappe, the vertex is the section's
    // nearest point to the apex.
    const double apexHeight = -radius / slope;
    const double reach = std::max(std::abs(z.min - apexHeight), std::abs(z.max - apexHeight));
    for (const double side : {1.0, -1.0}) {
        const double lean = s.leaning(side);
        const double at = s.vertexHeight(side);
        if (lean == 0.0 || !(std::abs(at - apexHeight) <= 2.0 * reach)) continue;
        const double r = radius + slope * at;
        // The trace's direction towards the inside of the cone, and the section's radius of
        // curvature: the cone's across its generator, r / cos(half-angle), times the cosine of the
        // plane's angle to the surface's normal there (Meusnier), which is lean cos(half-angle).
        const double inside = side * (r < 0.0 ? -1.0 : 1.0) * (lean < 0.0 ? -1.0 : 1.0);
        const Vec3 trace = s.axis * s.across - s.e * s.along;
        f.curves.push_back({conicCarrier(s.generatorPoint(side, at), trace * inside, s.y,
                                         std::abs(r * lean), s.shape()),
                            Contact::Crossing});
    }
    return f;
}

ClosedForm withSphere(const Operands& ops, const Plane& plane, const Sphere& sphere) {
    ClosedForm f;
    f.solved = true;
    const Flat flat(plane);
    const Vec3& c = sphere.frame().origin;
    const double r = sphere.radius();
    const double d = flat.distance(c);
    if (withinTolerance(std::abs(d) - r, ops.tol, largest(c) + r)) {
        const double side = d < 0.0 ? -1.0 : 1.0;
        f.points.push_back({c - flat.normal * (side * 0.5 * (std::abs(d) + r)), Contact::Touching});
        return f;
    }
    if (std::abs(d) > r) return f;
    const Frame at = Frame::fromAxis(c - flat.normal * d, flat.normal, sphere.frame().x);
    f.curves.push_back(
        {circleCarrier(at.origin, at.x, at.y, std::sqrt((r - std::abs(d)) * (r + std::abs(d)))),
         Contact::Crossing});
    return f;
}

ClosedForm withTorus(const Operands& ops, const Plane& plane, const Torus& torus) {
    ClosedForm f;
    const Flat flat(plane);
    const Frame& frame = torus.frame();
    const double major = torus.majorRadius();
    const double minor = torus.minorRadius();
    const double along = flat.normal.dot(frame.z);
    const double lean = (flat.normal - frame.z * along).length();
    const double off = flat.distance(frame.origin);
    if (lean * (std::abs(major) + minor) <= kAligned * ops.tol.linear) {
        // Square to the axis, at this height.
        f.solved = true;
        const double z = -off / along;
        const double side = z < 0.0 ? -1.0 : 1.0;
        const double size = largest(frame.origin) + std::abs(major) + minor;
        const auto circle = [&](double height, double radius) {
            return circleCarrier(frame.origin + frame.z * height, frame.x, frame.y, radius);
        };
        bool atPole = false;
        if (torus.reachesAxis()) {
            const double pole = minor * std::sin(torus.poleAngle());
            atPole = withinTolerance(std::abs(z) - pole, ops.tol, size);
            if (atPole) {
                // It touches the tip there. Within an apple it is on the way through the side.
                f.points.push_back({frame.origin + frame.z * (side * 0.5 * (std::abs(z) + pole)),
                                    Contact::Touching});
            }
        }
        if (withinTolerance(std::abs(z) - minor, ops.tol, size)) {
            // The top of the tube's circle, where that is on the torus's side of the axis.
            if (!atPole && major > 0.0) {
                f.curves.push_back(
                    {circle(side * 0.5 * (std::abs(z) + minor), major), Contact::Touching});
            }
            return f;
        }
        if (std::abs(z) > minor) return f;
        const double w = std::sqrt((minor - std::abs(z)) * (minor + std::abs(z)));
        for (const double radius : {major + w, major - w}) {
            // One no wider than nothing is on the part of the circle the surface does not have; and
            // a tip that touches the plane may stand through it, by less than the tolerance.
            if (!(radius > 0.0) || (atPole && radius != major + w)) continue;
            if (atPole && !(major > 0.0)) continue;
            f.curves.push_back({circle(z, radius), Contact::Crossing});
        }
        return f;
    }
    if (std::abs(along) * minor + std::abs(off) <= kAligned * ops.tol.linear) {
        // Through the axis: the tube's circle on either side, or as much of it as the torus has.
        // The two parts of that meet at the poles.
        f.solved = true;
        const double half = torus.reachesAxis() ? torus.poleAngle() : std::numbers::pi;
        if (torus.reachesAxis()) {
            const Vec3 up = frame.z * (minor * std::sin(torus.poleAngle()));
            f.meetings.push_back(frame.origin + up);
            if (2.0 * up.length() > ops.tol.linear) f.meetings.push_back(frame.origin - up);
        }
        const Vec3 out = frame.z.cross(flat.normal);
        const Vec3 e = out / out.length();
        for (const double side : {1.0, -1.0}) {
            f.curves.push_back(
                {arcCarrier(frame.origin + e * (side * major), e * side, frame.z, minor, half),
                 Contact::Crossing});
        }
        return f;
    }
    return f;  // the general path's
}

}  // namespace

ClosedForm planeWith(const Operands& ops) {
    const bool first = ops.a->kind() == SurfaceKind::Plane;
    const Surface& p = first ? *ops.a : *ops.b;
    const Surface& s = first ? *ops.b : *ops.a;
    const UvBox& box = first ? ops.boxB : ops.boxA;
    if (p.kind() != SurfaceKind::Plane) return {};
    const auto& plane = static_cast<const Plane&>(p);
    switch (s.kind()) {
        case SurfaceKind::Plane:
            return withPlane(ops);
        case SurfaceKind::Cylinder: {
            const auto& c = static_cast<const Cylinder&>(s);
            return withRound(ops, plane, c.frame(), c.radius(), 0.0,
                             heights(box.v, c.axialScale()));
        }
        case SurfaceKind::Cone: {
            const auto& c = static_cast<const Cone&>(s);
            return withRound(ops, plane, c.frame(), c.radius(), std::tan(c.halfAngle()),
                             heights(box.v, c.axialScale()));
        }
        case SurfaceKind::Sphere:
            return withSphere(ops, plane, static_cast<const Sphere&>(s));
        case SurfaceKind::Torus:
            return withTorus(ops, plane, static_cast<const Torus&>(s));
        case SurfaceKind::Nurbs:
            break;
    }
    return {};
}

}  // namespace hz::geo::intersect::detail
