// Coaxial surfaces of revolution, two spheres and parallel cylinders, in closed form (exact
// kernel, stage 4).
//
// Two surfaces of revolution about one axis are met in the half plane through it: each is a
// meridian there, a line (a cylinder's, a cone's) or a circle (a sphere's, a torus's), and where
// the two meridians meet, at the distance |x| from the axis and the height z, the surfaces meet in
// a circle, or, on the axis, in a point. The plane is taken whole, x signed, so that a cone's
// second nappe is its generator's line carried on past the apex: one of the first surface's two
// mirrored meridians is met with both of the second's, and each circle is found once. A tangency
// of the meridians is a touching circle, and meridians that are one line or one circle are one
// surface. The same plane geometry, across the axis instead of along it, gives two cylinders with
// parallel axes, and along the line of their centres two spheres.
//
// Two cylinders of one radius whose axes cross meet in two ellipses.

#include <algorithm>
#include <cmath>
#include <memory>
#include <optional>
#include <string>
#include <utility>
#include <vector>

#include "Clip.h"
#include "horizon/geometry/surfaces/AnalyticSurfaces.h"
#include "horizon/math/Vec2.h"

namespace hz::geo::intersect::detail {

namespace {

using math::Vec2;
using math::Vec3;

/// Two circles closer than this many tolerances in centre and radius together, and not one, lie
/// within the tolerance of each other over part of their length only.
constexpr double kNearlyOne = 4.0;
/// Places between a cone's apex and a circle about it where the separation is looked at: within
/// the tolerance at all of them, the circle is the apex's.
constexpr int kApexSamples = 8;
/// Two lines whose directions' cross product is below this are parallel, to rounding.
constexpr double kParallel = 1e-15;
/// The least the sine of the angle two cylinders cross at is, in tolerances over their radius, for
/// them to be taken as crossing: at less than that the one lies along the other for a good part of
/// it, within the tolerance.
constexpr double kLeastCrossing = 100.0;

double largest(const Vec3& v) {
    return std::max({std::abs(v.x), std::abs(v.y), std::abs(v.z)});
}

/// A meridian: x = radius + slope z (a line, over the box's heights), or the circle about
/// (centre.x, centre.y) of radius @c radius.
struct Meridian {
    bool line = false;
    double radius = 0.0, slope = 0.0;
    Interval heights;  ///< a line's, over its box
    Vec2 centre;       ///< a circle's, (x, z)
    /// Of a circle that reaches the axis (a torus's, whose tube does), the side of it the surface
    /// has: 1 for x > 0, -1 for x < 0; 0 for any other meridian, all of which counts.
    double side = 0.0;
    double end = 0.0;  ///< the angle at the centre, from that side, to where it comes to the axis
    /// Its mirror in the axis.
    Meridian mirrored() const {
        Meridian m = *this;
        if (line) {
            m.radius = -radius;
            m.slope = -slope;
        } else {
            m.centre.x = -centre.x;
            m.side = -side;
        }
        return m;
    }
    Vec2 at(double z) const { return {radius + slope * z, z}; }
    /// The angle at the centre of the direction to @p p, from the side the surface has.
    double angleOf(const Vec2& p) const {
        return std::atan2(p.y - centre.y, side * (p.x - centre.x));
    }
    /// The signed distance of @p p from it.
    double distance(const Vec2& p) const {
        if (line) return (p.x - radius - slope * p.y) / std::hypot(1.0, slope);
        if (side != 0.0 && std::abs(angleOf(p)) > end) {
            // Nearest an end of it: within an apple, or past a lemon's tip.
            const double pole = centre.y + std::copysign(radius * std::sin(end), p.y - centre.y);
            const double d = (p - Vec2{0.0, pole}).length();
            return side * centre.x < 0.0 ? d : -d;
        }
        return (p - centre).length() - radius;
    }
    /// The heights at which the surface comes to a point on the axis with its sides at an angle: a
    /// cone's apex, or a torus's two poles.
    std::vector<double> tips() const {
        if (line && slope != 0.0) return {-radius / slope};
        if (side == 0.0) return {};
        const double up = radius * std::sin(end);
        return {centre.y - up, centre.y + up};
    }
    /// The place the fraction @p f of the way along it from its tip @p tip to @p place, on it.
    Vec2 from(double tip, const Vec2& place, double f) const {
        if (line) return at(tip + (place.y - tip) * f);
        const double start = tip < centre.y ? -end : end;
        const double t = start + (angleOf(place) - start) * f;
        return centre + Vec2{side * std::cos(t), std::sin(t)} * radius;
    }
};

/// Where two plane curves meet.
struct Meetings {
    struct Place {
        Vec2 at;
        Contact contact = Contact::Crossing;
    };
    std::vector<Place> places;
    bool one = false;     ///< they are one curve
    bool partly = false;  ///< they run within the tolerance over part of their length
};

Meetings lineLine(const Meridian& a, const Meridian& b, const math::ModelTolerance& tol,
                  double size) {
    Meetings m;
    const auto lies = [&](const Meridian& p, const Meridian& q) {
        return withinTolerance(q.distance(p.at(p.heights.min)), tol, size) &&
               withinTolerance(q.distance(p.at(p.heights.max)), tol, size);
    };
    if (lies(a, b) || lies(b, a)) {
        m.one = true;
        return m;
    }
    const double part = a.slope - b.slope;
    if (std::abs(part) <= kParallel * (1.0 + std::abs(a.slope))) return m;
    m.places.push_back({a.at((b.radius - a.radius) / part), Contact::Crossing});
    return m;
}

Meetings lineCircle(const Meridian& line, const Meridian& circle, const math::ModelTolerance& tol,
                    double size) {
    Meetings m;
    const double norm = std::hypot(1.0, line.slope);
    const Vec2 along{line.slope / norm, 1.0 / norm};
    const Vec2 across{1.0 / norm, -line.slope / norm};
    const double d = line.distance(circle.centre);  // the centre is d along `across` from the line
    const Vec2 foot = circle.centre - across * d;
    const double r = circle.radius;
    if (withinTolerance(std::abs(d) - r, tol, size)) {
        const double side = d < 0.0 ? -1.0 : 1.0;
        m.places.push_back(
            {circle.centre - across * (side * 0.5 * (std::abs(d) + r)), Contact::Touching});
        return m;
    }
    if (std::abs(d) > r) return m;
    const double half = std::sqrt((r - std::abs(d)) * (r + std::abs(d)));
    m.places.push_back({foot + along * half, Contact::Crossing});
    m.places.push_back({foot - along * half, Contact::Crossing});
    return m;
}

/// Two circles about @p c1 and @p c2. A touching place is on the line of their centres, midway
/// between them.
Meetings circleCircle(const Vec2& c1, double r1, const Vec2& c2, double r2,
                      const math::ModelTolerance& tol, double size) {
    Meetings m;
    const Vec2 between = c2 - c1;
    const double d = between.length();
    const double larger = std::max(r1, r2);
    const double smaller = std::min(r1, r2);
    if (withinTolerance(d + (larger - smaller), tol, size)) {
        m.one = true;
        return m;
    }
    if (d + (larger - smaller) <= kNearlyOne * tol.linear &&
        withinTolerance((larger - smaller) - d, tol, size)) {
        m.partly = true;
        return m;
    }
    if (!(d > 0.0)) return m;
    const Vec2 u = between / d;
    if (withinTolerance(d - (r1 + r2), tol, size)) {
        m.places.push_back({c1 + u * (0.5 * (r1 + (d - r2))), Contact::Touching});
        return m;
    }
    if (withinTolerance(d - (larger - smaller), tol, size)) {
        // The smaller inside the larger, towards the smaller's centre.
        const Vec2 out = r1 >= r2 ? u : u * -1.0;
        const Vec2& c = r1 >= r2 ? c1 : c2;
        m.places.push_back({c + out * (0.5 * (larger + (d + smaller))), Contact::Touching});
        return m;
    }
    if (d > r1 + r2 || d < larger - smaller) return m;
    // Along the centres' line, and square to it (Heron's product, no cancellation).
    const double x = 0.5 * (d + (r1 - r2) * ((r1 + r2) / d));
    const double area = (d + r1 + r2) * (r1 + r2 - d) * (d - r1 + r2) * (d + r1 - r2);
    const double y = std::sqrt(std::max(0.0, area)) / (2.0 * d);
    const Vec2 v = u.perpendicular();
    m.places.push_back({c1 + u * x + v * y, Contact::Crossing});
    m.places.push_back({c1 + u * x - v * y, Contact::Crossing});
    return m;
}

const char* const kPartly =
    "the surfaces run within the tolerance of each other over part of the boxes, bounded by a "
    "curve";

/// The axis two surfaces share, with an x and y across it.
struct Axis {
    Vec3 o, x, y, z;
    double heightOf(const Vec3& p) const { return (p - o).dot(z); }
    double off(const Vec3& p) const {
        const Vec3 d = p - o;
        return (d - z * d.dot(z)).length();
    }
};

const Frame& frameOfRound(const Surface& s) {
    switch (s.kind()) {
        case SurfaceKind::Cylinder:
            return static_cast<const Cylinder&>(s).frame();
        case SurfaceKind::Cone:
            return static_cast<const Cone&>(s).frame();
        case SurfaceKind::Torus:
            return static_cast<const Torus&>(s).frame();
        default:
            return static_cast<const Sphere&>(s).frame();
    }
}

/// How far the surface's box reaches from its frame's origin.
double reachOf(const Surface& s, const UvBox& box) {
    const auto along = [&](double scale) {
        return std::max(std::abs(box.v.min), std::abs(box.v.max)) * std::abs(scale);
    };
    switch (s.kind()) {
        case SurfaceKind::Cylinder: {
            const auto& c = static_cast<const Cylinder&>(s);
            return along(c.axialScale()) + c.radius();
        }
        case SurfaceKind::Cone: {
            const auto& c = static_cast<const Cone&>(s);
            const double h = along(c.axialScale());
            return h * (1.0 + std::abs(std::tan(c.halfAngle()))) + std::abs(c.radius());
        }
        case SurfaceKind::Torus: {
            const auto& c = static_cast<const Torus&>(s);
            return std::abs(c.majorRadius()) + c.minorRadius();
        }
        default:
            return static_cast<const Sphere&>(s).radius();
    }
}

/// The meridian of @p s about @p axis (on the side x > 0 for a torus), its frame's axis along the
/// axis or against it.
Meridian meridianOf(const Surface& s, const UvBox& box, const Axis& axis) {
    Meridian m;
    const Frame& f = frameOfRound(s);
    const double at = axis.heightOf(f.origin);
    const double with = f.z.dot(axis.z) < 0.0 ? -1.0 : 1.0;
    const auto line = [&](double radius, double slope, double scale) {
        m.line = true;
        m.slope = slope * with;
        m.radius = radius - m.slope * at;
        const double a = at + with * scale * box.v.min;
        const double b = at + with * scale * box.v.max;
        m.heights = {std::min(a, b), std::max(a, b)};
    };
    switch (s.kind()) {
        case SurfaceKind::Cylinder: {
            const auto& c = static_cast<const Cylinder&>(s);
            line(c.radius(), 0.0, c.axialScale());
            break;
        }
        case SurfaceKind::Cone: {
            const auto& c = static_cast<const Cone&>(s);
            line(c.radius(), std::tan(c.halfAngle()), c.axialScale());
            break;
        }
        case SurfaceKind::Torus: {
            const auto& c = static_cast<const Torus&>(s);
            m.centre = {c.majorRadius(), at};
            m.radius = c.minorRadius();
            if (c.reachesAxis()) {
                m.side = 1.0;
                m.end = c.poleAngle();
            }
            break;
        }
        default:
            m.centre = {0.0, at};
            m.radius = static_cast<const Sphere&>(s).radius();
            break;
    }
    return m;
}

Meetings meet(const Meridian& a, const Meridian& b, const math::ModelTolerance& tol, double size) {
    if (a.line && b.line) return lineLine(a, b, tol, size);
    if (a.line) return lineCircle(a, b, tol, size);
    if (b.line) return lineCircle(b, a, tol, size);
    return circleCircle(a.centre, a.radius, b.centre, b.radius, tol, size);
}

/// Whether the circle at @p place is that of a tip of @p pointed: the other meridian stays within
/// the tolerance of its own from the tip to it. The two then meet at the tip, a point.
bool isTips(const Meridian& pointed, const Meridian& other, const Vec2& place,
            const math::ModelTolerance& tol, double size) {
    const auto stays = [&](double tip) {
        for (int i = 0; i <= kApexSamples; ++i) {
            const Vec2 p = pointed.from(tip, place, static_cast<double>(i) / kApexSamples);
            const double d =
                std::min(std::abs(other.distance(p)), std::abs(other.mirrored().distance(p)));
            if (!withinTolerance(d, tol, size)) return false;
        }
        return true;
    };
    const std::vector<double> tips = pointed.tips();
    return std::any_of(tips.begin(), tips.end(), stays);
}

/// The height @p other comes to the axis at beside @p tip, on it: a sphere's pole, or a tip of its
/// own; @p tip itself where it has none so near.
double axisHeight(const Meridian& other, double tip, const math::ModelTolerance& tol) {
    if (!other.line && other.side == 0.0 && other.centre.x == 0.0) {
        return other.centre.y + (tip < other.centre.y ? -other.radius : other.radius);
    }
    for (const double z : other.tips()) {
        if (std::abs(z - tip) <= 2.0 * tol.linear) return z;
    }
    return tip;
}

ClosedForm revolutions(const Operands& ops, const Axis& axis, double size) {
    ClosedForm f;
    f.solved = true;
    // One of the first's two mirrored meridians with both of the second's; a sphere's is its own
    // mirror, so it goes second.
    const bool swap = ops.a->kind() == SurfaceKind::Sphere;
    const Meridian a = meridianOf(swap ? *ops.b : *ops.a, swap ? ops.boxB : ops.boxA, axis);
    const Meridian b = meridianOf(swap ? *ops.a : *ops.b, swap ? ops.boxA : ops.boxB, axis);
    std::vector<Meridian> second{b};
    if (b.line || b.centre.x != 0.0 || b.side != 0.0) second.push_back(b.mirrored());
    // Whether a place is on the side of the axis a surface has.
    const auto has = [](const Meridian& m, const Vec2& at) { return m.side * at.x >= 0.0; };
    bool atApex = false;
    for (const Meridian& other : second) {
        // Across the axis from one another: they share its tips at most.
        if (a.side * other.side < 0.0) continue;
        const Meetings m = meet(a, other, ops.tol, size);
        if (m.one) {
            f.curves.clear();
            f.points.clear();
            f.coincident = true;
            return f;
        }
        if (m.partly) {
            f.problem = kPartly;
            return f;
        }
        for (const Meetings::Place& p : m.places) {
            if (!has(a, p.at) || !has(other, p.at)) continue;
            if (isTips(a, other, p.at, ops.tol, size) || isTips(other, a, p.at, ops.tol, size)) {
                atApex = true;
                continue;
            }
            const double r = std::abs(p.at.x);
            if (!(r > 0.0)) continue;
            f.curves.push_back(
                {circleCarrier(axis.o + axis.z * p.at.y, axis.x, axis.y, r), p.contact});
        }
    }
    // A tip on the other surface, or beside it on either side with no circle between.
    std::vector<double> found;
    for (const auto& [pointed, other] : {std::pair<const Meridian&, const Meridian&>{a, b},
                                         std::pair<const Meridian&, const Meridian&>{b, a}}) {
        for (const double tip : pointed.tips()) {
            if (!withinTolerance(other.distance({0.0, tip}), ops.tol, size)) continue;
            // Midway along the axis to the other surface.
            const double at = 0.5 * (tip + axisHeight(other, tip, ops.tol));
            const bool again = std::any_of(found.begin(), found.end(), [&](double z) {
                return std::abs(z - at) <= 2.0 * ops.tol.linear;
            });
            if (again) continue;
            found.push_back(at);
            f.points.push_back({axis.o + axis.z * at, Contact::Touching});
            atApex = false;
        }
    }
    if (atApex) f.problem = "a circle about an apex was found, and not the apex";
    return f;
}

ClosedForm twoSpheres(const Operands& ops, const Sphere& a, const Sphere& b) {
    ClosedForm f;
    f.solved = true;
    const Vec3& ca = a.frame().origin;
    const Vec3& cb = b.frame().origin;
    const double ra = a.radius();
    const double rb = b.radius();
    const Vec3 between = cb - ca;
    const double d = between.length();
    const double size = std::max(largest(ca) + ra, largest(cb) + rb);
    const Meetings m = circleCircle({0.0, 0.0}, ra, {d, 0.0}, rb, ops.tol, size);
    f.coincident = m.one;
    if (m.partly) f.problem = kPartly;
    if (m.places.empty()) return f;
    const Frame at = Frame::fromAxis(ca, between, a.frame().x);
    const Meetings::Place& p = m.places.front();
    if (p.contact == Contact::Touching) {
        f.points.push_back({ca + at.z * p.at.x, Contact::Touching});
    } else {
        f.curves.push_back(
            {circleCarrier(ca + at.z * p.at.x, at.x, at.y, std::abs(p.at.y)), Contact::Crossing});
    }
    return f;
}

ClosedForm parallelCylinders(const Operands& ops, const Cylinder& a, const Cylinder& b) {
    // Across A's axis: the two circles there.
    ClosedForm f;
    const Frame& fa = a.frame();
    const Frame& fb = b.frame();
    const double tilt = fa.z.cross(fb.z).length();
    const double reach = std::max(reachOf(a, ops.boxA), reachOf(b, ops.boxB));
    // B's axis is taken where it passes the middle of B's box.
    const Vec3 mid = fb.origin + fb.z * (0.5 * (ops.boxB.v.min + ops.boxB.v.max) * b.axialScale());
    if (tilt * reach > kAligned * ops.tol.linear) return f;
    f.solved = true;
    const Vec3 d = mid - fa.origin;
    const Vec2 centre{d.dot(fa.x), d.dot(fa.y)};
    const double size = std::max(largest(fa.origin), largest(fb.origin)) + reach;
    const Meetings m = circleCircle({0.0, 0.0}, a.radius(), centre, b.radius(), ops.tol, size);
    f.coincident = m.one;
    if (m.partly) f.problem = kPartly;
    for (const Meetings::Place& p : m.places) {
        f.curves.push_back(
            {lineCarrier(fa.origin + fa.x * p.at.x + fa.y * p.at.y, fa.z), p.contact});
    }
    return f;
}

/// Two cylinders of one radius whose axes cross: where their surfaces do is all in the two planes
/// midway between the axes, an ellipse in each. The two cross where they are both farthest from the
/// axes' plane, and there the surfaces touch.
ClosedForm crossingCylinders(const Operands& ops, const Cylinder& a, const Cylinder& b) {
    ClosedForm f;
    const Frame& fa = a.frame();
    const Frame& fb = b.frame();
    const double r = 0.5 * (a.radius() + b.radius());
    const Vec3 za = fa.z;
    const Vec3 zb = fa.z.dot(fb.z) < 0.0 ? fb.z * -1.0 : fb.z;
    const Vec3 across = za.cross(zb);
    const double sine = across.length();
    if (sine * r <= kLeastCrossing * ops.tol.linear) return f;
    // Where the one axis is nearest to the other, and how far they pass from one another.
    const Vec3 up = across / sine;
    const Vec3 between = fb.origin - fa.origin;
    const double apart = between.dot(up);
    if (std::abs(apart) + std::abs(a.radius() - b.radius()) > kAligned * ops.tol.linear) return f;
    const Vec3 centre = fa.origin + za * (between.cross(zb).dot(up) / sine) + up * (0.5 * apart);
    f.solved = true;
    f.meetings = {centre + up * r, centre - up * r};
    for (const double side : {1.0, -1.0}) {
        // Its long axis is as far from both axes: it is where that is a radius from them.
        const Vec3 way = (za + zb * side).normalized();
        f.curves.push_back(
            {ellipseCarrier(centre, way, up, r / za.cross(way).length(), r), Contact::Crossing});
    }
    return f;
}

/// The axis the two share, if they share one: within a small fraction of the tolerance over both
/// boxes.
std::optional<Axis> sharedAxis(const Operands& ops) {
    const bool swap = ops.a->kind() == SurfaceKind::Sphere;
    const Surface& first = swap ? *ops.b : *ops.a;
    const Surface& second = swap ? *ops.a : *ops.b;
    const UvBox& box = swap ? ops.boxA : ops.boxB;
    const Frame& f = frameOfRound(first);
    const Axis axis{f.origin, f.x, f.y, f.z};
    const Frame& g = frameOfRound(second);
    double off = axis.off(g.origin);
    if (second.kind() != SurfaceKind::Sphere) {
        off += f.z.cross(g.z).length() * reachOf(second, box);
    }
    if (off > kAligned * ops.tol.linear) return std::nullopt;
    return axis;
}

}  // namespace

ClosedForm coaxial(const Operands& ops) {
    const SurfaceKind ka = ops.a->kind();
    const SurfaceKind kb = ops.b->kind();
    const auto round = [](SurfaceKind k) {
        return k == SurfaceKind::Cylinder || k == SurfaceKind::Cone || k == SurfaceKind::Sphere ||
               k == SurfaceKind::Torus;
    };
    if (!round(ka) || !round(kb)) return {};
    if (ka == SurfaceKind::Sphere && kb == SurfaceKind::Sphere) {
        return twoSpheres(ops, static_cast<const Sphere&>(*ops.a),
                          static_cast<const Sphere&>(*ops.b));
    }
    if (ka == SurfaceKind::Cylinder && kb == SurfaceKind::Cylinder) {
        const auto& a = static_cast<const Cylinder&>(*ops.a);
        const auto& b = static_cast<const Cylinder&>(*ops.b);
        ClosedForm f = parallelCylinders(ops, a, b);
        return f.solved ? f : crossingCylinders(ops, a, b);
    }
    const std::optional<Axis> axis = sharedAxis(ops);
    if (!axis) return {};
    const double size = std::max(largest(frameOfRound(*ops.a).origin) + reachOf(*ops.a, ops.boxA),
                                 largest(frameOfRound(*ops.b).origin) + reachOf(*ops.b, ops.boxB));
    return revolutions(ops, *axis, size);
}

}  // namespace hz::geo::intersect::detail
