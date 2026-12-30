#pragma once

// Solids given by their numbers, so that what the exact Boolean makes of them can be checked
// against the numbers alone: which points a shape holds and what it measures are worked out here
// from closed forms, with nothing of the kernel's. For the tests, the fuzzer and the comparison
// with OpenCASCADE: no GoogleTest.

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstdlib>
#include <limits>
#include <memory>
#include <numbers>
#include <random>
#include <string>
#include <utility>
#include <vector>

#include "horizon/drafting/DraftEntity.h"
#include "horizon/drafting/DraftLine.h"
#include "horizon/drafting/SketchPlane.h"
#include "horizon/geometry/Frame.h"
#include "horizon/math/Vec2.h"
#include "horizon/math/Vec3.h"
#include "horizon/modeling/ExactBoolean.h"
#include "horizon/modeling/ExactExtrude.h"
#include "horizon/modeling/ExactPrimitives.h"
#include "horizon/modeling/ExactRevolve.h"
#include "horizon/modeling/Naming.h"
#include "horizon/topology/Solid.h"

namespace hz::boolean_cases {

inline constexpr double kPi = std::numbers::pi;

using SolidPtr = std::unique_ptr<topo::Solid>;

/// @p solid with its edges named as a feature names them.
inline SolidPtr named(SolidPtr solid) {
    model::nameEdgesLogically(*solid);
    return solid;
}

/// @p solid with its names those of the feature @p to.
inline SolidPtr renamed(SolidPtr solid, const std::string& to) {
    model::scopeToFeature(*solid, to);
    return named(std::move(solid));
}

/// The place of @p p in the axes of @p f.
inline math::Vec3 placeIn(const geo::Frame& f, const math::Vec3& p) {
    const math::Vec3 d = p - f.origin;
    return {d.dot(f.x), d.dot(f.y), d.dot(f.z)};
}

/// The point at @p at in the axes of @p f.
inline math::Vec3 pointOf(const geo::Frame& f, const math::Vec3& at) {
    return f.origin + f.x * at.x + f.y * at.y + f.z * at.z;
}

/// How far @p p is from the line from @p a to @p b.
inline double fromLine(const math::Vec2& p, const math::Vec2& a, const math::Vec2& b) {
    const math::Vec2 way = b - a;
    const double length = way.dot(way);
    const double t = length > 0.0 ? std::clamp((p - a).dot(way) / length, 0.0, 1.0) : 0.0;
    return (p - (a + way * t)).length();
}

/// A solid by its numbers, in its frame.
struct Shape {
    enum class Kind {
        Box,       ///< from the origin, a by b by c
        Cylinder,  ///< about z, radius a, c high
        Cone,      ///< about z, radius a at its foot and b at its top (0 for a tip), c high
        Sphere,    ///< about the origin, radius a
        Torus,     ///< about z, its tube's centre a out and b thick, b < a
        Sector,    ///< the part of a ball of radius a from x round to the angle b
        Prism,     ///< the polygon @c corners in x and y, c high
        Turned     ///< the polygon @c corners in x (never negative) and z, turned about z
    };
    Kind kind = Kind::Box;
    geo::Frame frame;
    double a = 1.0, b = 1.0, c = 1.0;
    std::vector<math::Vec2> corners;  ///< counter-clockwise

    /// The solid, by the kernel; null where it does not make one.
    SolidPtr made() const {
        switch (kind) {
            case Kind::Box:
                return model::exact::makeBox(frame, a, b, c);
            case Kind::Cylinder:
                return model::exact::makeCylinder(frame, a, c);
            case Kind::Cone:
                return model::exact::makeCone(frame, a, b, c);
            case Kind::Sphere:
                return model::exact::makeSphere(frame, a);
            case Kind::Torus:
                return model::exact::makeTorus(frame, a, b);
            case Kind::Sector:
                return model::exact::makeSphereSector(frame, a, b);
            case Kind::Prism:
                return model::exact::extrude(
                    profile(), draft::SketchPlane(frame.origin, frame.z, frame.x), frame.z, c, "x");
            case Kind::Turned:
                return model::exact::revolve(
                    profile(), draft::SketchPlane(frame.origin, frame.y * -1.0, frame.x),
                    frame.origin, frame.z, 2.0 * kPi, "x");
        }
        return nullptr;
    }

    /// Whether @p p is in it. On its skin, either.
    bool holds(const math::Vec3& p) const {
        const math::Vec3 at = placeIn(frame, p);
        const double rho = std::hypot(at.x, at.y);
        switch (kind) {
            case Kind::Box:
                return at.x > 0 && at.x < a && at.y > 0 && at.y < b && at.z > 0 && at.z < c;
            case Kind::Cylinder:
                return rho < a && at.z > 0 && at.z < c;
            case Kind::Cone:
                return at.z > 0 && at.z < c && rho < a + (b - a) * at.z / c;
            case Kind::Sphere:
                return at.length() < a;
            case Kind::Torus:
                return std::hypot(rho - a, at.z) < b;
            case Kind::Sector: {
                const double turn = std::atan2(at.y, at.x);
                return at.length() < a && (turn < 0.0 ? turn + 2.0 * kPi : turn) < b;
            }
            case Kind::Prism:
                return at.z > 0 && at.z < c && inPolygon({at.x, at.y});
            case Kind::Turned:
                return inPolygon({rho, at.z});
        }
        return false;
    }

    /// No farther than @p p is from its skin.
    double clear(const math::Vec3& p) const {
        const math::Vec3 at = placeIn(frame, p);
        const double rho = std::hypot(at.x, at.y);
        const double caps = std::min(std::abs(at.z), std::abs(at.z - c));
        switch (kind) {
            case Kind::Box:
                return std::min(
                    {caps, std::abs(at.x), std::abs(at.x - a), std::abs(at.y), std::abs(at.y - b)});
            case Kind::Cylinder:
                return std::min(caps, std::abs(rho - a));
            case Kind::Cone:
                return std::min(
                    caps, std::abs(rho - (a + (b - a) * at.z / c)) * c / std::hypot(c, b - a));
            case Kind::Sphere:
                return std::abs(at.length() - a);
            case Kind::Torus:
                return std::abs(std::hypot(rho - a, at.z) - b);
            case Kind::Sector:
                return std::min({std::abs(at.length() - a), std::abs(at.y),
                                 std::abs(at.x * std::sin(b) - at.y * std::cos(b))});
            case Kind::Prism:
                return std::min(caps, fromPolygon({at.x, at.y}));
            case Kind::Turned:
                return fromPolygon({rho, at.z});
        }
        return 0.0;
    }

    double volume() const {
        switch (kind) {
            case Kind::Box:
                return a * b * c;
            case Kind::Cylinder:
                return kPi * a * a * c;
            case Kind::Cone:
                return kPi / 3.0 * c * (a * a + a * b + b * b);
            case Kind::Sphere:
                return 4.0 / 3.0 * kPi * a * a * a;
            case Kind::Torus:
                return 2.0 * kPi * kPi * a * b * b;
            case Kind::Sector:
                return 2.0 / 3.0 * b * a * a * a;
            case Kind::Prism:
            case Kind::Turned:
                break;
        }
        double area = 0.0;    // of the polygon
        double moment = 0.0;  // its integral of x
        for (std::size_t i = 0; i < corners.size(); ++i) {
            const math::Vec2& p = corners[i];
            const math::Vec2& q = corners[(i + 1) % corners.size()];
            area += 0.5 * p.cross(q);
            moment += (p.x + q.x) * p.cross(q) / 6.0;
        }
        return kind == Kind::Prism ? area * c : 2.0 * kPi * moment;
    }

    /// A point within its reach, or a little beyond it, by three numbers from 0 to 1.
    math::Vec3 pointAbout(double p, double q, double r) const {
        math::Vec2 lo(-a, -a);
        math::Vec2 hi(a, a);
        double foot = 0.0;
        double top = c;
        switch (kind) {
            case Kind::Box:
                lo = {0, 0};
                hi = {a, b};
                break;
            case Kind::Cylinder:
                break;
            case Kind::Cone:
                hi = {std::max(a, b), std::max(a, b)};
                lo = hi * -1.0;
                break;
            case Kind::Sphere:
            case Kind::Sector:
                foot = -a;
                top = a;
                break;
            case Kind::Torus:
                hi = {a + b, a + b};
                lo = hi * -1.0;
                foot = -b;
                top = b;
                break;
            case Kind::Prism:
            case Kind::Turned: {
                hi = lo = corners.front();
                for (const math::Vec2& corner : corners) {
                    lo = {std::min(lo.x, corner.x), std::min(lo.y, corner.y)};
                    hi = {std::max(hi.x, corner.x), std::max(hi.y, corner.y)};
                }
                if (kind == Kind::Prism) break;
                foot = lo.y;
                top = hi.y;
                hi = {hi.x, hi.x};
                lo = hi * -1.0;
                break;
            }
        }
        const auto between = [](double from, double to, double t) {
            return from + (to - from) * (1.1 * t - 0.05);
        };
        return pointOf(frame,
                       {between(lo.x, hi.x, p), between(lo.y, hi.y, q), between(foot, top, r)});
    }

private:
    std::vector<std::shared_ptr<draft::DraftEntity>> profile() const {
        std::vector<std::shared_ptr<draft::DraftEntity>> lines;
        lines.reserve(corners.size());
        for (std::size_t i = 0; i < corners.size(); ++i) {
            lines.push_back(
                std::make_shared<draft::DraftLine>(corners[i], corners[(i + 1) % corners.size()]));
        }
        return lines;
    }

    bool inPolygon(const math::Vec2& p) const {
        bool in = false;
        for (std::size_t i = 0; i < corners.size(); ++i) {
            const math::Vec2& q = corners[i];
            const math::Vec2& r = corners[(i + 1) % corners.size()];
            if ((q.y > p.y) == (r.y > p.y)) continue;
            if (p.x < q.x + (r.x - q.x) * (p.y - q.y) / (r.y - q.y)) in = !in;
        }
        return in;
    }

    double fromPolygon(const math::Vec2& p) const {
        double least = std::numeric_limits<double>::infinity();
        for (std::size_t i = 0; i < corners.size(); ++i) {
            const math::Vec2& q = corners[i];
            const math::Vec2& r = corners[(i + 1) % corners.size()];
            // A turned polygon's side on the axis is no part of its skin.
            if (kind == Kind::Turned && q.x == 0.0 && r.x == 0.0) continue;
            least = std::min(least, fromLine(p, q, r));
        }
        return least;
    }
};

/// Shapes put together one after another: the first, and what each of the others does to it.
struct Recipe {
    struct Step {
        model::BooleanType type = model::BooleanType::Union;
        Shape shape;
    };
    Shape first;
    std::vector<Step> then;

    bool holds(const math::Vec3& p) const {
        bool in = first.holds(p);
        for (const Step& step : then) in = after(step.type, in, step.shape.holds(p));
        return in;
    }
    /// No farther than @p p is from the skin of any of them.
    double clear(const math::Vec3& p) const {
        double least = first.clear(p);
        for (const Step& step : then) least = std::min(least, step.shape.clear(p));
        return least;
    }
    static bool after(model::BooleanType type, bool one, bool other) {
        switch (type) {
            case model::BooleanType::Union:
                return one || other;
            case model::BooleanType::Subtract:
                return one && !other;
            case model::BooleanType::Intersect:
                return one && other;
        }
        return false;
    }
};

/// A number in [@p lo, @p hi), the same in every standard library (whose distributions differ).
inline double uniform(std::mt19937& rng, double lo, double hi) {
    return lo + (hi - lo) * (static_cast<double>(rng()) / 4294967296.0);
}

/// A whole number from @p lo to @p hi.
inline int whole(std::mt19937& rng, int lo, int hi) {
    return lo + static_cast<int>(rng() % static_cast<unsigned long>(hi - lo + 1));
}

/// The same with twice as many of its digits at random, as those of libstdc++ are.
inline double real(std::mt19937& rng, double lo, double hi) {
    const auto low = static_cast<double>(rng());
    const auto high = static_cast<double>(rng());
    return (low + high * 4294967296.0) / 18446744073709551616.0 * (hi - lo) + lo;
}

/// A whole number from @p lo to @p hi, each as often as the others.
inline int evenly(std::mt19937& rng, int lo, int hi) {
    const auto many = static_cast<std::uint32_t>(hi - lo + 1);
    std::uint64_t product = static_cast<std::uint64_t>(rng()) * many;
    while (static_cast<std::uint32_t>(product) < (0U - many) % many) {
        product = static_cast<std::uint64_t>(rng()) * many;
    }
    return lo + static_cast<int>(product >> 32U);
}

inline math::Vec3 randomDirection(std::mt19937& rng) {
    const double z = uniform(rng, -1.0, 1.0);
    const double turn = uniform(rng, 0.0, 2.0 * kPi);
    const double rho = std::sqrt(1.0 - z * z);
    return {rho * std::cos(turn), rho * std::sin(turn), z};
}

/// A frame turned any way, its origin within @p reach along each axis.
inline geo::Frame randomFrame(std::mt19937& rng, double reach) {
    // One at a time: the order a call's arguments are worked out in is the compiler's.
    const double x = uniform(rng, -reach, reach);
    const double y = uniform(rng, -reach, reach);
    const double z = uniform(rng, -reach, reach);
    const math::Vec3 axis = randomDirection(rng);
    const math::Vec3 hint = randomDirection(rng);
    return geo::Frame::fromAxis({x, y, z}, axis, hint);
}

/// @p f with the last digits of its numbers moved a little: what another machine's rounding makes
/// of it. What is built in it must come out the same.
inline geo::Frame nudged(geo::Frame f, std::mt19937& rng) {
    for (math::Vec3* v : {&f.origin, &f.x, &f.y, &f.z}) {
        for (double* x : {&v->x, &v->y, &v->z}) {
            const int steps = static_cast<int>(rng() % 9U) - 4;
            for (int i = 0; i < std::abs(steps); ++i) *x = std::nextafter(*x, steps * 1e9);
        }
    }
    return f;
}

/// A shape of kind @p kind (0 to 6: box, cylinder, cone, frustum, sphere, torus, sphere sector) of
/// about @p size, placed at random within @p reach.
inline Shape randomShape(std::mt19937& rng, unsigned kind, double size, double reach) {
    using Kind = Shape::Kind;
    const geo::Frame f = randomFrame(rng, reach);
    const double a = uniform(rng, 0.3, 1.0) * size;
    const double b = uniform(rng, 0.3, 1.0) * size;
    const double c = uniform(rng, 0.3, 1.0) * size;
    switch (kind % 7) {
        case 0:
            return {Kind::Box, f, a, b, c, {}};
        case 1:
            return {Kind::Cylinder, f, 0.5 * a, 0.0, b, {}};
        case 2:
            return {Kind::Cone, f, 0.6 * a, 0.0, b, {}};
        case 3:
            return {Kind::Cone, f, 0.5 * a, 0.25 * a, b, {}};
        case 4:
            return {Kind::Sphere, f, 0.6 * a, 0.0, 0.0, {}};
        case 5:
            return {Kind::Torus, f, 0.5 * a, 0.15 * b, 0.0, {}};
        default:
            return {Kind::Sector, f, 0.7 * a, uniform(rng, 0.5, 5.5), 0.0, {}};
    }
}

/// A place on a grid, up to 4 of @p unit along each axis of @p f, moved by @p by.
inline math::Vec3 gridPlace(std::mt19937& rng, const geo::Frame& f, double unit,
                            const math::Vec3& by) {
    const int x = whole(rng, 0, 4);
    const int y = whole(rng, 0, 4);
    const int z = whole(rng, 0, 4);
    return f.origin + f.x * (unit * x) + f.y * (unit * y) + f.z * (unit * z) + by;
}

/// A frame at @p origin along any of the axes of @p f, up or down, its x along another.
inline geo::Frame gridFrame(std::mt19937& rng, const geo::Frame& f, const math::Vec3& origin) {
    const std::array<math::Vec3, 3> axes = {f.x, f.y, f.z};
    const std::size_t up = rng() % 3;
    const std::size_t seam = (up + 1 + rng() % 2) % 3;
    const double way = rng() % 2 == 0 ? 1.0 : -1.0;
    const double turn = rng() % 2 == 0 ? 1.0 : -1.0;
    return geo::Frame::fromAxis(origin, axes[up] * way, axes[seam] * turn);
}

/// A box or a pin on a grid: every size and place a whole number of @p unit in the frame @p f, the
/// whole of it moved by @p by.
inline Shape gridShape(std::mt19937& rng, const geo::Frame& f = {}, double unit = 1.0,
                       const math::Vec3& by = {}) {
    const math::Vec3 foot = gridPlace(rng, f, unit, by);
    const double a = unit * whole(rng, 1, 4);
    const double b = unit * whole(rng, 1, 4);
    const double c = unit * whole(rng, 1, 4);
    if (rng() % 2 == 0) {
        geo::Frame placed = f;
        placed.origin = foot;
        return {Shape::Kind::Box, placed, a, b, c, {}};
    }
    return {Shape::Kind::Cylinder, gridFrame(rng, f, foot), a, 0.0, c, {}};
}

/// A cone, a frustum, a ball or a ring on the grid gridShape() uses.
inline Shape gridRoundShape(std::mt19937& rng, const geo::Frame& f = {}, double unit = 1.0,
                            const math::Vec3& by = {}) {
    using Kind = Shape::Kind;
    const math::Vec3 foot = gridPlace(rng, f, unit, by);
    const geo::Frame placed = gridFrame(rng, f, foot);
    const int a = whole(rng, 1, 4);
    const int b = whole(rng, 1, 4);
    switch (rng() % 4) {
        case 0:
            return {Kind::Cone, placed, unit * a, 0.0, unit * b, {}};
        case 1:
            return {Kind::Cone, placed, unit * (a + 1), unit * a, unit * b, {}};
        case 2:
            return {Kind::Sphere, placed, unit * a, 0.0, 0.0, {}};
        default:
            return {Kind::Torus, placed, unit * (a + 1), unit * std::min(a, b), 0.0, {}};
    }
}

struct ShapePair {
    Shape a, b;
};

/// Any two of the seven kinds, @p size across, turned and placed at random @p from the origin.
inline ShapePair randomPair(std::mt19937& rng, double size = 1.0, const math::Vec3& from = {}) {
    ShapePair pair;
    for (Shape* shape : {&pair.a, &pair.b}) {
        const auto kind = static_cast<unsigned>(rng());
        *shape = randomShape(rng, kind, 10.0 * size, 4.0 * size);
        shape->frame.origin += from;
    }
    return pair;
}

/// Two whose every size and place is a whole number of @p unit along the axes of @p f, the second
/// moved by @p by.
inline ShapePair pairOnGrid(std::mt19937& rng, const geo::Frame& f = {}, double unit = 1.0,
                            const math::Vec3& by = {}) {
    const auto pick = [&](const math::Vec3& moved) {
        return rng() % 2 == 0 ? gridShape(rng, f, unit, moved)
                              : gridRoundShape(rng, f, unit, moved);
    };
    ShapePair pair;
    pair.a = pick({});
    pair.b = pick(by);
    return pair;
}

}  // namespace hz::boolean_cases
