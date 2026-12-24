#pragma once

// Random parts, each with an edge between two faces that a ball rolled along it leaves a cylinder,
// a ring or a ball on (E1 to E5 of the catalogue of stage 6), of every size and turned every way.
// For the tests and the fuzzer: no GoogleTest.

#include <array>
#include <cmath>
#include <memory>
#include <optional>
#include <random>
#include <string>
#include <utility>
#include <vector>

#include "ExactBlendCases.h"
#include "ExactBooleanCases.h"
#include "exactboolean/Operand.h"
#include "horizon/drafting/DraftArc.h"
#include "horizon/drafting/DraftLine.h"
#include "horizon/geometry/Frame.h"
#include "horizon/geometry/surfaces/AnalyticSurfaces.h"
#include "horizon/math/Vec2.h"
#include "horizon/math/Vec3.h"
#include "horizon/modeling/ExactBoolean.h"
#include "horizon/modeling/Extrude.h"
#include "horizon/modeling/MassProperties.h"
#include "horizon/modeling/Revolve.h"
#include "horizon/topology/TopologyID.h"

namespace hz::blend_cases {

/// A part with the edge that is to be rounded, by a point on it, and how large it is round there.
struct Sample {
    SolidPtr part;
    Vec3 on;
    double size = 0.0;
    geo::Frame frame;     ///< the section's: its x and y, and z that it is swept along
    bool turns = false;   ///< turned about z instead, x the distance from it and y the height
    double length = 0.0;  ///< of what is swept

    /// @p p in the plane of the section through it.
    Vec2 flat(const Vec3& p) const {
        const Vec3 d = p - frame.origin;
        const Vec2 at(d.dot(frame.x), d.dot(frame.y));
        return turns ? Vec2(at.length(), d.dot(frame.z)) : at;
    }
};

class Random {
public:
    explicit Random(unsigned seed) : m_engine(seed) {}
    double between(double a, double b) {
        return std::uniform_real_distribution<double>(a, b)(m_engine);
    }
    bool oneIn(int n) { return std::uniform_int_distribution<int>(1, n)(m_engine) == 1; }
    Vec3 way() {
        for (;;) {
            const Vec3 v(between(-1, 1), between(-1, 1), between(-1, 1));
            if (v.length() > 0.1 && v.length() < 1.0) return v.normalized();
        }
    }
    geo::Frame frame(double size) {
        return geo::Frame::fromAxis(way() * between(0, 10 * size), way(), way());
    }

private:
    std::mt19937 m_engine;
};

/// Straight from @p a to @p b, or by an arc that leaves the straight line by up to 20 degrees.
inline void side(Profile& profile, const Vec2& a, const Vec2& b, double lean) {
    if (lean == 0.0) {
        profile.push_back(std::make_shared<draft::DraftLine>(a, b));
        return;
    }
    const Vec2 middle = (a + b) * 0.5;
    const Vec2 half = (b - a) * 0.5;
    const Vec2 centre = middle + half.perpendicular() / std::tan(lean);
    const Vec2 from = (lean > 0.0 ? a : b) - centre;
    const Vec2 to = (lean > 0.0 ? b : a) - centre;
    profile.push_back(std::make_shared<draft::DraftArc>(
        centre, from.length(), std::atan2(from.y, from.x), std::atan2(to.y, to.x)));
}

/// What the two sides at the corner of a section are.
enum class Sides { TwoLines, Square, LineAndArc, TwoArcs };

/// A closed profile with a corner at @p at whose two sides, about @p size long, have the material
/// between them.
inline Profile cornered(Random& random, const Vec2& at, double size, Sides sides) {
    // How far the material turns round the corner: neither flat nor folded, whichever way an arc
    // leaves it.
    const double least = sides == Sides::LineAndArc || sides == Sides::TwoArcs ? 0.95 : 0.35;
    double turn = random.between(least, kPi - least);
    if (random.oneIn(2)) turn = 2 * kPi - turn;
    double from = random.between(0, 2 * kPi);
    if (sides == Sides::Square) {
        turn = random.oneIn(2) ? kPi / 2 : 3 * kPi / 2;
        from = kPi / 2 * std::round(from / (kPi / 2));
    }
    const auto out = [&](double angle, double far) {
        return at + Vec2(std::cos(angle), std::sin(angle)) * far;
    };
    const Vec2 first = out(from, size * random.between(0.7, 1.0));
    const Vec2 last = out(from + turn, size * random.between(0.7, 1.0));
    const auto lean = [&](bool arc) {
        return arc ? random.between(0.05, 0.3) * (random.oneIn(2) ? 1 : -1) : 0.0;
    };
    Profile profile;
    side(profile, at, first, lean(sides == Sides::TwoArcs));
    Vec2 before = first;
    if (turn > kPi) {
        for (int i = 1; i <= 4; ++i) {
            const Vec2 next = out(from + turn * i / 5, 2 * size);
            side(profile, before, next, 0);
            before = next;
        }
    }
    side(profile, before, last, 0);
    side(profile, last, at, lean(sides == Sides::TwoArcs || sides == Sides::LineAndArc));
    return profile;
}

inline double sizeOf(Random& random) {
    return std::pow(10.0, random.between(-1, 4));
}

/// E1 and E5: a section swept along.
inline Sample swept(Random& random, Sides sides) {
    const double size = sizeOf(random);
    const geo::Frame f = random.frame(size);
    const Vec2 at(random.between(-size, size), random.between(-size, size));
    const double length = size * random.between(0.5, 3);
    std::string why;
    Sample made;
    made.size = size;
    made.frame = f;
    made.length = length;
    made.on = f.origin + f.x * at.x + f.y * at.y + f.z * (length * 0.3);
    made.part = madeOr(model::Extrude::exact(cornered(random, at, size, sides),
                                             {f.origin, f.z, f.x}, f.z, length, "swept", &why),
                       "swept", why);
    return made;
}

/// The profile's x is the distance from the axis, @p f's z, and its y the height.
inline Sample turnedRound(Random& random, const geo::Frame& f, const Profile& profile,
                          const Vec2& at, double size) {
    std::string why;
    Sample made;
    made.size = size;
    made.frame = f;
    made.turns = true;
    const double angle = random.between(0.1, 6.1);
    made.on = f.origin + (f.x * std::cos(angle) + f.y * std::sin(angle)) * at.x + f.z * at.y;
    made.part = madeOr(model::Revolve::exact(profile, {f.origin, f.y * -1.0, f.x}, f.origin, f.z,
                                             2 * kPi, "turned", &why),
                       "turned", why);
    return made;
}

/// E2 and E3: a section turned.
inline Sample turned(Random& random, Sides sides) {
    const double size = sizeOf(random);
    const Vec2 at(size * random.between(2.3, 5), random.between(-size, size));
    return turnedRound(random, random.frame(size), cornered(random, at, size, sides), at, size);
}

/// E4: a ball cut flat, or two that cross, joined or what they share. The balls' centres are on the
/// axis.
inline Sample balls(Random& random) {
    const double size = sizeOf(random);
    const double r = size * random.between(1, 3);
    const double angle = random.between(-1, 1);  // of the rim, up from level
    const Vec2 at(r * std::cos(angle), r * std::sin(angle));
    Profile profile;
    const bool up = random.oneIn(2);  // the first ball's part above the rim, or that below it
    const auto arc = [&](const Vec2& centre, bool above) {
        const Vec2 out = at - centre;
        const double rim = std::atan2(out.y, out.x);
        profile.push_back(std::make_shared<draft::DraftArc>(
            centre, out.length(), above ? rim : -kPi / 2, above ? kPi / 2 : rim));
        return Vec2(0, centre.y + (above ? 1 : -1) * out.length());
    };
    const Vec2 one = arc({0, 0}, up);
    Vec2 other(0, at.y);
    if (random.oneIn(3)) {
        side(profile, at, other, 0);
    } else {
        // Clear of the first ball's own centre, and of where the two would be one.
        const Vec2 centre(0, (up ? -1 : 1) * size * random.between(-0.8, 2.5));
        if (std::abs(centre.y) < 0.3 * size) return balls(random);
        other = arc(centre, !up);
    }
    side(profile, one, other, 0);
    return turnedRound(random, random.frame(size), profile, at, size);
}

/// What a blend whose lines on the two faces of the edge of @p made go through @p touch takes off
/// it or adds there: what is between the faces and the ball's skin, its centre at @p centre, or the
/// flat from the one line to the other where there is none. The faces' own lines and circles are
/// read from their surfaces.
inline double sliverAt(const Sample& made, const std::optional<Vec3>& centre,
                       const std::array<Vec3, 2>& touch) {
    const auto flat = [&](const Vec3& p) { return made.flat(p); };
    const auto along = [&](Outline& outline, const geo::Surface& face, const Vec2& from,
                           const Vec2& to) {
        std::optional<Vec2> middle;  // of the circle the face is across the edge
        if (const auto* ball = dynamic_cast<const geo::Sphere*>(&face)) {
            middle = flat(ball->frame().origin);
        } else if (const auto* ring = dynamic_cast<const geo::Torus*>(&face)) {
            middle = Vec2(ring->majorRadius(), flat(ring->frame().origin).y);
        } else if (const auto* rod = dynamic_cast<const geo::Cylinder*>(&face)) {
            if (!made.turns) middle = flat(rod->frame().origin);
        }
        if (!middle) {
            outline.to(to);
        } else {
            outline.round(*middle, to, (from - *middle).cross(to - *middle) > 0.0);
        }
    };
    const topo::HalfEdge& edge = *edgeAt(*made.part, made.on).halfEdge;
    const Vec2 corner = flat(made.on);
    const Vec2 left = flat(touch[0]);
    const Vec2 right = flat(touch[1]);
    Outline outline(corner);
    along(outline, *edge.face->exactSurface, corner, left);
    if (centre) {
        const Vec2 middle = flat(*centre);
        outline.round(middle, right, (left - middle).cross(right - middle) > 0.0);
    } else {
        outline.to(right);
    }
    along(outline, *edge.twin->face->exactSurface, right, corner);
    return std::abs(made.turns ? outline.turned() : outline.area() * made.length);
}

/// Every kind of sample.
struct Kind {
    const char* name;
    Sample (*make)(Random&);
};

inline std::vector<Kind> kinds() {
    return {{"ALineAndALineSwept", [](Random& r) { return swept(r, Sides::TwoLines); }},
            {"ALineAndAnArcSwept", [](Random& r) { return swept(r, Sides::LineAndArc); }},
            {"TwoArcsSwept", [](Random& r) { return swept(r, Sides::TwoArcs); }},
            {"ASquareCornerTurned", [](Random& r) { return turned(r, Sides::Square); }},
            {"ALineAndALineTurned", [](Random& r) { return turned(r, Sides::TwoLines); }},
            {"ALineAndAnArcTurned", [](Random& r) { return turned(r, Sides::LineAndArc); }},
            {"TwoArcsTurned", [](Random& r) { return turned(r, Sides::TwoArcs); }},
            {"Balls", [](Random& r) { return balls(r); }}};
}

/// A box of 20 by 20 by 10 whose edge along x = 20, z = 10 runs into something that stands in its
/// way, joined to it or cut out of it. Null where that leaves no single body, or not that edge.
struct IntoAWall {
    SolidPtr thing;
    SolidPtr part;
    topo::TopologyID edge;  ///< from the corner at y = 0 on
};

/// What stands in the way is a ball, a rod, a cone, a slanting block or a ring, by @p kind from 0.
inline IntoAWall intoAWall(Random& random, int kind) {
    using boolean_cases::Shape;
    IntoAWall made;
    const bool cut = random.oneIn(2);
    const Vec3 at(20 + random.between(-2, 2), 14 + random.between(-1, 1),
                  10 + random.between(-2, 2));
    const double size = random.between(2.2, 5);
    const geo::Frame frame = geo::Frame::fromAxis(at, random.way(), random.way());
    Shape wall;
    wall.frame = frame;
    wall.a = size;
    wall.c = 30;
    const Vec3 back = at - frame.z * 15;
    if (kind == 0) {
        wall.kind = Shape::Kind::Sphere;
    } else if (kind == 1) {
        wall.kind = Shape::Kind::Cylinder;
        wall.frame.origin = back;
    } else if (kind == 2) {
        wall.kind = Shape::Kind::Cone;
        wall.a = size + 1;
        wall.b = size - 1;
        wall.frame.origin = back;
    } else if (kind == 3) {
        wall.kind = Shape::Kind::Box;
        wall.a = wall.b = 2 * size;
        wall.frame.origin = back - (frame.x + frame.y) * size;
    } else {
        wall.kind = Shape::Kind::Torus;
        wall.a = size + 1;
        wall.b = 1.6;
        wall.frame.origin = at + frame.x * wall.a;
    }
    made.thing = wall.made();
    const SolidPtr box = upright("box", rectangle({0, 0}, {20, 20}), 0, 10);
    auto both =
        model::exact::combine(*box, *made.thing, cut ? BooleanType::Subtract : BooleanType::Union);
    if (both.bodies.size() != 1) return made;
    const Vec3 corner(20, 0, 10);
    for (const auto& each : both.bodies[0]->edges()) {
        const Vec3& from = each.halfEdge->origin->point;
        const Vec3& to = each.halfEdge->twin->origin->point;
        if ((from - corner).length() + (to - corner).length() < std::abs(from.y - to.y) + 1e-9) {
            made.edge = each.topoId;
        }
    }
    if (made.edge.isValid()) made.part = std::move(both.bodies[0]);
    return made;
}

/// What is left of @p section, swept along the whole of that edge, once the thing in its way is cut
/// out of it: of all its pieces those from y = 0 on, for past the thing the box's edge is another.
/// Nothing where that cannot be cut.
inline std::optional<double> upToTheWall(const Profile& section, const IntoAWall& made) {
    std::string why;
    const SolidPtr sliver =
        madeOr(model::Extrude::exact(section, {Vec3(), Vec3::UnitY * -1.0, Vec3::UnitX},
                                     Vec3::UnitY, 20, "sliver", &why),
               "sliver", why);
    const auto left = model::exact::combine(*sliver, *made.thing, BooleanType::Subtract);
    if (left.outcome != model::exact::BooleanOutcome::Made) return std::nullopt;
    double volume = 0.0;
    for (const auto& piece : left.bodies) {
        if (model::exact::boundsOf(*piece).min().y >= 1e-6) continue;
        volume += model::MassPropertiesCalculator::compute(*piece).volume;
    }
    return volume;
}

}  // namespace hz::blend_cases
