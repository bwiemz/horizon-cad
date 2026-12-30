#pragma once

// Random parts, each with an edge between two faces that a ball rolled along it leaves a cylinder,
// a ring or a ball on (E1 to E5 of the catalogue of stage 6), of every size and turned every way.
// For the tests and the fuzzer: no GoogleTest.

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <memory>
#include <optional>
#include <random>
#include <set>
#include <string>
#include <utility>
#include <vector>

#include "../PortableRandom.h"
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
#include "horizon/modeling/ExactExtrude.h"
#include "horizon/modeling/ExactRevolve.h"
#include "horizon/modeling/MassProperties.h"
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

/// Several draws in one expression are taken in whatever order the compiler likes, which makes
/// other parts of them on another: each is given a name, or braces round them all.
class Random {
public:
    explicit Random(unsigned seed) : m_engine(seed) {}
    double between(double a, double b) { return test::Uniform(a, b)(m_engine); }
    bool oneIn(int n) { return test::UniformInt(1, n)(m_engine) == 1; }
    Vec3 way() {
        for (;;) {
            const Vec3 v{between(-1, 1), between(-1, 1), between(-1, 1)};
            if (v.length() > 0.1 && v.length() < 1.0) return v.normalized();
        }
    }
    geo::Frame frame(double size) {
        const double away = between(0, 10 * size);
        const Vec3 to = way();
        const Vec3 axis = way();
        return geo::Frame::fromAxis(to * away, axis, way());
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
        if (!arc) return 0.0;
        const double by = random.between(0.05, 0.3);
        return random.oneIn(2) ? by : -by;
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
    const Vec2 at{random.between(-size, size), random.between(-size, size)};
    const double length = size * random.between(0.5, 3);
    std::string why;
    Sample made;
    made.size = size;
    made.frame = f;
    made.length = length;
    made.on = f.origin + f.x * at.x + f.y * at.y + f.z * (length * 0.3);
    made.part = madeOr(model::exact::extrude(cornered(random, at, size, sides),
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
    made.part = madeOr(model::exact::revolve(profile, {f.origin, f.y * -1.0, f.x}, f.origin, f.z,
                                             2 * kPi, "turned", &why),
                       "turned", why);
    return made;
}

/// E2 and E3: a section turned.
inline Sample turned(Random& random, Sides sides) {
    const double size = sizeOf(random);
    const Vec2 at{size * random.between(2.3, 5), random.between(-size, size)};
    const geo::Frame frame = random.frame(size);
    return turnedRound(random, frame, cornered(random, at, size, sides), at, size);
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
    const Vec3 at{20 + random.between(-2, 2), 14 + random.between(-1, 1),
                  10 + random.between(-2, 2)};
    const double size = random.between(2.2, 5);
    const Vec3 axis = random.way();
    const geo::Frame frame = geo::Frame::fromAxis(at, axis, random.way());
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
        madeOr(model::exact::extrude(section, {Vec3(), Vec3::UnitY * -1.0, Vec3::UnitX},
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

/// A chain of edges that carry on smoothly from one another, all in one level plane: the rim or the
/// foot of an upright wall whose outline has some of its corners rounded, and some of its lines and
/// arcs in two pieces.
struct Chained {
    SolidPtr part;
    std::string name;
    std::vector<Vec3> on;      ///< the middle of each edge of it, in order
    std::size_t bands = 0;     ///< how many surfaces they are blended in: pieces of one share it
    bool closes = false;       ///< all the corners are rounded
    bool meetsItself = false;  ///< all but one
    bool convex = false;       ///< the edges stick out
    bool within = false;       ///< the level face is inside of the outline
    double length = 0.0;       ///< of the edges
    double turn = 0.0;         ///< how far they turn to the left in all
    /// What the walls it ends at lean over it, the sum of their cot, or itself where it ends at its
    /// own start.
    double slant = 0.0;
    double least = 0.0;  ///< the least radius of those that a band turns round within

    /// What blends of @p area across, that with a @p moment about the wall, take or add in all.
    double volume(double area, double moment) const {
        return area * length + (within ? -1.0 : 1.0) * moment * (turn + slant);
    }
};

/// An outline of lines and arcs, run counter-clockwise, some of its corners sharp and some of its
/// lines and arcs in two pieces.
struct RandomOutline {
    struct Piece {
        std::shared_ptr<draft::DraftEntity> entity;
        Vec2 middle;
        double length = 0.0, turn = 0.0;
        double round = 0.0;  ///< its radius where it turns to the left, less than 0 to the right
        std::size_t of = 0;  ///< which line or arc it is a piece of
        int sharp = -1;      ///< the sharp corner before it
    };
    std::vector<Piece> pieces;
    std::vector<Vec2> corners;
    std::vector<double> turns;  ///< how far each corner turns to the left
};

/// @p sharp: one in how many corners is not rounded.
inline RandomOutline randomOutline(Random& random, int sharp = 5) {
    RandomOutline made;
    const int sides = 3 + static_cast<int>(random.between(0, 4.999));
    for (int i = 0; i < sides; ++i) {
        const double angle = 2 * kPi * (i + random.between(-0.2, 0.2)) / sides;
        const double far = random.between(8, 12);
        const double out = sides > 4 && random.oneIn(4) ? far / 2 : far;
        made.corners.emplace_back(out * std::cos(angle), out * std::sin(angle));
    }
    const auto at = [&](int i) {
        return made.corners[static_cast<std::size_t>((i + sides) % sides)];
    };
    const auto way = [&](int i) { return (at(i + 1) - at(i)).normalized(); };
    // Each corner: how far it turns, and round what radius; 0 for a sharp one.
    std::vector<double> radii;
    for (int i = 0; i < sides; ++i) {
        const double turn = std::atan2(way(i - 1).cross(way(i)), way(i - 1).dot(way(i)));
        const double room =
            0.45 * std::min((at(i) - at(i - 1)).length(), (at(i + 1) - at(i)).length());
        made.turns.push_back(turn);
        radii.push_back(random.oneIn(sharp)
                            ? 0.0
                            : room / std::tan(std::abs(turn) / 2) * random.between(0.1, 1));
    }
    std::size_t runs = 0;
    for (int i = 0; i < sides; ++i) {
        const std::size_t c = static_cast<std::size_t>(i);
        const std::size_t n = static_cast<std::size_t>((i + 1) % sides);
        const auto cut = [&](std::size_t k) {
            return radii[k] * std::tan(std::abs(made.turns[k]) / 2);
        };
        const Vec2 from = at(i) + way(i) * cut(c);
        const Vec2 to = at(i + 1) - way(i) * cut(n);
        if (radii[c] > 0) {
            const double side = made.turns[c] > 0 ? 1 : -1;
            const Vec2 left(-way(i - 1).y, way(i - 1).x);
            const Vec2 centre = at(i) - way(i - 1) * cut(c) + left * (side * radii[c]);
            const Vec2 out = left * -side;
            const double start = std::atan2(out.y, out.x);
            const int parts = random.oneIn(4) ? 2 : 1;
            for (int k = 0; k < parts; ++k) {
                const double a = start + made.turns[c] * k / parts;
                const double b = start + made.turns[c] * (k + 1) / parts;
                RandomOutline::Piece piece;
                piece.entity = std::make_shared<draft::DraftArc>(centre, radii[c], std::min(a, b),
                                                                 std::max(a, b));
                const double half = (a + b) / 2;
                piece.middle = centre + Vec2(std::cos(half), std::sin(half)) * radii[c];
                piece.length = radii[c] * std::abs(b - a);
                piece.turn = b - a;
                piece.round = side * radii[c];
                piece.of = runs;
                made.pieces.push_back(piece);
            }
            ++runs;
        }
        const int parts = random.oneIn(4) ? 2 : 1;
        for (int k = 0; k < parts; ++k) {
            const Vec2 a = from + (to - from) * (static_cast<double>(k) / parts);
            const Vec2 b = from + (to - from) * (static_cast<double>(k + 1) / parts);
            RandomOutline::Piece piece;
            piece.entity = std::make_shared<draft::DraftLine>(a, b);
            piece.middle = (a + b) * 0.5;
            piece.length = (b - a).length();
            piece.of = runs;
            if (k == 0 && radii[c] == 0) piece.sharp = i;
            made.pieces.push_back(piece);
        }
        ++runs;
    }
    return made;
}

/// What stands on or is sunk into a block with an outline, and the level face round or within that:
/// 0 a post's top, 1 a pocket's rim, 2 a post's foot, 3 a pocket's floor.
struct Outlined {
    SolidPtr part;
    std::string name;
    bool convex = false;  ///< the edges round the level face stick out
    bool within = false;  ///< that face is inside of the outline
    double z = 0.0;       ///< its height
};

inline Outlined standing(const RandomOutline& of, int kind) {
    Outlined made;
    Profile outline;
    for (const RandomOutline::Piece& piece : of.pieces) outline.push_back(piece.entity);
    const auto block = [&](double low, double height) {
        return upright("block", rectangle({-20, -20}, {20, 20}), low, height);
    };
    switch (kind) {
        case 0:
            made.name = "ARim";
            made.part = upright("post", outline, 0, 7);
            made.within = made.convex = true;
            made.z = 7;
            break;
        case 1:
            made.name = "APocketsRim";
            made.part = one(block(0, 10), upright("drill", outline, 3, 12), BooleanType::Subtract);
            made.convex = true;
            made.z = 10;
            break;
        case 2:
            made.name = "AFoot";
            made.part = one(block(-5, 5), upright("post", outline, 0, 7), BooleanType::Union);
            break;
        default:
            made.name = "APocketsFloor";
            made.part = one(block(0, 10), upright("drill", outline, 3, 12), BooleanType::Subtract);
            made.within = true;
            made.z = 3;
            break;
    }

    return made;
}

inline Chained chained(Random& random, int kind) {
    const RandomOutline outline = randomOutline(random);
    const std::vector<RandomOutline::Piece>& pieces = outline.pieces;
    Outlined of = standing(outline, kind);
    Chained made;
    made.part = std::move(of.part);
    made.name = of.name;
    made.convex = of.convex;
    made.within = of.within;

    const std::size_t all = pieces.size();
    const auto sharp = [&](std::size_t i) { return pieces[i % all].sharp >= 0; };
    std::size_t first =
        static_cast<std::size_t>(random.between(0, static_cast<double>(all) - 1e-6));
    std::size_t back = 0;
    while (back < all && !sharp(first)) {
        first = (first + all - 1) % all;
        ++back;
    }
    made.closes = back == all;
    std::size_t count = 1;
    while (count < all && !sharp(first + count)) ++count;
    made.meetsItself = !made.closes && count == all;
    made.least = 1e9;
    std::set<std::size_t> bands;
    for (std::size_t i = first; i < first + count; ++i) {
        const RandomOutline::Piece& piece = pieces[i % all];
        made.on.emplace_back(piece.middle.x, piece.middle.y, of.z);
        made.length += piece.length;
        made.turn += piece.turn;
        bands.insert(piece.of);
        const double round = made.within ? piece.round : -piece.round;
        if (round > 0) made.least = std::min(made.least, round);
    }
    made.bands = bands.size();
    if (!made.closes) {
        for (const std::size_t end : {first, first + count}) {
            const int corner = pieces[end % all].sharp;
            const double turn = outline.turns[static_cast<std::size_t>(corner)];
            // At a wall, or half way to where it comes from.
            made.slant += made.meetsItself ? std::tan(turn / 2) : std::tan(turn - kPi / 2);
        }
    }
    return made;
}

// ---- Whole rims

/// The section of a blend beside a level face: how far over that it reaches, at each depth.
struct Beside {
    Blend blend = Blend::Fillet;
    double level = 0.0, wall = 0.0;  ///< how far on each face

    double at(double depth) const {
        if (blend == Blend::Chamfer) return level * (1.0 - depth / wall);
        return level - std::sqrt(std::max(0.0, depth * (2.0 * level - depth)));
    }
    /// The integral over the depth of what this reaches, times what @p other does.
    double with(const Beside& other) const {
        // By the root of the depth, in which both are smooth.
        return integral([&](double u) { return this->at(u * u) * other.at(u * u) * 2.0 * u; }, 0.0,
                        std::sqrt(std::min(wall, other.wall)));
    }
    double area() const {
        return blend == Blend::Chamfer ? level * wall / 2 : sliverOf(blend, level).area;
    }
};

/// All of an outline's edges on its level face to be blended, each chain of them by a size of its
/// own, and some of the upright edges at its sharp corners by a ball.
struct Rim {
    struct Edge {
        Vec3 on;  ///< the middle of it
        double level = 0.0, wall = 0.0;
    };
    Outlined of;
    std::vector<Edge> edges;     ///< one of each chain
    std::vector<Edge> uprights;  ///< their radius twice
    double volume = 0.0;         ///< what it is all to take off, or to add where less than 0
    std::size_t faces = 0;       ///< how many more there are to be
    int sharp = 0;               ///< corners where two blends meet
    int round = 0;               ///< those that the part goes round
    int balls = 0, turns = 0;    ///< and those with a rounded upright edge, in and round
};

/// A chain's size: at most @p most.
inline Beside besideOf(Random& random, Blend blend, double most, bool even) {
    const double level = most * random.between(0.2, 1);
    return {blend, level, blend == Blend::Fillet || even ? level : most * random.between(0.2, 1)};
}

/// The largest blend that fits all round @p outline, roughly: the arcs it goes round within, and
/// half of each line less what its corners take of it.
inline double mostRound(const RandomOutline& outline, bool within) {
    double most = 2.5;
    double shortest = 1e9;
    double lean = 1;
    for (const RandomOutline::Piece& piece : outline.pieces) {
        const double round = within ? piece.round : -piece.round;
        if (round > 0) most = std::min(most, round);
        if (piece.round == 0) shortest = std::min(shortest, piece.length);
        if (piece.sharp < 0) continue;
        const double turn = outline.turns[static_cast<std::size_t>(piece.sharp)];
        lean = std::max(lean, 1 / std::abs(std::sin(turn)));
    }
    return std::min(most, 0.45 * shortest / (2 * lean));
}

/// @p uprights: whether there are any; then all the sizes are one, so that a ball rolls into each.
inline Rim rimOf(Random& random, int kind, Blend blend, bool uprights) {
    constexpr double kHeight = 7.0;  // what stands on the level face, or that stands on
    const bool within = kind == 0 || kind == 3;
    const auto sharp = [](const RandomOutline::Piece& piece) { return piece.sharp >= 0; };
    // Every other outline with a corner that turns in.
    const bool turnsIn = random.oneIn(2);
    RandomOutline outline;
    double most = 0.0;
    const auto counts = [&](const RandomOutline::Piece& piece) {
        return sharp(piece) &&
               (!turnsIn || outline.turns[static_cast<std::size_t>(piece.sharp)] < 0);
    };
    do {
        outline = randomOutline(random, 2);
        most = mostRound(outline, within);
    } while (most < 0.25 || std::none_of(outline.pieces.begin(), outline.pieces.end(), counts));
    Rim made;
    made.of = standing(outline, kind);
    const double inside = within ? 1 : -1;
    const std::size_t all = outline.pieces.size();

    // A chamfer's two distances are one for all left faces and one for all right ones: which of
    // them is a chain's on the level face is how its edge runs.
    const Beside same = besideOf(random, blend, most, true);
    const Beside bevel = besideOf(random, blend, most, false);
    const auto sizeOf = [&](const Vec3& on) -> Beside {
        if (blend == Blend::Fillet) {
            return uprights || random.oneIn(4) ? same : besideOf(random, blend, most, false);
        }
        const topo::Face& left = *edgeAt(*made.of.part, on).halfEdge->face;
        const Vec2 uv = left.exactSurface->invert(on);
        const bool isLevel = std::abs(left.exactSurface->normal(uv.x, uv.y).z) > 0.5;
        return isLevel ? bevel : Beside{blend, bevel.wall, bevel.level};
    };

    // The chains, from sharp corner to sharp corner.
    const auto first = static_cast<std::size_t>(
        std::find_if(outline.pieces.begin(), outline.pieces.end(), sharp) - outline.pieces.begin());
    struct Chain {
        Beside size;
        double length = 0.0, turn = 0.0;
        int from = -1;  // the sharp corner
    };
    std::vector<Chain> chains;
    std::set<std::size_t> bands;
    for (std::size_t k = 0; k < all; ++k) {
        const RandomOutline::Piece& piece = outline.pieces[(first + k) % all];
        if (sharp(piece)) {
            chains.push_back(
                {sizeOf({piece.middle.x, piece.middle.y, made.of.z}), 0.0, 0.0, piece.sharp});
            made.edges.push_back({{piece.middle.x, piece.middle.y, made.of.z},
                                  chains.back().size.level,
                                  chains.back().size.wall});
        }
        chains.back().length += piece.length;
        chains.back().turn += piece.turn;
        bands.insert(piece.of);
    }
    made.faces = bands.size();

    double taken = 0.0;  // by what sticks out, of the sign of the level face's edges
    for (std::size_t c = 0; c < chains.size(); ++c) {
        Chain& next = chains[c];
        Chain& before = chains[(c + chains.size() - 1) % chains.size()];
        const double turn = outline.turns[static_cast<std::size_t>(next.from)];
        const bool goesRound = inside * turn < 0;
        if (uprights && random.oneIn(2)) {
            // As if it had been round before.
            const double radius = goesRound ? same.level * random.between(0.3, 1.5) : same.level;
            const double cut = std::tan(std::abs(turn) / 2);
            next.length += radius * (std::abs(turn) - 2 * cut);
            next.turn += turn;
            taken += (goesRound ? -1 : 1) * kHeight * radius * radius * (cut - std::abs(turn) / 2);
            const Vec2 at = outline.corners[static_cast<std::size_t>(next.from)];
            const double middle = made.of.z + (kind == 0 || kind == 1 ? -kHeight / 2 : kHeight / 2);
            made.uprights.push_back({{at.x, at.y, middle}, radius, radius});
            made.faces += 2;  // the ball's, and what goes over it
            ++(goesRound ? made.turns : made.balls);
            continue;
        }
        // Between the two is the angle of the level face there.
        const double angle = kPi - inside * turn;
        taken -= (2 * next.size.with(before.size) +
                  (next.size.with(next.size) + before.size.with(before.size)) * std::cos(angle)) /
                 (2 * std::sin(angle));
        ++(goesRound ? made.round : made.sharp);
    }
    for (const Chain& chain : chains) {
        taken += chain.size.area() * chain.length -
                 inside * chain.size.with(chain.size) / 2 * chain.turn;
    }
    made.volume = made.of.convex ? taken : -taken;
    return made;
}

}  // namespace hz::blend_cases
