#pragma once

// Parts to hollow exactly, and what is left of each, worked out here from formulas with nothing of
// the kernel's: for the tests and the comparison with OpenCASCADE. No GoogleTest.

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <functional>
#include <initializer_list>
#include <numbers>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include "ExactBlendCases.h"
#include "ExactBooleanCases.h"
#include "exactboolean/Operand.h"
#include "exactboolean/Probe.h"
#include "horizon/modeling/ExactBlend.h"
#include "horizon/modeling/ExactExtrude.h"
#include "horizon/modeling/ExactReface.h"
#include "horizon/modeling/ExactRevolve.h"
#include "horizon/modeling/Pattern.h"
#include "horizon/topology/ExactTolerance.h"

namespace hz::blend_cases {

/// The face of @p part that @p at is inside.
inline const topo::Face& faceAt(const topo::Solid& part, const Vec3& at) {
    const math::ModelTolerance tolerance = topo::exactTolerance(part);
    const model::exact::Operand laid = model::exact::prepare(part, tolerance);
    const topo::Face* found = nullptr;
    for (const model::exact::FaceDomain& face : laid.faces) {
        const geo::Surface& surface = *face.face->exactSurface;
        const Vec2 uv = surface.invert(at);
        if (surface.evaluate(uv.x, uv.y).distanceTo(at) > 10.0 * tolerance.linear ||
            model::exact::pointInFace(face, uv, tolerance.linear) != model::exact::Where::Inside) {
            continue;
        }
        if (found != nullptr) throw std::runtime_error("two of the case's faces are there");
        found = face.face;
    }
    if (found == nullptr) throw std::runtime_error("no face of the case is there");
    return *found;
}

struct ShellCase {
    std::string name;
    std::function<SolidPtr()> part;
    double thickness = 1.0;
    std::vector<Vec3> open;  ///< a place on each open face
    double before = 0.0;     ///< the part's volume
    double after = 0.0;      ///< what is left of it
    std::size_t bodies = 1;

    std::vector<topo::TopologyID> ids(const topo::Solid& of) const {
        std::vector<topo::TopologyID> all;
        for (const Vec3& at : open) all.push_back(faceAt(of, at).topoId);
        return all;
    }
    model::exact::RefaceResult made(const topo::Solid& of) const {
        return model::exact::shell(of, thickness, ids(of), "shell");
    }
};

namespace shells {

inline constexpr double kSqrt2 = std::numbers::sqrt2;

/// The integral of @p f from @p from to @p to, where it is smooth.
inline double integral(const std::function<double(double)>& f, double from, double to) {
    constexpr int kSteps = 2000;
    const double step = (to - from) / kSteps;
    double sum = f(from) + f(to);
    for (int i = 1; i < kSteps; ++i) sum += (i % 2 == 0 ? 2.0 : 4.0) * f(from + i * step);
    return sum * step / 3.0;
}

/// What a round of @p radius leaves out of a sharp edge, to a unit of its length.
inline double sliver(double radius) {
    return (1.0 - 0.25 * kPi) * radius * radius;
}

/// A rod of @p radius and @p height with one rim rounded by @p round.
inline double roundedRod(double radius, double height, double round) {
    const auto lost = [&](double angle) {
        const double at = radius - round + round * std::cos(angle);
        return kPi * (radius * radius - at * at) * round * std::cos(angle);
    };
    return kPi * radius * radius * height - integral(lost, 0.0, 0.5 * kPi);
}

/// What a round of @p round in the corner at the foot of a post of @p radius adds.
inline double roundAtFoot(double radius, double round) {
    const auto added = [&](double angle) {
        const double out = radius + round - round * std::sin(angle);
        return kPi * (out * out - radius * radius) * round * std::sin(angle);
    };
    return integral(added, 0.0, 0.5 * kPi);
}

/// A box @p a by @p b by @p c with the three edges of one corner rounded by @p r, and it a ball's.
inline double corneredBox(double a, double b, double c, double r) {
    return a * b * c - sliver(r) * (a + b + c - 3.0 * r) - (1.0 - kPi / 6.0) * r * r * r;
}

/// A box @p a square and @p high, its top rim bevelled by @p leg.
inline double bevelledBox(double a, double high, double leg) {
    const double top = (a - 2.0 * leg) * (a - 2.0 * leg);
    return a * a * (high - leg) + leg / 3.0 * (a * a + top + std::sqrt(a * a * top));
}

/// A post of @p post up to @p high, over a rod of @p rod along x.
inline double postOnRod(double post, double rod, double high) {
    const auto at = [&](double angle) {
        const double y = post * std::sin(angle);
        const double wide = 2.0 * post * std::cos(angle);
        return wide * (high - std::sqrt(rod * rod - y * y)) * post * std::cos(angle);
    };
    return integral(at, -0.5 * kPi, 0.5 * kPi);
}

/// Between the sides |x| = @p a - @p b z and |y| = @p c - @p d z, each moved in by @p by, over
/// z = 0.
inline double underRoofs(double a, double b, double c, double d, double by) {
    const double x = a - by * std::sqrt(1.0 + b * b);
    const double y = c - by * std::sqrt(1.0 + d * d);
    return integral([&](double z) { return 4.0 * (x - b * z) * (y - d * z); }, 0.0,
                    std::min(x / b, y / d));
}

/// @p part with the edges through @p on rounded by @p radius.
inline SolidPtr rounded(const SolidPtr& part, const std::vector<Vec3>& on, double radius) {
    std::vector<model::exact::BlendEdge> edges;
    for (const Vec3& at : on) edges.push_back({edgeAt(*part, at).topoId, radius});
    auto result = model::exact::fillet(*part, edges, "round");
    if (result.bodies.size() != 1) throw std::runtime_error("the case's round: " + result.reason);
    return std::move(result.bodies.front());
}

/// @p part with the edges through @p on bevelled by @p leg.
inline SolidPtr bevelled(const SolidPtr& part, const std::vector<Vec3>& on, double leg) {
    std::vector<topo::TopologyID> edges;
    for (const Vec3& at : on) edges.push_back(edgeAt(*part, at).topoId);
    auto result = model::exact::chamfer(*part, edges, leg, leg, "bevel");
    if (result.bodies.size() != 1) throw std::runtime_error("the case's bevel: " + result.reason);
    return std::move(result.bodies.front());
}

/// A place on a circle about z, away from any seam.
inline Vec3 around(double radius, double z) {
    return {radius * std::cos(0.7), radius * std::sin(0.7), z};
}

/// What is under both of two roofs over z = 0: @p inX in x and z, all along y, and @p inY in y
/// and z.
inline SolidPtr underBoth(const std::vector<Vec2>& inX, const std::vector<Vec2>& inY) {
    std::string why;
    const SolidPtr along =
        madeOr(model::exact::extrude(polygon(inY), {Vec3(-20, 0, 0), Vec3::UnitX, Vec3::UnitY},
                                     Vec3::UnitX, 40, "along", &why),
               "along", why);
    const SolidPtr across =
        madeOr(model::Pattern::transformed(*alongY("across", inX, 40),
                                           math::Mat4::translation(Vec3(0, -20, 0)), &why),
               "across", why);
    return one(across, along, BooleanType::Intersect);
}

inline SolidPtr box() {
    return detail::box();
}
/// A box with an upright edge rounded by @p radius.
inline SolidPtr boxRounded(double radius) {
    return rounded(box(), {{0, 0, 5}}, radius);
}
/// A box with the three edges of a top corner rounded by 2.
inline SolidPtr boxCornered() {
    return rounded(box(), {{10, 0, 10}, {0, 10, 10}, {0, 0, 5}}, 2);
}
inline SolidPtr boxBevelled() {
    return bevelled(box(), {{10, 0, 10}, {20, 10, 10}, {10, 20, 10}, {0, 10, 10}}, 2);
}
inline SolidPtr rod() {
    return detail::cylinder();
}
inline SolidPtr rodRounded() {
    return rounded(rod(), {around(5, 10)}, 2);
}
/// A box with a hole of 3 from its top down to @p floor.
inline SolidPtr boxDrilled(double floor) {
    return one(box(), boolean_cases::pin({10, 10, floor}, 3, 12), BooleanType::Subtract);
}
/// A box with a post of 3 on it, 8 high.
inline SolidPtr boxWithPost() {
    return one(box(), boolean_cases::pin({10, 10, 9}, 3, 9), BooleanType::Union);
}
/// A rod of 4 along x with a post of 3 on it.
inline SolidPtr rodOnRod() {
    using boolean_cases::renamed;
    return one(renamed(boolean_cases::rod({-10, 0, 0}, {10, 0, 0}, 4, {0, 0, -1}), "lying"),
               renamed(boolean_cases::rod({0, 0, 0}, {0, 0, 10}, 3, {1, 0, 0}), "post"),
               BooleanType::Union);
}
/// Half a ring of 10, of a rod of 3.
inline SolidPtr bend() {
    std::string why;
    return madeOr(
        model::exact::revolve(circle({10, 0}, 3), {Vec3(), Vec3::UnitY * -1.0, Vec3::UnitX}, Vec3(),
                              Vec3::UnitZ, kPi, "bend", &why),
        "bend", why);
}
/// A pyramid twice as long as it is wide, and 10 high.
inline SolidPtr longPyramid() {
    return underBoth({{-10, 0}, {10, 0}, {0, 10}}, {{-5, 0}, {5, 0}, {0, 10}});
}
/// A roof with a ridge 2 long, whose ends are the steeper.
inline SolidPtr hippedRoof() {
    return underBoth({{-6, 0}, {6, 0}, {1, 10}, {-1, 10}}, {{-10, 0}, {10, 0}, {0, 10}});
}

inline std::vector<ShellCase> all() {
    const Vec3 top(10, 10, 10);
    const Vec3 bottom(10, 10, 0);
    const Vec3 side(20, 10, 5);
    const Vec3 rodTop(1, 1, 10);
    const Vec3 foot(1, 1, 0);
    std::vector<ShellCase> cases;
    // The part less its inside, which is @p hollow.
    const auto add = [&](const std::string& name, const std::function<SolidPtr()>& part,
                         double thickness, const std::vector<Vec3>& open, double before,
                         double hollow, std::size_t bodies = 1) {
        cases.push_back({name, part, thickness, open, before, before - hollow, bodies});
    };

    add("BoxOpenAtTheTop", box, 1, {top}, 4000, 18 * 18 * 9);
    add("BoxWithAThinWall", box, 1e-3, {top}, 4000, 19.998 * 19.998 * 9.999);
    add("BoxWithAThickWall", box, 9.9, {top}, 4000, 0.2 * 0.2 * 0.1);
    add("BoxOpenAtTheSide", box, 1, {side}, 4000, 19 * 18 * 8);
    add("BoxOpenAtTopAndSide", box, 1, {top, side}, 4000, 19 * 18 * 9);
    add("BoxOpenAtBothEnds", box, 1, {top, bottom}, 4000, 18 * 18 * 10);
    add("BoxOpenAllRound", box, 1, {side, {0, 10, 5}, {10, 0, 5}, {10, 20, 5}}, 4000, 400 * 8, 2);

    // A round is smaller inside; one that the wall is as thick as has none.
    const double four = (400 - sliver(4)) * 10;
    const double two = (400 - sliver(2)) * 10;
    const auto by4 = [] { return boxRounded(4); };
    const auto by2 = [] { return boxRounded(2); };
    add("RoundedBoxOpenAtTheTop", by4, 1, {top}, four, (18 * 18 - sliver(3)) * 9);
    add("RoundedBoxOpenAtTheBottom", by4, 1, {bottom}, four, (18 * 18 - sliver(3)) * 9);
    add("RoundJustThickerThanTheWall", by2, 1.999, {top}, two,
        (16.002 * 16.002 - sliver(1e-3)) * 8.001);
    add("RoundAsThickAsTheWall", by2, 2, {top}, two, 16 * 16 * 8);
    add("RoundThinnerThanTheWall", by2, 3, {top}, two, 14 * 14 * 7);
    const double cornered = corneredBox(20, 20, 10, 2);
    add("BallsCorner", boxCornered, 1, {bottom}, cornered, corneredBox(18, 18, 9, 1));
    add("BallsCornerAsThickAsTheWall", boxCornered, 2, {bottom}, cornered, 16 * 16 * 8);
    add("BallsCornerThinnerThanTheWall", boxCornered, 3, {bottom}, cornered, 14 * 14 * 7);

    // So is a bevel, and it goes too, if later.
    const double bevelled = bevelledBox(20, 10, 2);
    const double less = 2.0 - kSqrt2;  // what a bevel's leg loses to a wall of one
    add("BevelledBox", boxBevelled, 1, {bottom}, bevelled, bevelledBox(18, 9, 2 - less));
    add("BevelAHairWideInside", boxBevelled, 3, {bottom}, bevelled,
        bevelledBox(14, 7, 2 - 3 * less));
    add("BevelNarrowerThanTheWall", boxBevelled, 4, {bottom}, bevelled, 12 * 12 * 6);

    add("RodOpenAtTheTop", rod, 1, {rodTop}, 250 * kPi, 144 * kPi);
    add("RodOpenAtBothEnds", rod, 1, {rodTop, foot}, 250 * kPi, 160 * kPi);
    add("RodOpenAllRound", rod, 1, {{-5, 0, 5}}, 250 * kPi, 200 * kPi, 2);
    const double blunt = roundedRod(5, 10, 2);
    add("RoundedRodOpenAtTheFoot", rodRounded, 1, {foot}, blunt, roundedRod(4, 9, 1));
    // A wall that the open face goes over into smoothly ends square to it; one that is thicker than
    // the round goes on up through the open face.
    add("RoundedRodOpenAtTheTop", rodRounded, 1, {rodTop}, blunt, roundedRod(4, 8, 1) + 9 * kPi);
    add("RoundedRodOpenAtTheTopThicker", rodRounded, 3, {rodTop}, blunt, 4 * kPi * 7);

    // Holes have walls, and rounds in a corner are larger inside.
    const double through = 4000 - 90 * kPi;
    const double blind = 4000 - 45 * kPi;
    const auto drilled = [] { return boxDrilled(-1); };
    const auto halfway = [] { return boxDrilled(5); };
    add("DrilledBox", drilled, 1, {{1, 1, 10}}, through, (18 * 18 - 16 * kPi) * 9);
    add("DrilledBoxOpenAtBothEnds", drilled, 1, {{1, 1, 10}, foot}, through,
        (18 * 18 - 16 * kPi) * 10, 2);
    add("DrilledBoxOpenAtTheHole", drilled, 1, {Vec3(10, 10, 0) + around(3, 5)}, through,
        (18 * 18 - 9 * kPi) * 8);
    add("BlindHole", halfway, 1, {{10, 10, 0}}, blind, 18 * 18 * 9 - 16 * kPi * 5);
    add("BlindHoleOpenAtTheTop", halfway, 1, {{1, 1, 10}}, blind, 18 * 18 * 9 - 16 * kPi * 6, 2);
    const double posted = 4000 + 72 * kPi;
    const auto postRounded = [] {
        return rounded(boxWithPost(), {Vec3(10, 10, 0) + around(3, 10)}, 2);
    };
    add("BoxWithPost", boxWithPost, 1, {foot}, posted, 18 * 18 * 9 + 4 * kPi * 8);
    add("BoxWithPostRounded", postRounded, 1, {foot}, posted + roundAtFoot(3, 2),
        18 * 18 * 9 + 4 * kPi * 8 + roundAtFoot(2, 3));
    const double rods = 16 * kPi * 20 + postOnRod(3, 4, 10);
    add("RodOnRod", rodOnRod, 1, {{10, 0, 0}}, rods, 9 * kPi * 19 + postOnRod(2, 3, 9));
    add("RodOnRodOpenTwice", rodOnRod, 1, {{10, 0, 0}, {0, 0, 10}}, rods,
        9 * kPi * 19 + postOnRod(2, 3, 10));

    // The side of this cone leans by 3 in 4: a wall of 1 moves it in by 5/4, its tip down by 5/3.
    const auto cone = [] { return turned("cone", {{0, 0}, {6, 0}, {0, 8}}); };
    add("Cone", cone, 1, {foot}, 96 * kPi, kPi * 4.75 * 4.75 * (8 - 5.0 / 3.0) / 3.0);
    const auto half = [] {
        return one(ball({0, 0, 0}, 5), boolean_cases::block({-6, -6, 0}, {6, 6, 6}),
                   BooleanType::Intersect);
    };
    add("HalfABall", half, 1, {foot}, 250.0 / 3.0 * kPi, 128.0 / 3.0 * kPi);
    add("BentPipe", bend, 1, {{10, 0, 0}, {-10, 0, 0}}, 90 * kPi * kPi, 40 * kPi * kPi);
    const auto bowl = [] { return one(rod(), ball({0, 0, 10}, 4), BooleanType::Subtract); };
    // The top is a ring a hair wide: 4.5 round, and the ball half under it as much less a little.
    const double under = kPi * (4.5 * 4.5 * 0.5 - 0.125 / 3.0);
    add("Bowl", bowl, 0.5, {foot}, 250 * kPi - 128.0 / 3.0 * kPi,
        4.5 * 4.5 * kPi * 9.5 - (2.0 / 3.0 * kPi * 4.5 * 4.5 * 4.5 - under));

    // Where four sides meet, the steeper move in farther: the tip comes apart into a ridge, and a
    // ridge turns the other way.
    const double tip = underRoofs(10, 1, 5, 0.5, 0);
    const double hip = underRoofs(6, 0.5, 10, 1, 0);
    add("TipThatComesApart", longPyramid, 1, {foot}, tip, underRoofs(10, 1, 5, 0.5, 1));
    add("RidgeThatIsShorter", hippedRoof, 1, {foot}, hip, underRoofs(6, 0.5, 10, 1, 1));
    add("RidgeThatTurns", hippedRoof, 3, {foot}, hip, underRoofs(6, 0.5, 10, 1, 3));

    const auto withVoid = [] {
        return one(boolean_cases::block({-10, -10, -10}, {10, 10, 10}), ball({0, 0, 0}, 4),
                   BooleanType::Subtract);
    };
    add("VoidWithWallsOfItsOwn", withVoid, 1, {{5, 5, 10}}, 8000 - 256.0 / 3.0 * kPi,
        18 * 18 * 19 - 500.0 / 3.0 * kPi, 2);
    return cases;
}

}  // namespace shells

inline const std::vector<ShellCase>& shellCatalogue() {
    static const std::vector<ShellCase> kCases = shells::all();
    return kCases;
}

}  // namespace hz::blend_cases
