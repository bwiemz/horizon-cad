#pragma once

// Parts to draft exactly, and what each holds then, worked out here from formulas with nothing of
// the kernel's: for the tests and the comparison with OpenCASCADE. No GoogleTest.

#include <cmath>
#include <cstddef>
#include <functional>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include "ExactShellCases.h"
#include "horizon/modeling/ExactReface.h"

namespace hz::blend_cases {

struct DraftCase {
    std::string name;
    std::function<SolidPtr()> part;
    double rate = 0.1;  ///< the angle's tangent
    Vec3 neutral;
    Vec3 pull = Vec3::UnitZ;
    double before = 0.0;  ///< the part's volume
    double after = 0.0;   ///< and with its sides leaning
    std::size_t bodies = 1;

    model::exact::RefaceResult made(const topo::Solid& of) const {
        return model::exact::draft(of, pull, neutral, std::atan(rate));
    }
};

namespace drafts {

using shells::integral;
using shells::sliver;

/// How far from the middle of a wall that is @p foot from it at height 0 and leans out by @p rate a
/// round of @p radius is at the height @p z, between that wall and what is under it (@p convex: the
/// flat top at @p level, else the flat floor at it) by the way @p angle from its ball's middle.
struct RoundUnderWall {
    double foot, rate, radius, level;
    bool convex;

    double lean() const { return std::sqrt(1.0 + rate * rate); }
    double middleAt() const { return convex ? level - radius : level + radius; }
    double middleOut() const {
        return foot + rate * middleAt() + (convex ? -radius : radius) * lean();
    }
    /// The integral over the round's height of @p area, which is that of a slice by how far out the
    /// round is there and by how far out the wall is.
    double over(const std::function<double(double, double)>& area) const {
        const double touch = std::atan2(-rate, 1.0);  // up from level, the wall's way out
        const auto slice = [&](double angle) {
            const double sine = std::sin(angle);
            const double cosine = std::cos(angle);
            const double z = middleAt() + (convex ? radius : -radius) * sine;
            const double out = middleOut() + (convex ? radius : -radius) * cosine;
            return area(out, foot + rate * z) * radius * cosine;
        };
        return integral(slice, touch, 0.5 * kPi);
    }
};

/// The integral over heights from @p from to @p to of the outline's area when it is moved out by
/// @p rate for each of them.
inline double grown(const std::function<double(double)>& area, double rate, double from,
                    double to) {
    return integral([&](double z) { return area(rate * z); }, from, to);
}

inline double square(double out) {
    return (20.0 + 2.0 * out) * (20.0 + 2.0 * out);
}
inline double circleOf(double radius) {
    return kPi * radius * radius;
}

/// A box with its top rim rounded by 2, its upright edges sharp.
inline SolidPtr boxRimRounded() {
    return shells::rounded(shells::box(), {{10, 0, 10}, {20, 10, 10}, {10, 20, 10}, {0, 10, 10}},
                           2);
}
/// A box with all its edges rounded by @p radius.
inline SolidPtr boxAllRounded(double radius) {
    std::vector<Vec3> on;
    for (const double z : {0.0, 10.0}) {
        for (const Vec3& at : {Vec3(10, 0, z), {20, 10, z}, {10, 20, z}, {0, 10, z}}) {
            on.push_back(at);
        }
    }
    for (const Vec3& at : {Vec3(0, 0, 5), {20, 0, 5}, {20, 20, 5}, {0, 20, 5}}) on.push_back(at);
    return shells::rounded(shells::box(), on, radius);
}
/// An L of two arms 6 wide and 20 long, 10 high.
inline SolidPtr ell() {
    std::string why;
    return madeOr(
        model::Extrude::exact(polygon({{0, 0}, {20, 0}, {20, 6}, {6, 6}, {6, 20}, {0, 20}}),
                              {Vec3(), Vec3::UnitZ, Vec3::UnitX}, Vec3::UnitZ, 10, "ell", &why),
        "ell", why);
}
/// A box 20 square whose top is half a rod's round, from the height of 10 up.
inline SolidPtr halfRoundTop() {
    std::string why;
    const SolidPtr lying =
        madeOr(model::Extrude::exact(circle({10, -10}, 10), {Vec3(), Vec3::UnitY, Vec3::UnitX},
                                     Vec3::UnitY, 20, "lying", &why),
               "lying", why);
    return one(shells::box(), lying, BooleanType::Union);
}
/// A box with a hole of 2 through it along y, 5 up.
inline SolidPtr boxCrossDrilled() {
    return one(shells::box(), boolean_cases::rod({10, -1, 5}, {10, 21, 5}, 2, {1, 0, 0}),
               BooleanType::Subtract);
}

inline std::vector<DraftCase> all() {
    std::vector<DraftCase> cases;
    const auto add = [&](const std::string& name, const std::function<SolidPtr()>& part,
                         double rate, double neutral, double before, double after,
                         std::size_t bodies = 1) {
        cases.push_back({name, part, rate, {3, -7, neutral}, Vec3::UnitZ, before, after, bodies});
    };
    const auto boxed = [](double rate, double neutral) {
        return grown(square, rate, -neutral, 10 - neutral);
    };
    add("BoxOut", shells::box, 0.1, 0, 4000, boxed(0.1, 0));
    add("BoxIn", shells::box, -0.1, 0, 4000, boxed(-0.1, 0));
    add("BoxByAHair", shells::box, 1e-5, 0, 4000, boxed(1e-5, 0));
    add("BoxFarOut", shells::box, 1.5, 0, 4000, boxed(1.5, 0));
    add("BoxAboutItsMiddle", shells::box, 0.1, 5, 4000, boxed(0.1, 5));
    add("BoxAboutItsTop", shells::box, 0.1, 10, 4000, boxed(0.1, 10));
    add("BoxAboutAPlaneUnderIt", shells::box, 0.1, -20, 4000, boxed(0.1, -20));
    add("BoxNotAtAll", shells::box, 0, 0, 4000, 4000);

    // What is round along the pull is a cone.
    const auto rodAt = [](double out) { return circleOf(5 + out); };
    add("RodOut", shells::rod, 0.1, 0, 250 * kPi, grown(rodAt, 0.1, 0, 10));
    add("RodIn", shells::rod, -0.1, 0, 250 * kPi, grown(rodAt, -0.1, 0, 10));
    add("RodAboutItsMiddle", shells::rod, 0.1, 5, 250 * kPi, grown(rodAt, 0.1, -5, 5));
    const auto cone = [] { return turned("cone", {{0, 0}, {5, 0}, {4, 10}, {0, 10}}); };
    const double blunt = kPi * 10 / 3 * (25 + 20 + 16);
    add("ConeThatIsARodThen", cone, 0.1, 0, blunt, 250 * kPi);
    add("ConeThatGrowsTheOtherWay", cone, 0.3, 0, blunt, grown(rodAt, 0.2, 0, 10));
    const auto spike = [] { return turned("spike", {{0, 0}, {2, 0}, {0, 10}}); };
    add("SpikeWhoseTipGoesUp", spike, 0.1, 0, 40 * kPi / 3, 80 * kPi / 3);
    add("SpikeWhoseTipGoesDown", spike, -0.2, 0, 40 * kPi / 3, 20 * kPi / 3);

    // A hole gets narrower where the part gets wider.
    const double through = 4000 - 90 * kPi;
    const auto drilled = [](double out) { return square(out) - circleOf(3 - out); };
    add(
        "DrilledBoxOut", [] { return shells::boxDrilled(-1); }, 0.1, 0, through,
        grown(drilled, 0.1, 0, 10));
    add(
        "DrilledBoxIn", [] { return shells::boxDrilled(-1); }, -0.1, 0, through,
        grown(drilled, -0.1, 0, 10));
    add(
        "BlindHole", [] { return shells::boxDrilled(5); }, 0.1, 0, 4000 - 45 * kPi,
        grown(square, 0.1, 0, 5) + grown(drilled, 0.1, 5, 10));
    add("BoxWithPost", shells::boxWithPost, -0.1, 0, 4000 + 72 * kPi,
        grown(square, -0.1, 0, 10) +
            grown([](double out) { return circleOf(3 + out); }, -0.1, 10, 18));
    add("InnerCorner", ell, 0.1, 0, (120 + 84) * 10,
        grown([](double out) { return (20 + 2 * out) * (20 + 2 * out) - 14.0 * 14.0; }, 0.1, 0,
              10));

    // Rounds of upright edges follow as cones, their sides smooth with them still.
    add(
        "RoundedUprightEdge", [] { return shells::boxRounded(4); }, 0.1, 0, (400 - sliver(4)) * 10,
        grown([](double out) { return square(out) - sliver(4 + out); }, 0.1, 0, 10));
    add(
        "RoundedUprightEdgeIn", [] { return shells::boxRounded(4); }, -0.1, 0,
        (400 - sliver(4)) * 10,
        grown([](double out) { return square(out) - sliver(4 + out); }, -0.1, 0, 10));

    // Rounds at the foot or the top of a side keep their radius, and go where the side is then.
    for (const double rate : {0.1, -0.1}) {
        const std::string way = rate > 0 ? "Out" : "In";
        const RoundUnderWall rim{5, rate, 2, 10, true};
        add("RoundedRod" + way, shells::rodRounded, rate, 0, shells::roundedRod(5, 10, 2),
            grown(rodAt, rate, 0, 10) - rim.over([](double round, double wall) {
                return circleOf(wall) - circleOf(round);
            }));
        const RoundUnderWall foot{3, rate, 2, 10, false};
        add(
            "RoundedFootOfAPost" + way,
            [] {
                return shells::rounded(shells::boxWithPost(),
                                       {Vec3(10, 10, 0) + shells::around(3, 10)}, 2);
            },
            rate, 0, 4000 + 72 * kPi + shells::roundAtFoot(3, 2),
            grown(square, rate, 0, 10) +
                grown([](double out) { return circleOf(3 + out); }, rate, 10, 18) +
                foot.over(
                    [](double round, double wall) { return circleOf(round) - circleOf(wall); }));
        const RoundUnderWall flat{10, rate, 2, 10, true};
        const RoundUnderWall straight{10, 0, 2, 10, true};
        const auto less = [](double round, double wall) {
            return 4 * (wall * wall - round * round);
        };
        add("RoundedRimOfABox" + way, boxRimRounded, rate, 0, 4000 - straight.over(less),
            grown(square, rate, 0, 10) - flat.over(less));
    }
    // In a corner the ball goes on round a cone's foot, along an arc that was not there.
    const auto roundedSquare = [](double half) { return 4 * (half * half - sliver(half - 8)); };
    const auto lostOf = [&](double rate) {
        const auto less = [&](double round, double wall) {
            return roundedSquare(wall) - roundedSquare(round);
        };
        // The foot's, seen upside down: its wall leans the other way.
        return RoundUnderWall{10, rate, 2, 10, true}.over(less) +
               RoundUnderWall{10, -rate, 2, 0, true}.over(less);
    };
    add(
        "RoundedAllOver", [] { return boxAllRounded(2); }, 0.1, 0,
        roundedSquare(10) * 10 - lostOf(0),
        grown([&](double out) { return roundedSquare(10 + out); }, 0.1, 0, 10) - lostOf(0.1));

    // What is no side stays where it is.
    add("HoleAcross", boxCrossDrilled, 0.1, 0, 4000 - 80 * kPi, boxed(0.1, 0) - 4 * kPi * 21);
    add("HalfRoundTop", halfRoundTop, 0.1, 10, 4000 + 1000 * kPi,
        boxed(0.1, 10) + 1000 * kPi + 0.2 * 2000.0 / 3.0);
    return cases;
}

}  // namespace drafts

inline const std::vector<DraftCase>& draftCatalogue() {
    static const std::vector<DraftCase> cases = drafts::all();
    return cases;
}

}  // namespace hz::blend_cases
