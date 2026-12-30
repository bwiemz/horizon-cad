// Exact fillets whose radius changes along the edge (stage 6, R3): given at places of it, and
// straight between them by the edge's length. The catalogue has the plain ones.

#include <gtest/gtest.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <random>
#include <set>
#include <string>
#include <utility>
#include <vector>

#include "ExactBlendCases.h"
#include "ExactBlendOracle.h"
#include "ExactBlendResults.h"
#include "ExactBooleanResults.h"
#include "horizon/geometry/Frame.h"
#include "horizon/geometry/curves/Curve3.h"
#include "horizon/geometry/surfaces/NurbsSurface.h"
#include "horizon/geometry/surfaces/Surface.h"
#include "horizon/math/Vec3.h"
#include "horizon/modeling/ExactBlend.h"
#include "horizon/modeling/ExactBoolean.h"
#include "horizon/modeling/ExactPrimitives.h"
#include "horizon/modeling/PartPicks.h"
#include "horizon/topology/HalfEdge.h"
#include "horizon/topology/Solid.h"

namespace {

namespace exact = hz::model::exact;
using namespace hz::blend_cases;
using namespace hz::blend_cases::detail;
using hz::boolean_cases::measure;
using Radii = std::vector<exact::RadiusAt>;

/// An edge by a point of it, and the radii along it.
struct Changing {
    Vec3 on;
    Radii radii;
};

BlendResult changing(const hz::topo::Solid& part, const std::vector<Changing>& edges) {
    std::vector<exact::BlendEdge> chosen;
    for (const Changing& each : edges) {
        chosen.push_back({edgeAt(part, each.on).topoId, 0, each.radii});
    }
    return exact::fillet(part, chosen, "round");
}

double volumeOf(const SolidPtr& part) {
    return part ? measure(*part).volume : 0.0;
}

/// The names of the faces the fillets made.
std::set<std::string> madeIn(const hz::topo::Solid& part) {
    std::set<std::string> names;
    for (const auto& face : part.faces()) {
        if (face.topoId.tag().starts_with("round/")) names.insert(face.topoId.tag());
    }
    return names;
}

/// @p atOne where the edge at @p on ends at @p corner, and @p atOther at its other end.
Changing from(const hz::topo::Solid& part, const Vec3& on, const Vec3& corner, double atOne,
              double atOther) {
    const Vec3& start = edgeAt(part, on).halfEdge->origin->point;
    const bool first = start.distanceTo(corner) < 1e-9;
    return {on, {{0, first ? atOne : atOther}, {1, first ? atOther : atOne}}};
}

/// What a square edge loses for each unit of its length and of the radius times itself.
const double kSquare = sliverOf(Blend::Fillet, 1).area;

// ---- What a ball that grows leaves

/// Where the edge ends, the round is the ball's there: a quarter turn of 1 and of 2. Between two
/// planes it is a cone, exactly, and lies on straight lines along the edge.
TEST(ExactBlendChanging, HasTheRadiiItIsGiven) {
    const SolidPtr part = box();
    const Vec3 on(20, 10, 10);
    const Changing one = from(*part, on, {20, 0, 10}, 1, 2);
    const SolidPtr made = expectOne(changing(*part, {one}));
    ASSERT_NE(made, nullptr);
    const std::set<std::string> names = madeIn(*made);
    ASSERT_EQ(names, std::set<std::string>{"round/fillet/" + edgeAt(*part, on).topoId.tag()});
    for (const double y : {0.0, 5.0, 12.5, 20.0}) {
        SCOPED_TRACE(y);
        const double r = 1 + y / 20;
        for (const auto& face : made->faces()) {
            if (names.count(face.topoId.tag()) == 0) continue;
            for (const double angle : {0.0, 0.3, 0.8, 1.2, kPi / 2}) {
                const Vec3 at(20 - r + r * std::sin(angle), y, 10 - r + r * std::cos(angle));
                const Vec2 uv = face.exactSurface->invert(at);
                EXPECT_LT(face.exactSurface->evaluate(uv.x, uv.y).distanceTo(at), 1e-12);
                // Where it leaves the two planes it goes on from them smoothly.
                const Vec3 out =
                    face.exactSurface->normal(uv.x, uv.y) * (face.reversed ? -1.0 : 1.0);
                if (angle == 0.0) {
                    EXPECT_LT(out.distanceTo(Vec3::UnitZ), 1e-12);
                }
                if (angle > 1.5) {
                    EXPECT_LT(out.distanceTo(Vec3::UnitX), 1e-12);
                }
            }
        }
    }
}

/// Radii given from the edge's other end are the same turned round, but that its pieces are
/// numbered as they were given.
TEST(ExactBlendChanging, MayBeGivenFromEitherEnd) {
    const SolidPtr part = box();
    const Vec3 on(20, 10, 10);
    const hz::topo::Edge& edge = edgeAt(*part, on);
    const std::string name = "round/fillet/" + edge.topoId.tag();
    const auto of = [&](Radii radii, bool fromItsEnd) {
        return expectOne(
            exact::fillet(*part, {{edge.topoId, 0, std::move(radii), fromItsEnd}}, "round"));
    };
    const SolidPtr one = of({{0, 1}, {0.25, 3}, {1, 2}}, false);
    const SolidPtr other = of({{0, 2}, {0.75, 3}, {1, 1}}, true);
    ASSERT_NE(one, nullptr);
    ASSERT_NE(other, nullptr);
    EXPECT_NEAR(volumeOf(one), volumeOf(other), 1e-10);
    const auto areaOf = [&](const SolidPtr& made, const std::string& piece) {
        for (const auto& face : made->faces()) {
            if (face.topoId.tag() == name + piece) return *hz::model::areaOf(face);
        }
        return 0.0;
    };
    EXPECT_NEAR(areaOf(one, "/0"), areaOf(other, "/1"), 1e-9);
    EXPECT_NEAR(areaOf(one, "/1"), areaOf(other, "/0"), 1e-9);
    EXPECT_GT(areaOf(one, "/1"), 2 * areaOf(one, "/0"));
    EXPECT_EQ(madeIn(*one), madeIn(*other));
}

/// One face for each piece of the edge along which the radius goes one way: none ends where it
/// goes straight on over a place it is given at, and all the same is one ball's.
TEST(ExactBlendChanging, HasAFaceForEachStretch) {
    const SolidPtr part = box();
    const Vec3 on(20, 10, 10);
    const std::string name = "round/fillet/" + edgeAt(*part, on).topoId.tag();
    const auto namesOf = [&](const Radii& radii) {
        const SolidPtr made = expectOne(changing(*part, {{on, radii}}));
        double mean = 0.0;  // of the radius times itself
        for (std::size_t k = 1; k < radii.size(); ++k) {
            const double a = radii[k - 1].radius;
            const double b = radii[k].radius;
            mean += (radii[k].at - radii[k - 1].at) * (a * a + a * b + b * b) / 3;
        }
        EXPECT_NEAR(volumeOf(made), 4000 - 20 * kSquare * mean, 1e-9);
        return made ? madeIn(*made) : std::set<std::string>();
    };
    using Names = std::set<std::string>;
    EXPECT_EQ(namesOf({{0, 1}, {0.5, 2}, {1, 1}}), (Names{name + "/0", name + "/1"}));
    EXPECT_EQ(namesOf({{0, 1}, {0.3, 1.3}, {1, 2}}), Names{name});
    EXPECT_EQ(namesOf({{0, 1}, {0.25, 1}, {0.5, 3}, {0.75, 2}, {1, 2}}),
              (Names{name + "/0", name + "/1", name + "/2", name + "/3"}));
    EXPECT_EQ(namesOf({{0, 2}, {0.5, 2}, {1, 2}}), Names{name});
    EXPECT_EQ(namesOf({{0, 0.01}, {1, 9}}), Names{name});
}

/// Along an edge between planes that are not square to one another, with ends that are not square
/// to it, the ball goes on past them as it grows: against the volume by rays from the edge.
TEST(ExactBlendChanging, RunsOnPastSlantedEnds) {
    const SolidPtr part = pyramid();
    const Vec3 foot(0, 0, 0);
    const Vec3 tip(10, 10, 12);
    const Vec3 onX = Vec3(-12, 0, 10).normalized();
    const Vec3 onY = Vec3(0, -12, 10).normalized();
    const FlatEdge edge{tip.normalized(),
                        tip.length(),
                        {onX, onY},
                        Vec3(0, 0, -1),
                        {Vec3(12, 0, 10).normalized(), Vec3(0, 12, 10).normalized()}};
    for (const auto& [atFoot, atTip] :
         {std::pair{1.5, 0.5}, std::pair{0.5, 1.5}, std::pair{0.05, 2.5}, std::pair{3.0, 0.02}}) {
        SCOPED_TRACE(atFoot);
        const SolidPtr made =
            expectOne(changing(*part, {from(*part, tip * 0.5, foot, atFoot, atTip)}));
        EXPECT_NEAR(volumeOf(made), 1600 - edge.removed(Blend::Fillet, atFoot, atTip), 1e-9);
    }
}

/// An oval's length does not go with its curve's parameter, and its wall is rounder at some places
/// than at others: against the sections square to it, one after another.
TEST(ExactBlendChanging, GoesByTheLengthOfAnOval) {
    const SolidPtr part = scaled(cylinder(), Vec3(1.4, 1, 1));
    const Vec3 on(7 * std::cos(1.0), 5 * std::sin(1.0), 10);
    const Vec3 start = edgeAt(*part, on).halfEdge->origin->point;
    ASSERT_LT(start.distanceTo({7, 0, 10}), 1e-9);
    const SolidPtr made = expectOne(changing(*part, {{on, {{0, 0.5}, {0.5, 2}, {1, 0.5}}}}));

    const auto speed = [](double t) { return std::hypot(7 * std::sin(t), 5 * std::cos(t)); };
    const double half = gauss(speed, 0, 1) + gauss(speed, 1, 2) + gauss(speed, 2, kPi);
    const double moment = sliverOf(Blend::Fillet, 1).moment;
    double taken = 0.0;
    double run = 0.0;
    double last = 0.0;
    constexpr int kSteps = 24;
    const double step = kPi / kSteps;
    for (int k = 0; k < kSteps; ++k) {
        taken += gauss(
            [&](double t) {
                const double r = 0.5 + 1.5 * (run + gauss(speed, last, t)) / half;
                const double turns = 35 / (speed(t) * speed(t));  // for each unit of the parameter
                return kSquare * r * r * speed(t) - moment * r * r * r * turns;
            },
            k * step, (k + 1) * step);
        run += gauss(speed, last, (k + 1) * step);
        last = (k + 1) * step;
    }
    EXPECT_NEAR(volumeOf(made), 350 * kPi - 2 * taken, 1e-6);
}

/// A half circle from one pole of a ball to the other: past its ends, where its length is measured
/// straight on, it bends on still, and the ball there is to change as that measure does. Where it
/// did not, no span of the fit was good enough: 5,000 of them, and less than half the size.
TEST(ExactBlendChanging, GrowsOnSmoothlyPastTheEndsOfAnArc) {
    constexpr double kBall = 5.0;
    for (const double angle : {4.0, 1.5}) {
        const SolidPtr part = hz::boolean_cases::renamed(
            exact::makeSphereSector(hz::geo::Frame{}, kBall, angle), "wedge");
        for (const std::array<double, 2>& radii :
             {std::array{0.8, 0.4}, std::array{0.4, 0.8}, std::array{1.6, 0.8}}) {
            SCOPED_TRACE(::testing::Message() << angle << ", " << radii[0] << " to " << radii[1]);
            const Asked asked{
                true,
                {{edgeAt(*part, {kBall, 0, 0}).topoId, radii[0], {{0, radii[0]}, {1, radii[1]}}}},
                radii[0],
                radii[1]};
            const BlendResult result = asked.of(*part);
            ASSERT_EQ(result.outcome, exact::BooleanOutcome::Made) << result.reason;
            std::mt19937 rng(1);
            EXPECT_EQ(wrongWith(*part, asked, result, rng, 40), "");
            for (const auto& face : result.bodies.front()->faces()) {
                const auto* spline =
                    dynamic_cast<const hz::geo::NurbsSurface*>(face.exactSurface.get());
                if (spline != nullptr) {
                    EXPECT_LT(spline->knotsU().size() * spline->knotsV().size(), 6u * 400u);
                }
            }
        }
    }
}

// ---- With other edges

/// The edges that carry on from one whose radius changes have the radius that it ends with there.
/// Round a slot's rim one line grows and the other gets smaller, and each half-round has the same
/// all along.
TEST(ExactBlendChanging, WhatCarriesOnHasTheRadiusItEndsWith) {
    const SolidPtr part = slot();
    const Vec3 left(6, 4, 6);
    const Vec3 right(6, -4, 6);
    const Changing grows = from(*part, left, {0, 4, 6}, 1, 2);
    const Changing shrinks = from(*part, right, {0, -4, 6}, 1, 2);
    const double before = measure(*part).volume;
    const double moment = sliverOf(Blend::Fillet, 1).moment;
    const double taken = 2 * 12 * kSquare * 7 / 3 + kPi * (4 * kSquare - moment) +
                         kPi * (4 * kSquare * 4 - moment * 8);
    BlendResult both = changing(*part, {grows, shrinks});
    EXPECT_EQ(both.followed.size(), 2u);
    const SolidPtr made = expectOne(std::move(both));
    EXPECT_NEAR(volumeOf(made), before - taken, 1e-9 * before);
    ASSERT_NE(made, nullptr);
    EXPECT_EQ(madeIn(*made).size(), 4u);

    // Of one line alone all the rest comes back to its start with the radius of its end.
    EXPECT_NE(
        expectRefused(changing(*part, {grows})).find("the radius there is not the one at its end"),
        std::string::npos);
    // And of two that both start small, at opposite ends, each half-round is asked for both.
    const Changing against = from(*part, right, {0, -4, 6}, 2, 1);
    EXPECT_NE(expectRefused(changing(*part, {grows, against})).find("is given two sizes"),
              std::string::npos);
}

/// Two whose radii change and are the same where they meet at a corner, a mitre between them: what
/// both take there counts once.
TEST(ExactBlendChanging, TwoMeetAtACorner) {
    const SolidPtr part = box();
    const Vec3 corner(20, 20, 10);
    const Vec3 x(20, 10, 10);
    const Vec3 y(10, 20, 10);
    const SolidPtr made =
        expectOne(changing(*part, {from(*part, x, corner, 2, 1), from(*part, y, corner, 2, 1.5)}));
    // How wide each is at a depth, where it is so far from the corner.
    const auto wide = [](double radius, double deep) {
        return deep < radius ? radius - std::sqrt(deep * (2 * radius - deep)) : 0.0;
    };
    const auto both = [&](double deep) {
        const auto one = [&](double far) { return wide(2 - far / 20, deep); };
        const auto other = [&](double far) { return wide(2 - far / 40, deep); };
        double a = one(0);
        double b = other(0);
        for (int i = 0; i < 100; ++i) {
            a = one(b);
            b = other(a);
        }
        return gauss(one, 0, b) + gauss(other, 0, a) - a * b;
    };
    // By a depth of t * t, in which it is smooth.
    const double twice = integral([&](double t) { return both(t * t) * 2 * t; }, 0, std::sqrt(2.0));
    const double taken = 20 * kSquare * 7 / 3 + 20 * kSquare * (4 + 3 + 2.25) / 3 - twice;
    EXPECT_NEAR(volumeOf(made), 4000 - taken, 1e-7);
}

// ---- What is refused

TEST(ExactBlendChanging, RadiiThatAreNoneAreRefused) {
    const SolidPtr part = box();
    const auto why = [&](const Radii& radii) {
        return expectRefused(changing(*part, {{{20, 10, 10}, radii}}));
    };
    const std::string whole =
        "a radius that changes is to be given from where the edge starts, at 0, to where it ends, "
        "at 1";
    EXPECT_EQ(why({{0, 1}}), whole);
    EXPECT_EQ(why({{0.2, 1}, {1, 1}}), whole);
    EXPECT_EQ(why({{0, 1}, {0.9, 1}}), whole);
    const std::string order =
        "the places a radius is given at are to be one after another along the edge";
    EXPECT_EQ(why({{0, 1}, {0.5, 1}, {0.5, 2}, {1, 1}}), order);
    EXPECT_EQ(why({{0, 1}, {0.7, 1}, {0.4, 2}, {1, 1}}), order);
    EXPECT_EQ(why({{0, 1}, {std::nan(""), 1}, {1, 1}}), order);
    for (const double none : {0.0, -1.0, std::nan(""), HUGE_VAL}) {
        EXPECT_EQ(why({{0, 1}, {1, none}}), "the fillet's radius must be more than 0") << none;
    }
}

/// A ball that gets too large is refused with the largest that fits, all in proportion; and with
/// that one it is made.
TEST(ExactBlendChanging, OneThatGetsTooLargeSaysWhatFits) {
    const SolidPtr part = box();
    const Vec3 on(20, 10, 10);
    const std::string why = expectRefused(changing(*part, {{on, {{0, 3}, {1, 12}}}}));
    EXPECT_NE(why.find("cannot be rounded by up to 12: "), std::string::npos) << why;
    const double most = fittingOf(why);
    EXPECT_NEAR(most, 10, 0.01);
    const SolidPtr made = expectOne(changing(*part, {{on, {{0, most / 4}, {1, most}}}}));
    EXPECT_NEAR(volumeOf(made), 4000 - 20 * kSquare * most * most * (1 + 0.25 + 0.0625) / 3, 1e-8);
}

TEST(ExactBlendChanging, RadiiThatDoNotMeetAreRefused) {
    const SolidPtr rod = cylinder();
    const Vec3 rim(-5, 0, 10);
    EXPECT_NE(expectRefused(changing(*rod, {{rim, {{0, 1}, {1, 2}}}}))
                  .find("closes, and its radius at its end is not the one at its start"),
              std::string::npos);

    // The same edge twice, with other radii or the same.
    const SolidPtr part = box();
    const Vec3 on(20, 10, 10);
    const Radii up = {{0, 1}, {1, 2}};
    EXPECT_NE(expectRefused(changing(*part, {{on, up}, {on, {{0, 1}, {0.5, 1}, {1, 2}}}}))
                  .find("is given two sizes"),
              std::string::npos);
    EXPECT_NEAR(volumeOf(expectOne(changing(*part, {{on, up}, {on, up}}))),
                4000 - 20 * kSquare * 7 / 3, 1e-9);

    // No one ball rolls into a corner of three, of which one changes.
    const Vec3 corner(20, 20, 10);
    const std::string why = expectRefused(changing(*part, {from(*part, on, corner, 2, 1),
                                                           {{10, 20, 10}, {{0, 2}, {1, 2}}},
                                                           {{20, 20, 5}, {{0, 2}, {1, 2}}}}));
    EXPECT_NE(why.find("the radii are not all the same"), std::string::npos) << why;
}

}  // namespace
