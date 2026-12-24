// Exact fillets with a closed form (stage 6): random parts of every size against the section that
// is taken off or added, ends on slanted planes and round walls, several edges at once, and what is
// refused with what it says.

#include <gtest/gtest.h>

#include <array>
#include <atomic>
#include <cmath>
#include <cstddef>
#include <initializer_list>
#include <set>
#include <string>
#include <utility>
#include <vector>

#include "ExactBlendCases.h"
#include "ExactBlendRandom.h"
#include "ExactBooleanCases.h"
#include "ExactBooleanResults.h"
#include "exactblend/Roll.h"
#include "exactboolean/Operand.h"
#include "horizon/modeling/BooleanOp.h"
#include "horizon/modeling/ExactBlend.h"
#include "horizon/topology/ExactTolerance.h"

namespace {

namespace exact = hz::model::exact;
using namespace hz::blend_cases;
using hz::boolean_cases::expectSound;
using hz::boolean_cases::measure;
using hz::boolean_cases::Shape;
using hz::model::exact::BlendResult;
using hz::model::exact::BooleanOutcome;
using hz::model::exact::BooleanResult;

struct Rounded {
    Vec3 on;  ///< the edge, by a point of it
    double radius;
};

BlendResult rounded(const hz::topo::Solid& part, std::initializer_list<Rounded> edges) {
    std::vector<exact::BlendEdge> chosen;
    for (const Rounded& each : edges) {
        chosen.push_back({edgeAt(part, each.on).topoId, each.radius});
    }
    return exact::fillet(part, chosen, "round");
}

/// Expects @p result to be one sound body, and gives it.
SolidPtr expectOne(BlendResult result) {
    BooleanResult as;
    as.outcome = result.outcome;
    as.reason = result.reason;
    as.bodies = std::move(result.bodies);
    expectSound(as, 1);
    return as.bodies.empty() ? nullptr : SolidPtr(std::move(as.bodies[0]));
}

/// The number a refusal says the radius can be at most; 0 where it says none.
double mostOf(const std::string& reason) {
    const std::string says = "it can be at most ";
    const std::size_t at = reason.find(says);
    return at == std::string::npos ? 0.0 : std::stod(reason.substr(at + says.size()));
}

// ---- Of every size, turned every way

struct Kind {
    const char* name;
    Sample (*make)(Random&);
};

class ExactFilletOf : public ::testing::TestWithParam<Kind> {};

/// Random parts of 0.1 to 10,000, the ball from a thousandth of the part to half of it: what is
/// taken off or added is the section between the two faces and the ball, and there is one face
/// more. One too large is refused, and says what fits: and that does.
TEST_P(ExactFilletOf, IsTheSectionAllAlong) {
    Random random(11);
    int made = 0;
    for (int i = 0; i < 30; ++i) {
        SCOPED_TRACE(i);
        const Sample one = GetParam().make(random);
        double radius = one.size * std::pow(10.0, random.between(-3, -0.3));
        const hz::topo::Edge& edge = edgeAt(*one.part, one.on);
        BlendResult result = exact::fillet(*one.part, {{edge.topoId, radius}}, "round");
        if (result.outcome != BooleanOutcome::Made) {
            const double most = mostOf(result.reason);
            ASSERT_GT(most, 0.0) << result.reason;
            EXPECT_LT(most, radius);
            radius = most;
            result = exact::fillet(*one.part, {{edge.topoId, radius}}, "round");
        }
        const SolidPtr after = expectOne(std::move(result));
        ASSERT_NE(after, nullptr);
        ++made;
        EXPECT_EQ(after->faceCount(), one.part->faceCount() + 1);
        const auto rolled =
            exact::roll(*edge.halfEdge, radius, hz::topo::exactTolerance(*one.part));
        ASSERT_EQ(rolled.problem, "");
        const auto on = [](const exact::Line& line) {
            return line.curve ? line.curve->evaluate(line.from) : line.point;
        };
        const double sliver =
            sliverAt(one, on(rolled.path), {on(rolled.touches[0]), on(rolled.touches[1])});
        const double before = measure(*one.part).volume;
        EXPECT_NEAR(measure(*after).volume, before + (rolled.convex ? -sliver : sliver),
                    1e-10 * before);
    }
    EXPECT_EQ(made, 30);
}

INSTANTIATE_TEST_SUITE_P(
    Random, ExactFilletOf,
    ::testing::Values(
        Kind{"ALineAndALineSwept", [](Random& r) { return swept(r, Sides::TwoLines); }},
        Kind{"ALineAndAnArcSwept", [](Random& r) { return swept(r, Sides::LineAndArc); }},
        Kind{"TwoArcsSwept", [](Random& r) { return swept(r, Sides::TwoArcs); }},
        Kind{"ASquareCornerTurned", [](Random& r) { return turned(r, Sides::Square); }},
        Kind{"ALineAndALineTurned", [](Random& r) { return turned(r, Sides::TwoLines); }},
        Kind{"ALineAndAnArcTurned", [](Random& r) { return turned(r, Sides::LineAndArc); }},
        Kind{"TwoArcsTurned", [](Random& r) { return turned(r, Sides::TwoArcs); }},
        Kind{"Balls", [](Random& r) { return balls(r); }}),
    [](const auto& given) { return std::string(given.param.name); });

// ---- Where an edge ends

/// The edge of a box where it runs into a ball, a rod, a cone, a ring or a slanting block, that is
/// joined to it or cut out of it: the blend ends on that thing's own face. It takes off what is
/// left, of the sliver along the whole of the box's edge, once the thing is cut out of it.
TEST(ExactFillet, EndsOnSlantedPlanesAndRoundWalls) {
    Random random(5);
    std::array<int, 5> made{};
    for (int i = 0; i < 60; ++i) {
        SCOPED_TRACE(i);
        const auto kind = static_cast<std::size_t>(i % 5);
        const bool cut = random.oneIn(2);
        const Vec3 at(20 + random.between(-2, 2), 14 + random.between(-1, 1),
                      10 + random.between(-2, 2));
        const double size = random.between(2.2, 5);
        hz::geo::Frame frame = hz::geo::Frame::fromAxis(at, random.way(), random.way());
        const Vec3 back = frame.origin - frame.z * 15;
        Shape wall;
        wall.a = size;
        wall.c = 30;
        if (kind == 0) {
            wall.kind = Shape::Kind::Sphere;
        } else if (kind == 1) {
            wall.kind = Shape::Kind::Cylinder;
            frame.origin = back;
        } else if (kind == 2) {
            wall.kind = Shape::Kind::Cone;
            wall.a = size + 1;
            wall.b = size - 1;
            frame.origin = back;
        } else if (kind == 3) {
            wall.kind = Shape::Kind::Box;
            wall.a = wall.b = 2 * size;
            frame.origin = back - (frame.x + frame.y) * size;
        } else {
            wall.kind = Shape::Kind::Torus;
            wall.a = size + 1;
            wall.b = 1.6;
            frame.origin = at + frame.x * wall.a;
        }
        wall.frame = frame;
        const SolidPtr thing = wall.made();
        ASSERT_NE(thing, nullptr);
        const SolidPtr box = upright("box", rectangle({0, 0}, {20, 20}), 0, 10);
        const auto both =
            exact::combine(*box, *thing, cut ? BooleanType::Subtract : BooleanType::Union);
        if (both.bodies.size() != 1) continue;
        const hz::topo::Solid& part = *both.bodies[0];

        const double radius = std::pow(10.0, random.between(-1.5, 0.3));
        const hz::topo::Edge* edge = nullptr;  // from the box's corner on along y
        for (const auto& each : part.edges()) {
            const Vec3& from = each.halfEdge->origin->point;
            const Vec3& to = each.halfEdge->twin->origin->point;
            const Vec3 corner(20, 0, 10);
            if ((from - corner).length() + (to - corner).length() <
                std::abs(from.y - to.y) + 1e-9) {
                edge = &each;
            }
        }
        if (edge == nullptr) continue;
        BlendResult result = exact::fillet(part, {{edge->topoId, radius}}, "round");
        if (result.outcome != BooleanOutcome::Made) {
            EXPECT_NE(result.reason, "");
            continue;
        }
        const SolidPtr after = expectOne(std::move(result));
        ASSERT_NE(after, nullptr);

        const Profile section = {
            std::make_shared<hz::draft::DraftLine>(Vec2(20 - radius, 10), Vec2(20, 10)),
            std::make_shared<hz::draft::DraftLine>(Vec2(20, 10), Vec2(20, 10 - radius)),
            std::make_shared<hz::draft::DraftArc>(Vec2(20 - radius, 10 - radius), radius, 0,
                                                  kPi / 2)};
        std::string why;
        const SolidPtr sliver =
            madeOr(hz::model::Extrude::exact(section, {Vec3(), Vec3::UnitY * -1.0, Vec3::UnitX},
                                             Vec3::UnitY, 20, "sliver", &why),
                   "sliver", why);
        const auto left = exact::combine(*sliver, *thing, BooleanType::Subtract);
        if (left.outcome != BooleanOutcome::Made) continue;
        double taken = 0.0;
        for (const auto& piece : left.bodies) {
            // Past the thing the edge runs on, and is an edge of its own.
            if (exact::boundsOf(*piece).min().y < 1e-6) taken += measure(*piece).volume;
        }
        const double before = measure(part).volume;
        EXPECT_NEAR(before - measure(*after).volume, taken, 1e-9 * before);
        ++made[kind];
    }
    for (const int count : made) EXPECT_GE(count, 7);
}

/// The part of RegressionSet.AnEdgeThatRunsIntoARoundWallAtASlantIsNotRoundedYet: a post that
/// stands through a block's front edge, its axis behind the front.
TEST(ExactFillet, AnEdgeThatRunsIntoARoundWallAtASlantIsRounded) {
    const SolidPtr part = one(upright("block", rectangle({0, 0}, {40, 30}), 0, 20),
                              upright("post", circle({20, 5}, 10), 0, 40), BooleanType::Union);
    const SolidPtr after = expectOne(rounded(*part, {{{5, 0, 20}, 1.0}}));
    ASSERT_NE(after, nullptr);
    // A place y = 1 - sin t from the front is 1 - cos t deep in the sliver, and
    // 20 - sqrt(100 - (y - 5)^2) from the block's side to the post.
    const double taken = integral(
        [](double t) {
            const double y = 1 - std::sin(t);
            return (20 - std::sqrt(100 - (y - 5) * (y - 5))) * (1 - std::cos(t)) * std::cos(t);
        },
        0, kPi / 2);
    EXPECT_NEAR(measure(*part).volume - measure(*after).volume, taken, 1e-9);
}

// ---- Several at once

/// Four of a box's edges with a ball of their own each, and the foot of a post on it: the names of
/// the faces that are there already stay, and each blend is named after its edge.
TEST(ExactFillet, SeveralEdgesTogether) {
    const SolidPtr part = one(upright("box", rectangle({0, 0}, {20, 20}), 0, 10),
                              upright("post", circle({10, 10}, 4), 5, 15), BooleanType::Union);
    const std::array<Vec3, 4> uprights = {Vec3{0, 0, 5}, Vec3{20, 0, 5}, Vec3{20, 20, 5},
                                          Vec3{0, 20, 5}};
    BlendResult result = rounded(*part, {{uprights[0], 1},
                                         {uprights[1], 2},
                                         {uprights[2], 3},
                                         {uprights[3], 4},
                                         {{10, 14, 10}, 1}});
    EXPECT_TRUE(result.followed.empty());
    std::set<std::string> names;
    for (const auto& face : part->faces()) names.insert(face.topoId.tag());
    for (const Vec3& at : uprights) {
        names.insert("round/fillet/" + edgeAt(*part, at).topoId.tag());
    }
    names.insert("round/fillet/" + edgeAt(*part, {10, 14, 10}).topoId.tag());

    const SolidPtr after = expectOne(std::move(result));
    ASSERT_NE(after, nullptr);
    std::set<std::string> found;
    for (const auto& face : after->faces()) found.insert(face.topoId.tag());
    EXPECT_EQ(found, names);
    double change = 0.0;
    for (const double radius : {1.0, 2.0, 3.0, 4.0}) {
        change -= sliverOf(Blend::Fillet, radius).area * 10;
    }
    const Sliver foot = sliverOf(Blend::Fillet, 1);
    change += 2 * kPi * (4 * foot.area + foot.moment);
    EXPECT_NEAR(measure(*after).volume - measure(*part).volume, change, 1e-9);
}

/// A part that has one already, whose smooth line is no edge to round.
TEST(ExactFillet, OfAPartThatHasOneAlready) {
    const SolidPtr part = upright("box", rectangle({0, 0}, {20, 20}), 0, 10);
    const SolidPtr first = expectOne(rounded(*part, {{{20, 20, 5}, 4}}));
    ASSERT_NE(first, nullptr);
    const BlendResult smooth = rounded(*first, {{{20, 16, 5}, 1}});
    EXPECT_EQ(smooth.outcome, BooleanOutcome::Refused);
    EXPECT_NE(smooth.reason, "");
    const SolidPtr after = expectOne(rounded(*first, {{{0, 0, 5}, 2}}));
    ASSERT_NE(after, nullptr);
    EXPECT_NEAR(measure(*part).volume - measure(*after).volume,
                10 * (sliverOf(Blend::Fillet, 4).area + sliverOf(Blend::Fillet, 2).area), 1e-9);
}

// ---- What does not fit

/// A radius that is too large is refused with the largest there can be, and that is made: here as
/// wide as the box's lower side, whose face it leaves nothing of.
TEST(ExactFillet, SaysWhatTheRadiusCanBeAtMost) {
    const SolidPtr part = upright("box", rectangle({0, 0}, {20, 20}), 0, 10);
    const BlendResult result = rounded(*part, {{{20, 10, 10}, 12}});
    ASSERT_EQ(result.outcome, BooleanOutcome::Refused);
    EXPECT_TRUE(result.bodies.empty());
    EXPECT_EQ(result.reason.substr(result.reason.find("; ")), "; it can be at most 10")
        << result.reason;
    EXPECT_NE(result.reason.find("cannot be rounded by 12: "), std::string::npos) << result.reason;
    const SolidPtr after = expectOne(rounded(*part, {{{20, 10, 10}, 10}}));
    ASSERT_NE(after, nullptr);
    EXPECT_NEAR(measure(*after).volume, 4000 - 20 * sliverOf(Blend::Fillet, 10).area, 1e-9);
}

/// What stands in a blend's way beside its edge is not run over: the ball would have to leave the
/// faces it rolls on. Clear of the blend it does no harm.
TEST(ExactFillet, WhatIsBesideTheEdgeIsNotRunOver) {
    const SolidPtr box = upright("box", rectangle({0, 0}, {20, 20}), 0, 10);
    const auto thing = [](double z, double height) {
        return upright("thing", circle({17, 10}, 0.5), z, height);
    };
    std::vector<std::pair<std::string, SolidPtr>> parts;
    parts.emplace_back("a hole through", one(box, thing(-5, 20), BooleanType::Subtract));
    parts.emplace_back("a pocket", one(box, thing(9.5, 5), BooleanType::Subtract));
    parts.emplace_back("a boss", one(box, thing(5, 10), BooleanType::Union));
    for (const auto& [what, part] : parts) {
        SCOPED_TRACE(what);
        const BlendResult over = rounded(*part, {{{20, 10, 10}, 4}});
        EXPECT_EQ(over.outcome, BooleanOutcome::Refused);
        EXPECT_TRUE(over.bodies.empty());
        EXPECT_NE(over.reason, "");
        const SolidPtr clear = expectOne(rounded(*part, {{{20, 10, 10}, 2}}));
        ASSERT_NE(clear, nullptr);
        EXPECT_NEAR(measure(*part).volume - measure(*clear).volume,
                    20 * sliverOf(Blend::Fillet, 2).area, 1e-9);
    }
}

/// A void within the part, wholly in what is taken off or wholly beside it.
TEST(ExactFillet, AHollowWithinIsNotLost) {
    const SolidPtr box = upright("box", rectangle({0, 0}, {20, 20}), 0, 10);
    const SolidPtr part = one(box, ball({19.3, 10, 9.3}, 0.2), BooleanType::Subtract);
    ASSERT_NE(part, nullptr);
    const BlendResult over = rounded(*part, {{{20, 10, 10}, 8}});
    EXPECT_EQ(over.outcome, BooleanOutcome::Refused) << "the hollow would be lost";
    EXPECT_NE(over.reason, "");
    const SolidPtr clear = expectOne(rounded(*part, {{{20, 10, 10}, 1}}));
    ASSERT_NE(clear, nullptr);
    EXPECT_NEAR(measure(*part).volume - measure(*clear).volume,
                20 * sliverOf(Blend::Fillet, 1).area, 1e-9);
}

/// Two flats that turn by @p turn where they meet, above what they bound: rounded wherever the
/// model can hold what that changes, and refused in so many words where it cannot.
TEST(ExactFillet, OfAnEdgeThatIsAlmostSmooth) {
    const auto roof = [](double turn) {
        const double x = 10 * std::cos(turn / 2);
        const double y = -10 * std::sin(turn / 2);
        std::string why;
        return madeOr(hz::model::Extrude::exact(
                          polygon({{x, -10}, {x, y}, {0, 0}, {-x, y}, {-x, -10}}),
                          {Vec3(), Vec3::UnitZ, Vec3::UnitX}, Vec3::UnitZ, 5, "roof", &why),
                      "roof", why);
    };
    const Vec3 ridge(0, 0, 2);
    for (const double turn : {0.1, 0.01, 0.001, 0.0001}) {
        SCOPED_TRACE(turn);
        const SolidPtr part = roof(turn);
        const double radius = 3 / std::tan(turn / 2);
        const SolidPtr after = expectOne(rounded(*part, {{ridge, radius}}));
        ASSERT_NE(after, nullptr);
        // tan(t) - t of the half turn t, by its series: the difference would lose what is left.
        const double t = turn / 2;
        const double sliver =
            radius * radius *
            (t * t * t / 3 + 2 * std::pow(t, 5) / 15 + 17 * std::pow(t, 7) / 315) * 5;
        EXPECT_NEAR(measure(*part).volume - measure(*after).volume, sliver, 1e-8);
    }
    const auto refusal = [&](double turn, double radius) {
        const BlendResult result = rounded(*roof(turn), {{ridge, radius}});
        EXPECT_EQ(result.outcome, BooleanOutcome::Refused) << turn;
        const std::size_t said = result.reason.find(": it");
        return result.reason.substr(said == std::string::npos ? 0 : said + 2);
    };
    EXPECT_EQ(refusal(1e-4, 200), "it would change less of the part than can be told");
    EXPECT_NE(refusal(1e-7, 1e6).find("already meet smoothly"), std::string::npos);
}

/// The rim of a rod, by a ball that comes to the rod's axis or to within the resolution of it: a
/// dome, or refused, and never a face with no width.
TEST(ExactFillet, OfARimToItsAxis) {
    const SolidPtr rod = upright("rod", circle({0, 0}, 5), 0, 10);
    const double all = measure(*rod).volume;
    for (const double left : {1e-3, 1e-5, 1e-6, 3e-7, 1e-7, 1e-8, 0.0}) {
        SCOPED_TRACE(left);
        const double radius = 5 - left;
        BlendResult result = rounded(*rod, {{{0, 5, 10}, radius}});
        if (left > 1e-8 && left < 1e-5) {
            EXPECT_TRUE(result.outcome == BooleanOutcome::Made || !result.reason.empty());
            if (result.outcome != BooleanOutcome::Made) continue;
        }
        const SolidPtr after = expectOne(std::move(result));
        ASSERT_NE(after, nullptr);
        const Sliver sliver = sliverOf(Blend::Fillet, radius);
        // A ball that comes that near the axis is taken to be on it.
        EXPECT_NEAR(all - measure(*after).volume, 2 * kPi * (5 * sliver.area - sliver.moment),
                    left < 1e-7 && left > 0 ? 2e-6 : 1e-9);
    }
}

TEST(ExactFillet, StopsForACancel) {
    const SolidPtr part = upright("box", rectangle({0, 0}, {20, 20}), 0, 10);
    std::atomic<bool> cancelled{true};
    {
        const hz::model::BooleanCancellation stop(&cancelled);
        const BlendResult result = rounded(*part, {{{20, 10, 10}, 2}});
        EXPECT_EQ(result.outcome, BooleanOutcome::Cancelled);
        EXPECT_EQ(result.reason, "cancelled");
        EXPECT_TRUE(result.bodies.empty());
    }
    EXPECT_EQ(rounded(*part, {{{20, 10, 10}, 2}}).outcome, BooleanOutcome::Made);
}

}  // namespace
