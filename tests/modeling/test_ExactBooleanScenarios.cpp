// What test_BooleanOp, test_BooleanRobustness and test_AdversarialModels ask of the faceted
// Boolean, asked of the exact one (exact kernel, stage 5): parts as people model them, each step
// against its closed form, and with the faces a person would count.

#include <gtest/gtest.h>

#include <cmath>
#include <cstddef>
#include <map>
#include <memory>
#include <string>
#include <utility>
#include <vector>

#if defined(__unix__) || defined(__APPLE__)
#include <pthread.h>
#endif

#include "../TimeLimits.h"
#include "ExactBooleanCases.h"
#include "ExactBooleanResults.h"
#include "ExactShapes.h"
#include "horizon/geometry/Frame.h"
#include "horizon/math/Vec2.h"
#include "horizon/math/Vec3.h"
#include "horizon/modeling/BooleanOp.h"
#include "horizon/modeling/ExactBoolean.h"
#include "horizon/topology/HalfEdge.h"
#include "horizon/topology/Solid.h"

using namespace hz::boolean_cases;
using hz::geo::Frame;
using hz::math::Vec2;
using hz::math::Vec3;
using hz::model::BooleanType;
namespace exact = hz::model::exact;

namespace {

constexpr auto kJoin = BooleanType::Union;
constexpr auto kCut = BooleanType::Subtract;
constexpr auto kCommon = BooleanType::Intersect;

/// What a result comes to. No bodies: nothing is left.
struct Want {
    std::size_t bodies = 0;
    double volume = 0.0;
    double area = 0.0;
    std::size_t faces = 0;
};

void expectIs(const BooleanResult& result, const Want& want) {
    if (want.bodies == 0) {
        EXPECT_EQ(result.outcome, BooleanOutcome::Empty) << result.reason;
        return;
    }
    expectBodies(result, want.bodies, want.volume, want.area);
    std::size_t faces = 0;
    for (const auto& body : result.bodies) faces += body->faceCount();
    EXPECT_EQ(faces, want.faces);
}

/// @p body, one part, after @p type with @p tool: expected to come to one part of @p want's
/// numbers.
SolidPtr step(const SolidPtr& body, const SolidPtr& tool, BooleanType type, const Want& want) {
    BooleanResult result = exact::combine(*body, *tool, type);
    expectIs(result, want);
    return result.bodies.size() == 1 ? std::move(result.bodies[0]) : nullptr;
}

/// @p solids, named "<name>1" and on, as one tool.
SolidPtr oneTool(std::vector<SolidPtr> solids, const std::string& name) {
    int number = 0;
    for (SolidPtr& solid : solids)
        solid = renamed(std::move(solid), name + std::to_string(++number));
    return exact::gather(solids);
}

}  // namespace

TEST(ExactBooleanScenarios, TwoBoxesHoweverTheyLie) {
    const struct {
        const char* what;
        Vec3 lo, hi;
        Want join, cut, common;
    } cases[] = {
        {"corner in corner",
         {7, 7, 7},
         {17, 17, 17},
         {1, 1973, 1146, 12},
         {1, 973, 600, 9},
         {1, 27, 54, 6}},
        {"a bar right through",
         {3, 3, -5},
         {7, 7, 15},
         {1, 1160, 760, 16},
         {1, 840, 728, 10},
         {1, 160, 192, 6}},
        {"inside", {3, 3, 3}, {7, 7, 7}, {1, 1000, 600, 6}, {1, 936, 696, 12}, {1, 64, 96, 6}},
        {"far apart", {100, 0, 0}, {110, 10, 10}, {2, 2000, 1200, 12}, {1, 1000, 600, 6}, {}},
        {"face to face", {10, 0, 0}, {20, 10, 10}, {1, 2000, 1000, 6}, {1, 1000, 600, 6}, {}},
        {"on part of a face", {10, 2, 5}, {16, 6, 8}, {1, 1072, 684, 11}, {1, 1000, 600, 6}, {}},
        {"let into a face",
         {7, 2, 5},
         {13, 6, 8},
         {1, 1036, 642, 11},
         {1, 964, 642, 11},
         {1, 36, 66, 6}},
        {"flush above and below",
         {3, 3, 0},
         {7, 7, 10},
         {1, 1000, 600, 6},
         {1, 840, 728, 10},
         {1, 160, 192, 6}},
        {"an L, flush on three sides",
         {8, 0, 0},
         {18, 10, 5},
         {1, 1400, 840, 8},
         {1, 900, 580, 8},
         {1, 100, 160, 6}},
        {"along an edge", {10, 10, 0}, {20, 20, 10}, {2, 2000, 1200, 12}, {1, 1000, 600, 6}, {}},
        {"at a corner", {10, 10, 10}, {20, 20, 20}, {2, 2000, 1200, 12}, {1, 1000, 600, 6}, {}},
        {"in one place", {0, 0, 0}, {10, 10, 10}, {1, 1000, 600, 6}, {}, {1, 1000, 600, 6}},
    };
    const SolidPtr a = renamed(block({0, 0, 0}, {10, 10, 10}), "a");
    for (const auto& c : cases) {
        SCOPED_TRACE(c.what);
        const SolidPtr b = renamed(block(c.lo, c.hi), "b");
        expectIs(exact::combine(*a, *b, kJoin), c.join);
        expectIs(exact::combine(*b, *a, kJoin), c.join);
        expectIs(exact::combine(*a, *b, kCut), c.cut);
        expectIs(exact::combine(*a, *b, kCommon), c.common);
    }
}

TEST(ExactBooleanScenarios, APlateWithARowOfSquareHoles) {
    const SolidPtr plate = renamed(block({0, 0, 0}, {100, 60, 10}), "plate");
    std::vector<SolidPtr> drills;
    for (int i = 0; i < 5; ++i) {
        const double x = 10.0 + 18.0 * i;
        drills.push_back(block({x, 27, -10}, {x + 6, 33, 20}));
    }
    const auto holed = exact::combine(*plate, *oneTool(std::move(drills), "drill"), kCut);
    expectIs(holed, {1, 60000 - 1800, 15200 - 360 + 1200, 26});
    EXPECT_EQ(genusOf(holed), 5);
}

TEST(ExactBooleanScenarios, APlateWithManyRoundHoles) {
    const SolidPtr plate = renamed(block({0, 0, 0}, {10, 10, 1}), "plate");
    std::vector<SolidPtr> pins;
    for (int i = 1; i <= 9; ++i) {
        for (int j = 1; j <= 9; ++j) pins.push_back(pin(Vec3(j, i, -1), 0.25, 3));
    }
    const auto drilled = exact::combine(*plate, *oneTool(std::move(pins), "pin"), kCut);
    expectIs(drilled, {1, 100 - 81 * kPi / 16, 240 + 81 * kPi * (0.5 - 0.125), 87});
    EXPECT_EQ(genusOf(drilled), 81);
    // Its top is one face with 81 holes in it, and its bottom.
    int whole = 0;
    for (const auto& face : drilled.bodies.at(0)->faces()) {
        if (face.innerLoops.size() == 81) ++whole;
    }
    EXPECT_EQ(whole, 2);
}

TEST(ExactBooleanScenarios, PocketsInPocketsWithABoss) {
    SolidPtr part = renamed(block({0, 0, 0}, {50, 50, 50}), "block");
    double volume = 125000;
    double area = 15000;
    volume -= 30 * 30 * 20;
    area += 4 * 30 * 20;
    part = step(part, renamed(block({10, 10, 30}, {40, 40, 60}), "pocket"), kCut,
                {1, volume, area, 11});
    ASSERT_NE(part, nullptr);
    volume -= 25 * kPi * 15;
    area += 10 * kPi * 15;
    part = step(part, renamed(pin({25, 25, 15}, 5, 30), "bore"), kCut, {1, volume, area, 13});
    ASSERT_NE(part, nullptr);
    // The boss stands on the bore's floor, and stops below its rim.
    volume += 4 * kPi * 10;
    area += 4 * kPi * 10;
    part = step(part, renamed(pin({25, 25, 15}, 2, 10), "boss"), kJoin, {1, volume, area, 15});
    ASSERT_NE(part, nullptr);
    volume -= kPi * 25;
    area += 2 * kPi * 25 - 2 * kPi;
    part = step(part, renamed(pin({25, 25, -5}, 1, 60), "drill"), kCut, {1, volume, area, 16});
    ASSERT_NE(part, nullptr);
    EXPECT_EQ(part->genus(), 1);
}

TEST(ExactBooleanScenarios, AChamferedBlockDrilled) {
    // Two opposite top edges cut off by wedges, 2 by 2.
    Frame along;  // the wedges' outline in y and z, swept along x
    along.origin = {-1, 0, 0};
    along.x = {0, 1, 0};
    along.y = {0, 0, 1};
    along.z = {1, 0, 0};
    std::vector<SolidPtr> wedges;
    wedges.push_back(
        Shape{Shape::Kind::Prism, along, 1, 1, 22, {{-1, 17}, {3, 21}, {-1, 21}}}.made());
    wedges.push_back(
        Shape{Shape::Kind::Prism, along, 1, 1, 22, {{17, 21}, {21, 17}, {21, 21}}}.made());
    double volume = 8000 - 80;
    double area = 2400 - 2 * (80 + 4) + 80 * std::sqrt(2.0);
    SolidPtr part = step(renamed(block({0, 0, 0}, {20, 20, 20}), "block"),
                         oneTool(std::move(wedges), "wedge"), kCut, {1, volume, area, 8});
    ASSERT_NE(part, nullptr);
    volume -= 20 * kPi;
    area += 40 * kPi - 2 * kPi;
    part = step(part, renamed(pin({10, 10, -10}, 1, 40), "drill"), kCut, {1, volume, area, 9});
    ASSERT_NE(part, nullptr);
    // And down through a chamfer, which leaves an ellipse in it.
    volume -= 0.25 * kPi * 19;
    area += kPi * 19 - 0.25 * kPi * (1 + std::sqrt(2.0));
    step(part, renamed(pin({10, 1, -10}, 0.5, 40), "slant"), kCut, {1, volume, area, 10});
}

TEST(ExactBooleanScenarios, AnLBracketDrilledBothWays) {
    SolidPtr part =
        named(prism({{0, 0}, {40, 0}, {40, 15}, {15, 15}, {15, 40}, {0, 40}}, 0, 12, "bracket"));
    ASSERT_NE(part, nullptr);
    double volume = 975 * 12 - 300;
    double area = 2 * 975 + 160 * 12 - 50 + 240;
    part =
        step(part, renamed(block({25, 5, -10}, {30, 10, 30}), "slot"), kCut, {1, volume, area, 12});
    ASSERT_NE(part, nullptr);
    // Across the thin arm alone, though the drill runs on over the other.
    volume -= 9 * kPi * 15;
    area += 6 * kPi * 15 - 18 * kPi;
    step(part, renamed(rod({-5, 30, 6}, {45, 30, 6}, 3, {0, 0, 1}), "drill"), kCut,
         {1, volume, area, 13});
}

TEST(ExactBooleanScenarios, AGrooveLeavesTheFacesItShould) {
    // Two tops, the bottom, four sides, two of them notched, the groove's floor and its walls.
    step(renamed(block({0, 0, 0}, {10, 10, 5}), "block"),
         renamed(block({4, -1, 3}, {6, 11, 8}), "groove"), kCut, {1, 460, 432, 10});
}

TEST(ExactBooleanScenarios, WhatIsInABoxesCavityIsClearOfIt) {
    const SolidPtr box = step(renamed(block({0, 0, 0}, {20, 20, 20}), "box"),
                              renamed(block({2, 2, 2}, {18, 18, 30}), "cavity"), kCut,
                              {1, 8000 - 16 * 16 * 18, 2400 + 4 * 16 * 18, 11});
    ASSERT_NE(box, nullptr);
    const Measure own = measure(*box);
    const SolidPtr inside = renamed(block({8, 8, 8}, {12, 12, 12}), "part");
    expectIs(exact::combine(*box, *inside, kCommon), {});
    expectIs(exact::combine(*box, *inside, kJoin), {2, own.volume + 64, own.area + 96, 17});
    const SolidPtr intoAWall = renamed(block({0, 8, 8}, {4, 12, 12}), "part");
    expectIs(exact::combine(*box, *intoAWall, kCommon), {1, 32, 2 * (8 + 8 + 16), 6});
    // At rest on the floor, a ball touches it at a point: they share nothing.
    const SolidPtr ball = renamed(exact::makeSphere(frameAt({10, 10, 5}), 3), "ball");
    expectIs(exact::combine(*box, *ball, kCommon), {});
    expectIs(exact::combine(*box, *ball, kJoin),
             {2, own.volume + 36 * kPi, own.area + 36 * kPi, 12});
}

TEST(ExactBooleanScenarios, BoxesInARowCornerToCorner) {
    const SolidPtr first = renamed(block({0, 0, 0}, {10, 10, 10}), "first");
    const SolidPtr second = renamed(block({10, 10, 0}, {20, 20, 10}), "second");
    const auto two = exact::combine(*first, *second, kJoin);
    expectIs(two, {2, 2000, 1200, 12});
    // What is two bodies is joined as it is, the next beside one of them.
    const SolidPtr third = renamed(block({20, 20, 0}, {30, 30, 10}), "third");
    expectIs(exact::combine(*exact::gather(two.bodies), *third, kJoin), {3, 3000, 1800, 18});
}

TEST(ExactBooleanScenarios, WhatIsNotReachedIsLeftAsItIs) {
    const SolidPtr washer =
        named(Shape{Shape::Kind::Turned, {}, 1, 1, 1, {{5, 0}, {10, 0}, {10, 2}, {5, 2}}}.made());
    ASSERT_NE(washer, nullptr);
    const SolidPtr far = renamed(block({50, 0, 0}, {52, 2, 2}), "far");
    expectIs(exact::combine(*washer, *far, kJoin), {2, 150 * kPi + 8, 210 * kPi + 24, 10});
    const auto cut = exact::combine(*washer, *far, kCut);
    expectIs(cut, {1, 150 * kPi, 210 * kPi, 4});
    EXPECT_EQ(sorted(namesOf(cut).faces), sorted(namesOf(*washer).faces));
    EXPECT_EQ(sorted(namesOf(cut).edges), sorted(namesOf(*washer).edges));
    // In the washer's own hole, in its bounds but clear of it; and in the notch of an L.
    const SolidPtr within = renamed(pin({0, 0, 0}, 3, 2), "within");
    expectIs(exact::combine(*washer, *within, kJoin), {2, 168 * kPi, 240 * kPi, 7});
    expectIs(exact::combine(*washer, *within, kCommon), {});
    const SolidPtr bracket =
        named(prism({{0, 0}, {10, 0}, {10, 3}, {3, 3}, {3, 10}, {0, 10}}, 0, 3, "bracket"));
    const SolidPtr notch = renamed(block({6, 6, 0.5}, {8, 8, 2.5}), "notch");
    expectIs(exact::combine(*bracket, *notch, kCommon), {});
    expectIs(exact::combine(*bracket, *notch, kJoin), {2, 153 + 8, 102 + 120 + 24, 14});
}

TEST(ExactBooleanScenarios, ARowOfCylindersEachInTheNext) {
    // Six of radius 5, 6 apart: each meets its neighbours alone.
    const double angle = std::acos(0.6);
    const double lens = 50 * angle - 24;
    SolidPtr part = renamed(pin({0, 0, 0}, 5, 10), "pin0");
    for (int i = 1; i < 6; ++i) {
        SCOPED_TRACE(i);
        const double flat = 25 * kPi * (i + 1) - lens * i;
        const double round = 10 * kPi * (i + 1) - 20 * angle * i;
        // Its top, its bottom, the two ends, and two sides of each between.
        part = step(part, renamed(pin({6.0 * i, 0, 0}, 5, 10), "pin" + std::to_string(i)), kJoin,
                    {1, 10 * flat, 2 * flat + 10 * round, static_cast<std::size_t>(2 + 2 * i)});
        ASSERT_NE(part, nullptr);
    }
}

TEST(ExactBooleanScenarios, CylindersClimbingInARow) {
    // Three deep in places, and each a step up from the one before.
    SolidPtr part = renamed(pin({0, 0, 0}, 5, 10), "pin0");
    for (int i = 1; i < 6; ++i) {
        SCOPED_TRACE(i);
        const SolidPtr next =
            renamed(pin({3.0 * i, 1.0 * i, 0.5 * i}, 5, 10), "pin" + std::to_string(i));
        std::map<std::string, int> refused;
        EXPECT_EQ(expectAddsUp(*part, *next, refused), 3);
        for (const auto& [why, times] : refused) ADD_FAILURE() << why;
        BooleanResult joined = exact::combine(*part, *next, kJoin);
        ASSERT_EQ(joined.bodies.size(), 1U);
        part = std::move(joined.bodies[0]);
    }
}

TEST(ExactBooleanScenarios, JoinedThenDrilledThenSliced) {
    SolidPtr part = step(renamed(block({0, 0, 0}, {10, 10, 10}), "a"),
                         renamed(block({8, 0, 0}, {18, 10, 5}), "b"), kJoin, {1, 1400, 840, 8});
    ASSERT_NE(part, nullptr);
    part = step(part, renamed(block({4, 4, -10}, {6, 6, 20}), "drill"), kCut,
                {1, 1360, 840 - 8 + 80, 12});
    ASSERT_NE(part, nullptr);
    step(part, renamed(block({-10, -10, 0}, {40, 40, 2.5}), "slab"), kCommon, {1, 440, 512, 10});
}

TEST(ExactBooleanScenarios, ASmallStackIsEnough) {
#if defined(__unix__) || defined(__APPLE__)
    // A part is rebuilt on a thread of its own, whose stack macOS makes 512 KB of.
    const auto work = [](void*) -> void* {
        const SolidPtr ring = renamed(exact::makeTorus(frameAt({0, 0, 0}), 5, 2), "ring");
        const SolidPtr ball = renamed(exact::makeSphere(frameAt({5, 0.3, 0.2}), 2.5), "ball");
        SolidPtr plate = renamed(block({-9, -9, -1}, {9, 9, 1}), "plate");
        std::map<std::string, int> refused;
        EXPECT_EQ(expectAddsUp(*ring, *ball, refused), 3);
        EXPECT_EQ(expectAddsUp(*plate, *ring, refused), 3);
        std::vector<SolidPtr> pins;
        for (int i = 0; i < 10; ++i) {
            for (int j = 0; j < 10; ++j) pins.push_back(pin({j - 4.5, i - 4.5, -3}, 0.3, 6));
        }
        const auto drilled = exact::combine(*plate, *oneTool(std::move(pins), "pin"), kCut);
        expectSound(drilled, 1);
        for (const auto& [why, times] : refused) ADD_FAILURE() << why;
        return nullptr;
    };
#if HZ_TIME_LIMITS && defined(NDEBUG)
    const std::size_t bytes = std::size_t{256} << 10;
#else
    const std::size_t bytes = std::size_t{4}
                              << 20;  // a sanitizer's frames are several times larger
#endif
    pthread_attr_t attributes;
    ASSERT_EQ(pthread_attr_init(&attributes), 0);
    ASSERT_EQ(pthread_attr_setstacksize(&attributes, bytes), 0);
    pthread_t thread;
    ASSERT_EQ(pthread_create(&thread, &attributes, work, nullptr), 0);
    pthread_join(thread, nullptr);
    pthread_attr_destroy(&attributes);
#else
    GTEST_SKIP() << "a thread's stack size is set here with POSIX threads";
#endif
}
