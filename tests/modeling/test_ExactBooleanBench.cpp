// How long the exact Boolean takes (exact kernel, stage 5). Disabled, so ctest passes over them: a
// time is only worth reading in a Release build on an idle machine. Run them with
//
//   hz_modeling_tests --gtest_also_run_disabled_tests --gtest_filter='ExactBooleanBench*'
//
// Each prints the median beside the plan's budget and fails past it. The numbers are in
// docs/superpowers/plans/2026-12-22-exact-kernel-stage5-booleans.md.

#include <gtest/gtest.h>

#include <algorithm>
#include <array>
#include <chrono>
#include <cstddef>
#include <cstdio>
#include <functional>
#include <random>
#include <string>
#include <utility>
#include <vector>

#include "ExactBooleanCases.h"
#include "ExactBooleanResults.h"
#include "ExactShapes.h"
#include "horizon/math/Vec3.h"
#include "horizon/modeling/BooleanOp.h"
#include "horizon/modeling/ExactBoolean.h"
#include "horizon/topology/Solid.h"

using namespace hz::boolean_cases;
using hz::math::Vec3;
using hz::model::BooleanType;
namespace exact = hz::model::exact;

namespace {

constexpr std::array<BooleanType, 3> kAll = {BooleanType::Union, BooleanType::Subtract,
                                             BooleanType::Intersect};

/// How long @p work takes, in milliseconds: the median of @p runs.
double milliseconds(const std::function<void()>& work, int runs = 9) {
    std::vector<double> took;
    for (int i = 0; i < runs; ++i) {
        const auto start = std::chrono::steady_clock::now();
        work();
        const std::chrono::duration<double, std::milli> one =
            std::chrono::steady_clock::now() - start;
        took.push_back(one.count());
    }
    std::sort(took.begin(), took.end());
    return took[took.size() / 2];
}

void expectWithin(const std::string& name, double took, double budget) {
    std::printf("%-52s %8.2f ms   budget %4.0f\n", name.c_str(), took, budget);
    EXPECT_LE(took, budget) << name;
}

/// @p across by as many pins, 4 apart, as one tool: each from @p foot, @p high.
SolidPtr pinsAcross(int across, double radius, double foot, double high) {
    std::vector<SolidPtr> pins;
    for (int i = 0; i < across; ++i) {
        for (int j = 0; j < across; ++j) {
            pins.push_back(renamed(pin(Vec3(4 * i + 2, 4 * j + 2, foot), radius, high),
                                   "p" + std::to_string(i * across + j)));
        }
    }
    return exact::gather(pins);
}

const std::array<const char*, 7> kNames = {"box",    "cylinder", "cone",  "frustum",
                                           "sphere", "ring",     "sector"};
constexpr unsigned kRing = 5;

/// The median of a pair of these kinds' Booleans over a few places and all three operations.
double pairOf(unsigned one, unsigned two) {
    std::vector<double> took;
    for (unsigned seed = 0; seed < 5; ++seed) {
        std::mt19937 rng(100 * (7 * one + two) + seed);
        const SolidPtr a = renamed(randomShape(rng, one, 10.0, 2.0).made(), "a");
        const SolidPtr b = renamed(randomShape(rng, two, 10.0, 2.0).made(), "b");
        for (const BooleanType type : kAll) {
            took.push_back(milliseconds([&] { (void)exact::combine(*a, *b, type); }, 3));
        }
    }
    std::sort(took.begin(), took.end());
    return took[took.size() / 2];
}

}  // namespace

TEST(ExactBooleanBench, DISABLED_APlateLessAPin) {
    const SolidPtr plate = renamed(block({0, 0, 0}, {40, 40, 2}), "plate");
    const SolidPtr tool = renamed(pin(Vec3(20, 20, -1), 5.0, 4.0), "pin");
    ASSERT_EQ(exact::combine(*plate, *tool, BooleanType::Subtract).outcome, BooleanOutcome::Made);
    expectWithin(
        "a plate less a pin",
        milliseconds([&] { (void)exact::combine(*plate, *tool, BooleanType::Subtract); }, 101), 2);
}

TEST(ExactBooleanBench, DISABLED_AnyTwoPrimitives) {
    for (unsigned one = 0; one < 7; ++one) {
        for (unsigned two = one; two < 7; ++two) {
            const bool ring = one == kRing || two == kRing;
            expectWithin(std::string("a ") + kNames.at(one) + " and a " + kNames.at(two),
                         pairOf(one, two), ring ? 12 : 7);
        }
    }
}

TEST(ExactBooleanBench, DISABLED_AnySizeTakesAsLong) {
    // An edge's course is an angle one way and a length the other: at 1e5 one was once lost in the
    // other, and a Boolean took sixty times as long.
    for (const double size : {1e-3, 1.0, 1e5}) {
        std::vector<ShapePair> pairs;
        for (unsigned seed = 0; seed < 100; ++seed) {
            std::mt19937 rng(seed);
            pairs.push_back(randomPair(rng, size));
        }
        const double took = milliseconds(
            [&] {
                for (const ShapePair& pair : pairs) {
                    (void)exact::combine(*pair.a.made(), *pair.b.made(), BooleanType::Union);
                }
            },
            1);
        char name[64];
        std::snprintf(name, sizeof name, "one pair of a hundred, %g in size", size);
        expectWithin(name, took / 100.0, 7);
    }
}

TEST(ExactBooleanBench, DISABLED_AHoleInAPartOf500Faces) {
    // A plate with 256 round bosses, and a hole between them.
    const SolidPtr plate = renamed(block({0, 0, 0}, {64, 64, 2}), "plate");
    const SolidPtr bosses = pinsAcross(16, 1.0, 1.0, 3.0);
    const BooleanResult part = exact::combine(*plate, *bosses, BooleanType::Union);
    ASSERT_EQ(part.outcome, BooleanOutcome::Made) << part.reason;
    ASSERT_GE(part.bodies[0]->faces().size(), 500U);
    const SolidPtr tool = renamed(pin(Vec3(32, 32, -1), 0.8, 4.0), "drill");
    const auto drill = [&] {
        return exact::combine(*part.bodies[0], *tool, BooleanType::Subtract);
    };
    ASSERT_EQ(drill().outcome, BooleanOutcome::Made);
    expectWithin("a hole through a plate in a part of 500 faces",
                 milliseconds([&] { (void)drill(); }), 30);
}

TEST(ExactBooleanBench, DISABLED_APlateLessAHundredPins) {
    const SolidPtr plate = renamed(block({0, 0, 0}, {40, 40, 2}), "plate");
    const SolidPtr pins = pinsAcross(10, 1.0, -1.0, 4.0);
    ASSERT_EQ(exact::combine(*plate, *pins, BooleanType::Subtract).outcome, BooleanOutcome::Made);
    expectWithin("a plate less 100 pins as one tool",
                 milliseconds([&] { (void)exact::combine(*plate, *pins, BooleanType::Subtract); }),
                 60);
}
