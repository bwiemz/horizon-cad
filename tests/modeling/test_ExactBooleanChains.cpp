// Exact Booleans of Booleans' results (stage 5, Task 8): edges on fitted curves and faces already
// cut are operands like any other, however many came before.

#include <gtest/gtest.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <map>
#include <memory>
#include <random>
#include <string>
#include <utility>
#include <vector>

#include "ExactBooleanCases.h"
#include "ExactBooleanResults.h"
#include "horizon/geometry/curves/IntersectionCurve.h"
#include "horizon/math/Vec3.h"
#include "horizon/modeling/BooleanOp.h"
#include "horizon/modeling/ExactBoolean.h"
#include "horizon/topology/ExactTolerance.h"
#include "horizon/topology/ExactValidator.h"
#include "horizon/topology/Solid.h"

namespace {

using namespace hz::boolean_cases;  // NOLINT(google-build-using-namespace)
namespace exact = hz::model::exact;
namespace geo = hz::geo;
namespace topo = hz::topo;
using hz::math::Vec3;
using hz::model::BooleanType;

constexpr BooleanType kUnion = BooleanType::Union;
constexpr BooleanType kCut = BooleanType::Subtract;
constexpr BooleanType kCommon = BooleanType::Intersect;

/// How many of @p solid's edges run on a fitted curve.
int fittedEdges(const topo::Solid& solid) {
    int count = 0;
    for (const topo::Edge& edge : solid.edges()) {
        if (dynamic_cast<const geo::IntersectionCurve*>(edge.exactCurve.get()) != nullptr) ++count;
    }
    return count;
}

/// The one body @p type makes of @p a and @p b; null, and a failure, where it makes another number.
SolidPtr one(const topo::Solid& a, const topo::Solid& b, BooleanType type) {
    BooleanResult made = exact::combine(a, b, type);
    expectSound(made, 1);
    return made.bodies.size() == 1U ? std::move(made.bodies[0]) : nullptr;
}

/// expectAddsUp, and none refused.
void expectAllAddUp(const topo::Solid& a, const topo::Solid& b, bool flush = false) {
    std::map<std::string, int> refused;
    expectAddsUp(a, b, refused, flush);
    for (const auto& [why, times] : refused) ADD_FAILURE() << times << " refused: " << why;
}

TEST(ExactBooleanChains, AHoleThroughAHolesEdge) {
    // A rod with a crossing bore, then bores through the first one's rim, whose edge is fitted:
    // it is cut where the second bore meets it.
    const SolidPtr bar = renamed(rod({0, 0, -20}, {0, 0, 20}, 5.0, {1, 0, 0}), "bar");
    const SolidPtr first = renamed(rod({-20, 0, 0}, {20, 0, 0}, 3.0, {0, 0, 1}), "one");
    std::vector<std::pair<std::string, SolidPtr>> seconds;
    seconds.emplace_back("along the first", rod({-20, 0, 3}, {20, 0, 3}, 1.5, {0, 0, 1}));
    seconds.emplace_back("askew", rod({-20, 1, -4}, {20, 2, 9}, 1.5, {0, 0, 1}));
    seconds.emplace_back("square to both", rod({3.8, -20, 2.4}, {3.8, 20, 2.4}, 1.0, {0, 0, 1}));
    seconds.emplace_back("down the rod", rod({4.0, 1, -30}, {4.0, 1, 30}, 1.4, {1, 0, 0}));
    const SolidPtr bored = one(*bar, *first, kCut);
    ASSERT_NE(bored, nullptr);
    EXPECT_GE(fittedEdges(*bored), 2);
    for (auto& [name, tool] : seconds) {
        SCOPED_TRACE(name);
        const SolidPtr second = renamed(std::move(tool), "two");
        expectAllAddUp(*bored, *second);
        // The other way about it is the same part. (An edge cut twice is a piece of a piece, so the
        // names of its edges tell of the order.)
        const SolidPtr after = one(*bored, *second, kCut);
        const SolidPtr before = one(*bar, *second, kCut);
        ASSERT_NE(before, nullptr);
        const SolidPtr swapped = one(*before, *first, kCut);
        ASSERT_NE(after, nullptr);
        ASSERT_NE(swapped, nullptr);
        EXPECT_EQ(namesOf(*after).faces, namesOf(*swapped).faces);
        EXPECT_EQ(after->edgeCount(), swapped->edgeCount());
        const double volume = measure(*after).volume;
        EXPECT_NEAR(measure(*swapped).volume, volume, kFitted * volume);
    }
}

TEST(ExactBooleanChains, ABallWithOnlyAHoleInIt) {
    // A ball cut off the pole has no outer edge but its seam. Cut again beside that hole, across
    // its rim and round it, the rest of the ball is all that is past them, whichever side of the
    // ball is the part's.
    const SolidPtr whole = renamed(exact::makeSphere(geo::Frame{}, 10.0), "ball");
    const SolidPtr around = renamed(block({-15, -15, -15}, {15, 15, 15}), "box");
    const SolidPtr flat = renamed(block({6, -12, -12}, {20, 12, 12}), "flat");
    std::vector<std::pair<std::string, SolidPtr>> tools;
    tools.emplace_back("beside it", block({-20, -12, -12}, {-7, 12, 12}));
    tools.emplace_back("across its rim", rod({7, 7.5, -20}, {7, 7.5, 20}, 2.5, {0, 0, 1}));
    tools.emplace_back("round it", block({5, -13, -13}, {21, 13, 13}));
    tools.emplace_back("within it", rod({-20, 1, 2}, {20, 1, 2}, 3.0, {0, 0, 1}));
    const SolidPtr cut = one(*whole, *flat, kCut);
    const SolidPtr hollow = one(*around, *cut, kCut);
    ASSERT_NE(cut, nullptr);
    ASSERT_NE(hollow, nullptr);
    for (auto& [name, tool] : tools) {
        SCOPED_TRACE(name);
        const SolidPtr next = renamed(std::move(tool), "next");
        expectAllAddUp(*cut, *next);
        expectAllAddUp(*hollow, *next);
    }
}

TEST(ExactBooleanChains, OrderDoesNotMatter) {
    // Five holes that stand clear of one another, cut in each of their 120 orders.
    const SolidPtr plate = renamed(block({0, 0, 0}, {60, 40, 10}), "plate");
    std::array<SolidPtr, 5> tools;
    tools[0] = pin({10, 10, -5}, 4.0, 20.0);
    tools[1] = rod({30, -5, 5}, {30, 45, 5}, 2.0, {0, 0, 1});
    tools[2] = block({45, 5, -1}, {55, 15, 11});
    tools[3] = exact::makeSphere(frameAt({12, 30, 10}), 5.0);
    tools[4] = exact::makeCone(frameAt({48, 30, 0}), 5.0, 0.0, 12.0);
    for (std::size_t k = 0; k < tools.size(); ++k) {
        tools[k] = renamed(std::move(tools[k]), "tool" + std::to_string(k));
    }
    std::array<std::size_t, 5> order = {0, 1, 2, 3, 4};
    Names names;
    double volume = 0.0;
    do {
        SCOPED_TRACE(std::to_string(order[0]) + std::to_string(order[1]) +
                     std::to_string(order[2]) + std::to_string(order[3]) +
                     std::to_string(order[4]));
        SolidPtr part;
        for (const std::size_t k : order) {
            part = one(part != nullptr ? *part : *plate, *tools[k], kCut);
            ASSERT_NE(part, nullptr);
        }
        const Names found = namesOf(*part);
        const double left = measure(*part).volume;
        if (volume == 0.0) {
            names = found;
            volume = left;
        }
        EXPECT_EQ(found.faces, names.faces);
        EXPECT_EQ(found.edges, names.edges);
        EXPECT_NEAR(left, volume, 1e-12 * volume);
    } while (std::next_permutation(order.begin(), order.end()));
}

TEST(ExactBooleanChains, CutAndPutBack) {
    // What was cut from a rod, put back: the rod again, its side in one piece with one seam.
    const SolidPtr bar = renamed(rod({0, 0, -20}, {0, 0, 20}, 5.0, {1, 0, 0}), "bar");
    const double whole = kPi * 25.0 * 40.0;
    std::vector<std::pair<std::string, SolidPtr>> tools;
    tools.emplace_back("a bore across", rod({-20, 0, 0}, {20, 0, 0}, 3.0, {0, 0, 1}));
    tools.emplace_back("a bore askew", rod({-20, 1, -4}, {20, 2, 9}, 2.0, {0, 0, 1}));
    tools.emplace_back("a slot", block({-9, -2, 3}, {9, 9, 8}));
    tools.emplace_back("a ball", exact::makeSphere(frameAt({4, 2, 1}), 3.0));
    for (auto& [name, tool] : tools) {
        SCOPED_TRACE(name);
        const SolidPtr cutter = renamed(std::move(tool), "cut");
        const SolidPtr left = one(*bar, *cutter, kCut);
        const SolidPtr taken = one(*bar, *cutter, kCommon);
        ASSERT_NE(left, nullptr);
        ASSERT_NE(taken, nullptr);
        const SolidPtr back = one(*left, *renamed(one(*taken, *cutter, kCommon), "back"), kUnion);
        ASSERT_NE(back, nullptr);
        EXPECT_EQ(back->faceCount(), 3U);
        EXPECT_NEAR(measure(*back).volume, whole, kFitted * whole);
    }
}

TEST(ExactBooleanChains, ThirtyInARow) {
    // Boxes, pins and balls joined and cut in turn, each on what the ones before left.
    std::map<std::string, int> refused;
    for (unsigned seed = 0; seed < 4; ++seed) {
        std::mt19937 rng(seed);
        SolidPtr part = renamed(block({-10, -10, -10}, {10, 10, 10}), "base");
        for (int step = 0; step < 30; ++step) {
            SCOPED_TRACE("seed " + std::to_string(seed) + ", step " + std::to_string(step));
            const unsigned kinds[] = {0, 1, 4};
            const SolidPtr tool = renamed(randomPrimitive(rng, kinds[step % 3], 6.0, 11.0),
                                          "s" + std::to_string(step));
            std::map<std::string, int> why;
            expectAddsUp(*part, *tool, why);
            for (const auto& [reason, times] : why) {
                ADD_FAILURE() << times << " refused: " << reason;
            }
            BooleanResult next = exact::combine(*part, *tool, step % 2 == 0 ? kCut : kUnion);
            if (next.outcome != BooleanOutcome::Made) continue;
            part =
                next.bodies.size() == 1U ? std::move(next.bodies[0]) : exact::gather(next.bodies);
        }
        double worst = 0.0;
        for (const topo::Edge& edge : part->edges()) worst = std::max(worst, edge.tolerance);
        for (const topo::Vertex& v : part->vertices()) worst = std::max(worst, v.tolerance);
        // A tenth of the most a tolerance may grow to.
        EXPECT_LT(worst, 0.1 * topo::ToleranceGrowth(topo::exactExtent(*part)).limit)
            << "seed " << seed;
    }
}

}  // namespace
