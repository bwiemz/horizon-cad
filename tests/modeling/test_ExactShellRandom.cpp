// Exact shells of random parts, some with a random blend first, against how far each place is from
// the part's own faces (ExactShellOracle.h). What is not made has a reason.

#include <gtest/gtest.h>

#include <memory>
#include <optional>
#include <random>
#include <string>
#include <utility>

#include "../TimeLimits.h"
#include "ExactBlendCases.h"
#include "ExactBlendOracle.h"
#include "ExactShellOracle.h"
#include "horizon/modeling/ExactCheck.h"
#include "horizon/modeling/ExactReface.h"
#include "horizon/modeling/Naming.h"
#include "horizon/topology/ExactTolerance.h"

using namespace hz::blend_cases;
using hz::model::exact::BooleanOutcome;
using hz::model::exact::RefaceResult;
namespace topo = hz::topo;

namespace {

#ifdef NDEBUG
constexpr bool kOptimised = HZ_TIME_LIMITS != 0;  // which are off under a sanitizer
#else
constexpr bool kOptimised = false;
#endif

/// @p part with a random edge of it blended, as large as fits; @p part itself where none does.
SolidPtr blended(SolidPtr part, unsigned seed) {
    std::optional<Asked> asked = randomBlend(*part, seed);
    if (!asked) return part;
    asked->onRight = asked->onLeft;
    auto result = asked->of(*part);
    if (const double most = fittingOf(result.reason); most > 0.0) {
        *asked = scaled(*asked, 0.99 * most / asked->onLeft);
        result = asked->of(*part);
    }
    if (result.outcome != BooleanOutcome::Made || result.bodies.size() != 1) return part;
    return std::move(result.bodies[0]);
}

/// The part a seed stands for, half of them blended; null where it stands for none.
SolidPtr partOf(unsigned seed, bool onGrid) {
    SolidPtr part = randomPart(seed, onGrid);
    if (part == nullptr || seed / 2 % 2 == 0) return part;
    return blended(std::move(part), seed * 7919U);
}

/// Whether the @p k th shell of @p part, @p seed 's, is made. Expects it to be right if so, and to
/// have a reason if not.
bool isMadeRight(const topo::Solid& part, unsigned seed, unsigned k) {
    SCOPED_TRACE("part " + std::to_string(seed) + ", shell " + std::to_string(k));
    const AskedShell shell = randomShell(part, seed * 31U + k);
    const RefaceResult result = shell.of(part);
    if (result.outcome != BooleanOutcome::Made) {
        EXPECT_EQ(result.outcome, BooleanOutcome::Refused);
        EXPECT_FALSE(result.reason.empty());
        return false;
    }
    std::mt19937 rng(seed * 7U + k);
    EXPECT_EQ(Walls(part, shell).wrongWith(result, rng, 200), "");
    for (const auto& body : result.bodies) {
        EXPECT_TRUE(body->isValid()) << body->validationReport();
        for (const auto& issue : hz::model::checkExact(*body, topo::exactTolerance(*body))) {
            ADD_FAILURE() << issue.detail;
        }
    }
    return true;
}

}  // namespace

class RandomExactShell : public ::testing::TestWithParam<bool> {};

TEST_P(RandomExactShell, IsAsThickAsAskedEverywhere) {
    constexpr unsigned kParts = kOptimised ? 32 : 8;
    constexpr unsigned kEach = 2;
    int made = 0;
    int asked = 0;
    for (unsigned seed = 0; seed < kParts; ++seed) {
        const SolidPtr part = partOf(seed, GetParam());
        if (part == nullptr) continue;
        for (unsigned k = 0; k < kEach; ++k) {
            ++asked;
            if (isMadeRight(*part, seed, k)) ++made;
        }
    }
    // A wall up to a quarter of the part is often too thick for it.
    if (kOptimised) {
        EXPECT_GE(3 * made, asked) << made << " of " << asked;
    }
    RecordProperty("made", made);
}

INSTANTIATE_TEST_SUITE_P(Parts, RandomExactShell, ::testing::Bool(), [](const auto& info) {
    return std::string(info.param ? "OnGrid" : "AnyWay");
});

// Shells a face's inner side was left out of with some of its room still there, and so solid there,
// or hollow right through a wall: the cone's a boss stood on, a ball's no more than half in the
// part. Each is made right, or refused. The last is of a corner that comes apart where the edge it
// comes apart in is of no length.
TEST(ExactShellRoom, IsNotLostWithTheFaceItIsBy) {
    struct Found {
        unsigned seed;
        unsigned shell;
        bool onGrid;
    };
    for (const Found& found : {Found{449, 1, false}, Found{1314, 0, false}, Found{1190, 2, true},
                               Found{728, 0, true}, Found{1961, 2, true}}) {
        const SolidPtr part = partOf(found.seed, found.onGrid);
        ASSERT_NE(part, nullptr);
        isMadeRight(*part, found.seed, found.shell);
    }
}
