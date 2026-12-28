// Exact drafts of random parts, some with random blends first, against where each place of a face
// is to have come from (ExactDraftOracle.h). What is not made has a reason.

#include <gtest/gtest.h>

#include <memory>
#include <string>
#include <utility>

#include "../TimeLimits.h"
#include "ExactBlendCases.h"
#include "ExactBlendOracle.h"
#include "ExactBooleanResults.h"
#include "ExactDraftOracle.h"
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

/// The part a seed stands for, with none, one or two blends; null where it stands for none.
SolidPtr partOf(unsigned seed, bool onGrid) {
    SolidPtr part = randomPart(seed, onGrid);
    for (unsigned i = 0; part != nullptr && i < seed % 3; ++i) {
        part = blended(std::move(part), seed * 7919U + i);
        hz::model::nameEdgesByFaces(*part);
    }
    return part;
}

/// Whether the @p k th draft of @p part, @p seed 's, is made. Expects it to be right if so, and to
/// have a reason if not.
bool isMadeRight(const topo::Solid& part, unsigned seed, unsigned k) {
    SCOPED_TRACE("part " + std::to_string(seed) + ", draft " + std::to_string(k));
    const AskedDraft asked = randomDraft(part, seed * 31U + k);
    const RefaceResult result = asked.of(part);
    if (result.outcome != BooleanOutcome::Made) {
        EXPECT_EQ(result.outcome, BooleanOutcome::Refused);
        EXPECT_FALSE(result.reason.empty());
        return false;
    }
    EXPECT_EQ(Leans(part, asked).wrongWith(result), "");
    for (const auto& body : result.bodies) {
        EXPECT_TRUE(body->isValid()) << body->validationReport();
        for (const auto& issue : hz::model::checkExact(*body, topo::exactTolerance(*body))) {
            ADD_FAILURE() << issue.detail;
        }
        hz::boolean_cases::expectNamesApart(hz::boolean_cases::namesOf(*body));
    }
    return true;
}

}  // namespace

class RandomExactDraft : public ::testing::TestWithParam<bool> {};

TEST_P(RandomExactDraft, LeansAsAskedEverywhere) {
    constexpr unsigned kParts = kOptimised ? 24 : 9;
    constexpr unsigned kEach = 3;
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
    // Many have no side along a random pull, or walls that touch in one place and no other.
    if (kOptimised) {
        EXPECT_GE(4 * made, asked) << made << " of " << asked;
    }
    RecordProperty("made", made);
}

INSTANTIATE_TEST_SUITE_P(Parts, RandomExactDraft, ::testing::Bool(), [](const auto& info) {
    return std::string(info.param ? "OnGrid" : "AnyWay");
});

// Drafts that were wrong or refused once: an edge of two faces that stay, which a leaning one ends
// farther out than it went; a round that goes on farther than the wall it is along was fitted; one
// along edges that join up; one all round, which comes in two pieces; and one that stands up as a
// side does, along a wall that does not.
TEST(ExactDraftFound, IsMade) {
    struct Found {
        unsigned seed;
        unsigned draft;
        bool onGrid;
    };
    for (const Found& found : {Found{99, 2, false}, Found{229, 2, false}, Found{364, 1, false},
                               Found{145, 0, false}, Found{79, 1, false}, Found{2, 2, true}}) {
        const SolidPtr part = partOf(found.seed, found.onGrid);
        ASSERT_NE(part, nullptr);
        EXPECT_TRUE(isMadeRight(*part, found.seed, found.draft)) << found.seed;
    }
}
