// What a blend, a shell or a draft of a random part says where it is refused: which of the part's
// faces or edges is at fault, or that it is all of them.

#include <gtest/gtest.h>

#include <algorithm>
#include <memory>
#include <string>
#include <utility>
#include <vector>

#include "../TimeLimits.h"
#include "ExactBlendCases.h"
#include "ExactBlendOracle.h"
#include "ExactDraftOracle.h"
#include "ExactShellOracle.h"
#include "horizon/modeling/ExactReface.h"
#include "horizon/topology/Solid.h"

using namespace hz::blend_cases;
using hz::model::exact::BooleanOutcome;
namespace topo = hz::topo;

namespace {

#ifdef NDEBUG
constexpr bool kOptimised = HZ_TIME_LIMITS != 0;  // which are off under a sanitizer
#else
constexpr bool kOptimised = false;
#endif

/// Whether @p reason says which face or edge of @p part it is about, or that it is about them all.
/// One that is in pieces goes by the name they share.
bool saysWhere(const std::string& reason, const topo::Solid& part) {
    const auto names = [&reason](const auto& of) {
        std::string tag = of.topoId.tag();
        tag = tag.substr(0, tag.find("/chord:"));
        return !tag.empty() && reason.find(tag) != std::string::npos;
    };
    return std::any_of(part.faces().begin(), part.faces().end(), names) ||
           std::any_of(part.edges().begin(), part.edges().end(), names) ||
           reason == "every face is open: there is no wall left" ||
           reason == "the wall is too thick for this part: nothing is left of its inside";
}

/// Asks for a blend, a shell and two drafts of the part @p seed stands for, and holds what is
/// refused to saying where. How many are refused.
int refusalsOf(unsigned seed) {
    SCOPED_TRACE("part " + std::to_string(seed));
    SolidPtr part = randomPart(seed, seed % 2 != 0);
    if (part == nullptr) return 0;
    int refused = 0;
    const auto look = [&](const char* what, BooleanOutcome outcome, const std::string& reason) {
        if (outcome != BooleanOutcome::Refused) return;
        ++refused;
        EXPECT_TRUE(saysWhere(reason, *part)) << what << ": " << reason;
    };
    if (const auto blend = randomBlend(*part, seed * 7 + 1)) {
        const auto result = blend->of(*part);
        look("blend", result.outcome, result.reason);
    }
    if (seed / 2 % 2 != 0) {
        part = blended(std::move(part), seed * 7919U);
        if (part == nullptr) return refused;
    }
    for (unsigned k = 0; k < 2; ++k) {
        const auto shell = randomShell(*part, seed * 31U + k).of(*part);
        look("shell", shell.outcome, shell.reason);
        const auto draft = randomDraft(*part, seed * 31U + k).of(*part);
        if (!draft.isWithoutSides) look("draft", draft.outcome, draft.reason);
    }
    return refused;
}

}  // namespace

TEST(ExactRefusals, SayWhichFaceOrEdge) {
    constexpr unsigned kParts = kOptimised ? 30 : 6;
    int refused = 0;
    for (unsigned seed = 1; seed <= kParts; ++seed) refused += refusalsOf(seed);
    EXPECT_GT(refused, 0);
}

// Those that got as far as a body that is not sound said only what was wrong with it: "face has no
// loop".
TEST(ExactRefusals, OfABodyThatIsNotSoundSayWhichFaceIsAtFault) {
    int refused = 0;
    std::vector<unsigned> seeds{23, 24};
    if (kOptimised) seeds.insert(seeds.end(), {131, 212, 267, 289});
    for (const unsigned seed : seeds) refused += refusalsOf(seed);
    EXPECT_GT(refused, 0);
}
