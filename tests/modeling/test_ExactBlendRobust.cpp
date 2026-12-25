// Exact fillets and chamfers of random edges of random parts, against the numbers of the parts'
// faces alone (ExactBlendOracle.h): where the blend's faces are, and what it took away or added at
// points about each edge. What is not made has a reason, and what a reason says would fit does.

#include <gtest/gtest.h>

#include <chrono>
#include <cstdio>
#include <map>
#include <optional>
#include <random>
#include <sstream>
#include <string>
#include <utility>

#include "ExactBlendCases.h"
#include "ExactBlendOracle.h"
#include "ExactBlendResults.h"
#include "horizon/modeling/ExactBlend.h"
#include "horizon/modeling/ExactCheck.h"
#include "horizon/modeling/MassProperties.h"
#include "horizon/topology/ExactTolerance.h"
#include "horizon/topology/Solid.h"

#if defined(__SANITIZE_ADDRESS__) || defined(__SANITIZE_THREAD__)
#define HZ_SANITIZED 1
#elif defined(__has_feature)
#if __has_feature(address_sanitizer) || __has_feature(thread_sanitizer)
#define HZ_SANITIZED 1
#endif
#endif
#ifndef HZ_SANITIZED
#define HZ_SANITIZED 0
#endif

using namespace hz::blend_cases;
namespace topo = hz::topo;

namespace {

#ifdef NDEBUG
constexpr bool kOptimised = HZ_SANITIZED == 0;
#else
constexpr bool kOptimised = false;
#endif

constexpr int kEach = 4;  ///< blends asked of each part

/// @p reason without what it names and measures: refusals of one kind are one.
std::string kindOf(const std::string& reason) {
    std::istringstream in(reason.substr(0, reason.find(", near (")));
    std::string text;
    for (std::string word; in >> word;) {
        const bool isName = word.find('/') != std::string::npos;
        const bool isNumber = word.find_first_of("0123456789") != std::string::npos;
        text += (text.empty() ? "" : " ") + (isName ? "NAME" : isNumber ? "#" : word);
    }
    return text;
}

/// What came of so many blends.
struct Tally {
    int asked = 0;
    int made = 0;    ///< as asked
    int fitted = 0;  ///< a little smaller than what its refusal says fits
    int short_ = 0;  ///< not even then
    std::map<std::string, int> kinds;

    std::string text() const {
        std::ostringstream out;
        out << asked << " asked, " << made << " made, " << fitted << " made as large as fits, "
            << short_ << " not";
        for (const auto& [kind, count] : kinds) out << "\n  " << count << ": " << kind;
        return out.str();
    }
};

/// What is wrong with @p result, made of @p part by @p asked; empty when nothing is.
std::string faultOf(const topo::Solid& part, const Asked& asked, const BlendResult& result,
                    std::mt19937& rng, int points) {
    for (const auto& body : result.bodies) {
        if (!body->isValid()) return "a body whose topology does not hold";
        for (const auto& issue : hz::model::checkExact(*body, topo::exactTolerance(*body))) {
            return issue.detail;
        }
    }
    return wrongWith(part, asked, result, rng, points);
}

/// The blend of number @p id of the random parts: its last digit is which one of its part.
void check(int id, bool onGrid, double size, Tally& tally) {
    const auto seed = static_cast<unsigned>(id);
    const SolidPtr part = randomPart(seed / 10, onGrid, size);
    if (part == nullptr) return;
    std::mt19937 rng(seed * 7919u + 1u);
    const std::optional<Asked> asked = randomBlend(*part, seed * 7919u);
    if (!asked) return;
    SCOPED_TRACE(::testing::Message() << "number " << id << (onGrid ? " on the grid" : ""));
    ++tally.asked;
    const BlendResult result = asked->of(*part);
    if (result.outcome == BooleanOutcome::Made) {
        ++tally.made;
        EXPECT_EQ(faultOf(*part, *asked, result, rng, 20), "");
        return;
    }
    EXPECT_NE(result.reason, "");
    EXPECT_TRUE(result.bodies.empty());
    ++tally.kinds[kindOf(result.reason)];
    const double most = fittingOf(result.reason);
    if (most == 0.0) return;
    const Asked less = scaled(*asked, 0.999 * most / asked->onLeft);
    EXPECT_LT(less.onLeft, asked->onLeft) << result.reason;
    const BlendResult again = less.of(*part);
    if (again.outcome != BooleanOutcome::Made) {
        ++tally.short_;
        ++tally.kinds["then: " + kindOf(again.reason)];
        return;
    }
    ++tally.fitted;
    EXPECT_EQ(faultOf(*part, less, again, rng, 10), "");
}

/// Blocks of random parts, for them to be run beside one another: what stands anywhere, and what
/// stands on round numbers.
class ExactBlendRobustBlocks : public ::testing::TestWithParam<int> {
protected:
    static constexpr int kApart = 100;  ///< between the first parts of two blocks

    static Tally run(int parts, bool onGrid, double size = 1.0) {
        Tally tally;
        for (int k = 0; k < parts; ++k) {
            for (int each = 0; each < kEach; ++each) {
                check((GetParam() * kApart + k) * 10 + each, onGrid, size, tally);
            }
        }
        RecordProperty("asked", tally.asked);
        RecordProperty("made", tally.made);
        RecordProperty("fitted", tally.fitted);
        return tally;
    }

    /// Expects that what a refusal says would fit is made, but for @p in of every 100 and three
    /// more, for a block is small; and that half of all are made, if not as large as asked.
    static void expectFits(const Tally& tally, int in) {
        EXPECT_LE(tally.short_ * 100, in * tally.asked + 300) << tally.text();
        EXPECT_GE((tally.made + tally.fitted) * 2, tally.asked) << tally.text();
    }
};

constexpr int kParts = kOptimised ? 10 : HZ_SANITIZED != 0 ? 1 : 3;

TEST_P(ExactBlendRobustBlocks, OfPartsAnyhow) {
    const Tally tally = run(kParts, false);
    if (kOptimised) expectFits(tally, 8);
}

TEST_P(ExactBlendRobustBlocks, OfPartsOnRoundNumbers) {
    const Tally tally = run(kParts, true);
    if (kOptimised) expectFits(tally, 8);
}

INSTANTIATE_TEST_SUITE_P(Seeds, ExactBlendRobustBlocks, ::testing::Range(0, 12));

TEST(ExactBlendRobust, AtAnySizeOfPart) {
    for (const double size : {1e-3, 100.0, 1e5}) {
        SCOPED_TRACE(size);
        Tally tally;
        for (int seed = 0; seed < (kOptimised ? 15 : 2); ++seed) {
            for (const bool onGrid : {false, true}) check(seed * 10, onGrid, size, tally);
        }
        if (kOptimised) {
            EXPECT_GE((tally.made + tally.fitted) * 2, tally.asked) << tally.text();
        }
    }
}

/// Blends that were refused, each for a reason that was not one of its shape: they are made as
/// asked, or a little smaller than what is said to fit.
TEST(ExactBlendRobust, ThatWereRefusedForNoGoodReason) {
    struct Case {
        int id;
        bool onGrid;
        bool asAsked;
        const char* was;
    };
    for (const Case& each : {
             Case{781, false, false, "the seam where two are cut by one another ends off its face"},
             Case{571, true, true, "the seam where two are cut by one another ends off its face"},
             Case{1561, false, true, "a round face crosses its end, but not in one curve"},
             Case{16621, false, true, "a round face crosses its end, but not in one curve"},
             Case{10020, true, true, "a round face crosses its end, but not in one curve"},
             Case{13991, true, true, "a round face crosses its end, but not in one curve"},
             Case{10103, false, true, "it ends at a ball's pole"},
             Case{15641, false, true, "it is met where an edge that closes does, far off"},
             Case{16922, false, true, "it is met where an edge that closes does, far off"},
             Case{3652, false, true, "it is met where an edge that closes does, far off"},
             Case{7890, true, true, "it is met where an edge that closes does, far off"},
             Case{4231, false, false, "the most that is said to fit runs into itself"},
             Case{10003, false, false, "the most that is said to fit runs into itself"},
         }) {
        SCOPED_TRACE(each.was);
        Tally tally;
        check(each.id, each.onGrid, 1.0, tally);
        EXPECT_EQ(tally.made, each.asAsked ? 1 : 0) << tally.text();
        EXPECT_EQ(tally.fitted, each.asAsked ? 0 : 1) << tally.text();
    }
}

/// One missed step of the ball's growth made all that follow it as small, and the search for what
/// fits took half a minute.
TEST(ExactBlendRobust, IsRefusedSoon) {
    const auto start = std::chrono::steady_clock::now();
    Tally tally;
    check(12222, true, 1.0, tally);
    EXPECT_EQ(tally.fitted, 1) << tally.text();
    const std::chrono::duration<double> took = std::chrono::steady_clock::now() - start;
    if (kOptimised) {
        EXPECT_LT(took.count(), 5.0);
    }
}

/// All 20,000, and at three sizes of part, by hand: some ten minutes of one processor's time.
class ExactBlendSweep : public ExactBlendRobustBlocks {};

TEST_P(ExactBlendSweep, DISABLED_OfPartsAnyhow) {
    std::puts(run(kApart, false).text().c_str());
}

TEST_P(ExactBlendSweep, DISABLED_OfPartsOnRoundNumbers) {
    std::puts(run(kApart, true).text().c_str());
}

INSTANTIATE_TEST_SUITE_P(Seeds, ExactBlendSweep, ::testing::Range(0, 60));

}  // namespace
