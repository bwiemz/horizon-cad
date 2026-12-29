// Lofts and sweeps drawn at random, each cut by a box or a rod, then rounded or bevelled, and then
// shelled: every step is made and right, or says why not. The random check of them has done so for
// thousands; these are a few of them, and the ones it once found wrong.

#include <gtest/gtest.h>

#include <ostream>

#include "ExactSweptFuzz.h"

namespace hz::swept_cases {
namespace {

class ExactSweptFuzz : public ::testing::TestWithParam<unsigned> {};

TEST_P(ExactSweptFuzz, IsRightAfterEveryStep) {
    const AfterSwept after = SweptFuzz(GetParam()).run();
    EXPECT_EQ(after.wrong, "");
    EXPECT_EQ(after.steps.at("drawn"), "");
    EXPECT_EQ(after.steps.at("cut"), "");
}

INSTANTIATE_TEST_SUITE_P(AFew, ExactSweptFuzz, ::testing::Values(0U, 2U, 3U, 7U, 8U, 9U, 18U));

// 2691: a bevel that ends where four faces meet went on past its own border. 6122: where a flat
// face runs smoothly into a fitted one, a shell's volume did not settle. 700532: a rounding a
// millionth of the part across, whose integral asked for more than its points' rounding leaves.
INSTANTIATE_TEST_SUITE_P(OnceWrong, ExactSweptFuzz, ::testing::Values(2691U, 6122U, 700532U));

// ---- Thin walls

struct ThinWall {
    unsigned seed;
    double share;   ///< of the part's extent
    bool isWorked;  ///< after the cut and the blend, and not as drawn
    const char* what;
};

void PrintTo(const ThinWall& one, std::ostream* out) {
    *out << one.what << " (" << one.seed << ")";
}

class ExactSweptThinWall : public ::testing::TestWithParam<ThinWall> {};

TEST_P(ExactSweptThinWall, IsMade) {
    const ThinWall& one = GetParam();
    const AfterSwept after = SweptFuzz(one.seed).thin(one.share, one.isWorked);
    EXPECT_EQ(after.wrong, "");
    ASSERT_EQ(after.steps.count("shell"), 1U);
    EXPECT_EQ(after.steps.at("shell"), "");
}

// Each was refused as too thick for the part, at a thousandth of its extent and less.
INSTANTIATE_TEST_SUITE_P(
    OnceRefused, ExactSweptThinWall,
    ::testing::Values(
        ThinWall{40350, 1e-4, false, "a side whose box ends a hair past a knot of its fit"},
        ThinWall{40000, 1e-3, true, "a corner past the end of a bevel's inner side"},
        ThinWall{40026, 1e-3, true, "a bevelled rim's corner that slides out along one edge"},
        ThinWall{40069, 1e-3, true, "wall ends that touch by a rounded rim"},
        ThinWall{40048, 1e-3, true, "a corner that came apart, taken for sides that cross"},
        ThinWall{40197, 1e-3, true, "two rounds that touch where they meet a side"}));

}  // namespace
}  // namespace hz::swept_cases
