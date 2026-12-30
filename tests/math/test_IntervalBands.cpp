#include <gtest/gtest.h>

#include <algorithm>
#include <random>
#include <set>
#include <vector>

#include "../PortableRandom.h"
#include "horizon/math/IntervalBands.h"

using hz::math::IntervalBands;

namespace {

/// The places of those of @p all that reach into [@p lo, @p hi], looked at one by one.
std::set<std::size_t> those(const std::vector<IntervalBands::Interval>& all, double lo, double hi) {
    std::set<std::size_t> found;
    for (std::size_t i = 0; i < all.size(); ++i) {
        if (all[i].lo <= hi && all[i].hi >= lo) found.insert(i);
    }
    return found;
}

}  // namespace

TEST(IntervalBandsTest, EachThatReachesAPlaceIsFound) {
    std::mt19937 rng(7);
    for (const int count : {1, 2, 3, 40, 3000}) {
        for (const double longest : {0.0, 0.01, 5.0, 200.0}) {
            std::vector<IntervalBands::Interval> all;
            for (int i = 0; i < count; ++i) {
                const double lo = hz::test::Uniform(-50.0, 50.0)(rng);
                all.push_back({lo, lo + hz::test::Uniform(0.0, longest)(rng)});
            }
            const IntervalBands bands(all);
            for (int i = 0; i < 200; ++i) {
                // Past either end too, and at an interval's own.
                double lo = hz::test::Uniform(-60.0, 60.0)(rng);
                if (i % 4 == 0) lo = all[static_cast<std::size_t>(i) % all.size()].hi;
                const double hi = i % 2 == 0 ? lo : lo + 3.0;
                std::vector<std::size_t> met;
                EXPECT_FALSE(bands.anyIn(lo, hi, [&](std::size_t k) {
                    met.push_back(k);
                    return false;
                }));
                EXPECT_EQ(met.size(), bands.looksIn(lo, hi));
                const std::set<std::size_t> once(met.begin(), met.end());
                if (lo == hi) {
                    EXPECT_EQ(once.size(), met.size()) << "of one place, each once";
                }
                const auto wanted = those(all, lo, hi);
                EXPECT_TRUE(std::includes(once.begin(), once.end(), wanted.begin(), wanted.end()));
            }
        }
    }
}

TEST(IntervalBandsTest, FewAreLookedAtWhereFewAre) {
    std::vector<IntervalBands::Interval> all;
    for (int i = 0; i < 10000; ++i) all.push_back({0.1 * i, 0.1 * i + 0.05});
    const IntervalBands bands(all);
    EXPECT_LE(bands.looksIn(500.0, 500.0), 20U);
    int looks = 0;
    EXPECT_TRUE(bands.anyIn(0.0, 1000.0, [&](std::size_t) { return ++looks == 3; }));
    EXPECT_EQ(looks, 3) << "it stops where it is told to";
}

TEST(IntervalBandsTest, NoneOrAllInOnePlace) {
    EXPECT_TRUE(IntervalBands().empty());
    EXPECT_TRUE(IntervalBands(std::vector<IntervalBands::Interval>{}).empty());
    EXPECT_FALSE(IntervalBands().anyIn(0.0, 1.0, [](std::size_t) { return true; }));
    const IntervalBands bands(std::vector<IntervalBands::Interval>(50, {2.0, 2.0}));
    EXPECT_EQ(bands.looksIn(2.0, 2.0), 50U);
}
