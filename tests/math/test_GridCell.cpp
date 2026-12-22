#include <gtest/gtest.h>

#include <cstdint>
#include <limits>

#include "horizon/math/GridCell.h"

using hz::math::gridCell;

TEST(GridCell, TheCellACoordinateIsIn) {
    EXPECT_EQ(gridCell(0.0, 0.5), 0);
    EXPECT_EQ(gridCell(0.49, 0.5), 0);
    EXPECT_EQ(gridCell(0.5, 0.5), 1);
    EXPECT_EQ(gridCell(-0.01, 0.5), -1);
    EXPECT_EQ(gridCell(-1.0, 0.5), -2);
}

// A file may hold any number. Under the sanitizers a cast out of range fails here.
TEST(GridCell, OnePastWhatCanBeCountedIsInTheLast) {
    constexpr double kInfinity = std::numeric_limits<double>::infinity();
    const std::int64_t last = gridCell(kInfinity, 2e-7);
    const std::int64_t first = gridCell(-kInfinity, 2e-7);
    EXPECT_EQ(gridCell(5e129, 2e-7), last);
    EXPECT_EQ(gridCell(-5e129, 2e-7), first);
    EXPECT_EQ(gridCell(1.0, 1e-300), last);
    EXPECT_EQ(gridCell(std::numeric_limits<double>::quiet_NaN(), 2e-7), 0);
    // With room for the cells beside them, and for how many lie between.
    EXPECT_GT(last + 1, last);
    EXPECT_LT(first - 1, first);
    EXPECT_GT(last - first + 1, 0);
}
