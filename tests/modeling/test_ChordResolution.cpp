// How many chords round things are drawn with (ChordResolution).

#include <gtest/gtest.h>

#include <cmath>

#include "horizon/math/Constants.h"
#include "horizon/modeling/ChordResolution.h"

using hz::math::kPi;
using hz::math::kTwoPi;
using hz::model::ChordResolution;

namespace {

/// How far a chord of @p count to the turn is from its circle of @p radius at the middle.
double sag(double radius, int count) {
    return radius * (1.0 - std::cos(kPi / count));
}

}  // namespace

// The count holds the chords within the tolerance, and is the least that does.
TEST(ChordResolution, ACountHoldsTheToleranceAndNoMore) {
    for (const double radius : {5.0, 10.0}) {
        int previous = 0;
        for (const double tolerance : {1.0, 0.1, 0.01, 0.001}) {
            SCOPED_TRACE(tolerance);
            const int count = ChordResolution::forTolerance(radius, tolerance);
            EXPECT_GE(count, 3);
            EXPECT_GT(count, previous) << "finer asks for more";
            previous = count;
            EXPECT_LE(sag(radius, count), tolerance * (1.0 + 1e-9));
            EXPECT_GT(sag(radius, count - 1), tolerance);
        }
    }
}

// Coarser than the circle itself is a triangle, and nothing to go by is the usual count.
TEST(ChordResolution, WhatSaysNothingOfTheCircle) {
    EXPECT_EQ(ChordResolution::forTolerance(1.0, 5.0), 3);
    EXPECT_EQ(ChordResolution::forTolerance(0.0, 0.1), ChordResolution::kUsual);
    EXPECT_EQ(ChordResolution::forTolerance(5.0, 0.0), ChordResolution::kUsual);
    EXPECT_EQ(ChordResolution::forTolerance(5.0, -1.0), ChordResolution::kUsual);
}

// A tolerance so fine against the radius that 1 - tolerance/radius rounds to 1 asks for the most
// chords, not the fewest: the count was infinite, and as an int the least.
TEST(ChordResolution, TheFinestToleranceGivesTheMostChords) {
    EXPECT_EQ(ChordResolution::forTolerance(1000.0, 1e-14), 4096);
    EXPECT_EQ(ChordResolution::forTolerance(1.0, 1e-300), 4096);
}

// An arc has its share of the turn's count, rounded up, and at least one; each at its own radius
// where a tolerance is given.
TEST(ChordResolution, AnArcHasItsShareOfATurn) {
    const ChordResolution usual;
    EXPECT_EQ(usual.stepsFor(5.0, kTwoPi), 32);
    EXPECT_EQ(usual.stepsFor(5.0, kPi / 2.0), 8);
    EXPECT_EQ(usual.stepsFor(5.0, kPi / 2.0 + 0.01), 9);
    EXPECT_EQ(usual.stepsFor(5.0, 1e-6), 1);
    ChordResolution coarse;
    coarse.segmentsPerTurn = 1;
    EXPECT_EQ(coarse.stepsFor(5.0, kTwoPi), 3) << "no fewer than a triangle";
    ChordResolution byTolerance;
    byTolerance.chordTolerance = 0.01;
    for (const double radius : {1.0, 10.0, 100.0}) {
        EXPECT_EQ(byTolerance.stepsFor(radius, kTwoPi),
                  ChordResolution::forTolerance(radius, 0.01));
    }
}
