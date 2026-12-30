// How long exact views and sections take (exact kernel, stage 7). Disabled, so ctest passes over
// them: a time is only worth reading in a Release build on an idle machine. Run them with
//
//   hz_modeling_tests --gtest_also_run_disabled_tests --gtest_filter='ExactDrawingBench*'
//
// Each prints the median beside the plan's budget and fails past it. The numbers are in
// docs/superpowers/plans/2026-12-28-exact-kernel-stage7-one-kernel.md.

#include <gtest/gtest.h>

#include <array>
#include <cstddef>
#include <string>
#include <vector>

#include "BenchTimes.h"
#include "ExactDrilledShaft.h"
#include "ExactShapes.h"
#include "ExactViewCases.h"
#include "horizon/math/Vec3.h"
#include "horizon/modeling/DrawingProjection.h"
#include "horizon/modeling/ExactDrawing.h"

using hz::bench::expectWithin;
using hz::bench::milliseconds;
using hz::math::Vec3;
using hz::model::DrawingProjection;
using hz::model::StandardView;
using hz::model::exact::drawn;
using hz::model::exact::drawnCut;

TEST(ExactDrawingBench, DISABLED_ThePlatesThreeViews) {
    const auto part = hz::view_cases::plate(10.0);
    std::size_t lines = 0;
    const double took = milliseconds(
        [&] {
            lines = 0;
            for (const StandardView view :
                 {StandardView::Front, StandardView::Top, StandardView::Right}) {
                const auto seen = drawn({part.get()}, DrawingProjection::standardView(view));
                ASSERT_EQ(seen.problem, "");
                lines += seen.edges.size();
            }
        },
        31);
    expectWithin("three views, " + std::to_string(lines) + " lines", took, 75);
}

TEST(ExactDrawingBench, DISABLED_AShaftWithSixteenHolesFromItsEnd) {
    // The rims of all the holes lie on one circle in the view, each over all the others.
    std::vector<double> places;
    for (int k = 0; k < 16; ++k) places.push_back(6.0 + 12.0 * k);
    const auto part = hz::view_cases::drilledShaft(192.0, 10.0, 3.0, places);
    ASSERT_NE(part, nullptr);
    const double took = milliseconds(
        [&] {
            const auto seen =
                drawn({part.get()}, DrawingProjection::standardView(StandardView::Right));
            ASSERT_EQ(seen.problem, "");
        },
        3);
    expectWithin("from its end", took, 2500);
}

TEST(ExactDrawingBench, DISABLED_ASectionOfThePlate) {
    const auto part = hz::view_cases::plate(10.0);
    const auto time = [&](const std::string& name, const Vec3& point, const Vec3& normal) {
        const double took = milliseconds(
            [&] {
                const auto cut = drawnCut({part.get()}, point, normal, 3.0);
                ASSERT_EQ(cut.problem, "");
                ASSERT_TRUE(cut.cuts);
            },
            31);
        expectWithin(name, took, 40);
    };
    time("along a row of holes", {0, 31, 0}, {0, -1, 0});
    time("level, through all the holes", {0, 0, 5}, {0, 0, 1});
}
