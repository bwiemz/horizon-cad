// How long exact lofts and sweeps take (exact kernel, stage 7). Disabled, so ctest passes over
// them: a time is only worth reading in a Release build on an idle machine. Run them with
//
//   hz_modeling_tests --gtest_also_run_disabled_tests --gtest_filter='ExactSweptBench*'
//
// Each prints the median beside the plan's budget and fails past it. The numbers are in
// docs/superpowers/plans/2026-12-28-exact-kernel-stage7-one-kernel.md.

#include <gtest/gtest.h>

#include <cstddef>
#include <utility>
#include <vector>

#include "BenchTimes.h"
#include "ExactSweepCases.h"
#include "ExactSweptCases.h"
#include "horizon/modeling/ExactLoft.h"
#include "horizon/modeling/ExactSweep.h"

using namespace hz::swept_cases;
using hz::bench::expectWithin;
using hz::bench::milliseconds;

TEST(ExactSweptBench, DISABLED_ALoftOfUpToTwentyFaces) {
    std::vector<LoftCase> all = straightLofts();
    for (LoftCase& each : smoothLofts()) all.push_back(std::move(each));
    for (const LoftCase& each : all) {
        std::size_t faces = 0;
        const double took = milliseconds(
            [&] {
                const auto made = hz::model::exact::loft(each.sections, each.between, "loft");
                ASSERT_TRUE(made);
                faces = made->faces().size();
            },
            31);
        // Each more section is another span of every side.
        if (faces <= 20) expectWithin(each.name, took, each.sections.size() > 3 ? 15 : 5);
    }
}

namespace {

void time(const SweepCase& each, double budget) {
    std::size_t faces = 0;
    const double took = milliseconds(
        [&] {
            const auto made =
                hz::model::exact::sweep(each.profile(), each.plane, each.path(), "sweep");
            ASSERT_TRUE(made);
            faces = made->faceCount();
        },
        31);
    if (faces <= 20) expectWithin(each.name, took, budget);
}

}  // namespace

TEST(ExactSweptBench, DISABLED_ASweepAlongASpline) {
    // Of one with a hollow all round, which shell is inside the other is worked out too.
    for (const SweepCase& each : splineSweeps()) {
        time(each, each.isHoled && each.walk.isClosed ? 40 : 30);
    }
}

TEST(ExactSweptBench, DISABLED_ASweepAlongLinesAndArcs) {
    // Two holes in one another, or round things that meet at an angle, take a closer look.
    for (const SweepCase& each : directSweeps()) time(each, 10);
    // The edges on the inside of a corner at a curve are fitted.
    for (const SweepCase& each : bentSweeps()) time(each, 40);
}
