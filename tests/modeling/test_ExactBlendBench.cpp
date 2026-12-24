// How long exact fillets and chamfers take (exact kernel, stage 6). Disabled, so ctest passes over
// them: a time is only worth reading in a Release build on an idle machine. Run them with
//
//   hz_modeling_tests --gtest_also_run_disabled_tests --gtest_filter='ExactBlendBench*'
//
// Each prints the median beside the plan's budget and fails past it. The numbers are in
// docs/superpowers/plans/2026-12-24-exact-kernel-stage6-blends.md.

#include <gtest/gtest.h>

#include <string>

#include "BenchTimes.h"
#include "ExactBlendCases.h"
#include "horizon/modeling/ExactBoolean.h"

using namespace hz::blend_cases;
using hz::bench::expectWithin;
using hz::bench::milliseconds;

TEST(ExactBlendBench, DISABLED_ASlotsRim) {
    for (const std::string name : {"SlotRimFillet", "SlotRimChamfer"}) {
        const BlendCase one = named(name);
        const SolidPtr part = one.part();
        ASSERT_EQ(one.made(*part).outcome, hz::model::exact::BooleanOutcome::Made);
        expectWithin(name, milliseconds([&] { (void)one.made(*part); }, 101), 12);
    }
}

TEST(ExactBlendBench, DISABLED_ABoxAllRound) {
    for (const std::string name : {"BoxAllTwelveFillet", "BoxAllTwelveChamfer"}) {
        const BlendCase one = named(name);
        const SolidPtr part = one.part();
        ASSERT_EQ(one.made(*part).outcome, hz::model::exact::BooleanOutcome::Made);
        expectWithin(name, milliseconds([&] { (void)one.made(*part); }, 51), 25);
    }
}

TEST(ExactBlendBench, DISABLED_OneEdge) {
    for (const std::string name : {"BoxEdgeFillet", "BoxEdgeChamfer"}) {
        const BlendCase one = named(name);
        const SolidPtr part = one.part();
        ASSERT_EQ(one.made(*part).outcome, hz::model::exact::BooleanOutcome::Made);
        expectWithin(name, milliseconds([&] { (void)one.made(*part); }, 101), 4);
    }
}
