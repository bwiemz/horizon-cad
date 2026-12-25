// How long exact fillets and chamfers take (exact kernel, stage 6). Disabled, so ctest passes over
// them: a time is only worth reading in a Release build on an idle machine. Run them with
//
//   hz_modeling_tests --gtest_also_run_disabled_tests --gtest_filter='ExactBlendBench*'
//
// Each prints the median beside the plan's budget and fails past it. The numbers are in
// docs/superpowers/plans/2026-12-24-exact-kernel-stage6-blends.md.

#include <gtest/gtest.h>

#include <string>
#include <vector>

#include "BenchTimes.h"
#include "ExactBlendCases.h"
#include "ExactBooleanResults.h"
#include "horizon/math/Vec3.h"
#include "horizon/modeling/ExactBlend.h"
#include "horizon/modeling/ExactBoolean.h"

using namespace hz::blend_cases;
using namespace hz::model::exact;
using hz::bench::expectWithin;
using hz::bench::milliseconds;
using hz::model::BooleanType;

TEST(ExactBlendBench, DISABLED_ASlotsRim) {
    for (const std::string name : {"SlotRimFillet", "SlotRimChamfer"}) {
        const BlendCase one = named(name);
        const SolidPtr part = one.part();
        ASSERT_EQ(one.made(*part).outcome, BooleanOutcome::Made);
        expectWithin(name, milliseconds([&] { (void)one.made(*part); }, 101), 12);
    }
}

TEST(ExactBlendBench, DISABLED_ABoxAllRound) {
    for (const std::string name : {"BoxAllTwelveFillet", "BoxAllTwelveChamfer"}) {
        const BlendCase one = named(name);
        const SolidPtr part = one.part();
        ASSERT_EQ(one.made(*part).outcome, BooleanOutcome::Made);
        expectWithin(name, milliseconds([&] { (void)one.made(*part); }, 51), 25);
    }
}

TEST(ExactBlendBench, DISABLED_OneEdgeOrRim) {
    for (const std::string name :
         {"BoxEdgeFillet", "BoxEdgeChamfer", "RodRimFillet", "RodRimChamfer"}) {
        const BlendCase one = named(name);
        const SolidPtr part = one.part();
        ASSERT_EQ(one.made(*part).outcome, BooleanOutcome::Made);
        expectWithin(name, milliseconds([&] { (void)one.made(*part); }, 101), 4);
    }
}

TEST(ExactBlendBench, DISABLED_TwoRodsCrossing) {
    for (const std::string name :
         {"RodsAt90Fillet", "RodsAt60Fillet", "RodsAt30Fillet", "RodsAt60Chamfer"}) {
        const BlendCase one = named(name);
        const SolidPtr part = one.part();
        ASSERT_EQ(one.made(*part).outcome, BooleanOutcome::Made);
        expectWithin(name, milliseconds([&] { (void)one.made(*part); }, 21), 80);
    }
}

TEST(ExactBlendBench, DISABLED_OneEdgeInAPartOf500Faces) {
    // The plate with 256 round bosses that stage 5 drills: along the face they stand on.
    using namespace hz::boolean_cases;
    const SolidPtr plate = renamed(block({0, 0, 0}, {64, 64, 2}), "plate");
    const SolidPtr bosses = pinsAcross(16, 1.0, 1.0, 3.0);
    const BooleanResult part = combine(*plate, *bosses, BooleanType::Union);
    ASSERT_EQ(part.outcome, BooleanOutcome::Made) << part.reason;
    ASSERT_GE(part.bodies[0]->faces().size(), 500U);
    const hz::math::Vec3 middle(32, 0, 2);
    const std::vector<BlendEdge> edges = {{edgeAt(*part.bodies[0], middle).topoId, 0.5}};
    const auto round = [&] { return fillet(*part.bodies[0], edges, "blend"); };
    const auto made = round();
    ASSERT_EQ(made.outcome, BooleanOutcome::Made) << made.reason;
    expectWithin("an edge of a part of 500 faces", milliseconds([&] { (void)round(); }, 21), 45);
}
