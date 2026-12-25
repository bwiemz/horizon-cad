// A part read from a STEP file is rounded and bevelled as the part it was written from is, its
// B-spline faces among them, and what comes of that goes through a file again.

#include <gtest/gtest.h>

#include <memory>
#include <string>
#include <vector>

#include "../modeling/ExactBlendCases.h"
#include "horizon/fileio/StepFormat.h"
#include "horizon/geometry/surfaces/Surface.h"
#include "horizon/modeling/ExactCheck.h"
#include "horizon/modeling/MassProperties.h"
#include "horizon/topology/ExactTolerance.h"
#include "horizon/topology/Solid.h"

namespace {

using hz::io::StepFormat;
using namespace hz::blend_cases;

/// @p solid written and read again; null where it does not come back as one that is sound.
std::unique_ptr<hz::topo::Solid> throughAFile(const hz::topo::Solid& solid) {
    auto read = StepFormat::fromString(StepFormat::toString({&solid}));
    if (read.size() != 1) {
        ADD_FAILURE() << read.size() << " solids: " << StepFormat::lastError();
        return nullptr;
    }
    for (const auto& issue : hz::model::checkExact(*read[0], hz::topo::exactTolerance(*read[0]))) {
        ADD_FAILURE() << issue.detail;
    }
    return std::move(read[0]);
}

double volumeOf(const hz::topo::Solid& solid) {
    const auto found = hz::model::MassPropertiesCalculator::computeIdeal(solid);
    EXPECT_TRUE(found.properties.valid) << found.properties.problem;
    return found.properties.volume;
}

class StepBlend : public ::testing::TestWithParam<std::string> {};

TEST_P(StepBlend, OfWhatWasReadIsAsOfWhatWasWritten) {
    const BlendCase one = named(GetParam());
    const auto part = throughAFile(*one.part());
    ASSERT_NE(part, nullptr);
    EXPECT_NEAR(volumeOf(*part), one.before, 1e-8 * one.before);
    const auto result = one.made(*part);
    ASSERT_EQ(result.bodies.size(), 1u) << result.reason;
    EXPECT_NEAR(volumeOf(*result.bodies[0]), one.after, 1e-8 * one.after);
    EXPECT_EQ(result.bodies[0]->faceCount(), one.faces);
    const auto again = throughAFile(*result.bodies[0]);
    ASSERT_NE(again, nullptr);
    EXPECT_NEAR(volumeOf(*again), one.after, 1e-8 * one.after);
    EXPECT_EQ(again->faceCount(), one.faces);
}

INSTANTIATE_TEST_SUITE_P(Catalogue, StepBlend,
                         ::testing::Values("PostFootFillet", "RodsAt60Fillet",
                                           "RodThroughRodAt60Chamfer", "OvalFootFillet",
                                           "OvalRimChamfer", "BoxThreeAtACornerFilletOfSplines",
                                           "SlotRimChamferOfSplines"),
                         [](const auto& given) { return given.param; });

}  // namespace
