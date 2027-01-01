// The catalogue's lofts and sweeps go through a STEP file, and come back exact: the same faces,
// edges and corners, the same volume and area.

#include <gtest/gtest.h>

#include <cstddef>
#include <string>

#include "../modeling/ExactSweptParts.h"
#include "horizon/fileio/ImportReport.h"
#include "horizon/fileio/StepFormat.h"
#include "horizon/modeling/ExactCheck.h"
#include "horizon/modeling/MassProperties.h"
#include "horizon/topology/ExactTolerance.h"
#include "horizon/topology/Solid.h"

namespace {

using hz::io::StepFormat;

class StepSwept : public ::testing::TestWithParam<std::size_t> {};

TEST_P(StepSwept, ComesBackAsItWas) {
    constexpr std::size_t kParts = 8;  // so that they run side by side
    const auto all = hz::swept_cases::allParts(10.0);
    for (std::size_t i = GetParam(); i < all.size(); i += kParts) {
        SCOPED_TRACE(all[i].name);
        std::string why;
        const auto part = all[i].made(why);
        ASSERT_NE(part, nullptr) << why;
        hz::io::ImportReport report;
        const auto read = StepFormat::fromString(StepFormat::toString({part.get()}), &report);
        ASSERT_EQ(read.size(), 1u) << StepFormat::lastError();
        EXPECT_TRUE(report.empty()) << report.summary();
        for (const auto& issue :
             hz::model::checkExact(*read[0], hz::topo::exactTolerance(*read[0]))) {
            ADD_FAILURE() << issue.detail;
        }
        EXPECT_EQ(read[0]->faceCount(), part->faceCount());
        EXPECT_EQ(read[0]->edgeCount(), part->edgeCount());
        EXPECT_EQ(read[0]->vertexCount(), part->vertexCount());
        const auto was = hz::model::MassPropertiesCalculator::compute(*part);
        const auto is = hz::model::MassPropertiesCalculator::compute(*read[0]);
        ASSERT_TRUE(was.valid && is.valid) << was.problem << is.problem;
        EXPECT_NEAR(is.volume, was.volume, 1e-8 * was.volume);
        EXPECT_NEAR(is.surfaceArea, was.surfaceArea, 1e-8 * was.surfaceArea);
    }
}

INSTANTIATE_TEST_SUITE_P(Catalogue, StepSwept, ::testing::Range(std::size_t{0}, std::size_t{8}));

}  // namespace
