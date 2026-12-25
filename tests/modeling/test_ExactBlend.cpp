// Exact fillets and chamfers (stage 6): the catalogue they are bounded by, each case with its
// volume by formula, and what is refused.

#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <limits>
#include <map>
#include <set>
#include <sstream>
#include <string>
#include <utility>
#include <vector>

#include "ExactBlendCases.h"
#include "ExactBooleanResults.h"
#include "horizon/geometry/curves/Curve3.h"
#include "horizon/modeling/ChamferOp.h"
#include "horizon/modeling/ExactBlend.h"
#include "horizon/modeling/FacetResolution.h"
#include "horizon/modeling/Faceting.h"
#include "horizon/modeling/FilletOp.h"
#include "horizon/modeling/MassProperties.h"
#include "horizon/modeling/Naming.h"
#include "horizon/topology/Solid.h"
#include "horizon/topology/TopologyID.h"

namespace {

namespace exact = hz::model::exact;
using namespace hz::blend_cases;
using hz::boolean_cases::expectSound;
using hz::boolean_cases::measure;
using hz::model::exact::BlendResult;
using hz::model::exact::BooleanOutcome;
using hz::topo::TopologyID;

class ExactBlendCase : public ::testing::TestWithParam<std::string> {
protected:
    const BlendCase one = named(GetParam());
};

/// The part is a sound solid of the volume its formula says, and each point is on an edge of its
/// own.
TEST_P(ExactBlendCase, IsThePartItIsSaidToBe) {
    const SolidPtr part = one.part();
    for (const auto& issue : hz::model::checkExact(*part, hz::topo::exactTolerance(*part))) {
        ADD_FAILURE() << issue.detail;
    }
    // An edge that is fitted is where it should be only to a part of the tolerance.
    const auto& all = part->edges();
    const bool fitted = std::any_of(all.begin(), all.end(), [](const hz::topo::Edge& edge) {
        return edge.alive && edge.exactCurve->kind() == hz::geo::CurveKind::Intersection;
    });
    EXPECT_NEAR(measure(*part).volume, one.before, (fitted ? 1e-9 : 1e-11) * one.before);
    const std::vector<TopologyID> edges = one.edges(*part);
    EXPECT_EQ(std::set<TopologyID>(edges.begin(), edges.end()).size(), one.on.size());
}

/// Made as its formula says once its task is built, and refused until then.
TEST_P(ExactBlendCase, IsMadeOrStillToCome) {
    const SolidPtr part = one.part();
    const BlendResult result = one.made(*part);
    if (!one.due()) {
        EXPECT_EQ(result.outcome, BooleanOutcome::Refused);
        EXPECT_TRUE(result.bodies.empty());
        EXPECT_NE(result.reason.find("not supported yet"), std::string::npos) << result.reason;
        return;
    }
    ASSERT_EQ(result.outcome, BooleanOutcome::Made) << result.reason;
    ASSERT_EQ(result.bodies.size(), 1u);
    EXPECT_NEAR(measure(*result.bodies[0]).volume, one.after, 1e-9 * one.after);
    EXPECT_EQ(result.bodies[0]->faceCount(), one.faces);
}

/// What the faceted operations make of it at their default fineness, as the application measures
/// it: the record that the exact blends' regression set starts from.
TEST_P(ExactBlendCase, IsAsRecordedOnFacets) {
    const SolidPtr part = one.part();
    auto cut = hz::model::facetExact(*part, hz::model::FacetPlan{});
    ASSERT_NE(cut.solid, nullptr) << cut.error;
    if (!cut.copied) hz::model::nameBridgeEdges(*cut.solid, *part);
    const std::vector<TopologyID> edges = one.edges(*part);
    SolidPtr made;
    std::string why;
    if (!one.radii.empty()) {
        std::vector<hz::model::RadiusStop> stops;
        for (const exact::RadiusAt& each : one.radii) stops.push_back({each.at, each.radius});
        auto result =
            hz::model::FilletOp::executeVariable(*cut.solid, edges.front(), stops, "blend");
        made = std::move(result.solid);
        why = result.errorMessage;
    } else if (one.blend == Blend::Fillet) {
        auto result = hz::model::FilletOp::execute(*cut.solid, edges, one.size, "blend",
                                                   hz::model::FilletOp::kDefaultArcSegments,
                                                   hz::model::NamingScheme::Stable);
        made = std::move(result.solid);
        why = result.errorMessage;
    } else {
        auto result = hz::model::ChamferOp::executeEqual(*cut.solid, edges, one.size, "blend");
        made = std::move(result.solid);
        why = result.errorMessage;
    }
    ASSERT_EQ(made != nullptr, one.faceted.made) << why;
    if (!made) return;
    // With a sixth of the triangles allowed by default: the record is to half a hundredth.
    const auto volume = [](const hz::topo::Solid& solid) {
        return hz::model::MassPropertiesCalculator::computeIdeal(solid, nullptr, 1e-7, nullptr, 1e6)
            .properties.volume;
    };
    const double change = volume(*made) - volume(*cut.solid);
    EXPECT_NEAR(change / (one.after - one.before) - 1.0, one.faceted.off, 0.005);
}

std::vector<std::string> names() {
    std::vector<std::string> all;
    for (const BlendCase& each : catalogue()) all.push_back(each.name);
    return all;
}

INSTANTIATE_TEST_SUITE_P(Catalogue, ExactBlendCase, ::testing::ValuesIn(names()),
                         [](const auto& given) { return given.param; });

/// The plan's table: numbers worked out apart from ExactBlendCases.h, which works them out again.
TEST(ExactBlendCatalogue, TheFormulasGiveThePlansNumbers) {
    const std::map<std::string, double> table = {
        {"BoxEdgeFillet", 3982.831853071796},       {"BoxThreeAtACornerFillet", 3958.418866962737},
        {"BoxAllTwelveFillet", 3839.032404984},     {"RodRimFillet", 760.839985708257},
        {"RodRimOverHalfFillet", 732.852933595712}, {"RodDomeFillet", 654.498469497874},
        {"RodRimChamfer", 730.943890735225},        {"PostFootFillet", 8814.775309973653},
        {"PostFootChamfer", 8856.607596878817},     {"HoleRimFillet", 7577.923771725071},
        {"HoleRimChamfer", 7536.091484819907},      {"SlotRimFillet", 867.350103795},
        {"SlotRimChamfer", 854.073721681458},       {"CutBallRimFillet", 761.247125802848},
        {"FlatRodEdgeFillet", 1346.943605078},
    };
    for (const auto& [name, volume] : table) {
        EXPECT_NEAR(named(name).after, volume, 1e-9) << name;
    }
    const BlendCase slant = named("EdgeIntoPostFillet");
    EXPECT_NEAR(slant.before - slant.after, 5.009986505775, 1e-9);
}

/// Each row of the plan's catalogue has a case, or is listed here with the task that brings it.
TEST(ExactBlendCatalogue, EachRowHasACase) {
    const std::set<std::string> rows = {"E1", "E2", "E3", "E4", "E5", "E6", "E7", "E8", "R1", "R2",
                                        "R3", "V1", "V2", "V3", "V4", "V5", "V6", "V7", "V8"};
    const std::map<std::string, int> kToCome = {};
    std::set<std::string> found;
    std::set<std::string> seen;
    for (const BlendCase& each : catalogue()) {
        EXPECT_TRUE(seen.insert(each.name).second) << each.name << " is there twice";
        std::istringstream list(each.rows);
        for (std::string row; list >> row;) {
            EXPECT_TRUE(rows.count(row)) << each.name << ": " << row;
            found.insert(row);
        }
    }
    for (const std::string& row : rows) {
        const auto later = kToCome.find(row);
        EXPECT_NE(found.count(row) != 0, later != kToCome.end()) << row;
        if (later != kToCome.end()) {
            EXPECT_GT(later->second, kBuiltTo) << row << " is due";
        }
    }
}

/// What no blend can be made of is refused with its reason, and the part is not touched.
TEST(ExactBlend, WhatIsNoBlendIsRefused) {
    const SolidPtr part = named("BoxEdgeFillet").part();
    const TopologyID edge = edgeAt(*part, {20, 10, 10}).topoId;
    const auto fillet = [&](const std::vector<exact::BlendEdge>& edges) {
        const BlendResult result = exact::fillet(*part, edges, "blend");
        EXPECT_EQ(result.outcome, BooleanOutcome::Refused);
        EXPECT_TRUE(result.bodies.empty());
        return result.reason;
    };
    const auto chamfer = [&](const std::vector<TopologyID>& edges, double left, double right) {
        const BlendResult result = exact::chamfer(*part, edges, left, right, "blend");
        EXPECT_EQ(result.outcome, BooleanOutcome::Refused);
        EXPECT_TRUE(result.bodies.empty());
        return result.reason;
    };
    constexpr double kNaN = std::numeric_limits<double>::quiet_NaN();
    constexpr double kInfinity = std::numeric_limits<double>::infinity();
    const TopologyID gone = TopologyID::fromTag("box/edge:gone");
    EXPECT_EQ(fillet({}), "no edge is chosen");
    EXPECT_EQ(fillet({{gone, 1}}), "the part has no edge box/edge:gone");
    EXPECT_EQ(fillet({{TopologyID(), 1}}), "the part has no edge with no name");
    for (const double radius : {0.0, -1.0, kNaN, kInfinity}) {
        EXPECT_EQ(fillet({{edge, radius}}), "the fillet's radius must be more than 0") << radius;
    }
    EXPECT_EQ(chamfer({}, 1, 1), "no edge is chosen");
    EXPECT_EQ(chamfer({edge, gone}, 1, 1), "the part has no edge box/edge:gone");
    for (const double distance : {0.0, -1.0, kNaN, kInfinity}) {
        EXPECT_EQ(chamfer({edge}, distance, 1), "the chamfer's distances must be more than 0");
        EXPECT_EQ(chamfer({edge}, 1, distance), "the chamfer's distances must be more than 0");
    }
}

}  // namespace
