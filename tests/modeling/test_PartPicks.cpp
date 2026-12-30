// What a part offers to pick: its faces and edges by the names they are kept by, and what each is.

#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <numbers>
#include <string>
#include <vector>

#include "ExactShapes.h"
#include "horizon/geometry/curves/AnalyticCurves.h"
#include "horizon/modeling/ExactBlend.h"
#include "horizon/modeling/ExactBoolean.h"
#include "horizon/modeling/FacePlane.h"
#include "horizon/modeling/Faceting.h"
#include "horizon/modeling/MassProperties.h"
#include "horizon/modeling/Naming.h"
#include "horizon/modeling/PartPicks.h"

namespace {

using hz::math::Vec3;
using hz::model::EdgePick;
using hz::model::FacePick;
using hz::model::MateFrameKind;
namespace exact = hz::model::exact;
namespace cases = hz::boolean_cases;

constexpr double kPi = std::numbers::pi;

template <typename Pick>
const Pick* named(const std::vector<Pick>& picks, const std::string& name) {
    const auto found =
        std::find_if(picks.begin(), picks.end(), [&](const Pick& p) { return p.name == name; });
    return found == picks.end() ? nullptr : &*found;
}

/// A plate from (0, 0, 0) to (40, 20, 5), with a hole of radius 3 through it at (10, 7).
cases::SolidPtr drilledPlate() {
    return cases::renamed(exact::makePlateWithHole({0, 0, 0}, {40, 20, 5}, {10, 7}, 3.0), "plate");
}

}  // namespace

// A cylinder is three faces and two edges, each what it is.
TEST(PartPicksTest, ACylinderIsOneSideAndTwoRims) {
    const auto part = cases::renamed(exact::makeCylinder({}, 5.0, 10.0), "pin");
    const auto faces = hz::model::facePicks(*part);
    ASSERT_EQ(faces.size(), 3U);
    const FacePick* side = named(faces, "pin/side");
    ASSERT_NE(side, nullptr);
    ASSERT_TRUE(side->frame.has_value());
    EXPECT_FALSE(side->isFlat());
    EXPECT_EQ(side->frame->kind, MateFrameKind::Cylindrical);
    EXPECT_DOUBLE_EQ(side->frame->radius, 5.0);
    EXPECT_NEAR(side->middle.distanceTo({0, 0, 5}), 0.0, 1e-9);
    EXPECT_NEAR(hz::model::areaOf(*side->faces.front()).value_or(0.0), 100.0 * kPi, 1e-7);
    double area = 0.0;
    for (const FacePick& pick : faces) {
        ASSERT_EQ(pick.faces.size(), 1U);
        area += hz::model::areaOf(*pick.faces.front()).value_or(0.0);
        if (&pick == side) continue;
        EXPECT_TRUE(pick.isFlat());
        EXPECT_NEAR(std::hypot(pick.middle.x, pick.middle.y), 0.0, 1e-9) << pick.name;
        EXPECT_NEAR(pick.frame->direction.z, pick.middle.z > 5.0 ? 1.0 : -1.0, 1e-12);
    }
    EXPECT_NEAR(area, 150.0 * kPi, 1e-7);

    const auto edges = hz::model::edgePicks(*part);
    std::size_t rims = 0;
    for (const EdgePick& pick : edges) {
        EXPECT_TRUE(pick.isExact());
        ASSERT_TRUE(pick.frame.has_value()) << pick.name;
        if (pick.frame->kind != MateFrameKind::Circle) continue;
        ++rims;
        EXPECT_FALSE(pick.isStraight);
        EXPECT_DOUBLE_EQ(pick.frame->radius, 5.0);
        EXPECT_NEAR(pick.from.distanceTo(pick.to), 0.0, 1e-12);
        EXPECT_NEAR(pick.middle.distanceTo(pick.from), 10.0, 1e-9) << "across from its start";
        EXPECT_NEAR(hz::model::lengthOf(*pick.edges.front()), 10.0 * kPi, 1e-10);
    }
    EXPECT_EQ(rims, 2U);
}

// The same cylinder in facets is the same faces and edges, each of its facets and chords together.
TEST(PartPicksTest, ACylinderInFacetsIsAsManyFacesAndEdges) {
    const auto exactly = cases::renamed(exact::makeCylinder({{1, 2, 3}}, 5.0, 10.0), "pin");
    const auto made = hz::model::facetExact(*exactly, hz::model::FacetResolution{});
    ASSERT_NE(made.solid, nullptr) << made.error;
    hz::model::nameEdgesLogically(*made.solid);
    const auto& part = made.solid;
    const auto faces = hz::model::facePicks(*part);
    std::size_t round = 0, flat = 0, rims = 0;
    for (const FacePick& pick : faces) {
        if (pick.isFlat()) {
            ++flat;
            EXPECT_EQ(pick.faces.size(), 1U);
        } else if (pick.frame && pick.frame->kind == MateFrameKind::Cylindrical) {
            ++round;
            EXPECT_GT(pick.faces.size(), 8U);
            EXPECT_NEAR(pick.middle.distanceTo({1, 2, 8}), 0.0, 1e-9);
        }
    }
    const double outward = hz::model::outwardSign(*part);
    for (const EdgePick& pick : hz::model::edgePicks(*part)) {
        EXPECT_FALSE(pick.isExact());
        EXPECT_FALSE(pick.isStraight) << pick.name;
        EXPECT_GT(pick.edges.size(), 8U);
        ASSERT_TRUE(pick.frame.has_value());
        EXPECT_EQ(pick.frame->kind, MateFrameKind::Circle);
        ++rims;
    }
    EXPECT_EQ(flat, 2U);
    EXPECT_EQ(rims, 2U);
    EXPECT_GE(round, 1U);
    for (const FacePick& pick : faces) {
        if (!pick.isFlat()) continue;
        const Vec3 way = hz::model::facingAt(*pick.faces.front(), pick.middle, outward);
        EXPECT_NEAR(way.distanceTo(pick.frame->direction), 0.0, 1e-9) << pick.name;
    }
}

// A plate with a hole: its top is flat with the hole out of its area, the wall faces its axis.
TEST(PartPicksTest, AHolesWallAndTheFaceAroundIt) {
    const auto part = drilledPlate();
    const auto faces = hz::model::facePicks(*part);
    ASSERT_EQ(faces.size(), 7U);
    double area = 0.0;
    bool sawWall = false;
    for (const FacePick& pick : faces) {
        const auto own = hz::model::areaOf(*pick.faces.front());
        ASSERT_TRUE(own.has_value()) << pick.name;
        area += *own;
        if (pick.isFlat()) {
            if (std::abs(pick.frame->direction.z) > 0.5) {
                EXPECT_NEAR(*own, 800.0 - 9.0 * kPi, 1e-7);
            }
            continue;
        }
        sawWall = true;
        EXPECT_EQ(pick.frame->kind, MateFrameKind::Cylindrical);
        EXPECT_NEAR(pick.middle.distanceTo({10, 7, 2.5}), 0.0, 1e-9);
        EXPECT_NEAR(*own, 30.0 * kPi, 1e-7);
        const Vec3 way = hz::model::facingAt(*pick.faces.front(), {13, 7, 2}, 1.0);
        EXPECT_NEAR(way.distanceTo({-1, 0, 0}), 0.0, 1e-12) << "into the hole, out of the plate";
    }
    EXPECT_TRUE(sawWall);
    EXPECT_NEAR(area, hz::model::MassPropertiesCalculator::compute(*part).surfaceArea, 1e-7);
    std::size_t straight = 0;
    for (const EdgePick& pick : hz::model::edgePicks(*part)) {
        if (!pick.isStraight) continue;
        ASSERT_EQ(pick.frame->kind, MateFrameKind::Line);
        ++straight;
        const double length = hz::model::lengthOf(*pick.edges.front());
        EXPECT_NEAR(length, pick.from.distanceTo(pick.to), 1e-12);
        EXPECT_NEAR(pick.middle.distanceTo((pick.from + pick.to) * 0.5), 0.0, 1e-12);
    }
    EXPECT_GE(straight, 12U);
}

// A slot cut along a cylinder leaves two straight edges between the slot's floor and nothing else
// of that name: where two edges are between the same two faces, they are one to pick, of straight
// pieces, on no one line.
TEST(PartPicksTest, TwoEdgesBetweenTheSameTwoFacesAreOneToPick) {
    const auto bar = cases::renamed(exact::makeCylinder({}, 5.0, 10.0), "bar");
    const auto tool = cases::renamed(exact::makeBox({{-20, -20, -5}}, 40.0, 24.0, 40.0), "cut");
    const auto cut = exact::combine(*bar, *tool, hz::model::BooleanType::Subtract);
    ASSERT_EQ(cut.bodies.size(), 1U) << cut.reason;
    const cases::SolidPtr& part = cut.bodies.front();
    hz::model::nameEdgesLogically(*part);
    const EdgePick* both = nullptr;
    const auto edges = hz::model::edgePicks(*part);
    for (const EdgePick& pick : edges) {
        if (pick.edges.size() == 2) both = &pick;
    }
    ASSERT_NE(both, nullptr);
    EXPECT_TRUE(both->isStraight);
    EXPECT_FALSE(both->frame.has_value());
    for (const auto* edge : both->edges) {
        EXPECT_NEAR(hz::model::lengthOf(*edge), 10.0, 1e-9);
    }
}

// A length along a curve that has no closed form for it: where two round bars of one size meet
// squarely, an ellipse, whose quarter is a complete elliptic integral.
TEST(PartPicksTest, AnEllipsesLengthIsItsIntegral) {
    const auto bar = cases::renamed(exact::makeCylinder({}, 3.0, 20.0), "bar");
    const double slope = 1.0 / std::sqrt(2.0);
    hz::geo::Frame tilted;
    tilted.origin = {-40, -40, 10};
    tilted.x = {slope, 0, slope};
    tilted.y = {0, 1, 0};
    tilted.z = {-slope, 0, slope};
    // The half-space over the plane through (0, 0, 10) at 45 degrees.
    tilted.origin = Vec3(0, 0, 10) - tilted.x * 40.0 - tilted.y * 40.0;
    const auto tool = cases::renamed(exact::makeBox(tilted, 80.0, 80.0, 40.0), "cut");
    const auto cut = exact::combine(*bar, *tool, hz::model::BooleanType::Subtract);
    ASSERT_EQ(cut.bodies.size(), 1U) << cut.reason;
    double length = 0.0;
    for (const EdgePick& pick : hz::model::edgePicks(*cut.bodies.front())) {
        for (const auto* edge : pick.edges) {
            if (edge->exactCurve->kind() != hz::geo::CurveKind::Ellipse) continue;
            length += hz::model::lengthOf(*edge);
            EXPECT_FALSE(pick.isStraight);
        }
    }
    // Half-axes 3 and 3 sqrt 2: 4 a E, the elliptic integral for a half (not in every std).
    constexpr double kOfHalf = 1.3506438810476755;
    EXPECT_NEAR(length, 4.0 * 3.0 * std::sqrt(2.0) * kOfHalf, 1e-8);
}

// A rolled fillet along a straight edge is a cylinder of its radius, by its own name.
TEST(PartPicksTest, AFilletIsACylinderOfItsRadius) {
    const auto box = cases::renamed(exact::makeBlock({0, 0, 0}, {10, 20, 30}), "box");
    hz::topo::TopologyID upright;
    for (const auto& edge : box->edges()) {
        const Vec3 a = edge.halfEdge->origin->point, b = edge.halfEdge->next->origin->point;
        if (std::hypot(a.x, a.y) < 1e-9 && std::hypot(b.x, b.y) < 1e-9) upright = edge.topoId;
    }
    ASSERT_TRUE(upright.isValid());
    const auto made = exact::fillet(*box, {{upright, 2.0}}, "round");
    ASSERT_EQ(made.bodies.size(), 1U) << made.reason;
    std::size_t round = 0;
    for (const FacePick& pick : hz::model::facePicks(*made.bodies.front())) {
        if (pick.isFlat()) continue;
        ASSERT_TRUE(pick.frame.has_value()) << pick.name;
        EXPECT_EQ(pick.frame->kind, MateFrameKind::Cylindrical);
        EXPECT_NEAR(pick.frame->radius, 2.0, 1e-9);
        EXPECT_NEAR(hz::model::areaOf(*pick.faces.front()).value_or(0.0), kPi * 30.0, 1e-7);
        EXPECT_NEAR(pick.middle.distanceTo({1, 1, 15}), 0.0, 1e-9);
        ++round;
    }
    EXPECT_EQ(round, 1U);
}
