#include <gtest/gtest.h>

#include <cmath>
#include <memory>
#include <set>
#include <string>
#include <vector>

#include "ExactShapes.h"
#include "horizon/math/Mat4.h"
#include "horizon/math/Vec2.h"
#include "horizon/math/Vec3.h"
#include "horizon/modeling/DrawingDimension.h"
#include "horizon/modeling/DrawingView.h"
#include "horizon/modeling/ExactPrimitives.h"
#include "horizon/modeling/Pattern.h"
#include "horizon/modeling/PrimitiveFactory.h"
#include "horizon/topology/Solid.h"

using hz::boolean_cases::kPi;
using hz::boolean_cases::named;
using hz::math::Mat4;
using hz::math::Vec2;
using hz::math::Vec3;
using hz::model::DrawingDimensioner;
using hz::model::DrawingGenerator;
using hz::model::DrawingView;
using hz::model::Pattern;
using hz::model::PrimitiveFactory;
using hz::model::ProjectedEdge;
using hz::model::RadialDimension;

namespace {

/// The area @p view's hatch covers, its lines @p spacing apart.
double hatchedArea(const DrawingView& view, double spacing) {
    double length = 0.0;
    for (const auto& [a, b] : view.sectionHatch) length += (b - a).length();
    return length * spacing;
}

/// How long the lines round what @p view cuts are, together.
double roundTheCut(const DrawingView& view) {
    double length = 0.0;
    for (const ProjectedEdge& e : view.edges) length += e.onCut ? e.length() : 0.0;
    return length;
}

constexpr double kFine = 0.01;

}  // namespace

// ---------------------------------------------------------------------------
// Section views (Phase 61)
// ---------------------------------------------------------------------------

TEST(SectionViewTest, MidBoxSectionYieldsRectangularProfile) {
    // One made in facets, and one with exact faces.
    for (const auto& box : {PrimitiveFactory::makeBox(10.0, 6.0, 4.0),
                            hz::model::exact::makeBlock({0, 0, 0}, {10, 6, 4})}) {
        // Cut at x = 5 looking along -X: the profile is the 6×4 cross-section.
        const DrawingView view =
            DrawingGenerator::sectionView(*box, Vec3(5.0, 0.0, 0.0), Vec3(1.0, 0.0, 0.0), kFine);
        EXPECT_EQ(view.problem, "");
        EXPECT_EQ(view.role, hz::model::ViewRole::Section);
        EXPECT_NEAR(roundTheCut(view), 2.0 * (6.0 + 4.0), 1e-9);
        EXPECT_NEAR(hatchedArea(view, kFine), 6.0 * 4.0, 0.05);
        EXPECT_NEAR(view.width(), 6.0, 1e-9);
        EXPECT_NEAR(view.height(), 4.0, 1e-9);

        // The hatching stays inside the profile bounds.
        for (const auto& seg : view.sectionHatch) {
            for (const Vec2& p : {seg.first, seg.second}) {
                EXPECT_GE(p.x, view.boundsMin.x - 1e-9);
                EXPECT_LE(p.x, view.boundsMax.x + 1e-9);
                EXPECT_GE(p.y, view.boundsMin.y - 1e-9);
                EXPECT_LE(p.y, view.boundsMax.y + 1e-9);
            }
        }

        // Retained outline: the half behind the plane projects visible-only.
        EXPECT_FALSE(view.edges.empty());
        for (const auto& e : view.edges) {
            EXPECT_EQ(e.visibility, ProjectedEdge::Visibility::Visible);
        }
    }
}

// A bore is cut to its circle, which is one line: its radius can be read off the section.
TEST(SectionViewTest, ARoundPartIsCutToItsCircle) {
    const auto cyl = named(hz::model::exact::makeCylinder({}, 5.0, 20.0));
    const DrawingView view =
        DrawingGenerator::sectionView(*cyl, Vec3(0, 0, 8.0), Vec3(0, 0, 1), kFine);
    std::vector<ProjectedEdge> cut;
    for (const auto& e : view.edges) {
        if (e.onCut) cut.push_back(e);
    }
    ASSERT_EQ(cut.size(), 1u);
    ASSERT_TRUE(cut.front().round());
    EXPECT_TRUE(cut.front().round()->whole);
    EXPECT_NEAR(cut.front().round()->radius, 5.0, 1e-12);
    EXPECT_NEAR(hatchedArea(view, kFine), 25.0 * kPi, 0.1);
}

TEST(SectionViewTest, PlaneMissingTheSolidYieldsNoProfile) {
    auto box = PrimitiveFactory::makeBox(10.0, 6.0, 4.0);
    ASSERT_NE(box, nullptr);

    const DrawingView view =
        DrawingGenerator::sectionView(*box, Vec3(50.0, 0.0, 0.0), Vec3(1.0, 0.0, 0.0));
    EXPECT_TRUE(view.sectionHatch.empty());
    EXPECT_EQ(roundTheCut(view), 0.0);
}

// Bodies of one solid, and solids given together, are each cut.
TEST(SectionViewTest, EachBodyIsCutToAProfileOfItsOwn) {
    auto box = PrimitiveFactory::makeBox(4.0, 4.0, 4.0);
    ASSERT_NE(box, nullptr);
    auto pattern = Pattern::linear(*box, Vec3(0.0, 0.0, 1.0), 8.0, 2);
    ASSERT_NE(pattern, nullptr);
    ASSERT_EQ(pattern->shellCount(), 2u);
    const auto above = Pattern::transformed(*box, Mat4::translation(Vec3(0, 0, 8)));

    // A vertical plane cuts both stacked boxes: two separate profiles.
    for (const hz::model::DrawnBodies& bodies :
         {hz::model::DrawnBodies(*pattern),
          hz::model::DrawnBodies(std::vector<const hz::topo::Solid*>{box.get(), above.get()})}) {
        const DrawingView view =
            DrawingGenerator::sectionView(bodies, Vec3(2.0, 0.0, 0.0), Vec3(1.0, 0.0, 0.0), kFine);
        EXPECT_EQ(view.problem, "");
        EXPECT_NEAR(roundTheCut(view), 32.0, 1e-9);
        EXPECT_NEAR(hatchedArea(view, kFine), 32.0, 0.1);
        EXPECT_NEAR(view.height(), 12.0, 1e-9);
    }
}

// Two parts of an assembly that run into one another are each drawn, in a view and in a section.
TEST(SectionViewTest, BodiesThatRunIntoOneAnotherAreEachDrawn) {
    const auto block = named(hz::model::exact::makeBlock({0, 0, 0}, {20, 20, 10}));
    const auto pin = named(hz::model::exact::makeCylinder(
        hz::geo::Frame::fromAxis({10, 10, 5}, {0, 0, 1}), 4.0, 20.0));
    const std::vector<const hz::topo::Solid*> both = {block.get(), pin.get()};
    const DrawingView front = DrawingGenerator::makeView(both, hz::model::StandardView::Front);
    EXPECT_EQ(front.problem, "");
    EXPECT_NEAR(front.height(), 25.0, 1e-9);
    const DrawingView cut =
        DrawingGenerator::sectionView(both, Vec3(10, 10, 0), Vec3(0, -1, 0), kFine);
    EXPECT_EQ(cut.problem, "");
    EXPECT_NEAR(hatchedArea(cut, kFine), 20.0 * 10.0 + 8.0 * 20.0, 0.5) << "each body's own";
}

TEST(SectionViewTest, AngledSectionProfileAreaMatchesAnalytic) {
    auto box = PrimitiveFactory::makeBox(10.0, 10.0, 10.0);
    ASSERT_NE(box, nullptr);

    // Cut through the body diagonal plane x = y: the profile is the diagonal
    // rectangle 10√2 × 10.
    const Vec3 n = Vec3(1.0, -1.0, 0.0).normalized();
    const DrawingView view = DrawingGenerator::sectionView(*box, Vec3(5.0, 5.0, 0.0), n, kFine);
    EXPECT_NEAR(hatchedArea(view, kFine), 10.0 * std::sqrt(2.0) * 10.0, 0.2);
    EXPECT_NEAR(roundTheCut(view), 2.0 * (10.0 * std::sqrt(2.0) + 10.0), 1e-9);
}

// ---------------------------------------------------------------------------
// Radial dimensions (Phase 61)
// ---------------------------------------------------------------------------

TEST(RadialDimensionTest, MeasuresCylinderRimRadius) {
    auto cyl = PrimitiveFactory::makeCylinder(5.0, 10.0);
    ASSERT_NE(cyl, nullptr);

    // Find a circular edge (a rim) and measure it.
    bool measured = false;
    for (const auto& e : cyl->edges()) {
        double r = 0.0;
        if (DrawingDimensioner::measureRadius(*cyl, e.topoId, r)) {
            EXPECT_NEAR(r, 5.0, 1e-6);
            measured = true;

            RadialDimension dim;
            ASSERT_TRUE(DrawingDimensioner::dimensionRadius(*cyl, e.topoId, true, dim));
            EXPECT_NEAR(dim.value, 5.0, 1e-6);
            EXPECT_TRUE(dim.diameter);
            EXPECT_TRUE(dim.edge == e.topoId);
            break;
        }
    }
    EXPECT_TRUE(measured) << "no circular edge found on the cylinder";
}

// An exact rim is one edge, its circle: its radius is read, not fitted.
TEST(RadialDimensionTest, AnExactRimsRadiusIsItsCircles) {
    const auto cyl = named(hz::model::exact::makeCylinder({}, 5.25, 10.0));
    int rims = 0;
    for (const auto& e : cyl->edges()) {
        double r = 0.0;
        if (!DrawingDimensioner::measureRadius(*cyl, e.topoId, r)) continue;
        EXPECT_EQ(r, 5.25);
        EXPECT_FALSE(DrawingDimensioner::isStraight(*cyl, e.topoId.tag())) << "a closed curve";
        ++rims;
    }
    EXPECT_EQ(rims, 2) << "and not its seam";
}

TEST(RadialDimensionTest, StraightEdgeIsNotCircular) {
    auto box = PrimitiveFactory::makeBox(10.0, 10.0, 10.0);
    ASSERT_NE(box, nullptr);

    double r = 0.0;
    EXPECT_FALSE(DrawingDimensioner::measureRadius(*box, box->edges().front().topoId, r));
}

TEST(RadialDimensionTest, MissingEdgeFails) {
    auto box = PrimitiveFactory::makeBox(10.0, 10.0, 10.0);
    double r = 0.0;
    EXPECT_FALSE(
        DrawingDimensioner::measureRadius(*box, hz::topo::TopologyID::make("no", "such"), r));
}
