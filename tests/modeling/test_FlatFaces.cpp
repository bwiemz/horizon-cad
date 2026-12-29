// Facets as exact flat faces (FlatFaces.h).

#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <memory>
#include <set>
#include <string>
#include <vector>

#include "ExactShapes.h"
#include "horizon/drafting/DraftLine.h"
#include "horizon/drafting/SketchPlane.h"
#include "horizon/geometry/curves/Curve3.h"
#include "horizon/geometry/surfaces/Surface.h"
#include "horizon/math/ModelTolerance.h"
#include "horizon/math/Vec2.h"
#include "horizon/math/Vec3.h"
#include "horizon/modeling/ExactPrimitives.h"
#include "horizon/modeling/Extrude.h"
#include "horizon/modeling/FacetResolution.h"
#include "horizon/modeling/Faceting.h"
#include "horizon/modeling/FlatFaces.h"
#include "horizon/modeling/PrimitiveFactory.h"
#include "horizon/topology/ExactTolerance.h"
#include "horizon/topology/ExactValidator.h"
#include "horizon/topology/HalfEdge.h"
#include "horizon/topology/Queries.h"
#include "horizon/topology/Solid.h"

namespace {

using hz::boolean_cases::SolidPtr;
using hz::math::Vec2;
using hz::math::Vec3;
using hz::model::FacetResolution;
using hz::model::PrimitiveFactory;
using hz::model::exact::flatFaced;
using hz::model::exact::hasExactForm;
using hz::topo::Solid;

template <typename Items>
std::multiset<std::string> namesOf(const Items& items) {
    std::multiset<std::string> names;
    for (const auto& item : items) {
        if (item.alive) names.insert(item.topoId.tag());
    }
    return names;
}

/// That @p solid has nothing but planes and lines, that they agree, and that it is not inside out.
void expectFlat(const Solid& solid) {
    ASSERT_TRUE(hasExactForm(solid));
    for (const auto& face : solid.faces()) {
        EXPECT_EQ(face.exactSurface->kind(), hz::geo::SurfaceKind::Plane) << face.topoId.tag();
    }
    for (const auto& edge : solid.edges()) {
        EXPECT_EQ(edge.exactCurve->kind(), hz::geo::CurveKind::Line) << edge.topoId.tag();
    }
    EXPECT_TRUE(solid.isValid());
    for (const auto& issue : validateExact(solid, hz::topo::exactTolerance(solid))) {
        ADD_FAILURE() << issue.detail;
    }
    EXPECT_GT(hz::topo::signedVolume(solid), 0.0) << "it faces out";
}

/// The corner of @p solid at @p at.
hz::topo::Vertex& cornerAt(Solid& solid, const Vec3& at) {
    for (auto& vertex : solid.vertices()) {
        if ((vertex.point - at).length() < 1e-9) return vertex;
    }
    ADD_FAILURE() << "no corner there";
    return solid.vertices().front();
}

/// A plate that is 10 thick, its outline @p corners.
SolidPtr plate(const std::vector<Vec2>& corners) {
    std::vector<std::shared_ptr<hz::draft::DraftEntity>> profile;
    for (std::size_t i = 0; i < corners.size(); ++i) {
        profile.push_back(
            std::make_shared<hz::draft::DraftLine>(corners[i], corners[(i + 1) % corners.size()]));
    }
    auto exact =
        hz::model::Extrude::exact(profile, hz::draft::SketchPlane(), Vec3(0, 0, 1), 10.0, "plate");
    return exact ? hz::model::facetExact(*exact, FacetResolution{}).solid : nullptr;
}

}  // namespace

// A box made in facets, whose loops go round inward, faces out in its copy, by its own names.
TEST(FlatFacesTest, ABoxOfFacetsIsABoxOfPlanes) {
    const auto facets = PrimitiveFactory::makeBox(2.0, 3.0, 4.0);
    ASSERT_FALSE(hasExactForm(*facets));
    std::string problem = "left";
    const auto flat = flatFaced(*facets, &problem);
    ASSERT_NE(flat, nullptr) << problem;
    EXPECT_EQ(problem, "");
    expectFlat(*flat);
    EXPECT_EQ(namesOf(flat->faces()), namesOf(facets->faces()));
    EXPECT_EQ(namesOf(flat->edges()), namesOf(facets->edges()));
    EXPECT_NEAR(hz::topo::signedVolume(*flat), 24.0, 1e-12);
    EXPECT_FALSE(hasExactForm(*facets)) << "the facets are left as they were";
}

// A round part's facets, as an import that could not be read whole has them.
TEST(FlatFacesTest, ARoundPartsFacetsAreFlatFaces) {
    const auto ball = hz::model::exact::makeSphere({}, 5.0);
    const auto facets = hz::model::facetExact(*ball, FacetResolution{});
    ASSERT_NE(facets.solid, nullptr);
    std::string problem;
    const auto flat = flatFaced(*facets.solid, &problem);
    ASSERT_NE(flat, nullptr) << problem;
    expectFlat(*flat);
    EXPECT_GE(flat->faceCount(), facets.solid->faceCount());
    EXPECT_NEAR(hz::topo::signedVolume(*flat), hz::topo::signedVolume(*facets.solid), 1e-9);
}

// A face whose corners are not in one plane is divided, and so is each beside it that shares the
// corner; the rest keep their names.
TEST(FlatFacesTest, AFacetThatIsNotFlatIsDividedInTriangles) {
    const auto facets = PrimitiveFactory::makeBox(10.0, 10.0, 10.0);
    cornerAt(*facets, {10, 10, 10}).point = {11, 12, 13};
    std::string problem;
    const auto flat = flatFaced(*facets, &problem);
    ASSERT_NE(flat, nullptr) << problem;
    expectFlat(*flat);
    const auto faces = namesOf(flat->faces());
    const std::multiset<std::string> expected = {
        "box/back/facet:0",  "box/back/facet:1",  "box/bottom",      "box/front",      "box/left",
        "box/right/facet:0", "box/right/facet:1", "box/top/facet:0", "box/top/facet:1"};
    EXPECT_EQ(faces, expected);
    const auto edges = namesOf(flat->edges());
    for (const char* seam : {"box/back/seam:0", "box/right/seam:0", "box/top/seam:0"}) {
        EXPECT_EQ(edges.count(seam), 1u) << seam;
    }
    EXPECT_EQ(edges.size(), 15u);
}

// One that is not convex is divided inside itself: its triangles cover it once.
TEST(FlatFacesTest, AFacetThatTurnsInwardIsDividedInsideItself) {
    const std::vector<Vec2> corners = {{0, 0},  {30, 0},  {30, 30}, {20, 30},
                                       {20, 8}, {10, 12}, {10, 30}, {0, 30}};
    const auto facets = plate(corners);
    ASSERT_NE(facets, nullptr);
    cornerAt(*facets, {20, 8, 10}).point.z = 10.5;
    std::string problem;
    const auto flat = flatFaced(*facets, &problem);
    ASSERT_NE(flat, nullptr) << problem;
    expectFlat(*flat);
    double covered = 0.0;
    int triangles = 0;
    for (const auto& face : flat->faces()) {
        if (face.topoId.tag().find("plate/cap_top/facet:") != 0) continue;
        const auto corners3 = hz::topo::faceVertices(&face);
        ASSERT_EQ(corners3.size(), 3u);
        const Vec3 a = corners3[1]->point - corners3[0]->point;
        const Vec3 b = corners3[2]->point - corners3[0]->point;
        const double area = 0.5 * (a.x * b.y - a.y * b.x);
        EXPECT_GT(area, 0.0) << "each the way the face goes round";
        covered += area;
        ++triangles;
    }
    EXPECT_EQ(triangles, 6);
    double area = 0.0;
    for (std::size_t i = 0; i < corners.size(); ++i) {
        const Vec2& a = corners[i];
        const Vec2& b = corners[(i + 1) % corners.size()];
        area += 0.5 * (a.x * b.y - a.y * b.x);
    }
    EXPECT_NEAR(covered, area, 1e-9) << "all of it, and none of it twice";
}

// A face with a hole in it is not divided: it is said which, and why.
TEST(FlatFacesTest, AFacetWithAHoleThatIsNotFlatIsRefused) {
    std::vector<std::shared_ptr<hz::draft::DraftEntity>> profile;
    const auto ring = [&profile](double from, double to) {
        const std::vector<Vec2> corners = {{from, from}, {to, from}, {to, to}, {from, to}};
        for (std::size_t i = 0; i < 4; ++i) {
            profile.push_back(
                std::make_shared<hz::draft::DraftLine>(corners[i], corners[(i + 1) % 4]));
        }
    };
    ring(0, 10);
    ring(4, 6);
    const auto holed =
        hz::model::Extrude::exact(profile, hz::draft::SketchPlane(), Vec3(0, 0, 1), 10.0, "plate");
    ASSERT_NE(holed, nullptr);
    const auto facets = hz::model::facetExact(*holed, FacetResolution{}).solid;
    ASSERT_NE(facets, nullptr);
    std::string problem;
    ASSERT_NE(flatFaced(*facets, &problem), nullptr) << "flat, it is taken: " << problem;
    cornerAt(*facets, {10, 10, 10}).point.z = 11.0;
    EXPECT_EQ(flatFaced(*facets, &problem), nullptr);
    EXPECT_EQ(problem, "face plate/cap_top: it is not flat, and has a hole in it");
}
