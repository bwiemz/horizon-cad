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
#include "horizon/fileio/StepFormat.h"
#include "horizon/geometry/curves/Curve3.h"
#include "horizon/geometry/surfaces/Surface.h"
#include "horizon/math/Constants.h"
#include "horizon/math/ModelTolerance.h"
#include "horizon/math/Vec2.h"
#include "horizon/math/Vec3.h"
#include "horizon/modeling/ExactBoolean.h"
#include "horizon/modeling/ExactPrimitives.h"
#include "horizon/modeling/ExactReface.h"
#include "horizon/modeling/Extrude.h"
#include "horizon/modeling/FacetResolution.h"
#include "horizon/modeling/Faceting.h"
#include "horizon/modeling/FlatFaces.h"
#include "horizon/modeling/HoleCallout.h"
#include "horizon/modeling/MateGeometry.h"
#include "horizon/modeling/Naming.h"
#include "horizon/modeling/PrimitiveFactory.h"
#include "horizon/topology/ExactTolerance.h"
#include "horizon/topology/ExactValidator.h"
#include "horizon/topology/HalfEdge.h"
#include "horizon/topology/Queries.h"
#include "horizon/topology/Solid.h"

namespace {

using hz::boolean_cases::SolidPtr;
using hz::math::kPi;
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

namespace {

/// A plate of 10 by 10, 10 thick, with a square hole from (@p from, @p from) to (@p to, @p to), in
/// facets.
SolidPtr holedPlate(double from, double to) {
    std::vector<std::shared_ptr<hz::draft::DraftEntity>> profile;
    const auto ring = [&profile](double lo, double hi) {
        const std::vector<Vec2> corners = {{lo, lo}, {hi, lo}, {hi, hi}, {lo, hi}};
        for (std::size_t i = 0; i < 4; ++i) {
            profile.push_back(
                std::make_shared<hz::draft::DraftLine>(corners[i], corners[(i + 1) % 4]));
        }
    };
    ring(0, 10);
    ring(from, to);
    const auto holed =
        hz::model::Extrude::exact(profile, hz::draft::SketchPlane(), Vec3(0, 0, 1), 10.0, "plate");
    return holed ? hz::model::facetExact(*holed, FacetResolution{}).solid : nullptr;
}

}  // namespace

// So is one with a hole in it, round the hole.
TEST(FlatFacesTest, AFacetWithAHoleThatIsNotFlatIsDividedRoundIt) {
    const auto facets = holedPlate(4, 6);
    ASSERT_NE(facets, nullptr);
    std::string problem;
    const auto whole = flatFaced(*facets, &problem);
    ASSERT_NE(whole, nullptr) << "flat, it is one face: " << problem;
    EXPECT_EQ(namesOf(whole->faces()), namesOf(facets->faces()));
    cornerAt(*facets, {10, 10, 10}).point.z = 11.0;
    const auto flat = flatFaced(*facets, &problem);
    ASSERT_NE(flat, nullptr) << problem;
    expectFlat(*flat);
    double covered = 0.0;
    int triangles = 0;
    for (const auto& face : flat->faces()) {
        if (face.topoId.tag().find("plate/cap_top/facet:") != 0) continue;
        EXPECT_TRUE(face.innerLoops.empty());
        const auto at = hz::topo::faceVertices(&face);
        ASSERT_EQ(at.size(), 3u);
        const Vec3 a = at[1]->point - at[0]->point, b = at[2]->point - at[0]->point;
        covered += 0.5 * (a.x * b.y - a.y * b.x);
        ++triangles;
    }
    EXPECT_EQ(triangles, 8);
    EXPECT_NEAR(covered, 96.0, 1e-9) << "all of it but the hole, and none of it twice";
}

// A corner that is off where the others are takes no more of the face with it than it must: of a
// disc's rim, the one triangle with the corners beside it.
TEST(FlatFacesTest, OneCornerThatIsOffTakesLittleOfItsFace) {
    std::vector<Vec2> rim;
    for (int k = 0; k < 64; ++k) {
        rim.emplace_back(10 * std::cos(kPi * k / 32), 10 * std::sin(kPi * k / 32));
    }
    const auto facets = plate(rim);
    ASSERT_NE(facets, nullptr);
    const double before = hz::topo::signedVolume(*facets);
    cornerAt(*facets, {10, 0, 10}).point.z = 10.2;
    std::string problem;
    const auto flat = flatFaced(*facets, &problem);
    ASSERT_NE(flat, nullptr) << problem;
    expectFlat(*flat);
    const double ear = 0.5 * (rim[1] - rim[0]).cross(rim[63] - rim[0]);
    EXPECT_NEAR(hz::topo::signedVolume(*flat), before + 0.2 / 3 * std::abs(ear), 1e-9);
}

// One whose outline crosses itself as the plane nearest it shows it bounds nothing that could be
// divided: it is said which, and why.
TEST(FlatFacesTest, AFacetWhoseOutlineCrossesItselfIsRefused) {
    const auto facets = holedPlate(4, 6);
    ASSERT_NE(facets, nullptr);
    cornerAt(*facets, {6, 6, 10}).point = {12, 5, 10.5};  // its hole reaches out of it
    std::string problem;
    EXPECT_EQ(flatFaced(*facets, &problem), nullptr);
    EXPECT_EQ(problem.rfind("face plate/cap_top: it is not flat, and cannot be divided: ", 0), 0u)
        << problem;
}

namespace {

/// A cylinder of radius 5 and height 20 in flat faces, as an import that is not exact is: read from
/// a file, whose faces have B-splines to be cut on.
hz::model::exact::FlatForm flatCylinder() {
    const auto cylinder = hz::model::exact::makeCylinder({}, 5.0, 20.0);
    const auto read = hz::io::StepFormat::fromString(hz::io::StepFormat::toString({&*cylinder}));
    EXPECT_EQ(read.size(), 1u) << hz::io::StepFormat::lastError();
    if (read.size() != 1) return {};
    return hz::model::exact::flatForm(*read.front(),
                                      [](Solid& of) { hz::model::nameEdgesLogically(of); });
}

}  // namespace

// What an import that is not exact becomes: its round faces in facets, by their names, each knowing
// the round face it stands for, and so do the edges between; and the solid is clean.
TEST(FlatFacesTest, ABodyAsReadBecomesFlatFacesThatKnowWhatTheyStandFor) {
    const auto form = flatCylinder();
    ASSERT_NE(form.solid, nullptr) << form.problem;
    EXPECT_EQ(form.problem, "");
    expectFlat(*form.solid);
    int round = 0;
    for (const auto& face : form.solid->faces()) {
        EXPECT_EQ(face.surface, nullptr) << "its plane is all it lies on";
        if (face.analyticSurface == nullptr) continue;
        ++round;
        const auto frame = hz::model::MateGeometry::frameForFace(face);
        ASSERT_TRUE(frame);
        EXPECT_EQ(frame->kind, hz::model::MateFrameKind::Cylindrical);
        EXPECT_NEAR(frame->radius, 5.0, 1e-9);
    }
    EXPECT_GT(round, 8);
}

// Folded flat, each of its faces is sound and none goes through another, but there is no body.
TEST(FlatFacesTest, ABodyThatEnclosesNothingIsRefused) {
    const auto nameEdges = [](Solid& of) { hz::model::nameEdgesLogically(of); };
    const std::vector<Vec2> corners = {{0, 0}, {10, 0}, {0, 10}};
    for (const double thick : {10.0, 1e-3, 0.0}) {
        const auto body = plate(corners);
        ASSERT_NE(body, nullptr);
        for (auto& vertex : body->vertices()) {
            if (vertex.point.z < 5.0) continue;
            const Vec2 middle = (corners[0] + corners[1] + corners[2]) * (1.0 / 3.0);
            vertex.point = {0.5 * (vertex.point.x + middle.x), 0.5 * (vertex.point.y + middle.y),
                            thick};
        }
        for (auto& edge : body->edges()) edge.curve = nullptr;  // those of the plate as it was
        for (auto& face : body->faces()) face.surface = nullptr;
        const auto form = hz::model::exact::flatForm(*body, nameEdges);
        EXPECT_EQ(form.solid != nullptr, thick > 0.0) << thick << ": " << form.problem;
        EXPECT_EQ(form.problem, thick > 0.0 ? "" : "its flat faces enclose nothing") << thick;
    }
}

// A cut, a fillet and a shell make its faces anew: those left of the round ones know them still.
TEST(FlatFacesTest, FacesAnOperationMakesAnewKnowWhatTheyStandFor) {
    const auto form = flatCylinder();
    ASSERT_NE(form.solid, nullptr) << form.problem;
    const auto roundOf = [](const Solid& solid) {
        std::set<std::string> names;
        for (const auto& face : solid.faces()) {
            if (face.analyticSurface == nullptr) continue;
            names.insert(hz::model::withoutPiece(face.topoId.tag()));
        }
        return names;
    };
    const auto before = roundOf(*form.solid);
    ASSERT_GT(before.size(), 8u);
    const auto slot =
        hz::boolean_cases::renamed(hz::model::exact::makeBlock({-1, -20, 8}, {1, 20, 12}), "slot");
    const auto cut =
        hz::model::exact::combine(*form.solid, *slot, hz::model::BooleanType::Subtract);
    ASSERT_EQ(cut.outcome, hz::model::exact::BooleanOutcome::Made) << cut.reason;
    ASSERT_EQ(cut.bodies.size(), 1u);
    EXPECT_EQ(roundOf(*cut.bodies.front()), before);
    EXPECT_GT(cut.bodies.front()->faceCount(), form.solid->faceCount() + 4) << "some in two";
    const auto chordsOf = [](const Solid& solid) {
        std::set<std::string> names;
        for (const auto& edge : solid.edges()) {
            if (edge.analyticCurve != nullptr) names.insert(edge.topoId.tag());
        }
        return names;
    };
    ASSERT_GT(chordsOf(*form.solid).size(), 16u);
    EXPECT_EQ(chordsOf(*cut.bodies.front()), chordsOf(*form.solid));

    hz::topo::TopologyID top;
    for (const auto& face : form.solid->faces()) {
        if (face.exactSurface->normal(0, 0).z * (face.reversed ? -1.0 : 1.0) > 0.5) {
            top = face.topoId;
        }
    }
    const auto shelled = hz::model::exact::shell(*form.solid, 1.0, {top}, "shell_1");
    ASSERT_EQ(shelled.outcome, hz::model::exact::BooleanOutcome::Made) << shelled.reason;
    EXPECT_EQ(roundOf(*shelled.bodies.front()), before);
}
