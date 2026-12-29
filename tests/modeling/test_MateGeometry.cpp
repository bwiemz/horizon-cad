#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <memory>
#include <numbers>
#include <optional>
#include <string>
#include <vector>

#include "horizon/drafting/DraftCircle.h"
#include "horizon/drafting/DraftLine.h"
#include "horizon/drafting/SketchPlane.h"
#include "horizon/geometry/Frame.h"
#include "horizon/geometry/curves/AnalyticCurves.h"
#include "horizon/geometry/curves/NurbsCurve.h"
#include "horizon/geometry/surfaces/NurbsSurface.h"
#include "horizon/modeling/AssemblySolver.h"
#include "horizon/modeling/EdgeProjection.h"
#include "horizon/modeling/ExactBoolean.h"
#include "horizon/modeling/ExactPrimitives.h"
#include "horizon/modeling/Extrude.h"
#include "horizon/modeling/Faceting.h"
#include "horizon/modeling/MateGeometry.h"
#include "horizon/modeling/Naming.h"
#include "horizon/modeling/Pattern.h"
#include "horizon/modeling/PrimitiveFactory.h"
#include "horizon/topology/Solid.h"

using namespace hz::model;
using hz::math::Mat4;
using hz::math::Vec3;
using hz::topo::TopologyID;

// ---------------------------------------------------------------------------
// FindFaceByExactId
// ---------------------------------------------------------------------------

TEST(MateGeometryTest, FindFaceByExactId) {
    auto box = PrimitiveFactory::makeBox(10, 20, 30);
    ASSERT_NE(box, nullptr);

    const auto* top = MateGeometry::findFace(*box, TopologyID::make("box", "top"));
    ASSERT_NE(top, nullptr);
    EXPECT_EQ(top->topoId.tag(), "box/top");

    EXPECT_EQ(MateGeometry::findFace(*box, TopologyID::make("box", "nonexistent")), nullptr);
    EXPECT_EQ(MateGeometry::findFace(*box, TopologyID()), nullptr);
}

// ---------------------------------------------------------------------------
// PlanarFrameFromBoxFace
// ---------------------------------------------------------------------------

TEST(MateGeometryTest, PlanarFrameFromBoxFace) {
    auto box = PrimitiveFactory::makeBox(10, 20, 30);
    ASSERT_NE(box, nullptr);

    const auto* top = MateGeometry::findFace(*box, TopologyID::make("box", "top"));
    ASSERT_NE(top, nullptr);

    auto frame = MateGeometry::frameForFace(*top);
    if (!frame) FAIL() << "no frame";
    EXPECT_EQ(frame->kind, MateFrameKind::Planar);
    // The top face normal is +Z (or -Z depending on construction); the plane
    // must be at z = 30 either way.
    EXPECT_NEAR(std::abs(frame->direction.z), 1.0, 1e-9);
    EXPECT_NEAR(frame->origin.z, 30.0, 1e-9);
}

// ---------------------------------------------------------------------------
// CylindricalFrameFromCylinderFace
// ---------------------------------------------------------------------------

TEST(MateGeometryTest, CylindricalFrameFromCylinderFace) {
    auto cyl = PrimitiveFactory::makeCylinder(5.0, 12.0);
    ASSERT_NE(cyl, nullptr);

    // The lateral surface is built as four quarter-cylinder patches.
    const auto* lateral = MateGeometry::findFace(*cyl, TopologyID::make("cylinder", "side0"));
    ASSERT_NE(lateral, nullptr);

    auto frame = MateGeometry::frameForFace(*lateral);
    if (!frame) FAIL() << "no frame";
    EXPECT_EQ(frame->kind, MateFrameKind::Cylindrical);
    EXPECT_NEAR(std::abs(frame->direction.z), 1.0, 1e-6);
    EXPECT_NEAR(frame->radius, 5.0, 1e-6);
    EXPECT_NEAR(frame->origin.x, 0.0, 1e-6);
    EXPECT_NEAR(frame->origin.y, 0.0, 1e-6);
}

// ---------------------------------------------------------------------------
// TransformedFrame
// ---------------------------------------------------------------------------

TEST(MateGeometryTest, TransformedFrame) {
    MateFrame frame;
    frame.kind = MateFrameKind::Planar;
    frame.origin = Vec3(1, 0, 0);
    frame.direction = Vec3(0, 0, 1);

    Mat4 move = Mat4::translation(Vec3(0, 0, 5)) * Mat4::rotationX(std::numbers::pi / 2.0);
    MateFrame placed = frame.transformed(move);

    // Right-handed rotation about X maps +Z to -Y; the origin rotates then
    // translates.
    EXPECT_NEAR(placed.direction.y, -1.0, 1e-9);
    EXPECT_NEAR(placed.origin.x, 1.0, 1e-9);
    EXPECT_NEAR(placed.origin.z, 5.0, 1e-9);
}

// ---------------------------------------------------------------------------
// Phase 160: spheres, cones and edges
// ---------------------------------------------------------------------------

namespace {

/// The frame of the first face of @p solid with an ideal surface.
std::optional<MateFrame> curvedFrame(const hz::topo::Solid& solid) {
    for (const auto& face : solid.faces()) {
        if (face.analyticSurface) return MateGeometry::frameForFace(face);
    }
    return std::nullopt;
}

}  // namespace

TEST(MateGeometryTest, ASphereIsItsCentreAndRadius) {
    const auto ball = PrimitiveFactory::makeSphere(4.0);
    ASSERT_NE(ball, nullptr);
    const auto frame = curvedFrame(*ball);
    if (!frame) FAIL() << "no frame";
    EXPECT_EQ(frame->kind, MateFrameKind::Spherical);
    EXPECT_NEAR(frame->origin.length(), 0.0, 1e-6);
    EXPECT_NEAR(frame->radius, 4.0, 1e-6);
}

TEST(MateGeometryTest, AConeIsItsApexAxisAndHalfAngle) {
    // 4 at the bottom, 2 at the top, 6 high: its apex 12 up, where it would
    // come to a point.
    const auto cone = PrimitiveFactory::makeCone(4.0, 2.0, 6.0);
    ASSERT_NE(cone, nullptr);
    const auto frame = curvedFrame(*cone);
    if (!frame) FAIL() << "no frame";
    EXPECT_EQ(frame->kind, MateFrameKind::Conical);
    EXPECT_NEAR(frame->origin.x, 0.0, 1e-6);
    EXPECT_NEAR(frame->origin.y, 0.0, 1e-6);
    EXPECT_NEAR(frame->origin.z, 12.0, 1e-6);
    EXPECT_NEAR(frame->direction.z, -1.0, 1e-6) << "from the apex into the cone";
    EXPECT_NEAR(frame->angle, std::atan(1.0 / 3.0), 1e-6);
}

// The ends of a tapered bar, 40 long and as narrow as may be, are of one cone. Their normals lie
// within the tolerance of a plane when the bar is 6 wide or less, as a cylinder's do, and the mate
// was put on one, tilted, that touches neither end.
TEST(MateGeometryTest, ANarrowPieceOfAConeIsItsCone) {
    const auto cone = hz::model::exact::makeCone(
        hz::geo::Frame::fromAxis(Vec3(0, 0, 0), Vec3(0, 0, 1)), 20.0, 17.0, 20.0);
    for (const double wide : {12.0, 8.0, 6.0, 4.0, 2.0}) {
        SCOPED_TRACE(wide);
        const auto slab =
            hz::model::exact::makeBlock(Vec3(-30, -wide / 2, -5), Vec3(30, wide / 2, 55));
        const auto bar = hz::model::exact::combine(*cone, *slab, hz::model::BooleanType::Intersect);
        ASSERT_EQ(bar.bodies.size(), 1u) << bar.reason;
        const auto facets = hz::model::facetExact(*bar.bodies.front(), hz::model::FacetPlan{});
        ASSERT_NE(facets.solid, nullptr) << facets.error;
        int round = 0;
        for (const auto& face : facets.solid->faces()) {
            if (face.analyticSurface == nullptr) continue;
            const auto frame = MateGeometry::frameForFace(face);
            if (!frame) FAIL() << face.topoId.tag();
            ++round;
            EXPECT_EQ(frame->kind, MateFrameKind::Conical);
            EXPECT_NEAR(frame->origin.x, 0.0, 1e-6);
            EXPECT_NEAR(frame->origin.y, 0.0, 1e-6);
            EXPECT_NEAR(frame->origin.z, 400.0 / 3.0, 1e-5);
            EXPECT_NEAR(frame->direction.z, -1.0, 1e-9);
        }
        EXPECT_GE(round, 2);
    }
}

TEST(MateGeometryTest, AStraightEdgeIsALineAndARoundOneACircle) {
    const auto box = PrimitiveFactory::makeBox(10, 20, 30);
    std::string upright;
    for (const auto& e : box->edges()) {
        const auto* he = e.halfEdge;
        if (he == nullptr || he->origin == nullptr || he->next == nullptr) continue;
        const Vec3 a = he->origin->point;
        const Vec3 b = he->next->origin->point;
        if (a.x == 10.0 && b.x == 10.0 && a.y == 20.0 && b.y == 20.0) {
            upright = wholeEdgeName(e.topoId.tag());
        }
    }
    ASSERT_FALSE(upright.empty());
    const auto line = MateGeometry::frameForEdge(*box, upright);
    if (!line) FAIL() << "no line";
    EXPECT_EQ(line->kind, MateFrameKind::Line);
    EXPECT_NEAR(std::abs(line->direction.z), 1.0, 1e-12);
    EXPECT_NEAR(line->origin.x, 10.0, 1e-12);
    EXPECT_NEAR(line->origin.y, 20.0, 1e-12);

    // A disc's rim, named as features name it: one curve in chords.
    std::vector<std::shared_ptr<hz::draft::DraftEntity>> profile{
        std::make_shared<hz::draft::DraftCircle>(hz::math::Vec2(1, 2), 5.0)};
    const auto disc =
        Extrude::execute(profile, hz::draft::SketchPlane(), Vec3::UnitZ, 12.0, "extrude_7",
                         Extrude::kDefaultSegments, 0.0, nullptr, NamingScheme::Stable);
    ASSERT_NE(disc, nullptr);
    std::string rim;
    for (const auto& e : disc->edges()) {
        const auto* he = e.halfEdge;
        if (e.analyticCurve && he != nullptr && he->origin != nullptr &&
            std::abs(he->origin->point.z - 12.0) < 1e-9) {
            rim = wholeEdgeName(e.topoId.tag());
        }
    }
    ASSERT_FALSE(rim.empty());
    const auto circle = MateGeometry::frameForEdge(*disc, rim);
    if (!circle) FAIL() << "no circle";
    EXPECT_EQ(circle->kind, MateFrameKind::Circle);
    EXPECT_NEAR(circle->origin.x, 1.0, 1e-6);
    EXPECT_NEAR(circle->origin.y, 2.0, 1e-6);
    EXPECT_NEAR(circle->origin.z, 12.0, 1e-6);
    EXPECT_NEAR(circle->radius, 5.0, 1e-6);
    EXPECT_NEAR(std::abs(circle->direction.z), 1.0, 1e-9);

    EXPECT_FALSE(MateGeometry::frameForEdge(*box, "box/nosuch").has_value());
}

// ---------------------------------------------------------------------------
// A flat face's frame faces out of its part
// ---------------------------------------------------------------------------

namespace {

/// Each flat face of @p solid: its frame's direction leads out of the part,
/// away from @p inside.
void expectEveryFlatFaceFacesOut(const hz::topo::Solid& solid, const Vec3& inside) {
    for (const auto& face : solid.faces()) {
        const auto frame = MateGeometry::frameForFace(face);
        if (!frame || frame->kind != MateFrameKind::Planar) continue;
        EXPECT_GT(frame->direction.dot(frame->origin - inside), 0.0) << face.topoId.tag();
    }
}

MateFrame faceFrame(const hz::topo::Solid& solid, const std::string& tag) {
    const auto* face = MateGeometry::findFace(solid, TopologyID::fromTag(tag));
    EXPECT_NE(face, nullptr) << tag;
    const auto frame = face != nullptr ? MateGeometry::frameForFace(*face) : std::nullopt;
    EXPECT_TRUE(frame.has_value()) << tag;
    return frame.value_or(MateFrame{});
}

}  // namespace

// Its direction followed the way its surface was laid out, not the part: a
// box's bottom, back and left faces, an extrusion's bottom cap and the sides
// of a profile drawn clockwise faced into it.
TEST(MateGeometryTest, AFlatFaceFacesOutOfItsPart) {
    expectEveryFlatFaceFacesOut(*PrimitiveFactory::makeBox(10, 10, 10), Vec3(5, 5, 5));
    expectEveryFlatFaceFacesOut(*PrimitiveFactory::makeCylinder(3, 10), Vec3(0, 0, 5));

    std::vector<std::shared_ptr<hz::draft::DraftEntity>> clockwise;
    const std::vector<hz::math::Vec2> corners{{0, 0}, {0, 4}, {6, 4}, {6, 0}};
    for (size_t i = 0; i < corners.size(); ++i) {
        clockwise.push_back(
            std::make_shared<hz::draft::DraftLine>(corners[i], corners[(i + 1) % corners.size()]));
    }
    const auto prism =
        Extrude::execute(clockwise, hz::draft::SketchPlane(), Vec3::UnitZ, 2.0, "prism");
    ASSERT_NE(prism, nullptr);
    expectEveryFlatFaceFacesOut(*prism, Vec3(3, 2, 1));

    // A part far from the origin for its size, where measuring its winding
    // about the origin rounded the wrong way.
    const Mat4 far =
        Mat4::translation(Vec3(3e6, 7e6, 1e6)) * Mat4::rotationX(0.3) * Mat4::rotationZ(0.7);
    const auto moved = Pattern::transformed(*PrimitiveFactory::makeBox(1, 1, 1), far);
    expectEveryFlatFaceFacesOut(*moved, far.transformPoint(Vec3(0.5, 0.5, 0.5)));
}

// Mates on the faces of real parts, so on their frames as the assembly reads
// them: a cylinder tangent to a box's left face went inside the box, and a
// distance from it was measured into the box.
TEST(MateGeometryTest, MatesOnFlatFacesKeepThePartsOutsideEachOther) {
    const auto box = PrimitiveFactory::makeBox(10, 10, 10);
    const auto cylinder = PrimitiveFactory::makeCylinder(3, 10);
    SolverComponent base;
    base.id = 1;
    base.grounded = true;
    SolverComponent other;
    other.id = 2;
    AssemblySolver solver;

    SolverMate tangent;
    tangent.type = MateType::Tangent;
    tangent.componentA = 1;
    tangent.componentB = 2;
    tangent.frameA = faceFrame(*box, "box/left");
    tangent.frameB = faceFrame(*cylinder, "cylinder/side0");
    other.transform = Mat4::translation(Vec3(-20, 5, 0));
    auto result = solver.solve({base, other}, {tangent});
    ASSERT_EQ(result.status, AssemblySolveStatus::Success) << result.message;
    const MateFrame axis = tangent.frameB.transformed(result.transforms.at(2));
    EXPECT_NEAR(axis.origin.x, -3.0, 1e-6) << "the cylinder beside the box, not in it";

    // Another box 2 to the left of the first: its right face 2 out from the
    // first's left face.
    SolverMate apart;
    apart.type = MateType::Distance;
    apart.componentA = 1;
    apart.componentB = 2;
    apart.frameA = faceFrame(*box, "box/left");
    apart.frameB = faceFrame(*box, "box/right");
    apart.value = 2.0;
    other.transform = Mat4::translation(Vec3(-30, 0, 0));
    result = solver.solve({base, other}, {apart});
    ASSERT_EQ(result.status, AssemblySolveStatus::Success) << result.message;
    EXPECT_NEAR(apart.frameB.transformed(result.transforms.at(2)).origin.x, -2.0, 1e-6);

    // A bottom at 180 degrees to a top: the faces turned to each other, the
    // second box upright on the first, not upside down.
    SolverMate facing;
    facing.type = MateType::Angle;
    facing.componentA = 1;
    facing.componentB = 2;
    facing.frameA = faceFrame(*box, "box/top");
    facing.frameB = faceFrame(*box, "box/bottom");
    facing.value = std::numbers::pi;
    other.transform = Mat4::translation(Vec3(0, 0, 20)) * Mat4::rotationX(0.3);
    result = solver.solve({base, other}, {facing});
    ASSERT_EQ(result.status, AssemblySolveStatus::Success) << result.message;
    const MateFrame top = faceFrame(*box, "box/top").transformed(result.transforms.at(2));
    EXPECT_NEAR(top.direction.z, 1.0, 1e-6) << "upright";
}

// ---------------------------------------------------------------------------
// An exact part: its faces and edges are what they are, each of them whole
// ---------------------------------------------------------------------------

namespace {

namespace exact = hz::model::exact;

/// A frame that lies along none of the axes.
hz::geo::Frame leaning() {
    return hz::geo::Frame::fromAxis(Vec3(3, -4, 5), Vec3(1, 2, 2).normalized(),
                                    Vec3(2, 1, -2).normalized());
}

/// How far @p p is from the line through @p on along @p way, a unit vector.
double offLine(const Vec3& p, const Vec3& on, const Vec3& way) {
    return (p - on).cross(way).length();
}

/// The name of the edge of @p solid that is a circle of radius @p r; empty where there is none.
std::string rimOf(const hz::topo::Solid& solid, double r) {
    for (const auto& e : solid.edges()) {
        const auto* circle = dynamic_cast<const hz::geo::CircleCurve*>(e.exactCurve.get());
        if (circle != nullptr && std::abs(circle->radius() - r) < 1e-12) {
            return wholeEdgeName(e.topoId.tag());
        }
    }
    return {};
}

}  // namespace

TEST(MateGeometryTest, AnExactRoundFaceIsItsOwnAxisAndRadius) {
    const hz::geo::Frame at = leaning();
    const auto cylinder = exact::makeCylinder(at, 2.5, 12.0);
    ASSERT_NE(cylinder, nullptr);
    const MateFrame side = faceFrame(*cylinder, "cylinder/side");
    EXPECT_EQ(side.kind, MateFrameKind::Cylindrical);
    EXPECT_NEAR(side.radius, 2.5, 1e-12);
    EXPECT_NEAR(side.direction.dot(at.z), 1.0, 1e-12) << "the way the cylinder's own axis points";
    EXPECT_NEAR(offLine(side.origin, at.origin, at.z), 0.0, 1e-12);

    const auto ball = exact::makeSphere(at, 4.0);
    ASSERT_NE(ball, nullptr);
    const MateFrame round = faceFrame(*ball, "sphere/band");
    EXPECT_EQ(round.kind, MateFrameKind::Spherical);
    EXPECT_NEAR((round.origin - at.origin).length(), 0.0, 1e-12);
    EXPECT_NEAR(round.radius, 4.0, 1e-12);

    // 4 at the bottom and 2 at the top, 6 high; and the other way round. The apex is 12 along the
    // axis, or 12 below the top, and the cone opens away from it.
    for (const bool isWideAbove : {false, true}) {
        const auto cone =
            isWideAbove ? exact::makeCone(at, 2.0, 4.0, 6.0) : exact::makeCone(at, 4.0, 2.0, 6.0);
        ASSERT_NE(cone, nullptr);
        const MateFrame taper = faceFrame(*cone, "cone/side");
        EXPECT_EQ(taper.kind, MateFrameKind::Conical);
        const Vec3 apex = at.origin + at.z * (isWideAbove ? -6.0 : 12.0);
        EXPECT_NEAR((taper.origin - apex).length(), 0.0, 1e-11);
        EXPECT_NEAR(taper.direction.dot(at.z), isWideAbove ? 1.0 : -1.0, 1e-12) << "into the cone";
        EXPECT_NEAR(taper.angle, std::atan2(2.0, 6.0), 1e-12);
    }

    // A ring is none of these.
    const auto ring = exact::makeTorus(at, 10.0, 2.0);
    ASSERT_NE(ring, nullptr);
    EXPECT_FALSE(MateGeometry::frameForFace(ring->faces().front()).has_value());
}

TEST(MateGeometryTest, AHolesWallIsItsAxisAndTheFaceItIsInFacesOut) {
    const auto plate = exact::makePlateWithHole({0, 0, 0}, {40, 30, 8}, {12, 9}, 3.0);
    ASSERT_NE(plate, nullptr);
    const MateFrame wall = faceFrame(*plate, "hole/wall");
    EXPECT_EQ(wall.kind, MateFrameKind::Cylindrical);
    EXPECT_NEAR(wall.radius, 3.0, 1e-12);
    EXPECT_NEAR(offLine(wall.origin, {12, 9, 0}, Vec3::UnitZ), 0.0, 1e-12);
    int flat = 0;
    for (const auto& face : plate->faces()) {
        const auto frame = MateGeometry::frameForFace(face);
        if (!frame || frame->kind != MateFrameKind::Planar) continue;
        ++flat;
        // Out of the plate, from a point on the face.
        const Vec3 in = Vec3(20, 15, 4) - frame->origin;
        EXPECT_LT(in.dot(frame->direction), -1.0) << face.topoId.tag();
        const double off = std::min({std::abs(frame->origin.x), std::abs(frame->origin.x - 40.0),
                                     std::abs(frame->origin.y), std::abs(frame->origin.y - 30.0),
                                     std::abs(frame->origin.z), std::abs(frame->origin.z - 8.0)});
        EXPECT_NEAR(off, 0.0, 1e-12) << face.topoId.tag();
    }
    EXPECT_EQ(flat, 6);
}

// An imported part may hold a cylinder as a B-spline, and one that is swept freely is no cylinder.
TEST(MateGeometryTest, AFittedFaceIsWhatItsShapeIs) {
    const auto cylinder = exact::makeCylinder(leaning(), 2.5, 12.0);
    ASSERT_NE(cylinder, nullptr);
    hz::topo::Face* side = nullptr;
    for (auto& face : cylinder->faces()) {
        if (face.topoId.tag() == "cylinder/side") side = &face;
    }
    ASSERT_NE(side, nullptr);
    const Vec3 axis = leaning().z;
    side->exactSurface = std::make_shared<hz::geo::NurbsSurface>(
        hz::geo::NurbsSurface::makeCylinder(leaning().origin, axis, 2.5, 12.0));
    const auto held = MateGeometry::frameForFace(*side);
    if (!held) FAIL() << "no frame for a cylinder held as a B-spline";
    EXPECT_EQ(held->kind, MateFrameKind::Cylindrical);
    EXPECT_NEAR(held->radius, 2.5, 1e-9);
    EXPECT_NEAR(std::abs(held->direction.dot(axis)), 1.0, 1e-9);
    EXPECT_NEAR(offLine(held->origin, leaning().origin, axis), 0.0, 1e-6);

    const hz::geo::NurbsCurve bend({Vec3(0, 0, 0), Vec3(4, 6, 0), Vec3(9, -5, 0), Vec3(12, 2, 0)},
                                   {1, 1, 1, 1}, {0, 0, 0, 0, 1, 1, 1, 1}, 3);
    side->exactSurface = std::make_shared<hz::geo::NurbsSurface>(
        hz::geo::NurbsSurface::makeExtrusion(bend, Vec3(0, 0, 5)));
    EXPECT_FALSE(MateGeometry::frameForFace(*side).has_value());
    // A flat one is a plane.
    side->exactSurface = std::make_shared<hz::geo::NurbsSurface>(
        hz::geo::NurbsSurface::makePlane(leaning().origin, leaning().x, leaning().y, 5.0, 5.0));
    const auto flat = MateGeometry::frameForFace(*side);
    if (!flat) FAIL() << "no frame for a plane held as a B-spline";
    EXPECT_EQ(flat->kind, MateFrameKind::Planar);
    EXPECT_NEAR(std::abs(flat->direction.dot(axis)), 1.0, 1e-9);
}

TEST(MateGeometryTest, AnExactEdgeIsItsOwnLineOrCircle) {
    const hz::geo::Frame at = leaning();
    const auto cylinder = exact::makeCylinder(at, 2.5, 12.0);
    ASSERT_NE(cylinder, nullptr);
    nameEdgesLogically(*cylinder);
    // One edge all the way round, with one corner.
    const auto rim = MateGeometry::frameForEdge(*cylinder, rimOf(*cylinder, 2.5));
    if (!rim) FAIL() << "no circle";
    EXPECT_EQ(rim->kind, MateFrameKind::Circle);
    EXPECT_NEAR(rim->radius, 2.5, 1e-12);
    EXPECT_NEAR(offLine(rim->origin, at.origin, at.z), 0.0, 1e-12);
    EXPECT_NEAR(std::abs(rim->direction.dot(at.z)), 1.0, 1e-12);

    const auto box = exact::makeBox(at, 10, 20, 30);
    ASSERT_NE(box, nullptr);
    nameEdgesLogically(*box);
    int lines = 0;
    for (const auto& e : box->edges()) {
        const auto line = MateGeometry::frameForEdge(*box, wholeEdgeName(e.topoId.tag()));
        if (!line) {
            ADD_FAILURE() << "no line for " << e.topoId.tag();
            continue;
        }
        EXPECT_EQ(line->kind, MateFrameKind::Line);
        for (const Vec3& end : {e.halfEdge->origin->point, e.halfEdge->next->origin->point}) {
            EXPECT_NEAR(offLine(end, line->origin, line->direction), 0.0, 1e-11);
        }
        ++lines;
    }
    EXPECT_EQ(lines, 12);

    // A bore through a slanting face ends in an ellipse, which is neither.
    auto drill = exact::makeCylinder(
        hz::geo::Frame::fromAxis(Vec3(0, 0, -20), Vec3::UnitZ, Vec3::UnitX), 3.0, 40.0);
    scopeToFeature(*drill, "drill");
    nameEdgesLogically(*drill);
    auto slab = exact::makeBox(
        hz::geo::Frame::fromAxis(Vec3(-20, -20, 0), Vec3(1, 0, 3).normalized(), Vec3(3, 0, -1)), 40,
        40, 5);
    scopeToFeature(*slab, "slab");
    nameEdgesLogically(*slab);
    const auto bored = exact::combine(*slab, *drill, BooleanType::Subtract);
    ASSERT_EQ(bored.bodies.size(), 1U) << bored.reason;
    int ovals = 0;
    for (const auto& e : bored.bodies[0]->edges()) {
        if (dynamic_cast<const hz::geo::EllipseCurve*>(e.exactCurve.get()) == nullptr) continue;
        ++ovals;
        EXPECT_FALSE(MateGeometry::frameForEdge(*bored.bodies[0], wholeEdgeName(e.topoId.tag()))
                         .has_value());
    }
    EXPECT_GE(ovals, 2);
}

// A flat cut along a pin meets its round side in two lines that go by one name: a mate on it has no
// one line to be on. Four points are on a circle, which it was taken for.
TEST(MateGeometryTest, TwoLinesOfOneNameAreNoLine) {
    auto pin = exact::makeCylinder(hz::geo::Frame{}, 5.0, 10.0);
    scopeToFeature(*pin, "pin");
    nameEdgesLogically(*pin);
    auto saw = exact::makeBlock({3, -20, -1}, {20, 20, 11});
    scopeToFeature(*saw, "saw");
    nameEdgesLogically(*saw);
    const auto cut = exact::combine(*pin, *saw, BooleanType::Subtract);
    ASSERT_EQ(cut.bodies.size(), 1U) << cut.reason;
    int sides = 0;
    for (const auto& e : cut.bodies[0]->edges()) {
        const Vec3 a = e.halfEdge->origin->point, b = e.halfEdge->next->origin->point;
        if (std::abs((b - a).z) < 9.0 || std::abs(a.x - 3.0) > 1e-9) continue;
        ++sides;
        EXPECT_FALSE(
            MateGeometry::frameForEdge(*cut.bodies[0], wholeEdgeName(e.topoId.tag())).has_value())
            << e.topoId.tag();
    }
    EXPECT_EQ(sides, 2);
}
