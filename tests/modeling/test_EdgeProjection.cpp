// Phase 157: an edge of a part drawn straight onto a sketch plane.

#include <gtest/gtest.h>

#include <cmath>
#include <memory>
#include <numbers>
#include <string>
#include <vector>

#include "horizon/drafting/DraftArc.h"
#include "horizon/drafting/DraftCircle.h"
#include "horizon/drafting/DraftLine.h"
#include "horizon/drafting/DraftPolyline.h"
#include "horizon/drafting/SketchPlane.h"
#include "horizon/geometry/Frame.h"
#include "horizon/geometry/curves/Curve3.h"
#include "horizon/modeling/EdgeProjection.h"
#include "horizon/modeling/ExactBoolean.h"
#include "horizon/modeling/ExactPrimitives.h"
#include "horizon/modeling/Extrude.h"
#include "horizon/modeling/Naming.h"
#include "horizon/modeling/PrimitiveFactory.h"

using hz::draft::SketchPlane;
using hz::math::Vec2;
using hz::math::Vec3;
using hz::model::projectEdge;

namespace {

/// The logical name of the first edge of @p solid both of whose ends pass
/// @p test, and whether it has an ideal curve if @p round.
template <typename Test>
std::string edgeWhere(const hz::topo::Solid& solid, Test test, bool round = false) {
    for (const auto& e : solid.edges()) {
        const auto* he = e.halfEdge;
        if (he == nullptr || he->origin == nullptr || he->next == nullptr ||
            he->next->origin == nullptr || !e.topoId.isValid()) {
            continue;
        }
        if (round != (e.analyticCurve != nullptr)) continue;
        if (test(he->origin->point) && test(he->next->origin->point)) {
            return hz::model::wholeEdgeName(e.topoId.tag());
        }
    }
    return {};
}

void expectNear(const Vec2& a, const Vec2& b, const char* what) {
    EXPECT_NEAR(a.x, b.x, 1e-9) << what;
    EXPECT_NEAR(a.y, b.y, 1e-9) << what;
}

/// A D: half a disc of radius 5 on the XY plane, its arc above the x axis,
/// extruded 10 up, named as features name it.
std::unique_ptr<hz::topo::Solid> dShape() {
    std::vector<std::shared_ptr<hz::draft::DraftEntity>> profile{
        std::make_shared<hz::draft::DraftArc>(Vec2(0, 0), 5.0, 0.0, std::numbers::pi),
        std::make_shared<hz::draft::DraftLine>(Vec2(-5, 0), Vec2(5, 0))};
    return hz::model::Extrude::execute(profile, SketchPlane(), Vec3::UnitZ, 10.0, "extrude_9",
                                       hz::model::Extrude::kDefaultSegments, 0.0, nullptr,
                                       hz::model::NamingScheme::Stable);
}

/// A disc of radius 5 about the z axis, 12 high, named as features name it:
/// each rim one curve in chords.
std::unique_ptr<hz::topo::Solid> disc() {
    std::vector<std::shared_ptr<hz::draft::DraftEntity>> profile{
        std::make_shared<hz::draft::DraftCircle>(Vec2(0, 0), 5.0)};
    return hz::model::Extrude::execute(profile, SketchPlane(), Vec3::UnitZ, 12.0, "extrude_8",
                                       hz::model::Extrude::kDefaultSegments, 0.0, nullptr,
                                       hz::model::NamingScheme::Stable);
}

}  // namespace

TEST(EdgeProjectionTest, AStraightEdgeIsALine) {
    const auto box = hz::model::PrimitiveFactory::makeBox(10, 20, 30);
    // The top's edge along x at y = 20.
    const std::string edge =
        edgeWhere(*box, [](const Vec3& p) { return p.z == 30.0 && p.y == 20.0; });
    ASSERT_FALSE(edge.empty());
    const auto entity = projectEdge(*box, edge, SketchPlane());
    const auto* line = dynamic_cast<const hz::draft::DraftLine*>(entity.get());
    ASSERT_NE(line, nullptr);
    EXPECT_NEAR(line->start().y, 20.0, 1e-12);
    EXPECT_NEAR(line->end().y, 20.0, 1e-12);
    EXPECT_NEAR(std::abs(line->end().x - line->start().x), 10.0, 1e-12);
    EXPECT_TRUE(entity->sourceEdge().empty()) << "its caller names the edge";
}

TEST(EdgeProjectionTest, NothingIsDrawnForAnEdgeGoneOrSeenEndOn) {
    const auto box = hz::model::PrimitiveFactory::makeBox(10, 20, 30);
    std::string why;
    EXPECT_EQ(projectEdge(*box, "box/nosuch", SketchPlane(), &why), nullptr);
    EXPECT_EQ(why, "is not there");
    // An upright edge, seen from above.
    const std::string upright =
        edgeWhere(*box, [](const Vec3& p) { return p.x == 0.0 && p.y == 0.0; });
    ASSERT_FALSE(upright.empty());
    EXPECT_EQ(projectEdge(*box, upright, SketchPlane(), &why), nullptr);
    EXPECT_EQ(why, "is seen end on");
}

TEST(EdgeProjectionTest, ARimIsACircleSeenSquareOnAndALineSeenEdgeOn) {
    const auto cylinder = disc();
    ASSERT_NE(cylinder, nullptr);
    const std::string rim = edgeWhere(
        *cylinder, [](const Vec3& p) { return std::abs(p.z - 12.0) < 1e-12; }, true);
    ASSERT_FALSE(rim.empty());

    const auto above =
        projectEdge(*cylinder, rim, SketchPlane(Vec3(1, 2, 40), Vec3::UnitZ, Vec3::UnitX));
    const auto* circle = dynamic_cast<const hz::draft::DraftCircle*>(above.get());
    ASSERT_NE(circle, nullptr) << "the whole rim, round";
    expectNear(circle->center(), Vec2(-1, -2), "about the axis, in the plane's own terms");
    EXPECT_NEAR(circle->radius(), 5.0, 1e-9);

    // From the front (the XZ plane): the rim is a line across the top.
    const auto front =
        projectEdge(*cylinder, rim, SketchPlane(Vec3::Zero, Vec3(0, -1, 0), Vec3::UnitX));
    const auto* line = dynamic_cast<const hz::draft::DraftLine*>(front.get());
    ASSERT_NE(line, nullptr) << "seen edge on";
    EXPECT_NEAR(std::abs(line->end().x - line->start().x), 10.0, 1e-9);
    EXPECT_NEAR(line->start().y, 12.0, 1e-9);

    // At a slant: an ellipse, drawn through the chords' ends.
    const double c = std::cos(std::numbers::pi / 6.0);
    const double s = std::sin(std::numbers::pi / 6.0);
    const auto slant =
        projectEdge(*cylinder, rim, SketchPlane(Vec3::Zero, Vec3(0, -s, c), Vec3::UnitX));
    const auto* polyline = dynamic_cast<const hz::draft::DraftPolyline*>(slant.get());
    ASSERT_NE(polyline, nullptr);
    EXPECT_TRUE(polyline->closed());
}

TEST(EdgeProjectionTest, AnArcRunsCounterclockwiseFromItsStart) {
    const auto d = dShape();
    ASSERT_NE(d, nullptr);
    const std::string top = edgeWhere(
        *d, [](const Vec3& p) { return std::abs(p.z - 10.0) < 1e-12; }, true);
    ASSERT_FALSE(top.empty());
    const auto entity = projectEdge(*d, top, SketchPlane());
    const auto* arc = dynamic_cast<const hz::draft::DraftArc*>(entity.get());
    ASSERT_NE(arc, nullptr) << top;
    expectNear(arc->center(), Vec2(0, 0), "centre");
    EXPECT_NEAR(arc->radius(), 5.0, 1e-9);
    expectNear(arc->startPoint(), Vec2(5, 0), "from the right");
    expectNear(arc->endPoint(), Vec2(-5, 0), "over the top to the left");

    // Seen from below (the plane facing down, so its y axis is the world's
    // -y), the arc is below the plane's x axis, and still counterclockwise
    // from its start: its middle is where the arc is.
    const auto below = projectEdge(*d, top, SketchPlane(Vec3::Zero, Vec3(0, 0, -1), Vec3::UnitX));
    const auto* flipped = dynamic_cast<const hz::draft::DraftArc*>(below.get());
    ASSERT_NE(flipped, nullptr);
    double sweep = flipped->endAngle() - flipped->startAngle();
    if (sweep <= 0.0) sweep += 2.0 * std::numbers::pi;
    EXPECT_NEAR(sweep, std::numbers::pi, 1e-9) << "half a turn, not the other half";
    const double middle = flipped->startAngle() + sweep / 2.0;
    EXPECT_NEAR(flipped->center().y + flipped->radius() * std::sin(middle), -5.0, 1e-9);
}

// The edges of exact bodies: a rim is its own circle, whatever its facets; seen at a slant a
// polyline of 32 to the turn through points of it, as its facets' was; and one between faces
// another took in, flush with it, is found by the name it had.
TEST(EdgeProjectionTest, AnExactRimIsItsOwnCircle) {
    namespace exact = hz::model::exact;
    using hz::model::BooleanType;
    const auto named = [](std::unique_ptr<hz::topo::Solid> solid, const std::string& feature) {
        hz::model::scopeToFeature(*solid, feature);
        hz::model::nameEdgesLogically(*solid);
        return solid;
    };
    const auto at = [](double x, double y, double z) {
        return hz::geo::Frame::fromAxis(Vec3(x, y, z), Vec3::UnitZ, Vec3::UnitX);
    };
    const auto rimAt = [](const hz::topo::Solid& solid, double z) {
        for (const auto& edge : solid.edges()) {
            if (edge.exactCurve && edge.exactCurve->kind() == hz::geo::CurveKind::Circle &&
                std::abs(edge.halfEdge->origin->point.z - z) < 1e-9) {
                return hz::model::wholeEdgeName(edge.topoId.tag());
            }
        }
        return std::string();
    };
    const auto plate = named(exact::makeBlock({0, 0, 0}, {40, 30, 10}), "plate");
    const auto bored = exact::combine(
        *plate, *named(exact::makeCylinder(at(12, 9, -1), 4.5, 12), "bore"), BooleanType::Subtract);
    ASSERT_EQ(bored.bodies.size(), 1U) << bored.reason;
    const std::vector<const hz::topo::Solid*> part{bored.bodies[0].get()};
    const std::string rim = rimAt(*part[0], 10);
    ASSERT_FALSE(rim.empty());
    std::string why;
    const auto drawn = std::dynamic_pointer_cast<hz::draft::DraftCircle>(
        projectEdge(part, rim, SketchPlane(), &why));
    ASSERT_NE(drawn, nullptr) << why;
    expectNear(drawn->center(), {12, 9}, "the bore's own centre");
    EXPECT_NEAR(drawn->radius(), 4.5, 1e-12);

    const SketchPlane slanted(Vec3(0, 0, 0), Vec3(0, 0.6, 0.8), Vec3(1, 0, 0));
    const auto seen =
        std::dynamic_pointer_cast<hz::draft::DraftPolyline>(projectEdge(part, rim, slanted, &why));
    ASSERT_NE(seen, nullptr) << why;
    EXPECT_TRUE(seen->closed());
    EXPECT_EQ(seen->points().size(), 32U);
    for (const Vec2& p : seen->points()) {
        const Vec3 on = slanted.localToWorld(p);
        // Back along the plane's normal to z = 10.
        const Vec3 there = on + Vec3(0, 0.6, 0.8) * ((10.0 - on.z) / 0.8);
        EXPECT_NEAR(std::hypot(there.x - 12.0, there.y - 9.0), 4.5, 1e-9);
    }

    // A boss set on the plate, flush with a block beside it: its foot's name is its own still.
    const auto joined = exact::combine(
        *plate, *named(exact::makeCylinder(at(28, 15, 10), 5, 6), "boss"), BooleanType::Union);
    ASSERT_EQ(joined.bodies.size(), 1U) << joined.reason;
    const auto beside = named(exact::makeBlock({40, 0, 0}, {60, 30, 10}), "beside");
    const auto both = exact::combine(*beside, *joined.bodies[0], BooleanType::Union);
    ASSERT_EQ(both.bodies.size(), 1U) << both.reason;
    const std::string foot = rimAt(*joined.bodies[0], 10);
    ASSERT_NE(foot.find("plate/"), std::string::npos) << foot;
    const auto footDrawn = std::dynamic_pointer_cast<hz::draft::DraftCircle>(
        projectEdge({both.bodies[0].get()}, foot, SketchPlane(), &why));
    ASSERT_NE(footDrawn, nullptr) << foot << ": " << why;
    expectNear(footDrawn->center(), {28, 15}, "the boss's foot");
    EXPECT_NEAR(footDrawn->radius(), 5.0, 1e-12);
}
