// Phase 157: an edge of a part drawn straight onto a sketch plane.

#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <memory>
#include <numbers>
#include <set>
#include <string>
#include <utility>
#include <vector>

#include "ExactShapes.h"
#include "SketchSplines.h"
#include "horizon/drafting/DraftArc.h"
#include "horizon/drafting/DraftCircle.h"
#include "horizon/drafting/DraftEllipse.h"
#include "horizon/drafting/DraftLine.h"
#include "horizon/drafting/DraftPolyline.h"
#include "horizon/drafting/DraftSpline.h"
#include "horizon/drafting/SketchPlane.h"
#include "horizon/geometry/Frame.h"
#include "horizon/geometry/curves/Curve3.h"
#include "horizon/geometry/curves/NurbsCurve.h"
#include "horizon/modeling/EdgeProjection.h"
#include "horizon/modeling/ExactBoolean.h"
#include "horizon/modeling/ExactPrimitives.h"
#include "horizon/modeling/Extrude.h"
#include "horizon/modeling/FacePlane.h"
#include "horizon/modeling/MassProperties.h"
#include "horizon/modeling/Naming.h"
#include "horizon/modeling/PartPicks.h"
#include "horizon/modeling/PrimitiveFactory.h"
#include "horizon/topology/ExactTolerance.h"
#include "horizon/topology/ExactValidator.h"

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

/// How far @p entity, an ellipse or a spline, passes @p place at.
double farFrom(const hz::draft::DraftEntity& entity, const Vec2& place) {
    if (const auto* ellipse = dynamic_cast<const hz::draft::DraftEllipse*>(&entity)) {
        return ellipse->distanceTo(place);
    }
    const auto* spline = dynamic_cast<const hz::draft::DraftSpline*>(&entity);
    if (spline == nullptr) return 1e300;
    const auto curve = spline->curve();
    const Vec3 at(place.x, place.y, 0.0);
    return (curve->evaluate(curve->closestPoint(at, 1e-12)) - at).length();
}

/// The ends of what @p entity, a part of an ellipse or a spline, draws.
std::pair<Vec2, Vec2> endsOf(const hz::draft::DraftEntity& entity) {
    if (const auto* ellipse = dynamic_cast<const hz::draft::DraftEllipse*>(&entity)) {
        return {ellipse->startPoint(), ellipse->endPoint()};
    }
    const auto& points = dynamic_cast<const hz::draft::DraftSpline&>(entity).controlPoints();
    return {points.front(), points.back()};
}

/// That @p entity draws @p edge on @p plane, all of it and no more: places along the edge are on
/// it, and its ends are the edge's.
void expectDraws(const hz::draft::DraftEntity& entity, const hz::topo::Edge& edge,
                 const SketchPlane& plane, double within = 1e-9) {
    const auto at = [&](double part) {
        return plane.worldToLocal(
            edge.exactCurve->evaluate(edge.curveStart + part * (edge.curveEnd - edge.curveStart)));
    };
    for (int k = 0; k <= 40; ++k) {
        EXPECT_LT(farFrom(entity, at(k / 40.0)), within) << "at " << k << " fortieths of the edge";
    }
    const auto* whole = dynamic_cast<const hz::draft::DraftEllipse*>(&entity);
    if (whole != nullptr && whole->isWhole()) return;
    const auto [a, b] = endsOf(entity);
    const double onward = std::max(a.distanceTo(at(0.0)), b.distanceTo(at(1.0)));
    const double back = std::max(a.distanceTo(at(1.0)), b.distanceTo(at(0.0)));
    EXPECT_LT(std::min(onward, back), within);
}

/// The first edge of @p solid that is of @p kind and passes @p test at its middle.
template <typename Test>
const hz::topo::Edge* edgeOf(const hz::topo::Solid& solid, hz::geo::CurveKind kind, Test test) {
    for (const auto& edge : solid.edges()) {
        if (!edge.alive || !edge.exactCurve || edge.exactCurve->kind() != kind) continue;
        if (test(edge.exactCurve->evaluate(0.5 * (edge.curveStart + edge.curveEnd)))) return &edge;
    }
    return nullptr;
}

/// Planes that show an edge at a slant: turned about an axis along which nothing lies, and one
/// that looks the other way.
std::vector<SketchPlane> slants() {
    return {SketchPlane({0, 0, 0}, {0, 0.6, 0.8}, {1, 0, 0}),
            SketchPlane({3, -2, 5}, Vec3(0.3, -0.4, 0.8).normalized(),
                        Vec3(0.8, 0.6, 0.0).normalized()),
            SketchPlane({3, -2, 5}, Vec3(0.5, 0.4, -0.7).normalized(),
                        Vec3(0.4, -0.5, 0.0).normalized())};
}

/// @p profile extruded 10 up, exactly.
std::unique_ptr<hz::topo::Solid> exactly(
    const std::vector<std::shared_ptr<hz::draft::DraftEntity>>& profile) {
    for (std::size_t k = 0; k < profile.size(); ++k) profile[k]->setId(k + 1);
    std::string why;
    auto made = hz::model::Extrude::exact(profile, SketchPlane(), Vec3::UnitZ, 10.0, "x", &why);
    EXPECT_NE(made, nullptr) << why;
    return made;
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

// The edges of exact bodies: a rim is its own circle, whatever its facets; seen at a slant the
// ellipse that it is there, or, for a sketch that had it so, a polyline of 32 to the turn through
// points of it, as its facets' was; and one between faces another took in, flush with it, is found
// by the name it had.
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
    const auto oval =
        std::dynamic_pointer_cast<hz::draft::DraftEllipse>(projectEdge(part, rim, slanted, &why));
    ASSERT_NE(oval, nullptr) << why;
    EXPECT_TRUE(oval->isWhole());
    expectNear(oval->center(), slanted.worldToLocal({12, 9, 10}), "the rim's centre");
    EXPECT_NEAR(oval->semiMajor(), 4.5, 1e-12);
    EXPECT_NEAR(oval->semiMinor(), 4.5 * 0.8, 1e-12);
    EXPECT_NEAR(std::sin(oval->rotation()), 0.0, 1e-12);

    const auto seen = std::dynamic_pointer_cast<hz::draft::DraftPolyline>(
        projectEdge(part, rim, slanted, &why, hz::model::ProjectedAs::Polyline));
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

// An arc seen at a slant is the part of an ellipse that it is there, whichever side it is seen
// from, and as long as it.
TEST(EdgeProjectionTest, AnArcAtASlantIsAPartOfAnEllipse) {
    const auto d = exactly(
        {std::make_shared<hz::draft::DraftArc>(Vec2(0, 0), 5.0, 0.4, 2.9),
         std::make_shared<hz::draft::DraftLine>(Vec2(5.0 * std::cos(2.9), 5.0 * std::sin(2.9)),
                                                Vec2(5.0 * std::cos(0.4), 5.0 * std::sin(0.4)))});
    ASSERT_NE(d, nullptr);
    const auto* arc = edgeOf(*d, hz::geo::CurveKind::Circle, [](const Vec3& p) { return p.z > 5; });
    ASSERT_NE(arc, nullptr);
    for (const SketchPlane& plane : slants()) {
        const auto drawn = projectEdge(*d, arc->topoId.tag(), plane);
        const auto* part = dynamic_cast<const hz::draft::DraftEllipse*>(drawn.get());
        ASSERT_NE(part, nullptr);
        EXPECT_NEAR(part->sweep(), 2.5, 1e-12);
        expectDraws(*part, *arc, plane);
    }
}

// The slanted end of a bar is an ellipse; along the bar it is seen as the bar's own circle, and
// square to that as a line as long as it is.
TEST(EdgeProjectionTest, ASlantedCutIsACircleSeenAlongTheBar) {
    namespace exact = hz::model::exact;
    using hz::boolean_cases::renamed;
    const auto bar = renamed(
        exact::makeCylinder(hz::geo::Frame::fromAxis({0, 0, 0}, Vec3::UnitZ, Vec3::UnitX), 6, 40),
        "bar");
    const auto block = renamed(
        exact::makeBox(hz::geo::Frame::fromAxis({-20, -20, 20}, Vec3(0, -0.6, 0.8), Vec3::UnitX),
                       60, 60, 60),
        "saw");
    const auto cut = exact::combine(*bar, *block, hz::model::BooleanType::Subtract);
    ASSERT_EQ(cut.bodies.size(), 1U) << cut.reason;
    const auto* rim =
        edgeOf(*cut.bodies[0], hz::geo::CurveKind::Ellipse, [](auto) { return true; });
    ASSERT_NE(rim, nullptr);
    const std::string name = hz::model::wholeEdgeName(rim->topoId.tag());
    const auto along = projectEdge(*cut.bodies[0], name, SketchPlane());
    const auto* circle = dynamic_cast<const hz::draft::DraftCircle*>(along.get());
    ASSERT_NE(circle, nullptr);
    EXPECT_NEAR(circle->radius(), 6.0, 1e-9);
    expectNear(circle->center(), {0, 0}, "the bar's axis");
    // From the side the cut goes up along.
    const auto beside =
        projectEdge(*cut.bodies[0], name, SketchPlane(Vec3::Zero, Vec3::UnitX, Vec3(0, 1, 0)));
    const auto* line = dynamic_cast<const hz::draft::DraftLine*>(beside.get());
    ASSERT_NE(line, nullptr);
    EXPECT_NEAR(line->start().distanceTo(line->end()), 12.0 / 0.8, 1e-9);
    // From the front it is as wide as the bar and as high as the cut goes.
    const auto front =
        projectEdge(*cut.bodies[0], name, SketchPlane(Vec3::Zero, Vec3(0, -1, 0), Vec3::UnitX));
    const auto* oval = dynamic_cast<const hz::draft::DraftEllipse*>(front.get());
    ASSERT_NE(oval, nullptr);
    EXPECT_NEAR(oval->semiMajor(), 6.0, 1e-9);
    EXPECT_NEAR(oval->semiMinor(), 6.0 * 0.75, 1e-9);
    expectDraws(*oval, *rim, SketchPlane(Vec3::Zero, Vec3(0, -1, 0), Vec3::UnitX));
}

// A spline's edge is that spline, and one between two crossing pipes the curve that they meet in.
TEST(EdgeProjectionTest, AFreeCurveIsASpline) {
    namespace exact = hz::model::exact;
    using hz::boolean_cases::renamed;
    const auto leaf =
        exactly({hz::draft::DraftSpline::onKnots({{0, 0}, {4, 9}, {15, 11}, {22, 3}, {30, 0}},
                                                 {1, 1, 1, 1, 1}, 3, {0, 0, 0, 0, 1, 2, 2, 2, 2}),
                 std::make_shared<hz::draft::DraftLine>(Vec2(0, 0), Vec2(30, 0))});
    if (leaf) {
        const auto* edge =
            edgeOf(*leaf, hz::geo::CurveKind::Nurbs, [](const Vec3& p) { return p.z > 5; });
        ASSERT_NE(edge, nullptr);
        std::vector<SketchPlane> planes = slants();
        planes.emplace_back();
        for (const SketchPlane& plane : planes) {
            const auto drawn = projectEdge(*leaf, edge->topoId.tag(), plane);
            ASSERT_NE(dynamic_cast<const hz::draft::DraftSpline*>(drawn.get()), nullptr);
            expectDraws(*drawn, *edge, plane);
        }
        // Edge on it is as long as it reaches.
        const auto side = projectEdge(*leaf, edge->topoId.tag(),
                                      SketchPlane(Vec3::Zero, Vec3(0, -1, 0), Vec3::UnitX));
        const auto* line = dynamic_cast<const hz::draft::DraftLine*>(side.get());
        ASSERT_NE(line, nullptr);
        EXPECT_NEAR(line->start().distanceTo(line->end()), 30.0, 1e-9);
    }

    const auto pipe = renamed(
        exact::makeCylinder(hz::geo::Frame::fromAxis({0, 0, -20}, Vec3::UnitZ, Vec3::UnitX), 6, 40),
        "pipe");
    const auto branch = renamed(
        exact::makeCylinder(hz::geo::Frame::fromAxis({0, 0, 0}, Vec3::UnitX, Vec3::UnitY), 4, 20),
        "branch");
    const auto both = exact::combine(*pipe, *branch, hz::model::BooleanType::Union);
    ASSERT_EQ(both.bodies.size(), 1U) << both.reason;
    const auto* saddle =
        edgeOf(*both.bodies[0], hz::geo::CurveKind::Intersection, [](auto) { return true; });
    ASSERT_NE(saddle, nullptr);
    for (const SketchPlane& plane : slants()) {
        const auto drawn =
            projectEdge(*both.bodies[0], hz::model::wholeEdgeName(saddle->topoId.tag()), plane);
        const auto* spline = dynamic_cast<const hz::draft::DraftSpline*>(drawn.get());
        ASSERT_NE(spline, nullptr);
        expectNear(spline->controlPoints().front(), spline->controlPoints().back(), "closed");
        expectDraws(*spline, *saddle, plane);
    }
}

// An edge in several pieces, as a Boolean may leave it: on one circle they are one part of it, and
// along different curves one spline that turns where they do.
TEST(EdgeProjectionTest, PiecesAreOneCurve) {
    const auto d = exactly({std::make_shared<hz::draft::DraftArc>(Vec2(0, 0), 5.0, 0.0, 1.0),
                            std::make_shared<hz::draft::DraftArc>(Vec2(0, 0), 5.0, 1.0, 2.5),
                            std::make_shared<hz::draft::DraftLine>(
                                Vec2(5.0 * std::cos(2.5), 5.0 * std::sin(2.5)), Vec2(5.0, 0.0))});
    ASSERT_NE(d, nullptr);
    std::vector<hz::topo::Edge*> top;
    for (auto& edge : d->edges()) {
        if (edge.alive && edge.exactCurve && edge.exactCurve->evaluate(edge.curveStart).z > 5.0 &&
            edge.exactCurve->evaluate(edge.curveEnd).z > 5.0) {
            top.push_back(&edge);
        }
    }
    ASSERT_EQ(top.size(), 3U);
    int piece = 0;
    std::vector<const hz::topo::Edge*> arcs;
    for (hz::topo::Edge* edge : top) {
        if (edge->exactCurve->kind() == hz::geo::CurveKind::Line) continue;
        edge->topoId = hz::topo::TopologyID::fromTag("x/rim/piece:" + std::to_string(piece++));
        arcs.push_back(edge);
    }
    ASSERT_EQ(piece, 2);
    for (const SketchPlane& plane : slants()) {
        const auto drawn = projectEdge(*d, "x/rim", plane);
        const auto* part = dynamic_cast<const hz::draft::DraftEllipse*>(drawn.get());
        ASSERT_NE(part, nullptr);
        EXPECT_NEAR(part->sweep(), 2.5, 1e-12);
        for (const auto* arc : arcs) {
            for (const double t :
                 {arc->curveStart, 0.5 * (arc->curveStart + arc->curveEnd), arc->curveEnd}) {
                const Vec2 at = plane.worldToLocal(arc->exactCurve->evaluate(t));
                EXPECT_LT(part->distanceTo(at), 1e-9);
            }
        }
    }
    // And with the chord: one closed curve, of an arc's two parts and a line.
    for (hz::topo::Edge* edge : top) {
        if (edge->exactCurve->kind() != hz::geo::CurveKind::Line) continue;
        edge->topoId = hz::topo::TopologyID::fromTag("x/rim/piece:2");
    }
    std::vector<SketchPlane> planes = slants();
    planes.emplace_back();
    for (const SketchPlane& plane : planes) {
        const auto drawn = projectEdge(*d, "x/rim", plane);
        const auto* spline = dynamic_cast<const hz::draft::DraftSpline*>(drawn.get());
        ASSERT_NE(spline, nullptr);
        expectNear(spline->controlPoints().front(), spline->controlPoints().back(), "closed");
        for (const hz::topo::Edge* edge : top) {
            for (int k = 0; k <= 20; ++k) {
                const Vec3 at = edge->exactCurve->evaluate(
                    edge->curveStart + k / 20.0 * (edge->curveEnd - edge->curveStart));
                EXPECT_LT(farFrom(*spline, plane.worldToLocal(at)), 1e-9);
            }
        }
    }
}

// The edges round a cut face, drawn on it, are a profile of it: a post with a hole across it, its
// top cut off at a slant through the hole, whose fitted edges end within their tolerance of the
// corners that the arcs beside them end at, far more than a sketch's ends may be apart. (From a
// radius of 20 on they were refused for the gap.)
TEST(EdgeProjectionTest, ACutFacesOwnOutlineIsAProfile) {
    using hz::boolean_cases::renamed;
    using hz::geo::Frame;
    using hz::model::BooleanType;
    namespace exact = hz::model::exact;
    for (const double radius : {20.0, 100.0, 500.0}) {
        for (const double slant : {25.0, 45.0, 60.0}) {
            SCOPED_TRACE(testing::Message() << radius << " at " << slant);
            const double turned = slant * std::numbers::pi / 180.0;
            const Vec3 up(std::sin(turned), 0, std::cos(turned));
            const auto post =
                renamed(exact::makeCylinder(Frame::fromAxis({0, 0, 0}, {0, 0, 1}, {1, 0, 0}),
                                            radius, 6 * radius),
                        "post");
            const auto hole = renamed(
                exact::makeCylinder(
                    Frame::fromAxis({0, 0, radius * (3 - std::tan(turned))}, {1, 0, 0}, {0, 1, 0}),
                    radius / 3, 4 * radius),
                "hole");
            Frame top = Frame::fromAxis({0, 0, 3 * radius}, up, {1, 0, 0});
            top.origin = top.origin - (top.x + top.y) * (5 * radius);
            const auto off =
                renamed(exact::makeBox(top, 10 * radius, 10 * radius, 10 * radius), "off");
            const auto holed = exact::combine(*post, *hole, BooleanType::Subtract);
            ASSERT_EQ(holed.bodies.size(), 1U) << holed.reason;
            const auto cut = exact::combine(*holed.bodies.front(), *off, BooleanType::Subtract);
            ASSERT_FALSE(cut.bodies.empty()) << cut.reason;
            int faces = 0;
            for (const auto& body : cut.bodies) {
                for (const auto& face : body->faces()) {
                    const auto on = hz::model::planeOf(face, 1.0);
                    if (!on || on->normal.dot(up) < 1.0 - 1e-9) continue;
                    ++faces;
                    const SketchPlane plane(on->origin, on->normal, {1, 0, 0});
                    std::vector<std::shared_ptr<hz::draft::DraftEntity>> drawn;
                    std::set<std::string> names;
                    const auto* half = face.outerLoop->halfEdge;
                    do {
                        names.insert(hz::model::wholeEdgeName(half->edge->topoId.tag()));
                        half = half->next;
                    } while (half != face.outerLoop->halfEdge);
                    for (const std::string& name : names) {
                        std::string why;
                        drawn.push_back(projectEdge(*body, name, plane, &why));
                        ASSERT_NE(drawn.back(), nullptr) << why;
                        drawn.back()->setId(drawn.size());
                    }
                    ASSERT_GT(drawn.size(), 1U);
                    // A corner of one is a corner of the next, but where an arc's own circle is
                    // off it.
                    std::string why;
                    const auto solid =
                        hz::model::Extrude::exact(drawn, plane, on->normal, radius, "x", &why);
                    ASSERT_NE(solid, nullptr) << why;
                    const auto measured = hz::model::MassPropertiesCalculator::compute(*solid);
                    const double area = hz::model::areaOf(face).value_or(0.0);
                    EXPECT_NEAR(measured.volume, area * radius, 1e-7 * area * radius);
                    EXPECT_TRUE(
                        hz::topo::validateExact(*solid, hz::topo::exactTolerance(*solid)).empty());
                }
            }
            EXPECT_GT(faces, 0);
        }
    }
}

// Whatever draws an edge that ends at corners ends where they are seen.
TEST(EdgeProjectionTest, ADrawnEdgeEndsAtItsCorners) {
    const auto post = hz::boolean_cases::named(hz::model::exact::makeCylinder(
        hz::geo::Frame::fromAxis({0, 0, 0}, {0, 0, 1}, {1, 0, 0}), 100, 600));
    const auto hole = hz::boolean_cases::renamed(
        hz::model::exact::makeCylinder(
            hz::geo::Frame::fromAxis({-200, 30, 300}, {1, 0.3, 0.2}, {0, 1, 0}), 40, 500),
        "hole");
    const auto off = hz::boolean_cases::renamed(
        hz::model::exact::makeBlock({-300, 20, -100}, {300, 300, 700}), "off");
    const auto holed = hz::model::exact::combine(*post, *hole, hz::model::BooleanType::Subtract);
    ASSERT_EQ(holed.bodies.size(), 1U) << holed.reason;
    const auto cut =
        hz::model::exact::combine(*holed.bodies.front(), *off, hz::model::BooleanType::Subtract);
    ASSERT_EQ(cut.bodies.size(), 1U) << cut.reason;
    int splines = 0;
    for (const auto& edge : cut.bodies.front()->edges()) {
        const Vec3 from = edge.halfEdge->origin->point;
        const Vec3 to = edge.halfEdge->next->origin->point;
        if ((to - from).length() < 1.0) continue;
        for (const SketchPlane& plane : slants()) {
            for (const auto as :
                 {hz::model::ProjectedAs::Curve, hz::model::ProjectedAs::Polyline}) {
                const auto drawn =
                    projectEdge(*cut.bodies.front(), edge.topoId.tag(), plane, nullptr, as);
                if (drawn == nullptr) continue;
                Vec2 first, last;
                if (const auto* spline = dynamic_cast<const hz::draft::DraftSpline*>(drawn.get())) {
                    first = spline->controlPoints().front();
                    last = spline->controlPoints().back();
                    ++splines;
                } else if (const auto* line =
                               dynamic_cast<const hz::draft::DraftPolyline*>(drawn.get())) {
                    first = line->points().front();
                    last = line->points().back();
                } else {
                    continue;
                }
                const Vec2 a = plane.worldToLocal(from), b = plane.worldToLocal(to);
                const double apart = std::min(first.distanceTo(a) + last.distanceTo(b),
                                              first.distanceTo(b) + last.distanceTo(a));
                EXPECT_LT(apart, 1e-12) << edge.topoId.tag();
            }
        }
    }
    EXPECT_GT(splines, 0);
}

// B-splines put end to end: each as it was, and as smooth where two go on the same way as a
// derivative says, whatever their degrees, their weights and how fast each was run through.
TEST(EdgeProjectionTest, SplinesEndToEndAreOne) {
    using hz::geo::NurbsCurve;
    const double r = std::sqrt(0.5);
    // A quarter turn about the origin, then a cubic off the way it went, then a line at a corner.
    const NurbsCurve quarter({{4, 0, 0}, {4, 4, 0}, {0, 4, 0}}, {1, r, 1}, {0, 0, 0, 1, 1, 1}, 2);
    const NurbsCurve cubic({{0, 4, 0}, {-3, 4, 0}, {-5, 6, 0}, {-9, 5, 0}}, {2, 2, 2, 2},
                           {5, 5, 5, 5, 9, 9, 9, 9}, 3);
    const NurbsCurve line({{-9, 5, 0}, {-9, 0, 0}}, {1, 1}, {0, 0, 3, 3}, 1);
    const std::vector<NurbsCurve> parts{quarter, cubic, line};
    const NurbsCurve all = hz::model::exact::endToEnd(parts);
    EXPECT_EQ(all.degree(), 3);
    EXPECT_EQ(all.controlPoints().size(), 10U);
    for (const NurbsCurve& part : parts) {
        for (int k = 0; k <= 16; ++k) {
            const Vec3 at = part.evaluate(part.tMin() + k / 16.0 * (part.tMax() - part.tMin()));
            EXPECT_LT((all.evaluate(all.closestPoint(at, 1e-12)) - at).length(), 1e-12);
        }
    }
    const double first = all.closestPoint({0, 4, 0}, 1e-12);
    const Vec3 before = all.derivative(first - 1e-9);
    const Vec3 after = all.derivative(first + 1e-9);
    EXPECT_LT((after - before).length(), 1e-7 * before.length()) << "as fast on as it came";
    // The other way it is the same places from the other end.
    const NurbsCurve back = hz::model::exact::otherWay(all);
    for (int k = 0; k <= 16; ++k) {
        const double t = all.tMin() + k / 16.0 * (all.tMax() - all.tMin());
        EXPECT_LT((back.evaluate(all.tMin() + all.tMax() - t) - all.evaluate(t)).length(), 1e-12);
    }
}
