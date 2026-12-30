#include <gtest/gtest.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <cstdio>
#include <map>
#include <memory>
#include <set>
#include <string>
#include <utility>
#include <vector>

#include "../TimeLimits.h"
#include "ExactShapes.h"
#include "horizon/geometry/Frame.h"
#include "horizon/geometry/curves/AnalyticCurves.h"
#include "horizon/geometry/curves/NurbsCurve.h"
#include "horizon/math/Vec2.h"
#include "horizon/math/Vec3.h"
#include "horizon/modeling/DrawingProjection.h"
#include "horizon/modeling/DrawingView.h"
#include "horizon/modeling/ExactBlend.h"
#include "horizon/modeling/ExactPrimitives.h"
#include "horizon/modeling/FacetResolution.h"
#include "horizon/modeling/Faceting.h"
#include "horizon/modeling/PrimitiveFactory.h"
#include "horizon/topology/Solid.h"

using hz::boolean_cases::kPi;
using hz::boolean_cases::named;
using hz::boolean_cases::SolidPtr;
using hz::math::Vec2;
using hz::math::Vec3;
using hz::model::DrawingGenerator;
using hz::model::DrawingProjection;
using hz::model::PrimitiveFactory;
using hz::model::ProjectedEdge;
using hz::model::StandardView;

namespace {

int countVisible(const std::vector<ProjectedEdge>& edges) {
    return static_cast<int>(std::count_if(edges.begin(), edges.end(), [](const auto& e) {
        return e.visibility == ProjectedEdge::Visibility::Visible;
    }));
}

SolidPtr cylinder(double radius, double height) {
    return named(hz::model::exact::makeCylinder({}, radius, height));
}

ProjectedEdge lineFrom(std::shared_ptr<const hz::geo::Curve3> curve, double from, double to) {
    ProjectedEdge line;
    line.curve = std::move(curve);
    line.t0 = from;
    line.t1 = to;
    line.a = line.at(0.0);
    line.b = line.at(1.0);
    return line;
}

/// @p line's length, its box and how far @p from is from it, by @p steps places along it.
struct Walked {
    double length = 0.0;
    Vec2 low, high;
    double distance = 0.0;
};

Walked walked(const ProjectedEdge& line, const Vec2& from, int steps = 200000) {
    Walked along{0.0, line.at(0.0), line.at(0.0), (line.at(0.0) - from).length()};
    Vec2 before = line.at(0.0);
    for (int i = 1; i <= steps; ++i) {
        const Vec2 here = line.at(static_cast<double>(i) / steps);
        along.length += (here - before).length();
        along.low = {std::min(along.low.x, here.x), std::min(along.low.y, here.y)};
        along.high = {std::max(along.high.x, here.x), std::max(along.high.y, here.y)};
        along.distance = std::min(along.distance, (here - from).length());
        before = here;
    }
    return along;
}

}  // namespace

// ---------------------------------------------------------------------------
// What a drawn line says of itself.
// ---------------------------------------------------------------------------

// A line's length, box and distance are those of the places along it, whatever it is.
TEST(ProjectedEdgeTest, ItIsMeasuredAlongItsCurve) {
    const hz::geo::Frame frame = hz::geo::Frame::fromAxis({3, -2, 0}, {0, 0, 1}, {0.6, 0.8, 0});
    const auto nurbs = std::make_shared<hz::geo::EllipseCurve>(frame, 7.0, 2.0)->toNurbs(0.3, 4.0);
    std::map<std::string, ProjectedEdge> lines;
    lines["a line"].b = {4.0, 3.0};
    lines["a circle"] =
        lineFrom(std::make_shared<hz::geo::CircleCurve>(frame, 5.0), 0.0, 2.0 * kPi);
    lines["an arc"] = lineFrom(std::make_shared<hz::geo::CircleCurve>(frame, 5.0), 1.0, 2.5);
    lines["part of an ellipse"] =
        lineFrom(std::make_shared<hz::geo::EllipseCurve>(frame, 7.0, 2.0), -1.0, 2.5);
    lines["a spline"] = lineFrom(nurbs, nurbs->tMin(), nurbs->tMax());
    for (const auto& [what, line] : lines) {
        SCOPED_TRACE(what);
        for (const Vec2& from : {Vec2(3.5, -1.0), Vec2(12.0, 4.0), Vec2(-6.0, -7.0)}) {
            const Walked along = walked(line, from);
            EXPECT_NEAR(line.length(), along.length, 1e-6);
            EXPECT_NEAR(line.distanceTo(from), along.distance, 1e-8);
            const auto [low, high] = line.bounds();
            EXPECT_NEAR(low.x, along.low.x, 1e-7);
            EXPECT_NEAR(low.y, along.low.y, 1e-7);
            EXPECT_NEAR(high.x, along.high.x, 1e-7);
            EXPECT_NEAR(high.y, along.high.y, 1e-7);
        }
        const ProjectedEdge part = line.between(0.25, 0.75);
        for (const double t : {0.0, 0.3, 1.0}) {
            EXPECT_LE((part.at(t) - line.at(0.25 + 0.5 * t)).length(), 1e-12);
        }
        EXPECT_LE((part.a - part.at(0.0)).length() + (part.b - part.at(1.0)).length(), 1e-12);
    }
    EXPECT_FALSE(lines["a line"].round());
    EXPECT_FALSE(lines["part of an ellipse"].round());
    ASSERT_TRUE(lines["an arc"].round());
    EXPECT_FALSE(lines["an arc"].round()->whole);
    ASSERT_TRUE(lines["a circle"].round());
    EXPECT_TRUE(lines["a circle"].round()->whole);
    EXPECT_EQ(lines["a circle"].round()->radius, 5.0);
    EXPECT_LE((lines["a circle"].round()->centre - Vec2(3, -2)).length(), 1e-12);
    EXPECT_NEAR(lines["a circle"].length(), 10.0 * kPi, 1e-12);
}

// ---------------------------------------------------------------------------
// The classic hidden-line result: an isometric cube shows 9 visible edges and
// 3 hidden edges (the three meeting at the occluded far corner), whether it
// has exact faces or was made in facets.
// ---------------------------------------------------------------------------

TEST(DrawingProjectionTest, IsometricCubeNineVisibleThreeHidden) {
    for (const SolidPtr& box : {PrimitiveFactory::makeBox(2.0, 2.0, 2.0),
                                hz::model::exact::makeBlock({0, 0, 0}, {2, 2, 2})}) {
        const auto view = DrawingGenerator::makeView(*box, StandardView::Isometric);
        EXPECT_EQ(view.problem, "");
        ASSERT_EQ(view.edges.size(), 12u);  // straight edges → one segment each
        EXPECT_EQ(countVisible(view.edges), 9);
    }
}

// ---------------------------------------------------------------------------
// Orthographic projection: edges parallel to the view direction collapse to
// (near) points, while edges across the near face keep their length.
// ---------------------------------------------------------------------------

TEST(DrawingProjectionTest, FrontViewDropsViewParallelEdges) {
    auto box = PrimitiveFactory::makeBox(2.0, 2.0, 2.0);
    // Front view looks along +Y: the four Y-parallel "depth" edges project to
    // points and are dropped, leaving the eight edges in the XZ view plane —
    // four on the near face (visible) and four on the far face (hidden), which
    // lie under those of the near one.
    const auto edges = DrawingGenerator::makeView(*box, StandardView::Front).edges;
    ASSERT_EQ(edges.size(), 8u);
    for (const auto& e : edges) {
        EXPECT_NEAR(e.length(), 2.0, 1e-12);  // no collapsed segments remain
        EXPECT_EQ(e.covered, e.visibility == ProjectedEdge::Visibility::Hidden);
    }
    EXPECT_EQ(countVisible(edges), 4);  // near face visible, far face hidden
}

// ---------------------------------------------------------------------------
// Model association: every projected edge carries the TopologyID of the model
// edge it came from, so downstream dimensioning can reference the 3D geometry.
// ---------------------------------------------------------------------------

TEST(DrawingProjectionTest, ProjectedEdgesCarrySourceTopologyId) {
    auto box = PrimitiveFactory::makeBox(4.0, 3.0, 2.0);
    const auto edges = DrawingGenerator::makeView(*box, StandardView::Isometric).edges;
    ASSERT_FALSE(edges.empty());
    for (const auto& e : edges) {
        EXPECT_TRUE(e.sourceEdge.isValid());
    }
}

// ---------------------------------------------------------------------------
// A cylinder's near rim is seen whole; its far one is hidden where the body is
// in front of it, and is two ellipses that meet at the outlines.
// ---------------------------------------------------------------------------

TEST(DrawingProjectionTest, CylinderRimsSplitIntoVisibleAndHidden) {
    const auto cyl = cylinder(3.0, 6.0);
    const auto view = DrawingGenerator::makeView(*cyl, StandardView::Isometric);
    double seen = 0.0, hidden = 0.0;
    for (const auto& e : view.edges) {
        if (e.kind == ProjectedEdge::Kind::Silhouette) continue;
        ASSERT_NE(e.curve, nullptr);
        EXPECT_EQ(e.curve->kind(), hz::geo::CurveKind::Ellipse);
        (e.visibility == ProjectedEdge::Visibility::Visible ? seen : hidden) += e.length();
    }
    EXPECT_NEAR(seen, 3.0 * hidden, 1e-6) << "one rim and half the other, and the other half";
}

// ---------------------------------------------------------------------------
// Standard views are distinct orthographic directions.
// ---------------------------------------------------------------------------

TEST(DrawingProjectionTest, StandardViewsHaveDistinctDirections) {
    const auto front = DrawingProjection::standardView(StandardView::Front);
    const auto top = DrawingProjection::standardView(StandardView::Top);
    const auto right = DrawingProjection::standardView(StandardView::Right);
    EXPECT_GT((front.dir - top.dir).length(), 1e-6);
    EXPECT_GT((front.dir - right.dir).length(), 1e-6);
    EXPECT_GT((top.dir - right.dir).length(), 1e-6);
}

// ---------------------------------------------------------------------------
// Each edge by what it is, curves drawn as curves, and a Front view seen from
// the front.
// ---------------------------------------------------------------------------

// A cylinder seen side-on is its two outlines and its two rims, seen edge-on.
TEST(DrawingProjectionTest, ACylinderSeenSideOnIsItsOutlinesAndRims) {
    constexpr double r = 3.0;
    const auto view = DrawingGenerator::makeView(*cylinder(r, 6.0), StandardView::Front);
    int outlines = 0;
    for (const auto& e : view.edges) {
        if (std::abs(e.a.x - e.b.x) > 1e-9) {
            EXPECT_NEAR(e.a.y, e.b.y, 1e-12) << "a rim, seen edge-on, is level";
            continue;
        }
        EXPECT_EQ(e.kind, ProjectedEdge::Kind::Silhouette);
        EXPECT_EQ(e.visibility, ProjectedEdge::Visibility::Visible);
        EXPECT_NEAR(std::abs(e.a.x), r, 1e-12);
        EXPECT_NEAR(e.length(), 6.0, 1e-12);
        ++outlines;
    }
    EXPECT_EQ(outlines, 2);
    EXPECT_NEAR(view.width(), 2.0 * r, 1e-12);
}

// One in facets, as an import that could not be read whole is, shows no line between two facets
// of its round side but where the side turns away from the viewer.
TEST(DrawingProjectionTest, ACylinderInFacetsIsItsOutlinesAndRims) {
    constexpr double r = 3.0;
    const auto facets =
        hz::model::facetExact(*cylinder(r, 6.0), hz::model::FacetResolution{}).solid;
    ASSERT_NE(facets, nullptr);
    const auto view = DrawingGenerator::makeView(*facets, StandardView::Front);
    EXPECT_EQ(view.problem, "");
    int outlines = 0;
    for (const auto& e : view.edges) {
        if (std::abs(e.a.x - e.b.x) > 1e-9) {
            EXPECT_NEAR(e.a.y, e.b.y, 1e-12) << "a chord of a rim, seen edge-on, is level";
            continue;
        }
        EXPECT_EQ(e.kind, ProjectedEdge::Kind::Silhouette) << "a seam drawn at x = " << e.a.x;
        EXPECT_NEAR(std::abs(e.a.x), r, r * (1.0 - std::cos(kPi / 32)) + 1e-9);
        ++outlines;
    }
    EXPECT_EQ(outlines, 2);
}

// Seen from above, a rim is its circle.
TEST(DrawingProjectionTest, ARimSeenFromAboveIsItsCircle) {
    const auto view = DrawingGenerator::makeView(*cylinder(3.0, 6.0), StandardView::Top);
    int seen = 0;
    for (const auto& e : view.edges) {
        const auto round = e.round();
        ASSERT_TRUE(round) << e.sourceEdge.tag();
        EXPECT_TRUE(round->whole);
        EXPECT_NEAR(round->radius, 3.0, 1e-12);
        EXPECT_NEAR(round->centre.length(), 0.0, 1e-12);
        if (e.visibility == ProjectedEdge::Visibility::Visible) ++seen;
    }
    EXPECT_EQ(seen, 1) << "the far rim is under it";
}

// A fillet meets the faces it joins smoothly: those edges are Tangent, for
// the drawing to show or leave out.
TEST(DrawingProjectionTest, AFilletsEdgesWithItsFacesAreTangent) {
    const auto box = named(hz::model::exact::makeBlock({0, 0, 0}, {10, 10, 10}));
    const auto rounded = hz::model::exact::fillet(*box, {{box->edges().front().topoId, 2.0}}, "f");
    ASSERT_EQ(rounded.bodies.size(), 1u) << rounded.reason;
    const auto view = DrawingGenerator::makeView(*rounded.bodies.front(), StandardView::Isometric);
    std::set<std::string> tangent;
    for (const auto& e : view.edges) {
        if (e.kind == ProjectedEdge::Kind::Tangent) tangent.insert(e.sourceEdge.tag());
    }
    EXPECT_EQ(tangent.size(), 2u) << "the fillet's two edges with the box";
}

// The Front view looks from the front, as the viewport's Front does, with
// +X to the right. It looked from behind, mirrored.
TEST(DrawingProjectionTest, TheFrontViewHasXToTheRight) {
    auto box = PrimitiveFactory::makeBox(10, 4, 2);  // x in [0, 10]
    const auto view = DrawingGenerator::makeView(*box, StandardView::Front);
    ASSERT_FALSE(view.edges.empty());
    EXPECT_NEAR(view.boundsMin.x, 0.0, 1e-12);
    EXPECT_NEAR(view.boundsMax.x, 10.0, 1e-12);
}

// A finely faceted part is drawn in a moment: every edge was cut into 24
// pieces, however short, and each piece's ray tried every triangle.
TEST(DrawingProjectionTest, AFinelyFacetedCylinderIsDrawnQuickly) {
    auto cyl = PrimitiveFactory::makeCylinder(10.0, 10.0, 2048);
    const auto start = std::chrono::steady_clock::now();
    const auto view = DrawingGenerator::makeView(*cyl, StandardView::Isometric);
    const double seconds =
        std::chrono::duration<double>(std::chrono::steady_clock::now() - start).count();
    EXPECT_FALSE(view.edges.empty());
    std::printf("[   INFO   ] 2048-facet cylinder drawn in %.3f s\n", seconds);
#if HZ_TIME_LIMITS
    // It took 27 s before the bounding-volume tree. The limits leave room for CI's shared
    // runners, four tests at once.
#ifdef NDEBUG
    EXPECT_LT(seconds, 3.0);
#else
    EXPECT_LT(seconds, 30.0) << "unoptimized: a generous bound";
#endif
#endif
}

// A detail view keeps what each edge is: a silhouette cropped into it is
// still one. It was made a plain edge.
TEST(DrawingProjectionTest, ADetailViewKeepsEachEdgesKind) {
    const auto front = DrawingGenerator::makeView(*cylinder(3.0, 6.0), StandardView::Front);
    const auto outline = std::find_if(front.edges.begin(), front.edges.end(), [](const auto& e) {
        return e.kind == ProjectedEdge::Kind::Silhouette;
    });
    ASSERT_NE(outline, front.edges.end());
    const auto detail = DrawingGenerator::detailView(front, outline->at(0.5), 0.5);
    ASSERT_EQ(detail.edges.size(), 1u);
    EXPECT_EQ(detail.edges.front().kind, ProjectedEdge::Kind::Silhouette);
    EXPECT_NEAR(detail.edges.front().length(), 1.0, 1e-12);
}
