#include <gtest/gtest.h>

#include <algorithm>
#include <clocale>
#include <cmath>
#include <optional>
#include <string>
#include <vector>

#include "ExactShapes.h"
#include "horizon/geometry/Frame.h"
#include "horizon/math/Mat4.h"
#include "horizon/math/Vec2.h"
#include "horizon/math/Vec3.h"
#include "horizon/modeling/DrawingDimension.h"
#include "horizon/modeling/DrawingProjection.h"
#include "horizon/modeling/DrawingView.h"
#include "horizon/modeling/ExactBlend.h"
#include "horizon/modeling/ExactBoolean.h"
#include "horizon/modeling/ExactPrimitives.h"
#include "horizon/modeling/Pattern.h"
#include "horizon/modeling/PrimitiveFactory.h"
#include "horizon/topology/Solid.h"

using hz::boolean_cases::named;
using hz::math::Vec2;
using hz::math::Vec3;
using hz::model::Drawing;
using hz::model::DrawingGenerator;
using hz::model::DrawingView;
using hz::model::PrimitiveFactory;
using hz::model::StandardView;
using hz::model::ViewProjection;

namespace {

// Placed axis-aligned bounds of a view: [placement, placement + size].
struct Box2 {
    double x0, y0, x1, y1;
};

Box2 placedBox(const DrawingView& v) {
    return {v.placement.x, v.placement.y, v.placement.x + v.width(), v.placement.y + v.height()};
}

bool overlaps(const Box2& a, const Box2& b) {
    return a.x0 < b.x1 && b.x0 < a.x1 && a.y0 < b.y1 && b.y0 < a.y1;
}

}  // namespace

TEST(DrawingViewTest, MakeViewComputesBounds) {
    auto box = PrimitiveFactory::makeBox(4.0, 3.0, 2.0);
    DrawingView v = DrawingGenerator::makeView(*box, StandardView::Front);
    ASSERT_FALSE(v.edges.empty());
    // Front view (look -Y) shows the XZ face: width = X extent, height = Z extent.
    EXPECT_NEAR(v.width(), 4.0, 1e-6);
    EXPECT_NEAR(v.height(), 2.0, 1e-6);
}

// A view asked for again is the one made before, its curves the same objects: a sheet is drawn anew
// at every edit. One of another camera, or a section hatched otherwise, is not.
TEST(DrawingViewTest, AViewOfTheSameBodiesIsMadeOnce) {
    const auto pin = hz::model::exact::makeCylinder({}, 5.0, 20.0);
    ASSERT_NE(pin, nullptr);
    const hz::model::DrawnBodies bodies(*pin);
    const auto curvesOf = [](const DrawingView& view) {
        std::vector<const void*> curves;
        for (const auto& e : view.edges) {
            if (e.curve) curves.push_back(e.curve.get());
        }
        return curves;
    };
    const DrawingView first = DrawingGenerator::makeView(bodies, StandardView::Top);
    ASSERT_FALSE(curvesOf(first).empty());
    EXPECT_EQ(curvesOf(DrawingGenerator::makeView(bodies, StandardView::Top)), curvesOf(first));
    const hz::model::DrawnBodies copied = bodies;
    EXPECT_EQ(curvesOf(DrawingGenerator::makeView(copied, StandardView::Top)), curvesOf(first));
    EXPECT_NE(curvesOf(DrawingGenerator::makeView(*pin, StandardView::Top)), curvesOf(first));

    const auto cut = [&bodies](double spacing) {
        return DrawingGenerator::sectionView(bodies, {0.0, 0.0, 10.0}, {0.0, 0.0, 1.0}, spacing);
    };
    const DrawingView section = cut(1.0);
    ASSERT_FALSE(curvesOf(section).empty());
    EXPECT_EQ(curvesOf(cut(1.0)), curvesOf(section));
    const DrawingView finer = cut(0.5);
    EXPECT_NE(curvesOf(finer), curvesOf(section));
    EXPECT_GT(finer.sectionHatch.size(), section.sectionHatch.size());
}

TEST(DrawingViewTest, StandardViewsProducesFourNonEmptyViews) {
    auto box = PrimitiveFactory::makeBox(2.0, 2.0, 2.0);
    Drawing d = DrawingGenerator::standardViews(*box);
    ASSERT_EQ(d.views.size(), 4u);

    EXPECT_EQ(d.views[0].kind, StandardView::Front);
    EXPECT_EQ(d.views[1].kind, StandardView::Top);
    EXPECT_EQ(d.views[2].kind, StandardView::Right);
    EXPECT_EQ(d.views[3].kind, StandardView::Isometric);

    for (const auto& v : d.views) {
        EXPECT_FALSE(v.edges.empty());
        EXPECT_GT(v.width(), 0.0);
        EXPECT_GT(v.height(), 0.0);
    }
}

TEST(DrawingViewTest, StandardViewsAreLaidOutWithoutOverlap) {
    auto box = PrimitiveFactory::makeBox(3.0, 2.0, 4.0);
    Drawing d = DrawingGenerator::standardViews(*box, 10.0);
    ASSERT_EQ(d.views.size(), 4u);

    // Every pair of placed views must be disjoint on the sheet.
    for (size_t i = 0; i < d.views.size(); ++i) {
        for (size_t j = i + 1; j < d.views.size(); ++j) {
            EXPECT_FALSE(overlaps(placedBox(d.views[i]), placedBox(d.views[j])))
                << "views " << i << " and " << j << " overlap";
        }
    }
}

TEST(DrawingViewTest, MakeViewFromArbitraryProjection) {
    auto box = PrimitiveFactory::makeBox(4.0, 3.0, 2.0);
    ViewProjection proj;
    proj.dir = Vec3(-1.0, -1.0, -1.0);  // an isometric-ish direction
    proj.up = Vec3(0.0, 0.0, 1.0);

    DrawingView v = DrawingGenerator::makeView(*box, proj);
    EXPECT_FALSE(v.edges.empty());
    EXPECT_GT(v.width(), 0.0);
    EXPECT_GT(v.height(), 0.0);
    // The view records the camera it was projected through.
    EXPECT_DOUBLE_EQ(v.projection.dir.x, -1.0);
    EXPECT_DOUBLE_EQ(v.projection.dir.z, -1.0);
}

TEST(DrawingViewTest, AuxiliaryViewMatchesEquivalentStandardView) {
    // Looking square at the +X face (outward normal +X) means viewing along -X,
    // which is exactly the Right standard view — so the two agree edge-for-edge.
    auto box = PrimitiveFactory::makeBox(4.0, 3.0, 2.0);

    DrawingView aux = DrawingGenerator::auxiliaryView(*box, Vec3(1.0, 0.0, 0.0));
    DrawingView right = DrawingGenerator::makeView(*box, StandardView::Right);

    EXPECT_DOUBLE_EQ(aux.projection.dir.x, -1.0);  // opposite the outward normal
    EXPECT_EQ(aux.edges.size(), right.edges.size());
    EXPECT_NEAR(aux.width(), right.width(), 1e-9);
    EXPECT_NEAR(aux.height(), right.height(), 1e-9);
}

// An auxiliary view folds out about an edge of its view as third-angle
// projection folds the standard views out of the front: from the front's top
// edge it is the top view, from its right edge the right view, each as the
// standard layout draws it.
TEST(DrawingViewTest, AnAuxiliaryViewFoldsOutAboutTheEdgeItLooksSquareTo) {
    const ViewProjection front = hz::model::DrawingProjection::standardView(StandardView::Front);
    const Vec2 middle{0.0, 0.0};
    const auto expectCamera = [](const std::optional<ViewProjection>& got,
                                 const ViewProjection& want, const char* what) {
        ASSERT_TRUE(got.has_value()) << what;
        const auto [gotRight, gotUp] = hz::model::DrawingProjection::axes(*got);
        const auto [wantRight, wantUp] = hz::model::DrawingProjection::axes(want);
        EXPECT_NEAR(got->dir.normalized().dot(want.dir.normalized()), 1.0, 1e-12) << what;
        EXPECT_NEAR(gotRight.dot(wantRight), 1.0, 1e-12) << what << ": its right";
        EXPECT_NEAR(gotUp.dot(wantUp), 1.0, 1e-12) << what << ": its up";
    };

    // Either way along the edge: the same view.
    for (const bool reversed : {false, true}) {
        const Vec2 a{-20.0, 10.0};
        const Vec2 b{20.0, 10.0};
        expectCamera(reversed ? DrawingGenerator::auxiliaryProjection(front, b, a, middle)
                              : DrawingGenerator::auxiliaryProjection(front, a, b, middle),
                     hz::model::DrawingProjection::standardView(StandardView::Top), "the top edge");
    }
    expectCamera(DrawingGenerator::auxiliaryProjection(front, {20.0, -10.0}, {20.0, 10.0}, middle),
                 hz::model::DrawingProjection::standardView(StandardView::Right), "the right edge");
    // The views the standard layout leaves out, folded the same way: the
    // bottom view looks up, its top toward the front; the left looks along +X.
    expectCamera(
        DrawingGenerator::auxiliaryProjection(front, {-20.0, -10.0}, {20.0, -10.0}, middle),
        {Vec3(0, 0, 0), Vec3(0, 0, 1), Vec3(0, -1, 0)}, "the bottom edge");
    expectCamera(
        DrawingGenerator::auxiliaryProjection(front, {-20.0, -10.0}, {-20.0, 10.0}, middle),
        {Vec3(0, 0, 0), Vec3(1, 0, 0), Vec3(0, 0, 1)}, "the left edge");
    // Flipped: seen from the view's middle, toward the edge, so the top edge
    // gives the bottom view.
    expectCamera(
        DrawingGenerator::auxiliaryProjection(front, {-20.0, 10.0}, {20.0, 10.0}, middle, true),
        {Vec3(0, 0, 0), Vec3(0, 0, 1), Vec3(0, -1, 0)}, "the top edge, flipped");
}

// Square to an inclined edge: the view looks across its view's plane, square
// to the edge, from outside; it is centred on the edge, on its view's plane.
TEST(DrawingViewTest, AnAuxiliaryViewOfAnInclinedEdgeLooksSquareToIt) {
    const ViewProjection right = hz::model::DrawingProjection::standardView(StandardView::Right);
    const auto [across, up] = hz::model::DrawingProjection::axes(right);
    // A 45° edge at the view's upper right, as a chamfer seen edge-on.
    const Vec2 a{6.0, 10.0};
    const Vec2 b{10.0, 6.0};
    const auto aux = DrawingGenerator::auxiliaryProjection(right, a, b, {0.0, 0.0});
    ASSERT_TRUE(aux.has_value());
    const Vec3 dir = aux->dir.normalized();
    const Vec3 edge = (across * (b.x - a.x) + up * (b.y - a.y)).normalized();
    EXPECT_NEAR(dir.dot(edge), 0.0, 1e-12) << "square to the edge";
    EXPECT_NEAR(dir.dot(right.dir.normalized()), 0.0, 1e-12) << "across its view";
    // From outside: looking back toward the view's middle, down and in.
    const Vec3 outward = (across + up).normalized();
    EXPECT_NEAR(dir.dot(outward), -1.0, 1e-12);
    // Its up is square to where it looks.
    EXPECT_NEAR(aux->up.normalized().dot(dir), 0.0, 1e-12);
    // Centred on the edge's middle, which it sees there.
    const Vec2 middle = hz::model::DrawingProjection::toView(right, aux->origin);
    EXPECT_NEAR(middle.x, 8.0, 1e-12);
    EXPECT_NEAR(middle.y, 8.0, 1e-12);

    // A line with no length has no square to it.
    EXPECT_FALSE(DrawingGenerator::auxiliaryProjection(right, a, a, {0.0, 0.0}).has_value());
    EXPECT_FALSE(DrawingGenerator::auxiliaryProjection(right, a, {a.x, std::nan("")}, {0.0, 0.0})
                     .has_value());
}

TEST(DrawingViewTest, DetailViewCropsToCircle) {
    auto box = PrimitiveFactory::makeBox(4.0, 3.0, 2.0);
    DrawingView front = DrawingGenerator::makeView(*box, StandardView::Front);
    ASSERT_FALSE(front.edges.empty());

    // Detail around a corner of the front view.
    const Vec2 corner = front.boundsMin;
    const double radius = 1.0;
    DrawingView detail = DrawingGenerator::detailView(front, corner, radius);

    ASSERT_FALSE(detail.edges.empty());  // the corner has geometry within the circle
    // The two edges of the near corner, and the two of the far one under them.
    ASSERT_EQ(detail.edges.size(), 4u);
    for (const auto& e : detail.edges) {
        EXPECT_NEAR(e.length(), radius, 1e-12) << "from the corner to the circle";
        for (const Vec2& p : {e.a, e.b}) EXPECT_LE((p - corner).length(), radius + 1e-12);
    }
}

// A curve that leaves the circle ends on it, and is the same curve; what it is and whether it is
// seen are kept.
TEST(DrawingViewTest, ADetailCutsCurvesWhereTheyCrossItsCircle) {
    const auto cyl = named(hz::model::exact::makeCylinder({}, 10.0, 5.0));
    const DrawingView top = DrawingGenerator::makeView(*cyl, StandardView::Top);
    // Round where the rim's own circle starts and ends, and elsewhere.
    for (const Vec2& centre : {Vec2(10, 0), Vec2(0, 10), Vec2(-6, -8)}) {
        const DrawingView detail = DrawingGenerator::detailView(top, centre, 4.0);
        ASSERT_EQ(detail.edges.size(), top.edges.size()) << "each rim in one piece";
        for (const auto& e : detail.edges) {
            const auto round = e.round();
            ASSERT_TRUE(round);
            EXPECT_FALSE(round->whole);
            EXPECT_NEAR(round->radius, 10.0, 1e-12);
            EXPECT_NEAR((e.a - centre).length(), 4.0, 1e-9);
            EXPECT_NEAR((e.b - centre).length(), 4.0, 1e-9);
            EXPECT_NEAR(e.length(), 10.0 * 4.0 * std::asin(4.0 / 20.0), 1e-9);
        }
        EXPECT_NEAR(detail.boundsMin.x, centre.x == 10 ? 9.2 : detail.boundsMin.x, 1e-9);
    }
    const DrawingView all = DrawingGenerator::detailView(top, {0, 0}, 12.0);
    ASSERT_EQ(all.edges.size(), top.edges.size());
    for (const auto& e : all.edges) EXPECT_TRUE(e.round() && e.round()->whole);

    // Ellipses, from an angle, and splines.
    const DrawingView iso = DrawingGenerator::makeView(*cyl, StandardView::Isometric);
    const Vec2 near = iso.boundsMin + (iso.boundsMax - iso.boundsMin) * 0.25;
    const DrawingView part = DrawingGenerator::detailView(iso, near, 5.0);
    ASSERT_FALSE(part.edges.empty());
    double inside = 0.0;
    for (const auto& e : iso.edges) {
        constexpr int kSteps = 20000;
        for (int i = 0; i < kSteps; ++i) {
            const Vec2 from = e.at(static_cast<double>(i) / kSteps);
            const Vec2 to = e.at(static_cast<double>(i + 1) / kSteps);
            if (((from + to) * 0.5 - near).length() < 5.0) inside += (to - from).length();
        }
    }
    double drawn = 0.0;
    for (const auto& e : part.edges) drawn += e.length();
    EXPECT_NEAR(drawn, inside, 0.02);
}

TEST(DrawingViewTest, DetailViewEmptyWhenCircleMissesGeometry) {
    auto box = PrimitiveFactory::makeBox(4.0, 3.0, 2.0);
    DrawingView front = DrawingGenerator::makeView(*box, StandardView::Front);
    DrawingView detail = DrawingGenerator::detailView(front, Vec2(1000.0, 1000.0), 1.0);
    EXPECT_TRUE(detail.edges.empty());
}

// ---------------------------------------------------------------------------
// A drawing sheet (Phase 148): views laid out on a sheet at a standard scale.
// ---------------------------------------------------------------------------

namespace {

struct SheetBox {
    double x0, y0, x1, y1;
};

SheetBox onSheet(const hz::model::DrawingView& v) {
    const Vec2 lo = v.toSheet(v.boundsMin);
    return {lo.x, lo.y, lo.x + v.sheetWidth(), lo.y + v.sheetHeight()};
}

bool overlap(const SheetBox& a, const SheetBox& b) {
    return a.x0 < b.x1 - 1e-9 && b.x0 < a.x1 - 1e-9 && a.y0 < b.y1 - 1e-9 && b.y0 < a.y1 - 1e-9;
}

}  // namespace

// Four views on an A3 sheet at the largest standard scale they fit at: inside
// the border, above the title block, apart from each other, with Top over
// Front and Right beside it, aligned as third-angle projection has them.
TEST(DrawingViewTest, TheSheetLayoutFitsAtAStandardScale) {
    auto box = PrimitiveFactory::makeBox(100.0, 50.0, 20.0);
    hz::model::Sheet sheet;  // A3 landscape, 10 mm margin
    hz::model::TitleBlock tb;
    double scale = 0.0;
    const auto d = DrawingGenerator::sheetLayout(*box, sheet, tb, 10.0, &scale);
    ASSERT_EQ(d.views.size(), 4u);
    EXPECT_DOUBLE_EQ(scale, 1.0) << "2:1 is too wide for A3; 1:1 fits";
    for (const auto& v : d.views) {
        EXPECT_DOUBLE_EQ(v.scale, scale);
        EXPECT_FALSE(v.showTangentEdges) << "a drawing leaves tangent edges out";
        const SheetBox b = onSheet(v);
        EXPECT_GE(b.x0, sheet.margin);
        EXPECT_LE(b.x1, sheet.widthMm() - sheet.margin);
        EXPECT_GE(b.y0, sheet.margin + tb.height) << "above the title block";
        EXPECT_LE(b.y1, sheet.heightMm() - sheet.margin);
    }
    for (size_t i = 0; i < d.views.size(); ++i) {
        for (size_t j = i + 1; j < d.views.size(); ++j) {
            EXPECT_FALSE(overlap(onSheet(d.views[i]), onSheet(d.views[j]))) << i << " and " << j;
        }
    }
    const auto& front = d.views[0];
    const auto& top = d.views[1];
    const auto& right = d.views[2];
    EXPECT_NEAR(front.toSheet(front.boundsMin).x, top.toSheet(top.boundsMin).x, 1e-9)
        << "Top above Front, x aligned";
    EXPECT_NEAR(front.toSheet(front.boundsMin).y, right.toSheet(right.boundsMin).y, 1e-9)
        << "Right beside Front, z aligned";
}

// A large part is drawn smaller, a small one larger, at standard scales.
TEST(DrawingViewTest, TheSheetScaleFollowsThePartsSize) {
    hz::model::Sheet sheet;
    hz::model::TitleBlock tb;
    double scale = 0.0;
    auto big = PrimitiveFactory::makeBox(2000.0, 1000.0, 400.0);
    DrawingGenerator::sheetLayout(*big, sheet, tb, 10.0, &scale);
    EXPECT_LE(scale, 0.1);
    auto small = PrimitiveFactory::makeBox(5.0, 3.0, 2.0);
    DrawingGenerator::sheetLayout(*small, sheet, tb, 10.0, &scale);
    EXPECT_DOUBLE_EQ(scale, 10.0);
    EXPECT_EQ(DrawingGenerator::scaleName(0.5), "1:2");
    EXPECT_EQ(DrawingGenerator::scaleName(0.01), "1:100");
    EXPECT_EQ(DrawingGenerator::scaleName(1.0), "1:1");
    EXPECT_EQ(DrawingGenerator::scaleName(5.0), "5:1");
}

// A scale that is not a whole ratio is named with a point, whatever the
// locale (when a comma-decimal one is installed): printf's "%.4g" followed
// the C locale Qt sets, and the title block read "2,5:1" under de_DE.
TEST(DrawingViewTest, AScaleIsNamedWithAPoint) {
    const char* previous = std::setlocale(LC_NUMERIC, nullptr);
    const std::string saved = previous ? previous : "C";
    for (const char* name : {"de_DE.UTF-8", "de_DE.utf8", "fr_FR.UTF-8", "ru_RU.UTF-8"}) {
        if (std::setlocale(LC_NUMERIC, name) != nullptr) break;
    }
    const std::string enlarged = DrawingGenerator::scaleName(2.5);
    const std::string reduced = DrawingGenerator::scaleName(1.0 / 2.5);
    std::setlocale(LC_NUMERIC, saved.c_str());
    EXPECT_EQ(enlarged, "2.5:1");
    EXPECT_EQ(reduced, "1:2.5");
}

// A scale the user chose is used as chosen, even where the views do not fit:
// the sheet says so by what it shows, not by choosing again.
TEST(DrawingViewTest, AChosenSheetScaleIsKept) {
    hz::model::Sheet sheet;
    hz::model::TitleBlock tb;
    auto box = PrimitiveFactory::makeBox(100.0, 50.0, 20.0);
    double scale = 0.0;
    const auto d = DrawingGenerator::sheetLayout(*box, sheet, tb, 10.0, &scale, 5.0);
    EXPECT_DOUBLE_EQ(scale, 5.0);
    ASSERT_EQ(d.views.size(), 4u);
    for (const auto& v : d.views) EXPECT_DOUBLE_EQ(v.scale, 5.0);
    DrawingGenerator::sheetLayout(*box, sheet, tb, 10.0, &scale, 0.0);
    EXPECT_DOUBLE_EQ(scale, 1.0) << "none chosen: the largest that fits";
}

// A view added to a sheet goes where there is room: inside the border, clear
// of the title block, and the gap from every view and caption. One too large
// for any room goes beside the sheet, and says so.
TEST(DrawingViewTest, AnAddedViewIsPlacedWhereThereIsRoom) {
    auto box = PrimitiveFactory::makeBox(100.0, 50.0, 20.0);
    hz::model::Sheet sheet;  // A3 landscape
    hz::model::TitleBlock tb;
    hz::model::Drawing d = DrawingGenerator::sheetLayout(*box, sheet, tb);
    hz::model::DrawingView added;
    added.label = "A";
    added.boundsMax = {30.0, 30.0};
    const double gap = 10.0;
    bool fits = false;
    added.placement = DrawingGenerator::freePlacement(d, added, sheet, tb, gap, &fits);
    ASSERT_TRUE(fits);
    const auto [low, high] = added.sheetFootprint();
    EXPECT_NEAR(high.y - low.y, 30.0 + hz::model::DrawingView::kCaptionRoom, 1e-9)
        << "its caption's room is below it";
    EXPECT_GE(low.x, sheet.margin + gap - 1e-9);
    EXPECT_GE(low.y, sheet.margin + gap - 1e-9);
    EXPECT_LE(high.x, sheet.widthMm() - sheet.margin - gap + 1e-9);
    EXPECT_LE(high.y, sheet.heightMm() - sheet.margin - gap + 1e-9);
    const double tbLeft = sheet.widthMm() - sheet.margin - tb.width;
    const double tbTop = sheet.margin + tb.height;
    EXPECT_TRUE(high.x <= tbLeft - gap + 1e-9 || low.y >= tbTop + gap - 1e-9)
        << "clear of the title block";
    for (const auto& v : d.views) {
        const auto [vl, vh] = v.sheetFootprint();
        const bool apart = high.x <= vl.x - gap + 1e-9 || vh.x + gap <= low.x + 1e-9 ||
                           high.y <= vl.y - gap + 1e-9 || vh.y + gap <= low.y + 1e-9;
        EXPECT_TRUE(apart);
    }

    // Placed, it is taken: the next goes elsewhere.
    d.views.push_back(added);
    hz::model::DrawingView next = added;
    next.placement = DrawingGenerator::freePlacement(d, next, sheet, tb, gap, &fits);
    EXPECT_TRUE(fits);
    EXPECT_FALSE(next.placement.x == added.placement.x && next.placement.y == added.placement.y);

    hz::model::DrawingView huge;
    huge.boundsMax = {1000.0, 1000.0};
    huge.placement = DrawingGenerator::freePlacement(d, huge, sheet, tb, gap, &fits);
    EXPECT_FALSE(fits);
    EXPECT_GT(huge.placement.x, sheet.widthMm()) << "beside the sheet";
}

namespace {

/// The lengths of @p view's centre lines, shortest first.
std::vector<double> centreLineLengths(const DrawingView& view) {
    std::vector<double> lengths;
    for (const auto& [a, b] : view.centreLines) lengths.push_back((b - a).length());
    std::sort(lengths.begin(), lengths.end());
    return lengths;
}

}  // namespace

// A cylinder seen end-on has a cross on its centre, its arms to the
// outline; seen side-on, its axis end to end; at an angle, none.
TEST(DrawingViewTest, ACylinderHasCentreLines) {
    const auto cyl = named(hz::model::exact::makeCylinder({}, 10.0, 30.0));  // from z = 0
    const DrawingView top = DrawingGenerator::makeView(*cyl, StandardView::Top);
    ASSERT_EQ(top.centreLines.size(), 2u) << "a cross";
    for (const double length : centreLineLengths(top)) EXPECT_NEAR(length, 20.0, 1e-9);
    const Vec2 centre = hz::model::DrawingProjection::toView(top.projection, Vec3(0, 0, 0));
    for (const auto& [a, b] : top.centreLines) {
        EXPECT_NEAR((a.x + b.x) / 2.0, centre.x, 1e-9);
        EXPECT_NEAR((a.y + b.y) / 2.0, centre.y, 1e-9);
    }

    const DrawingView front = DrawingGenerator::makeView(*cyl, StandardView::Front);
    ASSERT_EQ(front.centreLines.size(), 1u) << "its axis";
    EXPECT_NEAR(centreLineLengths(front)[0], 30.0, 1e-9);

    const DrawingView iso = DrawingGenerator::makeView(*cyl, StandardView::Isometric);
    EXPECT_TRUE(iso.centreLines.empty()) << "seen at an angle: an ellipse, not marked";

    // A detail keeps what of them is inside its circle.
    const DrawingView detail = DrawingGenerator::detailView(top, centre, 4.0);
    ASSERT_EQ(detail.centreLines.size(), 2u);
    for (const double length : centreLineLengths(detail)) EXPECT_NEAR(length, 8.0, 1e-9);
}

// A hole through a block is marked; the block's straight faces are not.
TEST(DrawingViewTest, AHoleThroughABlockHasACentreMark) {
    const auto block = named(hz::model::exact::makeBlock({0, 0, 0}, {40, 40, 10}));
    const auto drill = named(hz::model::exact::makeCylinder(
        hz::geo::Frame::fromAxis({20, 20, -10}, {0, 0, 1}), 5.0, 30.0));
    const auto holed = hz::model::exact::combine(*block, *drill, hz::model::BooleanType::Subtract);
    ASSERT_EQ(holed.bodies.size(), 1u) << holed.reason;
    const DrawingView top = DrawingGenerator::makeView(*holed.bodies[0], StandardView::Top);
    ASSERT_EQ(top.centreLines.size(), 2u);
    for (const double length : centreLineLengths(top)) EXPECT_NEAR(length, 10.0, 1e-9);
    const DrawingView front = DrawingGenerator::makeView(*holed.bodies[0], StandardView::Front);
    ASSERT_EQ(front.centreLines.size(), 1u);
    EXPECT_NEAR(centreLineLengths(front)[0], 10.0, 1e-9) << "through the block, not past it";
}

// Bores about one axis share a mark, the largest's; two that are apart have one each, and so has
// each part of an assembly.
TEST(DrawingViewTest, ACounterboreHasOneMark) {
    const auto drilled = [](const Vec3& at) {
        auto part = named(hz::model::exact::makeBlock(at, at + Vec3(40, 40, 20)));
        for (const auto& [radius, from] : {std::pair(4.0, -5.0), std::pair(9.0, 12.0)}) {
            const auto tool = named(hz::model::exact::makeCylinder(
                hz::geo::Frame::fromAxis(at + Vec3(20, 20, from), {0, 0, 1}), radius, 30.0));
            auto cut = hz::model::exact::combine(*part, *tool, hz::model::BooleanType::Subtract);
            EXPECT_EQ(cut.bodies.size(), 1u) << cut.reason;
            if (!cut.bodies.empty()) part = std::move(cut.bodies[0]);
        }
        return part;
    };
    const auto one = drilled({0, 0, 0});
    const auto two = drilled({100, 0, 0});
    const DrawingView top = DrawingGenerator::makeView(*one, StandardView::Top);
    ASSERT_EQ(top.centreLines.size(), 2u);
    for (const double length : centreLineLengths(top)) EXPECT_NEAR(length, 18.0, 1e-9);
    const DrawingView front = DrawingGenerator::makeView(*one, StandardView::Front);
    ASSERT_EQ(front.centreLines.size(), 1u);
    EXPECT_NEAR(centreLineLengths(front)[0], 20.0, 1e-9) << "both bores' depth";
    const DrawingView both = DrawingGenerator::makeView(
        std::vector<const hz::topo::Solid*>{one.get(), two.get()}, StandardView::Front);
    EXPECT_EQ(both.centreLines.size(), 2u);
}

// A fillet goes a quarter of the way round: not a hole, and not marked, in
// any view.
TEST(DrawingViewTest, AFilletHasNoCentreLines) {
    const auto box = named(hz::model::exact::makeBlock({0, 0, 0}, {10, 10, 10}));
    const auto rounded = hz::model::exact::fillet(*box, {{box->edges().front().topoId, 2.0}}, "f");
    ASSERT_EQ(rounded.bodies.size(), 1u) << rounded.reason;
    for (const StandardView v : {StandardView::Front, StandardView::Top, StandardView::Right}) {
        EXPECT_TRUE(DrawingGenerator::makeView(*rounded.bodies[0], v).centreLines.empty());
    }
}

// A length is stated only for a straight edge: a box's edge is one, and a
// name the part does not have is not. (A part's rim, a curve of chords by
// one name, is not straight: DrawingDocumentIOTest builds one as the
// application does.)
TEST(DrawingViewTest, OnlyAStraightEdgeHasALength) {
    auto box = PrimitiveFactory::makeBox(10, 20, 30);
    for (const auto& e : box->edges()) {
        EXPECT_TRUE(hz::model::DrawingDimensioner::isStraight(*box, e.topoId.tag()));
    }
    EXPECT_FALSE(hz::model::DrawingDimensioner::isStraight(*box, "no/such/edge"));
}

// A balloon goes on the longest edge the view shows of its component, its
// circle outside the view; a component the view does not show has none.
TEST(DrawingViewTest, ABalloonPointsAtItsComponentFromOutsideTheView) {
    auto a = PrimitiveFactory::makeBox(10, 10, 10);
    auto b = hz::model::Pattern::transformed(*PrimitiveFactory::makeBox(20, 10, 10),
                                             hz::math::Mat4::translation(Vec3(30, 0, 0)));
    for (auto& e : a->edges()) e.topoId = hz::topo::TopologyID::fromTag("c1/" + e.topoId.tag());
    for (auto& e : b->edges()) e.topoId = hz::topo::TopologyID::fromTag("c2/" + e.topoId.tag());
    const auto both = hz::model::Pattern::collect(*a, *b);
    DrawingView front = DrawingGenerator::makeView(*both, StandardView::Front);
    front.scale = 2.0;
    front.placement = {100.0, 100.0};

    const auto balloon = DrawingGenerator::balloonFor(front, "c2/", 3);
    ASSERT_TRUE(balloon.has_value());
    EXPECT_EQ(balloon->item, 3);
    EXPECT_EQ(balloon->feature.tag().rfind("c2/", 0), 0u) << "on the second component";
    // Its circle, as BalloonRenderer places it: off the first piece's middle.
    const hz::model::ProjectedEdge* first = nullptr;
    for (const auto& e : front.edges) {
        if (e.sourceEdge == balloon->feature) {
            first = &e;
            break;
        }
    }
    ASSERT_NE(first, nullptr);
    const Vec2 tip = front.toSheet(first->at(0.5));
    const Vec2 circle = tip + balloon->offset;
    const bool outside = circle.x + balloon->radius < front.placement.x ||
                         circle.x - balloon->radius > front.placement.x + front.sheetWidth() ||
                         circle.y + balloon->radius < front.placement.y ||
                         circle.y - balloon->radius > front.placement.y + front.sheetHeight();
    EXPECT_TRUE(outside) << "clear of the view";
    EXPECT_FALSE(DrawingGenerator::balloonFor(front, "c9/", 1).has_value());
}
