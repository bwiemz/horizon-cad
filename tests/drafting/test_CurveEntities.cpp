// A part of an ellipse, and a B-spline on knots of its own: what a drawing of an exact part is made
// of besides lines and arcs. And the curves a plot is made of.

#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <memory>
#include <random>
#include <vector>

#include "../PortableRandom.h"
#include "horizon/drafting/BlockDefinition.h"
#include "horizon/drafting/DimensionStyle.h"
#include "horizon/drafting/DraftArc.h"
#include "horizon/drafting/DraftBlockRef.h"
#include "horizon/drafting/DraftCircle.h"
#include "horizon/drafting/DraftDocument.h"
#include "horizon/drafting/DraftEllipse.h"
#include "horizon/drafting/DraftLine.h"
#include "horizon/drafting/DraftSpline.h"
#include "horizon/drafting/Intersection.h"
#include "horizon/drafting/Layer.h"
#include "horizon/drafting/PlotScene.h"
#include "horizon/math/Constants.h"

using hz::draft::DraftEllipse;
using hz::draft::DraftSpline;
using hz::draft::PlotScene;
using hz::draft::PlotStroke;
using hz::draft::SnapType;
using hz::math::kHalfPi;
using hz::math::kPi;
using hz::math::kTwoPi;
using hz::math::Vec2;

namespace {

bool near(const Vec2& a, const Vec2& b, double tol = 1e-9) {
    return (a - b).length() <= tol;
}

Vec2 mirrored(const Vec2& p, const Vec2& a, const Vec2& b) {
    const Vec2 d = (b - a).normalized();
    const Vec2 v = p - a;
    return a + d * (2.0 * v.dot(d)) - v;
}

Vec2 turned(const Vec2& p, const Vec2& c, double angle) {
    const Vec2 v = p - c;
    return {c.x + v.x * std::cos(angle) - v.y * std::sin(angle),
            c.y + v.x * std::sin(angle) + v.y * std::cos(angle)};
}

/// The upper half of an ellipse 8 long and 4 wide.
DraftEllipse half() {
    DraftEllipse ellipse(Vec2(0, 0), 4.0, 2.0);
    ellipse.setPart(0.0, kPi);
    return ellipse;
}

/// A quarter of a circle of radius 1 about the origin as a rational parabola, and on from its end
/// straight up: with a corner between, on a knot there twice.
std::shared_ptr<DraftSpline> quarterAndLine() {
    return DraftSpline::onKnots({{1, 0}, {1, 1}, {0, 1}, {0, 2}, {0, 3}},
                                {1, std::sqrt(0.5), 1, 1, 1}, 2, {0, 0, 0, 1, 1, 2, 2, 2});
}

/// The place of the cubic Bezier of @p p at @p t.
Vec2 bezier(const Vec2* p, double t) {
    const double s = 1.0 - t;
    return p[0] * (s * s * s) + p[1] * (3 * s * s * t) + p[2] * (3 * s * t * t) +
           p[3] * (t * t * t);
}

/// Places along the curve that @p stroke is, 16 to each of its cubics.
std::vector<Vec2> along(const PlotStroke& stroke) {
    std::vector<Vec2> places;
    for (std::size_t i = 0; i + 3 < stroke.cubics.size(); i += 3) {
        for (int k = 0; k <= 16; ++k) places.push_back(bezier(&stroke.cubics[i], k / 16.0));
    }
    return places;
}

PlotScene plotOf(const std::vector<std::shared_ptr<hz::draft::DraftEntity>>& entities) {
    hz::draft::DraftDocument drawing;
    for (const auto& entity : entities) drawing.addEntity(entity);
    return hz::draft::buildPlotScene(drawing, hz::draft::LayerManager{},
                                     hz::draft::DimensionStyle{});
}

}  // namespace

// -- A part of an ellipse ------------------------------------------------------

TEST(EllipsePartTest, IsDrawnFromItsStartToItsEnd) {
    const DraftEllipse whole(Vec2(0, 0), 4.0, 2.0);
    EXPECT_TRUE(whole.isWhole());
    const DraftEllipse part = half();
    EXPECT_FALSE(part.isWhole());
    EXPECT_TRUE(near(part.startPoint(), Vec2(4, 0)));
    EXPECT_TRUE(near(part.endPoint(), Vec2(-4, 0)));
    const auto points = part.evaluate();
    EXPECT_TRUE(near(points.front(), Vec2(4, 0)));
    EXPECT_TRUE(near(points.back(), Vec2(-4, 0)));
    for (const Vec2& p : points) {
        EXPECT_GE(p.y, -1e-12);
        EXPECT_NEAR(p.x * p.x / 16 + p.y * p.y / 4, 1.0, 1e-12);
    }
    // As far apart as those of the whole ellipse.
    EXPECT_EQ(points.size(), 33U);
}

TEST(EllipsePartTest, AWholeTurnIsTheWholeEllipse) {
    DraftEllipse ellipse(Vec2(0, 0), 4.0, 2.0);
    ellipse.setPart(1.0, kTwoPi);
    EXPECT_TRUE(ellipse.isWhole());
    ellipse.setPart(1.0, 3 * kTwoPi);
    EXPECT_TRUE(ellipse.isWhole());
    EXPECT_EQ(ellipse.sweep(), kTwoPi);
    ellipse.setPart(1.0, 2.0);
    EXPECT_FALSE(ellipse.isWhole());
    ellipse.setPart(-1.0, 2.0);
    EXPECT_NEAR(ellipse.start(), kTwoPi - 1.0, 1e-12);
    EXPECT_TRUE(near(ellipse.startPoint(), ellipse.pointAt(-1.0)));
}

// Its box is that of the part: with the ellipse's own sides only where the part gets to them.
TEST(EllipsePartTest, ItsBoxIsThatOfThePart) {
    std::mt19937 rng(7);
    hz::test::Uniform any(0.0, 1.0);
    for (int n = 0; n < 200; ++n) {
        DraftEllipse ellipse(Vec2(any(rng), any(rng)), 0.5 + 5 * any(rng), 0.5 + 5 * any(rng),
                             kTwoPi * any(rng));
        ellipse.setPart(kTwoPi * any(rng), 0.1 + 6.0 * any(rng));
        double left = 1e9, right = -1e9, low = 1e9, high = -1e9;
        for (const Vec2& p : ellipse.evaluate(20000)) {
            left = std::min(left, p.x), right = std::max(right, p.x);
            low = std::min(low, p.y), high = std::max(high, p.y);
        }
        const auto box = ellipse.boundingBox();
        EXPECT_NEAR(box.min().x, left, 1e-6) << n;
        EXPECT_NEAR(box.max().x, right, 1e-6) << n;
        EXPECT_NEAR(box.min().y, low, 1e-6) << n;
        EXPECT_NEAR(box.max().y, high, 1e-6) << n;
    }
}

TEST(EllipsePartTest, IsPickedWhereItIsDrawnOnly) {
    const DraftEllipse part = half();
    EXPECT_TRUE(part.hitTest(Vec2(0, 2.05), 0.1));
    EXPECT_FALSE(part.hitTest(Vec2(0, -2.05), 0.1)) << "the half that is not drawn";
    EXPECT_NEAR(part.distanceTo(Vec2(4, -1)), 1.0, 1e-9) << "its end is nearest";
    EXPECT_NEAR(part.distanceTo(Vec2(0, 5)), 3.0, 1e-9);

    std::mt19937 rng(11);
    hz::test::Uniform any(0.0, 1.0);
    for (int n = 0; n < 200; ++n) {
        DraftEllipse ellipse(Vec2(any(rng), any(rng)), 0.5 + 5 * any(rng), 0.5 + 5 * any(rng),
                             kTwoPi * any(rng));
        ellipse.setPart(kTwoPi * any(rng), 0.1 + 6.0 * any(rng));
        const Vec2 from(12 * any(rng) - 6, 12 * any(rng) - 6);
        double least = 1e9;
        for (const Vec2& p : ellipse.evaluate(20000)) least = std::min(least, p.distanceTo(from));
        EXPECT_NEAR(ellipse.distanceTo(from), least, 1e-5) << n;
        EXPECT_LE(ellipse.distanceTo(from), least + 1e-9) << n;
    }
}

TEST(EllipsePartTest, SnapsToItsEndsAndToWhatIsDrawnOfItsQuadrants) {
    const DraftEllipse part = half();
    const auto snaps = part.typedSnapPoints();
    const auto has = [&](const Vec2& at, SnapType type) {
        return std::any_of(snaps.begin(), snaps.end(), [&](const auto& snap) {
            return snap.type == type && near(snap.point, at);
        });
    };
    EXPECT_TRUE(has(Vec2(0, 0), SnapType::Center));
    EXPECT_TRUE(has(Vec2(4, 0), SnapType::Endpoint));
    EXPECT_TRUE(has(Vec2(-4, 0), SnapType::Endpoint));
    EXPECT_TRUE(has(Vec2(0, 2), SnapType::Quadrant));
    EXPECT_FALSE(has(Vec2(0, -2), SnapType::Quadrant)) << "there is nothing there";
}

// Mirrored, turned, scaled and copied, each of its places goes where the ellipse's own does.
TEST(EllipsePartTest, GoesWhereItsPlacesGo) {
    DraftEllipse part(Vec2(3, 1), 4.0, 2.0, 0.3);
    part.setPart(0.4, 1.9);
    const auto before = part.evaluate(64);
    const auto expectAt = [&](const DraftEllipse& moved, auto&& where, bool isTurnedRound) {
        auto after = moved.evaluate(64);
        if (isTurnedRound) std::reverse(after.begin(), after.end());
        ASSERT_EQ(after.size(), before.size());
        for (std::size_t i = 0; i < after.size(); ++i)
            EXPECT_TRUE(near(after[i], where(before[i])));
    };
    const Vec2 a(1, -2), b(2, 5);
    const auto mirroredCopy = std::dynamic_pointer_cast<DraftEllipse>(part.mirroredCopy(a, b));
    ASSERT_TRUE(mirroredCopy);
    expectAt(
        *mirroredCopy, [&](const Vec2& p) { return mirrored(p, a, b); }, true);
    const auto turnedCopy = std::dynamic_pointer_cast<DraftEllipse>(part.rotatedCopy(a, 2.2));
    ASSERT_TRUE(turnedCopy);
    expectAt(
        *turnedCopy, [&](const Vec2& p) { return turned(p, a, 2.2); }, false);
    for (const double factor : {2.5, -1.5}) {
        const auto scaled = std::dynamic_pointer_cast<DraftEllipse>(part.clone());
        ASSERT_TRUE(scaled);
        scaled->scale(b, factor);
        expectAt(
            *scaled, [&](const Vec2& p) { return b + (p - b) * factor; }, false);
    }
}

TEST(EllipsePartTest, IsMetWhereItIsDrawnOnly) {
    const DraftEllipse part = half();
    const hz::draft::DraftLine line(Vec2(0.1, -5), Vec2(0.1, 5));
    const auto met = hz::draft::intersect(part, line);
    ASSERT_EQ(met.points.size(), 1U);
    EXPECT_TRUE(near(met.points.front(), Vec2(0.1, 2), 1e-2));
}

// -- A spline on knots of its own ----------------------------------------------

TEST(SplineOnKnotsTest, IsTheCurveItsKnotsSay) {
    const auto spline = quarterAndLine();
    ASSERT_TRUE(spline);
    EXPECT_TRUE(spline->hasKnots());
    EXPECT_EQ(spline->degree(), 2);
    const auto points = spline->evaluate(16);
    ASSERT_EQ(points.size(), 33U) << "two spans";
    EXPECT_TRUE(near(points.front(), Vec2(1, 0)));
    EXPECT_TRUE(near(points[16], Vec2(0, 1)));
    EXPECT_TRUE(near(points.back(), Vec2(0, 3)));
    for (std::size_t i = 0; i <= 16; ++i) EXPECT_NEAR(points[i].length(), 1.0, 1e-12);
    for (std::size_t i = 16; i <= 32; ++i) EXPECT_NEAR(points[i].x, 0.0, 1e-12);

    const DraftSpline uniform({{0, 0}, {1, 1}, {2, 0}, {3, 1}});
    EXPECT_FALSE(uniform.hasKnots());
    EXPECT_EQ(uniform.degree(), 3);
}

TEST(SplineOnKnotsTest, KnotsThatMakeNoCurveAreRefused) {
    const std::vector<Vec2> points = {{0, 0}, {1, 1}, {2, 0}};
    EXPECT_TRUE(DraftSpline::onKnots(points, {}, 2, {0, 0, 0, 1, 1, 1}));
    EXPECT_FALSE(DraftSpline::onKnots(points, {}, 2, {0, 0, 0, 1, 1})) << "one too few";
    EXPECT_FALSE(DraftSpline::onKnots(points, {}, 2, {0, 0, 0, 1, 0.5, 1})) << "going back";
    EXPECT_FALSE(DraftSpline::onKnots(points, {}, 2, {1, 1, 1, 1, 1, 1})) << "no length";
    EXPECT_FALSE(DraftSpline::onKnots(points, {}, 3, {0, 0, 0, 0, 1, 1, 1})) << "too few points";
    EXPECT_FALSE(DraftSpline::onKnots(points, {}, 0, {0, 1, 2, 3}));
    EXPECT_FALSE(DraftSpline::onKnots(points, {1, 0, 1}, 2, {0, 0, 0, 1, 1, 1})) << "no weight";
    EXPECT_FALSE(DraftSpline::onKnots(points, {}, 2, {0, 0, 0, 1, 1, std::nan("")}));
    // In two pieces: a knot inside there more times than the degree.
    EXPECT_FALSE(DraftSpline::onKnots({{0, 0}, {1, 0}, {5, 0}, {6, 0}}, {}, 1, {0, 0, 1, 1, 2, 2}));
}

TEST(SplineOnKnotsTest, IsCopiedMovedAndPickedAsItIs) {
    const auto spline = quarterAndLine();
    const auto copy = std::dynamic_pointer_cast<DraftSpline>(spline->clone());
    ASSERT_TRUE(copy);
    EXPECT_EQ(copy->knots(), spline->knots());
    EXPECT_EQ(copy->degree(), 2);
    copy->translate(Vec2(5, 0));
    copy->rotate(Vec2(5, 0), kHalfPi);
    const auto points = copy->evaluate(16);
    EXPECT_TRUE(near(points.front(), Vec2(5, 1)));
    EXPECT_TRUE(near(points.back(), Vec2(2, 0)));
    const Vec2 onTheQuarter(std::cos(0.7), std::sin(0.7));
    EXPECT_TRUE(spline->hitTest(onTheQuarter, 1e-2));
    EXPECT_FALSE(spline->hitTest(Vec2(0.5, 0.5), 0.1));
    EXPECT_FALSE(spline->hitTest(Vec2(0, -0.1), 0.5));
    const auto box = spline->boundingBox();
    EXPECT_NEAR(box.max().y, 3.0, 1e-9);
    EXPECT_NEAR(box.max().x, 1.0, 1e-9);
    // One of its points moved, its knots stay; with another number of points they mean nothing.
    auto places = spline->controlPoints();
    places.back() = Vec2(1, 3);
    spline->setControlPoints(places);
    EXPECT_TRUE(spline->hasKnots());
    EXPECT_TRUE(near(spline->evaluate(16).back(), Vec2(1, 3)));
    places.push_back(Vec2(2, 3));
    spline->setControlPoints(places);
    EXPECT_FALSE(spline->hasKnots());
    EXPECT_EQ(spline->degree(), 3);
}

// -- The curves of a plot ------------------------------------------------------

// A circle plots as curves, not as the sides of a polygon: they are off it by less than any plotter
// can tell, a ten-millionth of its radius.
TEST(PlotCurvesTest, ACurvePlotsAsCurves) {
    auto part = std::make_shared<DraftEllipse>(Vec2(3, 1), 4.0, 2.0, 0.3);
    part->setPart(0.4, 1.9);
    const PlotScene scene = plotOf(
        {std::make_shared<hz::draft::DraftCircle>(Vec2(2, 1), 5.0),
         std::make_shared<hz::draft::DraftArc>(Vec2(2, 1), 5.0, 0.2, 1.4), part, quarterAndLine(),
         std::make_shared<DraftSpline>(std::vector<Vec2>{{0, 0}, {1, 2}, {3, 2}, {4, 0}, {6, 1}}),
         std::make_shared<hz::draft::DraftLine>(Vec2(0, 0), Vec2(1, 1))});
    ASSERT_EQ(scene.strokes.size(), 6U);
    for (std::size_t i = 0; i < 5; ++i) {
        SCOPED_TRACE(i);
        const PlotStroke& stroke = scene.strokes[i];
        ASSERT_GE(stroke.cubics.size(), 4U);
        ASSERT_EQ(stroke.cubics.size() % 3, 1U);
        EXPECT_TRUE(near(stroke.cubics.front(), stroke.points.front()));
        // Where the points are closed by the stroke, the curve comes back by itself.
        EXPECT_TRUE(near(stroke.cubics.back(),
                         stroke.closed ? stroke.points.front() : stroke.points.back()));
    }
    EXPECT_TRUE(scene.strokes[5].cubics.empty()) << "a line is one";
    for (const Vec2& p : along(scene.strokes[0])) {
        EXPECT_NEAR(p.distanceTo(Vec2(2, 1)), 5.0, 5e-7);
    }
    for (const Vec2& p : along(scene.strokes[1])) {
        EXPECT_NEAR(p.distanceTo(Vec2(2, 1)), 5.0, 5e-7);
        EXPECT_GE(p.y, 1.0 + 5.0 * std::sin(0.2) - 1e-6);
    }
    for (const Vec2& p : along(scene.strokes[2])) EXPECT_LE(part->distanceTo(p), 1e-6);
    for (const Vec2& p : along(scene.strokes[3])) {
        EXPECT_NEAR(p.y <= 1.0 ? p.length() : 1.0 + p.x, 1.0, 1e-6) << p.x << ", " << p.y;
    }
    // A uniform cubic's spans are cubics: exactly, and no more of them.
    EXPECT_EQ(scene.strokes[4].cubics.size(), 7U);
    const auto places = along(scene.strokes[4]);
    for (std::size_t i = 0; i < scene.strokes[4].points.size(); ++i) {
        double least = 1e9;
        for (const Vec2& p : places)
            least = std::min(least, p.distanceTo(scene.strokes[4].points[i]));
        EXPECT_LE(least, 0.2);
    }
}

// In a block too, placed as the block is.
TEST(PlotCurvesTest, ABlocksCurvesArePlacedWithIt) {
    auto block = std::make_shared<hz::draft::BlockDefinition>();
    block->name = "Eye";
    block->entities.push_back(std::make_shared<hz::draft::DraftCircle>(Vec2(1, 2), 0.5));
    const PlotScene scene =
        plotOf({std::make_shared<hz::draft::DraftBlockRef>(block, Vec2(10, 0), kHalfPi, 2.0)});
    ASSERT_EQ(scene.strokes.size(), 1U);
    ASSERT_FALSE(scene.strokes[0].cubics.empty());
    for (const Vec2& p : along(scene.strokes[0])) {
        EXPECT_NEAR(p.distanceTo(Vec2(6, 2)), 1.0, 1e-7);
    }
}
