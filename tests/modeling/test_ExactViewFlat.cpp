// How a view shows a curve in space (exactview/Flat.h).

#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <memory>
#include <random>
#include <string>
#include <vector>

#include "../PortableRandom.h"
#include "exactview/Flat.h"
#include "horizon/geometry/curves/AnalyticCurves.h"
#include "horizon/geometry/curves/NurbsCurve.h"
#include "horizon/math/Constants.h"

namespace {

using hz::geo::CircleCurve;
using hz::geo::Curve3;
using hz::geo::CurveKind;
using hz::geo::EllipseCurve;
using hz::geo::Frame;
using hz::geo::LineCurve;
using hz::geo::NurbsCurve;
using hz::math::kDegToRad;
using hz::math::kPi;
using hz::math::Vec3;
using hz::model::DrawingProjection;
using hz::model::StandardView;
using hz::model::exact::FlatPiece;
using hz::model::exact::flattened;
using hz::model::exact::ViewPlane;

constexpr double kTol = 1e-6;

ViewPlane planeOf(StandardView view) {
    return ViewPlane(DrawingProjection::standardView(view));
}

double off(const Vec3& a, const Vec3& b) {
    return (a - b).length();
}

/// Checks that each piece shows its stretch of the curve, to @p allowed, its two parameters in
/// step, and that what no piece shows between @p t0 and @p t1 is a point.
void check(const std::shared_ptr<const Curve3>& curve, double t0, double t1, const ViewPlane& plane,
           const std::vector<FlatPiece>& pieces, double allowed, const std::string& what = "") {
    double last = t0;
    const auto gap = [&](double a, double b) {
        const Vec3 at = plane.flat(curve->evaluate(a));
        for (int i = 1; i <= 20; ++i) {
            EXPECT_LE(off(plane.flat(curve->evaluate(a + (b - a) * i / 20.0)), at), kTol) << what;
        }
    };
    for (const FlatPiece& piece : pieces) {
        ASSERT_NE(piece.curve, nullptr) << what;
        ASSERT_LT(piece.lo, piece.hi) << what;
        ASSERT_LT(piece.from, piece.to) << what;
        EXPECT_GE(piece.from, last - 1e-12) << what;
        if (piece.from > last + 1e-12) gap(last, piece.from);
        last = piece.to;
        EXPECT_EQ(piece.timeAt(piece.lo), piece.from) << what;
        EXPECT_EQ(piece.timeAt(piece.hi), piece.to) << what;
        for (int i = 0; i <= 40; ++i) {
            const double s = piece.lo + (piece.hi - piece.lo) * i / 40.0;
            const Vec3 shown = piece.curve->evaluate(s);
            EXPECT_EQ(shown.z, 0.0) << what;
            EXPECT_LE(off(shown, plane.flat(piece.placeAt(s))), allowed) << what << " at " << s;
            EXPECT_NEAR(piece.partAt(piece.timeAt(s)), s, 1e-9 * (1.0 + std::abs(s))) << what;
        }
    }
    EXPECT_LE(last, t1 + 1e-12) << what;
    if (last < t1 - 1e-12) gap(last, t1);
}

Vec3 anyWay(std::mt19937& rng) {
    while (true) {
        const double x = hz::test::Uniform(-1.0, 1.0)(rng);
        const double y = hz::test::Uniform(-1.0, 1.0)(rng);
        const double z = hz::test::Uniform(-1.0, 1.0)(rng);
        const Vec3 v(x, y, z);
        if (v.length() > 0.1 && v.length() < 1.0) return v / v.length();
    }
}

}  // namespace

TEST(ExactViewFlat, TheAxesAreTheProjections) {
    for (const StandardView view :
         {StandardView::Front, StandardView::Top, StandardView::Right, StandardView::Isometric}) {
        const ViewPlane plane = planeOf(view);
        const Vec3 p(3.0, -4.0, 5.0);
        const auto at = DrawingProjection::toView(DrawingProjection::standardView(view), p);
        EXPECT_LE(off(plane.flat(p), Vec3(at.x, at.y, 0.0)), 1e-14);
        EXPECT_LE(off(plane.right.cross(plane.up), plane.toViewer), 1e-14);
        EXPECT_LE(off(plane.place(plane.flat(p), plane.height(p)), p), 1e-14);
    }
}

TEST(ExactViewFlat, ALineIsALineAndAPointAlongTheView) {
    const auto line = std::make_shared<LineCurve>(Vec3(1, 2, 3), Vec3(3, 4, 12), 2.0);
    const ViewPlane top = planeOf(StandardView::Top);
    const auto pieces = flattened(line, -1.0, 5.0, top, kTol);
    ASSERT_EQ(pieces.size(), 1u);
    EXPECT_EQ(pieces[0].curve->kind(), CurveKind::Line);
    EXPECT_EQ(pieces[0].lo, -1.0);
    EXPECT_EQ(pieces[0].hi, 5.0);
    check(line, -1.0, 5.0, top, pieces, 1e-13);
    // 12 units along it are 10/13 of that across the view.
    EXPECT_NEAR(off(pieces[0].curve->evaluate(-1.0), pieces[0].curve->evaluate(5.0)),
                12.0 * 5.0 / 13.0, 1e-13);

    const auto upright = std::make_shared<LineCurve>(Vec3(1, 2, 3), Vec3(0, 0, 1));
    EXPECT_TRUE(flattened(upright, 0.0, 50.0, top, kTol).empty());
    EXPECT_EQ(flattened(upright, 0.0, 50.0, planeOf(StandardView::Front), kTol).size(), 1u);
}

TEST(ExactViewFlat, ACircleIsACircleAnEllipseOrALineBackAndForth) {
    const Frame frame = Frame::fromAxis({10, 20, 30}, {0, 0, 1});
    const auto circle = std::make_shared<CircleCurve>(frame, 4.0);

    const auto top = flattened(circle, 0.0, 2.0 * kPi, planeOf(StandardView::Top), kTol);
    ASSERT_EQ(top.size(), 1u);
    ASSERT_EQ(top[0].curve->kind(), CurveKind::Circle);
    EXPECT_EQ(static_cast<const CircleCurve&>(*top[0].curve).radius(), 4.0);
    check(circle, 0.0, 2.0 * kPi, planeOf(StandardView::Top), top, 1e-13);

    // From a corner of the world it is an ellipse, as narrow as the plane leans.
    const ViewPlane corner = planeOf(StandardView::Isometric);
    const auto seen = flattened(circle, 0.5, 5.0, corner, kTol);
    ASSERT_EQ(seen.size(), 1u);
    ASSERT_EQ(seen[0].curve->kind(), CurveKind::Ellipse);
    const auto& ellipse = static_cast<const EllipseCurve&>(*seen[0].curve);
    EXPECT_NEAR(ellipse.majorRadius(), 4.0, 1e-13);
    EXPECT_NEAR(ellipse.minorRadius(), 4.0 / std::sqrt(3.0), 1e-13);
    check(circle, 0.5, 5.0, corner, seen, 1e-13);

    // Edge on, the far half goes one way and the near half back.
    const ViewPlane front = planeOf(StandardView::Front);
    const auto whole = flattened(circle, 0.0, 2.0 * kPi, front, kTol);
    ASSERT_EQ(whole.size(), 2u);
    for (const FlatPiece& piece : whole) {
        EXPECT_EQ(piece.curve->kind(), CurveKind::Line);
        EXPECT_TRUE(piece.folded);
        EXPECT_NEAR(piece.hi - piece.lo, 8.0, 1e-13);
    }
    check(circle, 0.0, 2.0 * kPi, front, whole, 1e-13);
    // An arc of it that does not come round an end is one line, and one that does is two.
    EXPECT_EQ(flattened(circle, 0.1, 3.0, front, kTol).size(), 1u);
    const auto arc = flattened(circle, 1.0, 4.0, front, kTol);
    ASSERT_EQ(arc.size(), 2u);
    check(circle, 1.0, 4.0, front, arc, 1e-13);
}

TEST(ExactViewFlat, ANarrowEllipseIsInHalvesOfOneCurve) {
    const auto circle = std::make_shared<CircleCurve>(Frame::fromAxis({0, 0, 0}, {0, 0, 1}), 10.0);
    // Two degrees off edge on.
    const double lean = 2.0 * kDegToRad;
    const ViewPlane plane({{0, 0, 0}, {0, std::cos(lean), -std::sin(lean)}, {0, 0, 1}});
    const auto pieces = flattened(circle, 1.0, 1.0 + 2.0 * kPi, plane, kTol);
    ASSERT_EQ(pieces.size(), 3u);
    for (const FlatPiece& piece : pieces) {
        EXPECT_EQ(piece.curve, pieces[0].curve);
        EXPECT_EQ(piece.curve->kind(), CurveKind::Ellipse);
        EXPECT_FALSE(piece.folded);
    }
    check(circle, 1.0, 1.0 + 2.0 * kPi, plane, pieces, 1e-13);
}

TEST(ExactViewFlat, ABSplineKeepsItsParameterAndTurnsNoMoreThanARightAngleInAPiece) {
    // A helix's turns, by its points: from the front it crosses itself.
    std::vector<Vec3> points;
    std::vector<double> weights;
    std::vector<double> knots{0, 0, 0};
    for (int i = 0; i < 24; ++i) {
        points.push_back({5.0 * std::cos(0.9 * i), 5.0 * std::sin(0.9 * i), 0.2 * i});
        weights.push_back(1.0 + 0.3 * (i % 2));
        knots.push_back(std::max(0, std::min(i, 21)));
    }
    knots.insert(knots.end(), {21, 21});
    knots.erase(knots.begin());
    const auto helix = std::make_shared<NurbsCurve>(points, weights, knots, 3);
    const double t0 = helix->tMin() + 0.3;
    const double t1 = helix->tMax() - 0.4;
    for (const StandardView view : {StandardView::Front, StandardView::Isometric}) {
        const ViewPlane plane = planeOf(view);
        const auto pieces = flattened(helix, t0, t1, plane, kTol);
        ASSERT_GT(pieces.size(), 4u);
        check(helix, t0, t1, plane, pieces, 1e-12);
        EXPECT_EQ(pieces.front().from, t0);
        EXPECT_EQ(pieces.back().to, t1);
        for (std::size_t i = 0; i < pieces.size(); ++i) {
            EXPECT_EQ(pieces[i].curve, pieces[0].curve);
            if (i > 0) {
                EXPECT_EQ(pieces[i].lo, pieces[i - 1].hi);
            }
            std::vector<Vec3> ways;
            for (int k = 0; k <= 30; ++k) {
                const double s = pieces[i].lo + (pieces[i].hi - pieces[i].lo) * k / 30.0;
                const Vec3 d = pieces[i].curve->derivatives(s).d1;
                ways.push_back(d / d.length());
            }
            for (const Vec3& a : ways) {
                for (const Vec3& b : ways) EXPECT_GT(a.dot(b), 0.0);
            }
        }
    }
}

TEST(ExactViewFlat, AFlatBSplineSeenEdgeOnIsLines) {
    // It goes right, back left, and right again.
    const std::vector<Vec3> points{{0, 0, 7},  {6, 3, 7},  {12, 6, 7}, {3, 9, 7},
                                   {-4, 5, 7}, {10, 2, 7}, {20, 0, 7}};
    const auto curve =
        std::make_shared<NurbsCurve>(points, std::vector<double>(7, 1.0),
                                     std::vector<double>{0, 0, 0, 0, 1, 2, 3, 4, 4, 4, 4}, 3);
    const ViewPlane front = planeOf(StandardView::Front);
    const auto pieces = flattened(curve, 0.0, 4.0, front, kTol);
    ASSERT_EQ(pieces.size(), 3u);
    for (const FlatPiece& piece : pieces) {
        EXPECT_EQ(piece.curve->kind(), CurveKind::Line);
        EXPECT_TRUE(piece.folded);
    }
    // It turns where its x does, to well within the tolerance.
    check(curve, 0.0, 4.0, front, pieces, 0.2 * kTol);
    EXPECT_LE(off(pieces[0].curve->evaluate(pieces[0].hi), pieces[1].curve->evaluate(0.0)), 1e-12);
    // A straight one is one line whichever way it is looked at, and nothing along the view.
    const auto straight = std::make_shared<NurbsCurve>(
        std::vector<Vec3>{{0, 0, 0}, {1, 1, 1}, {4, 4, 4}, {6, 6, 6}},
        std::vector<double>{1, 2, 1, 1}, std::vector<double>{0, 0, 0, 0, 1, 1, 1, 1}, 3);
    EXPECT_EQ(flattened(straight, 0.0, 1.0, front, kTol).size(), 1u);
    EXPECT_TRUE(flattened(straight, 0.0, 1.0, planeOf(StandardView::Isometric), kTol).empty());
}

TEST(ExactViewFlat, AnyCurveFromAnywhere) {
    std::mt19937 rng(4);
    const auto length = [&](double lo, double hi) { return hz::test::Uniform(lo, hi)(rng); };
    for (int k = 0; k < 400; ++k) {
        const Vec3 axis = anyWay(rng);
        const Vec3 hint = anyWay(rng);
        const Vec3 origin = anyWay(rng) * 20.0;
        const Frame frame = Frame::fromAxis(origin, axis, hint);
        std::shared_ptr<const Curve3> curve;
        double t0 = length(-7.0, 7.0);
        double t1 = t0 + length(0.01, 2.0 * kPi);
        switch (k % 4) {
            case 0:
                curve = std::make_shared<LineCurve>(origin, axis, length(-3.0, 3.0));
                break;
            case 1:
                curve = std::make_shared<CircleCurve>(frame, length(0.1, 10.0));
                break;
            case 2: {
                const double major = length(1.0, 10.0);
                curve = std::make_shared<EllipseCurve>(frame, major, major * length(0.05, 1.0));
                break;
            }
            default: {
                std::vector<Vec3> points;
                std::vector<double> weights;
                std::vector<double> knots{0, 0, 0, 0};
                for (int i = 0; i < 9; ++i) {
                    points.push_back(anyWay(rng) * 5.0);
                    weights.push_back(length(0.5, 2.0));
                    if (i > 0 && i < 6) knots.push_back(i);
                }
                knots.insert(knots.end(), {6, 6, 6, 6});
                curve = std::make_shared<NurbsCurve>(points, weights, knots, 3);
                t0 = length(0.0, 2.0);
                t1 = length(3.0, 6.0);
            }
        }
        // Now and then from right beside its plane, or in it.
        Vec3 way = anyWay(rng);
        if (k % 3 == 0) way = frame.x * std::cos(0.1 * k) + frame.y * std::sin(0.1 * k);
        if (k % 9 == 0) way = way + frame.z * std::pow(10.0, -(k % 12));
        const Vec3 up = anyWay(rng);
        const ViewPlane plane({anyWay(rng), way, up});
        const auto pieces = flattened(curve, t0, t1, plane, kTol);
        check(curve, t0, t1, plane, pieces, 0.2 * kTol, "curve " + std::to_string(k));
    }
}
