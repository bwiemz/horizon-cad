// IntersectionCurve (exact kernel, stage 4): a fitted curve that keeps its two surfaces.

#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <memory>
#include <numbers>
#include <stdexcept>
#include <utility>
#include <vector>

#include "horizon/geometry/Frame.h"
#include "horizon/geometry/curves/IntersectionCurve.h"
#include "horizon/geometry/curves/Nurbs2D.h"
#include "horizon/geometry/curves/NurbsCurve.h"
#include "horizon/geometry/surfaces/AnalyticSurfaces.h"
#include "horizon/geometry/surfaces/SignedDistance.h"
#include "horizon/math/Mat4.h"
#include "horizon/math/Vec2.h"
#include "horizon/math/Vec3.h"

namespace {

using hz::geo::CurveKind;
using hz::geo::Cylinder;
using hz::geo::Frame;
using hz::geo::IntersectionCurve;
using hz::geo::joined;
using hz::geo::Nurbs2D;
using hz::geo::NurbsCurve;
using hz::geo::Plane;
using hz::geo::signedDistance;
using hz::geo::Surface;
using hz::geo::SurfaceKind;
using hz::math::Mat4;
using hz::math::Vec2;
using hz::math::Vec3;

constexpr double kPi = std::numbers::pi;

/// The basis function values N_0..N_{n-1} of degree @p p at @p t (The NURBS Book, A2.1 and A2.2).
std::vector<double> basisAll(const std::vector<double>& knots, int n, int p, double t) {
    int span = p;
    while (span < n - 1 && t >= knots[static_cast<size_t>(span + 1)]) ++span;
    std::vector<double> local(static_cast<size_t>(p) + 1, 0.0);
    std::vector<double> left(static_cast<size_t>(p) + 1, 0.0);
    std::vector<double> right(static_cast<size_t>(p) + 1, 0.0);
    local[0] = 1.0;
    for (int j = 1; j <= p; ++j) {
        left[static_cast<size_t>(j)] = t - knots[static_cast<size_t>(span + 1 - j)];
        right[static_cast<size_t>(j)] = knots[static_cast<size_t>(span + j)] - t;
        double saved = 0.0;
        for (int r = 0; r < j; ++r) {
            const double temp = local[static_cast<size_t>(r)] / (right[static_cast<size_t>(r + 1)] +
                                                                 left[static_cast<size_t>(j - r)]);
            local[static_cast<size_t>(r)] = saved + right[static_cast<size_t>(r + 1)] * temp;
            saved = left[static_cast<size_t>(j - r)] * temp;
        }
        local[static_cast<size_t>(j)] = saved;
    }
    std::vector<double> all(static_cast<size_t>(n), 0.0);
    for (int j = 0; j <= p; ++j)
        all[static_cast<size_t>(span - p + j)] = local[static_cast<size_t>(j)];
    return all;
}

/// Test-only: the clamped cubic through @p points at the parameters @p at (increasing), by
/// solving the interpolation system densely. (The kernel's own fitting is stage 4's Task 7.)
NurbsCurve interpolate(const std::vector<Vec3>& points, const std::vector<double>& at) {
    const int n = static_cast<int>(points.size());
    constexpr int p = 3;
    std::vector<double> knots(static_cast<size_t>(n + p + 1));
    for (int i = 0; i <= p; ++i) {
        knots[static_cast<size_t>(i)] = at.front();
        knots[static_cast<size_t>(n + i)] = at.back();
    }
    for (int j = 1; j < n - p; ++j) {
        double sum = 0.0;
        for (int i = j; i < j + p; ++i) sum += at[static_cast<size_t>(i)];
        knots[static_cast<size_t>(j + p)] = sum / p;
    }
    std::vector<std::vector<double>> a(static_cast<size_t>(n));
    std::vector<Vec3> rhs = points;
    for (int k = 0; k < n; ++k)
        a[static_cast<size_t>(k)] = basisAll(knots, n, p, at[static_cast<size_t>(k)]);
    for (int col = 0; col < n; ++col) {
        int pivot = col;
        for (int r = col + 1; r < n; ++r) {
            if (std::abs(a[static_cast<size_t>(r)][static_cast<size_t>(col)]) >
                std::abs(a[static_cast<size_t>(pivot)][static_cast<size_t>(col)])) {
                pivot = r;
            }
        }
        std::swap(a[static_cast<size_t>(col)], a[static_cast<size_t>(pivot)]);
        std::swap(rhs[static_cast<size_t>(col)], rhs[static_cast<size_t>(pivot)]);
        for (int r = col + 1; r < n; ++r) {
            const double f = a[static_cast<size_t>(r)][static_cast<size_t>(col)] /
                             a[static_cast<size_t>(col)][static_cast<size_t>(col)];
            for (int c = col; c < n; ++c) {
                a[static_cast<size_t>(r)][static_cast<size_t>(c)] -=
                    f * a[static_cast<size_t>(col)][static_cast<size_t>(c)];
            }
            rhs[static_cast<size_t>(r)] -= rhs[static_cast<size_t>(col)] * f;
        }
    }
    std::vector<Vec3> controls(static_cast<size_t>(n));
    for (int i = n - 1; i >= 0; --i) {
        Vec3 sum = rhs[static_cast<size_t>(i)];
        for (int c = i + 1; c < n; ++c) {
            sum -= controls[static_cast<size_t>(c)] *
                   a[static_cast<size_t>(i)][static_cast<size_t>(c)];
        }
        controls[static_cast<size_t>(i)] = sum / a[static_cast<size_t>(i)][static_cast<size_t>(i)];
    }
    return NurbsCurve(std::move(controls), std::vector<double>(static_cast<size_t>(n), 1.0),
                      std::move(knots), p);
}

std::shared_ptr<const Nurbs2D> interpolate2D(const std::vector<Vec2>& points,
                                             const std::vector<double>& at) {
    std::vector<Vec3> lifted;
    for (const Vec2& q : points) lifted.push_back({q.x, q.y, 0.0});
    const NurbsCurve c = interpolate(lifted, at);
    std::vector<Vec2> controls;
    for (const Vec3& q : c.controlPoints()) controls.emplace_back(q.x, q.y);
    return std::make_shared<Nurbs2D>(std::move(controls), c.weights(), c.knots(), c.degree());
}

/// A tilted plane meeting a cylinder in an ellipse, with its fit through 40 exact points.
struct EllipseFixture {
    std::shared_ptr<const Plane> plane;
    std::shared_ptr<const Cylinder> cylinder;
    std::shared_ptr<const IntersectionCurve> curve;
    double size = 4.0;
};

EllipseFixture ellipseFixture() {
    EllipseFixture fx;
    const Frame planeFrame = Frame::fromAxis({0.3, -0.2, 0.5}, Vec3{0.3, 0.2, 1.0}, {1, 0, 0});
    const Frame cylFrame = Frame::fromAxis({0.2, 0.1, -0.4}, Vec3{0.0, 0.0, 1.0}, {1, 0, 0});
    fx.plane = std::make_shared<Plane>(planeFrame, 1.0);
    fx.cylinder = std::make_shared<Cylinder>(cylFrame, 1.5, 1.0);
    const Vec3 n = planeFrame.x.cross(planeFrame.y);

    constexpr int kPieces = 40;
    std::vector<Vec3> points;
    std::vector<double> at;
    std::vector<Vec2> onPlane;
    std::vector<Vec2> onCylinder;
    for (int k = 0; k <= kPieces; ++k) {
        const double u = 2.0 * kPi * k / kPieces;
        const Vec3 ring =
            cylFrame.origin + (cylFrame.x * std::cos(u) + cylFrame.y * std::sin(u)) * 1.5;
        const double v = -(ring - planeFrame.origin).dot(n) / cylFrame.z.dot(n);
        const Vec3 p = ring + cylFrame.z * v;
        points.push_back(p);
        at.push_back(u);
        onPlane.push_back(fx.plane->invert(p));
        onCylinder.emplace_back(u, v);  // u unwrapped: it runs on past 2 pi
    }
    auto fit = std::make_shared<NurbsCurve>(interpolate(points, at));
    // The fit's own farthest stand-off from either surface, measured densely, and a margin.
    double worst = 0.0;
    for (int i = 0; i <= 4000; ++i) {
        const double t = at.front() + (at.back() - at.front()) * i / 4000.0;
        const Vec3 p = fit->evaluate(t);
        worst = std::max({worst, std::abs(*signedDistance(*fx.plane, p)),
                          std::abs(*signedDistance(*fx.cylinder, p))});
    }
    fx.curve =
        std::make_shared<IntersectionCurve>(fx.plane, fx.cylinder, fit, interpolate2D(onPlane, at),
                                            interpolate2D(onCylinder, at), worst * 1.1);
    return fx;
}

}  // namespace

TEST(IntersectionCurve, ItsRefinedPointsLieOnBothSurfaces) {
    const EllipseFixture fx = ellipseFixture();
    const IntersectionCurve& c = *fx.curve;
    EXPECT_EQ(c.kind(), CurveKind::Intersection);
    EXPECT_GT(c.tolerance(), 0.0);
    EXPECT_LT(c.tolerance(), 1e-3);  // 40 cubic pieces round an ellipse of radius 1.5 closely

    const auto expectOnBoth = [&](const IntersectionCurve& curve, const char* what) {
        const auto range = curve.range();
        double offA = 0.0;
        double offB = 0.0;
        double refinedFromFit = 0.0;
        for (int i = 0; i < 100; ++i) {
            const double t = range.min + (range.max - range.min) * (i + 0.37) / 100.0;
            const Vec3 fitPoint = curve.evaluate(t);
            EXPECT_LE(std::abs(*signedDistance(*curve.surfaceA(), fitPoint)), curve.tolerance())
                << what;
            EXPECT_LE(std::abs(*signedDistance(*curve.surfaceB(), fitPoint)), curve.tolerance())
                << what;
            const Vec3 p = curve.refined(t);
            offA = std::max(offA, std::abs(*signedDistance(*curve.surfaceA(), p)));
            offB = std::max(offB, std::abs(*signedDistance(*curve.surfaceB(), p)));
            refinedFromFit = std::max(refinedFromFit, (p - fitPoint).length());
        }
        EXPECT_LE(offA, 1e-12 * fx.size) << what;
        EXPECT_LE(offB, 1e-12 * fx.size) << what;
        // The refined point is the fit's, corrected: it moves no farther than the fit's own error.
        EXPECT_LE(refinedFromFit, 2.0 * curve.tolerance()) << what;
    };
    expectOnBoth(c, "as made");

    // A rigid motion keeps both: the surfaces, the fit and the pcurves move together.
    const Mat4 motion =
        Mat4::translation({1.5, -2.0, 0.7}) * Mat4::rotationX(0.6) * Mat4::rotationZ(-1.1);
    const auto moved = c.transformed(motion);
    const auto* movedCurve = dynamic_cast<const IntersectionCurve*>(moved.get());
    ASSERT_NE(movedCurve, nullptr);
    EXPECT_NEAR(movedCurve->tolerance(), c.tolerance(),
                1e-15 * c.tolerance());  // scaleOf is 1 +- ulps
    for (const double t : {0.0, 1.3, 4.0}) {
        EXPECT_LE((movedCurve->evaluate(t) - motion.transformPoint(c.evaluate(t))).length(), 1e-12);
    }
    expectOnBoth(*movedCurve, "moved");
}

TEST(IntersectionCurve, ACopyThatIsNoSimilarityKeepsItsSurfaces) {
    const EllipseFixture fx = ellipseFixture();
    const IntersectionCurve& c = *fx.curve;
    // Stretched, sheared, and turned inside out; by no more than twice.
    Mat4 shear = Mat4::identity();
    shear.m[0][2] = 0.7;
    const std::pair<const char*, Mat4> ways[] = {
        {"stretched", Mat4::scale({1.0, 1.7, 0.6})},
        {"sheared", shear},
        {"mirrored and moved",
         Mat4::translation({3, 1, -2}) * Mat4::rotationX(0.4) * Mat4::scale({-1.3, 0.8, 1.0})},
    };
    for (const auto& [what, way] : ways) {
        SCOPED_TRACE(what);
        const auto moved = c.stretched(way, 2.0);
        ASSERT_NE(moved, nullptr);
        EXPECT_EQ(moved->surfaceA()->kind(), SurfaceKind::Nurbs);
        EXPECT_EQ(moved->surfaceB()->kind(), SurfaceKind::Nurbs);
        EXPECT_EQ(moved->range().min, c.range().min);
        EXPECT_EQ(moved->range().max, c.range().max);
        EXPECT_DOUBLE_EQ(moved->tolerance(), 2.0 * c.tolerance());
        const Mat4 back = way.inverse();
        for (int i = 0; i <= 200; ++i) {
            const double t = 2.0 * kPi * i / 200.0;
            const Vec3 p = moved->evaluate(t);
            EXPECT_LE((p - way.transformPoint(c.evaluate(t))).length(), 1e-12);
            // Its courses are of that point, and its refined point is on both surfaces, as they
            // were before the move.
            const Vec2 a = moved->pcurveA()->evaluate(t);
            const Vec2 b = moved->pcurveB()->evaluate(t);
            EXPECT_LE((moved->surfaceA()->evaluate(a.x, a.y) - p).length(), moved->tolerance());
            EXPECT_LE((moved->surfaceB()->evaluate(b.x, b.y) - p).length(), moved->tolerance());
            const Vec3 q = back.transformPoint(moved->refined(t));
            EXPECT_LE(std::abs(*signedDistance(*fx.plane, q)), 1e-12 * fx.size);
            EXPECT_LE(std::abs(*signedDistance(*fx.cylinder, q)), 1e-12 * fx.size);
        }
        // Once more: a B-spline moves as it is, and its course with it.
        const auto again = moved->stretched(back, 2.0);
        ASSERT_NE(again, nullptr);
        EXPECT_EQ(again->pcurveB(), moved->pcurveB());
        EXPECT_LE((again->refined(1.0) - c.refined(1.0)).length(), 4.0 * c.tolerance());
    }
}

TEST(IntersectionCurve, ItIsItsFitToEveryCurveQuery) {
    const EllipseFixture fx = ellipseFixture();
    const IntersectionCurve& c = *fx.curve;
    const NurbsCurve& fit = *c.fit();
    EXPECT_EQ(c.range().min, fit.range().min);
    EXPECT_EQ(c.range().max, fit.range().max);
    EXPECT_FALSE(c.periodic());
    EXPECT_LE((c.evaluate(2.0) - fit.evaluate(2.0)).length(), 0.0);
    EXPECT_LE((c.derivatives(2.0).d1 - fit.derivatives(2.0).d1).length(), 0.0);
    const Vec3 near = fit.evaluate(3.0) + Vec3{0.01, 0.0, 0.02};
    EXPECT_NEAR(c.closestParameter(near), fit.closestPoint(near), 1e-7);
    const auto nurbs = c.toNurbs(1.0, 2.0);
    ASSERT_NE(nurbs, nullptr);
    EXPECT_LE((nurbs->evaluate(1.5) - fit.evaluate(1.5)).length(), 1e-12);
}

TEST(IntersectionCurve, ItsNearestPointIsFoundOnACurveOfManyTurns) {
    // A course that winds to and fro thirty times, its legs 0.2 apart: more turns than a look at
    // 21 places can tell apart.
    std::vector<Vec3> points;
    std::vector<double> at;
    std::vector<Vec2> flat;
    constexpr int kPoints = 360;
    for (int k = 0; k <= kPoints; ++k) {
        const double s = 30.0 * kPi * k / kPoints;
        points.push_back({0.2 * s / kPi, std::sin(s), 0.0});
        flat.emplace_back(points.back().x, points.back().y);
        at.push_back(s);
    }
    const auto plane = std::make_shared<Plane>(Frame{}, 1.0);
    const auto uv = interpolate2D(flat, at);
    const IntersectionCurve c(plane, plane, std::make_shared<NurbsCurve>(interpolate(points, at)),
                              uv, uv, 1e-7);
    for (int k = 0; k <= 1000; ++k) {
        const double t = at.back() * k / 1000.0;
        EXPECT_NEAR(c.closestParameter(c.evaluate(t)), t, 1e-9);
        // From beside it, half a way to the next leg at most.
        const Vec3 p = c.evaluate(t) + Vec3{0.0, 0.0, 0.3};
        EXPECT_NEAR(c.closestParameter(p), t, 1e-7);
    }
    // Past an end, the end.
    EXPECT_EQ(c.closestParameter({-1.0, 0.0, 0.0}), 0.0);
    EXPECT_EQ(c.closestParameter({7.0, 0.0, 0.0}), at.back());
}

TEST(IntersectionCurve, ARefinementThatCannotGoOnReturnsItsBestPoint) {
    // Two parallel planes never meet: the step is singular, and the point is the surfaces'
    // midway, within what the fit said.
    const Frame low = Frame::fromAxis({0, 0, 0}, {0, 0, 1});
    const Frame high = Frame::fromAxis({0, 0, 1e-9}, {0, 0, 1});
    const auto a = std::make_shared<Plane>(low);
    const auto b = std::make_shared<Plane>(high);
    const auto fit = std::make_shared<NurbsCurve>(std::vector<Vec3>{{0, 0, 0}, {1, 0, 0}},
                                                  std::vector<double>{1.0, 1.0},
                                                  std::vector<double>{0, 0, 1, 1}, 1);
    const auto line2d =
        std::make_shared<Nurbs2D>(std::vector<Vec2>{{0, 0}, {1, 0}}, std::vector<double>{1.0, 1.0},
                                  std::vector<double>{0, 0, 1, 1}, 1);
    const IntersectionCurve c(a, b, fit, line2d, line2d, 1e-9);
    const Vec3 p = c.refined(0.5);
    EXPECT_TRUE(std::isfinite(p.x) && std::isfinite(p.y) && std::isfinite(p.z));
    EXPECT_LE((p - c.evaluate(0.5)).length(), 1e-8);
}

/// The part of @p c from @p t0 to @p t1, with its parameters from @p start, and its course on the
/// second surface @p turn on in u: as a part found by itself would come.
IntersectionCurve partOf(const IntersectionCurve& c, double t0, double t1, double start,
                         double turn) {
    const auto movedKnots = [&](std::vector<double> knots) {
        for (double& k : knots) k += start - t0;
        return knots;
    };
    const auto course = [&](const hz::geo::Curve2D& of, double du) {
        const NurbsCurve part = dynamic_cast<const Nurbs2D&>(of).curve().segment(t0, t1);
        std::vector<Vec2> controls;
        for (const Vec3& q : part.controlPoints()) controls.emplace_back(q.x + du, q.y);
        return std::make_shared<Nurbs2D>(std::move(controls), part.weights(),
                                         movedKnots(part.knots()), part.degree());
    };
    const NurbsCurve part = c.fit()->segment(t0, t1);
    return {c.surfaceA(),
            c.surfaceB(),
            std::make_shared<NurbsCurve>(part.controlPoints(), part.weights(),
                                         movedKnots(part.knots()), part.degree()),
            course(*c.pcurveA(), 0.0),
            course(*c.pcurveB(), turn),
            c.tolerance()};
}

TEST(IntersectionCurve, TwoPartsOfACurveAreJoined) {
    const EllipseFixture fx = ellipseFixture();
    const IntersectionCurve first = partOf(*fx.curve, 1.0, 4.0, 1.0, 0.0);
    // Found in another window of the cylinder's u, and from another parameter.
    const IntersectionCurve second = partOf(*fx.curve, 4.0, 6.0, -7.0, -2.0 * kPi);
    // From a little after the one's start to a little before the other's end.
    const auto whole = joined({&first, 1.25, 4.0}, {&second, -7.0, -5.5}, 1e-9);
    ASSERT_NE(whole, nullptr);
    EXPECT_DOUBLE_EQ(whole->range().min, 1.25);
    EXPECT_DOUBLE_EQ(whole->range().max, 5.5);
    EXPECT_NEAR(whole->tolerance(), fx.curve->tolerance(), 1e-12);
    for (int i = 0; i <= 100; ++i) {
        const double t = 1.25 + 4.25 * i / 100.0;
        EXPECT_LT((whole->evaluate(t) - fx.curve->evaluate(t)).length(), 1e-12) << t;
        const Vec2 a = whole->pcurveA()->evaluate(t) - fx.curve->pcurveA()->evaluate(t);
        const Vec2 b = whole->pcurveB()->evaluate(t) - fx.curve->pcurveB()->evaluate(t);
        EXPECT_LT(a.length(), 1e-12) << t;
        EXPECT_LT(b.length(), 1e-12) << t;
    }
}

TEST(IntersectionCurve, StretchesOfTwoFitsAreJoinedWhicheverWayTheyRun) {
    // The same curve as two Booleans find it: one fit of it from the middle of the other, of the
    // surfaces in the other order, run either way.
    const EllipseFixture fx = ellipseFixture();
    const IntersectionCurve& one = *fx.curve;
    const IntersectionCurve two(one.surfaceB(), one.surfaceA(), one.fit(), one.pcurveB(),
                                one.pcurveA(), one.tolerance());
    const auto expectRun = [&](const IntersectionCurve& whole, double from, double to) {
        const double way = to > from ? 1.0 : -1.0;
        const auto range = whole.range();
        EXPECT_DOUBLE_EQ(range.max - range.min, std::abs(to - from));
        for (int i = 0; i <= 100; ++i) {
            const double t = range.min + (range.max - range.min) * i / 100.0;
            const double own = from + way * (t - range.min);
            const Vec3 p = whole.evaluate(t);
            EXPECT_LT((p - one.evaluate(own)).length(), 1e-12) << t;
            const Vec2 a = whole.pcurveA()->evaluate(t);
            const Vec2 b = whole.pcurveB()->evaluate(t);
            EXPECT_LE((whole.surfaceA()->evaluate(a.x, a.y) - p).length(), one.tolerance()) << t;
            EXPECT_LE((whole.surfaceB()->evaluate(b.x, b.y) - p).length(), one.tolerance()) << t;
        }
    };
    for (const IntersectionCurve* second : {&one, &two}) {
        const auto on = joined({&one, 1.3, 2.9}, {second, 2.9, 5.1}, 1e-9);
        ASSERT_NE(on, nullptr);
        EXPECT_EQ(on->surfaceA(), one.surfaceA());
        EXPECT_DOUBLE_EQ(on->range().min, 1.3);
        expectRun(*on, 1.3, 5.1);
        const auto back = joined({&one, 5.1, 2.9}, {second, 2.9, 1.3}, 1e-9);
        ASSERT_NE(back, nullptr);
        expectRun(*back, 5.1, 1.3);
    }
    // A fit that itself runs the other way.
    const auto turned = joined({&one, 5.1, 2.9}, {&one, 2.9, 0.7}, 1e-9);
    ASSERT_NE(turned, nullptr);
    const auto range = turned->range();
    const auto mixed = joined({&one, 5.9, 5.1}, {turned.get(), range.min, range.max}, 1e-9);
    ASSERT_NE(mixed, nullptr);
    expectRun(*mixed, 5.9, 0.7);
    const auto against = joined({turned.get(), range.max, range.min}, {&one, 5.1, 5.9}, 1e-9);
    ASSERT_NE(against, nullptr);
    expectRun(*against, 0.7, 5.9);
}

TEST(IntersectionCurve, ItsCourseThroughAPoleBreaksThere) {
    // The circle a plane cuts from a ball over its pole, found up to it and on from it: the angle
    // round the ball jumps half a turn there.
    const auto ball = std::make_shared<hz::geo::Sphere>(Frame{}, 10.0);
    const auto plane =
        std::make_shared<Plane>(Frame::fromAxis({0, 0, 0}, Vec3{0, -1, 0}, Vec3{1, 0, 0}), 1.0);
    const auto arc = [&](double from, double to) {  // by the angle up from (10, 0, 0)
        std::vector<Vec3> points;
        std::vector<double> at;
        std::vector<Vec2> onBall;
        std::vector<Vec2> onPlane;
        for (int k = 0; k <= 20; ++k) {
            const double a = from + (to - from) * k / 20.0;
            points.push_back(Vec3{std::cos(a), 0.0, std::sin(a)} * 10.0);
            at.push_back(a);
            onBall.emplace_back(to > 2.0 ? kPi : 0.0, to > 2.0 ? kPi - a : a);
            onPlane.push_back(plane->invert(points.back()));
        }
        return IntersectionCurve(ball, plane, std::make_shared<NurbsCurve>(interpolate(points, at)),
                                 interpolate2D(onBall, at), interpolate2D(onPlane, at), 1e-6);
    };
    const IntersectionCurve up = arc(0.3, kPi / 2);
    const IntersectionCurve down = arc(kPi / 2, 2.9);
    const auto whole = joined({&up, 0.3, kPi / 2}, {&down, kPi / 2, 2.9}, 1e-9);
    ASSERT_NE(whole, nullptr);
    // A part of it, cut at the pole and beside it, is as well.
    const auto part = joined({whole.get(), 1.0, 1.5}, {whole.get(), 1.5, 2.0}, 1e-9);
    ASSERT_NE(part, nullptr);
    const auto after = joined({whole.get(), 1.0, kPi / 2}, {whole.get(), kPi / 2, 2.0}, 1e-9);
    ASSERT_NE(after, nullptr);
    for (const auto& c : {whole, part, after}) {
        const auto range = c->range();
        for (int i = 0; i <= 1000; ++i) {
            const double t = range.min + (range.max - range.min) * i / 1000.0;
            const Vec2 uv = c->pcurveA()->evaluate(t);
            EXPECT_LT((ball->evaluate(uv.x, uv.y) - c->evaluate(t)).length(), 1e-5) << t;
        }
    }
}

TEST(IntersectionCurve, OneThatClosesIsStartedElsewhere) {
    const EllipseFixture fx = ellipseFixture();
    const IntersectionCurve& c = *fx.curve;
    const double start = 2.0;
    const auto whole = joined({&c, start, 2.0 * kPi}, {&c, 0.0, start}, 1e-6);
    ASSERT_NE(whole, nullptr);
    EXPECT_DOUBLE_EQ(whole->range().min, start);
    EXPECT_DOUBLE_EQ(whole->range().max, start + 2.0 * kPi);
    for (int i = 0; i <= 100; ++i) {
        const double t = start + 2.0 * kPi * i / 100.0;
        const double own = t > 2.0 * kPi ? t - 2.0 * kPi : t;
        EXPECT_LT((whole->evaluate(t) - fx.curve->evaluate(own)).length(), 1e-12) << t;
        // Its course on the cylinder runs on.
        EXPECT_NEAR(whole->pcurveB()->evaluate(t).x, t, 1e-9) << t;
    }
}

TEST(IntersectionCurve, OneOfTwoFitsThatClosesHasOneEnd) {
    // The other half from a fit that stands a little off, as another Boolean's does: a curve is
    // taken for a closed one by its two ends being one point.
    const EllipseFixture fx = ellipseFixture();
    const IntersectionCurve& one = *fx.curve;
    std::vector<Vec3> moved = one.fit()->controlPoints();
    for (Vec3& q : moved) q = q + Vec3(0.0, 0.0, 3e-8);
    const IntersectionCurve two(
        one.surfaceA(), one.surfaceB(),
        std::make_shared<NurbsCurve>(moved, one.fit()->weights(), one.fit()->knots(),
                                     one.fit()->degree()),
        one.pcurveA(), one.pcurveB(), one.tolerance());
    const auto whole = joined({&one, 0.0, 3.0}, {&two, 3.0, 2.0 * kPi}, 1e-6);
    ASSERT_NE(whole, nullptr);
    const auto range = whole->range();
    EXPECT_EQ((whole->fit()->evaluate(range.max) - whole->fit()->evaluate(range.min)).length(),
              0.0);
    EXPECT_GE(whole->tolerance(), one.tolerance() + 5.9e-8);
    // One that does not come round keeps its own ends.
    const auto open = joined({&one, 0.0, 3.0}, {&two, 3.0, 6.0}, 1e-6);
    ASSERT_NE(open, nullptr);
    EXPECT_LT((open->fit()->evaluate(6.0) - two.fit()->evaluate(6.0)).length(), 1e-12);
}

TEST(IntersectionCurve, WhatIsNotOneCurveIsNotJoined) {
    const EllipseFixture fx = ellipseFixture();
    const IntersectionCurve first = partOf(*fx.curve, 1.0, 4.0, 1.0, 0.0);
    const IntersectionCurve second = partOf(*fx.curve, 4.0, 6.0, 4.0, 0.0);
    // They do not meet: a thousandth too far on, and the other way round.
    const IntersectionCurve later = partOf(*fx.curve, 4.001, 6.0, 0.0, 0.0);
    EXPECT_EQ(joined({&first, 1.0, 4.0}, {&later, 0.0, later.range().max}, 1e-9), nullptr);
    EXPECT_NE(joined({&first, 1.0, 4.0}, {&later, 0.0, later.range().max}, 1e-2), nullptr);
    EXPECT_EQ(joined({&second, 4.0, 6.0}, {&first, 1.0, 4.0}, 1e-9), nullptr);
    // They meet, and the one comes back along the other.
    EXPECT_EQ(joined({&first, 1.0, 4.0}, {&first, 4.0, 1.0}, 1e-9), nullptr);
    // They meet at a corner: the second turned a quarter about where the first ends.
    const Vec3 at = fx.curve->evaluate(4.0);
    std::vector<Vec3> turned;
    for (const Vec3& q : second.fit()->controlPoints()) {
        const Vec3 off = q - at;
        turned.push_back(at + Vec3{-off.y, off.x, off.z});
    }
    const IntersectionCurve corner(
        second.surfaceA(), second.surfaceB(),
        std::make_shared<NurbsCurve>(turned, second.fit()->weights(), second.fit()->knots(), 3),
        second.pcurveA(), second.pcurveB(), second.tolerance());
    EXPECT_EQ(joined({&first, 1.0, 4.0}, {&corner, 4.0, 6.0}, 1e-9), nullptr);
    // They are of two pairs of surfaces.
    const IntersectionCurve elsewhere(second.surfaceA(), std::make_shared<Cylinder>(*fx.cylinder),
                                      second.fit(), second.pcurveA(), second.pcurveB(),
                                      second.tolerance());
    EXPECT_EQ(joined({&first, 1.0, 4.0}, {&elsewhere, 4.0, 6.0}, 1e-9), nullptr);
    // Nothing is left of one of them.
    EXPECT_NE(joined({&first, 1.0, 4.0}, {&second, 4.0, 6.0}, 1e-9), nullptr);
    EXPECT_EQ(joined({&first, 4.0, 4.0}, {&second, 4.0, 6.0}, 1e-9), nullptr);
    EXPECT_EQ(joined({&first, 1.0, 4.0}, {&second, 4.0, 4.0}, 1e-9), nullptr);
    // One runs past its curve's end.
    EXPECT_EQ(joined({&first, 0.5, 4.0}, {&second, 4.0, 6.0}, 1e-9), nullptr);
    EXPECT_EQ(joined({&first, 1.0, 4.0}, {&second, 4.0, 6.5}, 1e-9), nullptr);
}

TEST(IntersectionCurve, ItNeedsItsSurfacesFitAndPcurves) {
    const Frame f = Frame::fromAxis({0, 0, 0}, {0, 0, 1});
    const auto plane = std::make_shared<Plane>(f);
    const auto fit = std::make_shared<NurbsCurve>(std::vector<Vec3>{{0, 0, 0}, {1, 0, 0}},
                                                  std::vector<double>{1.0, 1.0},
                                                  std::vector<double>{0, 0, 1, 1}, 1);
    const auto line2d =
        std::make_shared<Nurbs2D>(std::vector<Vec2>{{0, 0}, {1, 0}}, std::vector<double>{1.0, 1.0},
                                  std::vector<double>{0, 0, 1, 1}, 1);
    EXPECT_THROW(IntersectionCurve(nullptr, plane, fit, line2d, line2d, 0.0),
                 std::invalid_argument);
    EXPECT_THROW(IntersectionCurve(plane, plane, nullptr, line2d, line2d, 0.0),
                 std::invalid_argument);
    EXPECT_THROW(IntersectionCurve(plane, plane, fit, nullptr, line2d, 0.0), std::invalid_argument);
}
