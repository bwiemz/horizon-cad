// The outlines of surfaces: where each turns from the viewer (exact kernel, stage 7).

#include <gtest/gtest.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <memory>
#include <random>
#include <string>
#include <vector>

#include "../PortableRandom.h"
#include "horizon/geometry/curves/AnalyticCurves.h"
#include "horizon/geometry/curves/NurbsCurve.h"
#include "horizon/geometry/surfaces/AnalyticSurfaces.h"
#include "horizon/geometry/surfaces/NurbsSurface.h"
#include "horizon/geometry/surfaces/Outline.h"
#include "horizon/geometry/surfaces/SignedDistance.h"
#include "horizon/math/Constants.h"
#include "horizon/math/ModelTolerance.h"
#include "horizon/math/Vec3.h"

namespace {

using hz::geo::Cone;
using hz::geo::CurveKind;
using hz::geo::Cylinder;
using hz::geo::Frame;
using hz::geo::NurbsSurface;
using hz::geo::Outline;
using hz::geo::Outlines;
using hz::geo::outlinesOf;
using hz::geo::Plane;
using hz::geo::Sphere;
using hz::geo::Surface;
using hz::geo::SurfaceDerivatives;
using hz::geo::Torus;
using hz::geo::intersect::UvBox;
using hz::math::kHalfPi;
using hz::math::kPi;
using hz::math::kTwoPi;
using hz::math::ModelTolerance;
using hz::math::Vec2;
using hz::math::Vec3;

Vec3 unit(const Vec3& v) {
    return v / v.length();
}

ModelTolerance within(double linear) {
    ModelTolerance t;
    t.linear = linear;
    return t;
}

UvBox whole(const Surface& s, double v0 = 0.0, double v1 = 1.0) {
    UvBox box{s.uRange(), s.vRange()};
    if (!std::isfinite(box.v.min)) box.v = {v0, v1};
    if (!std::isfinite(box.u.min)) box.u = {v0, v1};
    return box;
}

/// n . w at (u, v), n the unit normal.
double facing(const Surface& s, const Vec2& uv, const Vec3& w) {
    const SurfaceDerivatives d = s.derivatives(uv.x, uv.y);
    const Vec3 n = d.du.cross(d.dv);
    return n.length() > 0.0 ? n.dot(w) / n.length() : 0.0;
}

/// About how far the place at (u, v) is from where n . w is 0, in space.
double offOutline(const Surface& s, const Vec2& uv, const Vec3& w) {
    const SurfaceDerivatives d = s.derivatives(uv.x, uv.y);
    const double g = d.du.cross(d.dv).dot(w);
    const double gu = (d.duu.cross(d.dv) + d.du.cross(d.duv)).dot(w);
    const double gv = (d.duv.cross(d.dv) + d.du.cross(d.dvv)).dot(w);
    // The way across it in space is no shorter than the larger of the two along u and along v.
    const double byU = d.du.length() > 0.0 ? std::abs(gu) / d.du.length() : 0.0;
    const double byV = d.dv.length() > 0.0 ? std::abs(gv) / d.dv.length() : 0.0;
    const double steep = std::max(byU, byV);
    return steep > 0.0 ? std::abs(g) / steep : 0.0;
}

/// Checks that every place of @p outlines is where the surface turns from the viewer, to @p
/// allowed, and the course of each that has one in step with it.
void checkOn(const Surface& s, const Outlines& outlines, const Vec3& w, double allowed,
             const std::string& what) {
    EXPECT_EQ(outlines.problem, "") << what;
    for (const Outline& o : outlines.curves) {
        ASSERT_NE(o.curve, nullptr) << what;
        ASSERT_LT(o.t0, o.t1) << what;
        double worst = 0.0;
        double off = 0.0;
        double step = 0.0;
        for (int i = 0; i <= 200; ++i) {
            const double t = o.t0 + (o.t1 - o.t0) * i / 200.0;
            const Vec3 p = o.curve->evaluate(t);
            const Vec2 uv = o.at(s, t);
            const Vec2 near = s.kind() == hz::geo::SurfaceKind::Nurbs
                                  ? [&] {
                                        const auto [u, v] =
                                            static_cast<const NurbsSurface&>(s).project(p, uv.x,
                                                                                        uv.y);
                                        return Vec2(u, v);
                                    }()
                                  : uv;
            off = std::max(off, (s.evaluate(near.x, near.y) - p).length());
            step = std::max(step, (s.evaluate(uv.x, uv.y) - p).length());
            worst = std::max(worst, offOutline(s, near, w));
        }
        EXPECT_LE(off, allowed) << what;
        EXPECT_LE(worst, 2.0 * allowed) << what;
        EXPECT_LE(step, 50.0 * allowed) << what;
        const double gap = (o.curve->evaluate(o.t0) - o.curve->evaluate(o.t1)).length();
        if (o.closed) {
            EXPECT_LE(gap, allowed) << what;
        }
    }
}

/// Checks that an outline passes within @p reach of every place where the facing changes along the
/// lines of a grid of @p n by @p n in (u, v).
void checkComplete(const Surface& s, const UvBox& box, const Outlines& outlines, const Vec3& w,
                   double reach, int n, const std::string& what) {
    std::vector<Vec3> on;
    for (const Outline& o : outlines.curves) {
        for (int i = 0; i <= 2000; ++i) {
            on.push_back(o.curve->evaluate(o.t0 + (o.t1 - o.t0) * i / 2000.0));
        }
    }
    const auto at = [&](double i, double j) {
        return Vec2(box.u.min + (box.u.max - box.u.min) * i / n,
                    box.v.min + (box.v.max - box.v.min) * j / n);
    };
    int changes = 0;
    int missed = 0;
    const auto look = [&](Vec2 a, Vec2 b) {
        double ga = facing(s, a, w);
        const double gb = facing(s, b, w);
        if (std::abs(ga) < 1e-9 || std::abs(gb) < 1e-9 || (ga < 0.0) == (gb < 0.0)) return;
        for (int k = 0; k < 50; ++k) {
            const Vec2 m = (a + b) * 0.5;
            const double gm = facing(s, m, w);
            ((gm < 0.0) == (ga < 0.0) ? a : b) = m;
        }
        ++changes;
        const Vec3 p = s.evaluate(a.x, a.y);
        double least = 1e300;
        for (const Vec3& q : on) least = std::min(least, (p - q).length());
        if (least > reach) ++missed;
    };
    for (int i = 0; i < n; ++i) {
        for (int j = 0; j < n; ++j) {
            if (i + 1 < n) look(at(i + 0.5, j + 0.5), at(i + 1.5, j + 0.5));
            if (j + 1 < n) look(at(i + 0.5, j + 0.5), at(i + 0.5, j + 1.5));
        }
    }
    EXPECT_EQ(missed, 0) << what << ": of " << changes;
}

Vec3 anyWay(std::mt19937& rng) {
    while (true) {
        const double x = hz::test::Uniform(-1.0, 1.0)(rng);
        const double y = hz::test::Uniform(-1.0, 1.0)(rng);
        const double z = hz::test::Uniform(-1.0, 1.0)(rng);
        const Vec3 v(x, y, z);
        if (v.length() > 0.1 && v.length() < 1.0) return unit(v);
    }
}

/// How far the farthest place of @p from is off @p to: in space, or as seen from @p way.
double farthest(const Outlines& from, const Outlines& to, const Vec3& way = {}) {
    const auto seen = [&](const Vec3& v) { return v - way * v.dot(way); };
    // From @p t on to the nearest place round it.
    const auto nearest = [&](const Outline& b, double t, const Vec3& p) {
        double least = 1e300;
        for (int k = 0; k < 10; ++k) {
            t = std::clamp(t, b.t0, b.t1);
            const Vec3 off = seen(b.curve->evaluate(t) - p);
            least = std::min(least, off.length());
            const Vec3 d = seen(b.curve->derivatives(t).d1);
            if (!(d.dot(d) > 0.0)) break;
            t -= off.dot(d) / d.dot(d);
        }
        return least;
    };
    double worst = 0.0;
    for (const Outline& a : from.curves) {
        for (int i = 0; i <= 60; ++i) {
            const Vec3 p = a.curve->evaluate(a.t0 + (a.t1 - a.t0) * i / 60.0);
            double least = 1e300;
            for (const Outline& b : to.curves) {
                double t = b.curve->closestParameter(p);
                if (b.curve->periodic()) {
                    while (t < b.t0 - 1e-9) t += kTwoPi;
                    while (t > b.t1 + 1e-9) t -= kTwoPi;
                }
                least = std::min(least, nearest(b, t, p));
            }
            // What looks nearest need not be the nearest in space.
            for (const Outline& b : to.curves) {
                for (int k = 0; k <= 1000 && least > 1e-6 && way.length() > 0.0; ++k) {
                    least = std::min(least, nearest(b, b.t0 + (b.t1 - b.t0) * k / 1000.0, p));
                }
            }
            worst = std::max(worst, least);
        }
    }
    return worst;
}

}  // namespace

TEST(Outline, APlaneHasNoneAndIsSeenEdgeOnOrNot) {
    const Plane plane(Frame{});
    const UvBox box{{0.0, 10.0}, {0.0, 10.0}};
    EXPECT_FALSE(outlinesOf(plane, box, {0, 0, 1}, within(1e-6)).edgeOn);
    EXPECT_TRUE(outlinesOf(plane, box, {1, 0, 0}, within(1e-6)).edgeOn);
    EXPECT_TRUE(outlinesOf(plane, box, unit({1, 0, 1e-8}), within(1e-6)).edgeOn);
    EXPECT_FALSE(outlinesOf(plane, box, unit({1, 0, 1e-5}), within(1e-6)).edgeOn);
    EXPECT_TRUE(outlinesOf(plane, box, {0, 0, 1}, within(1e-6)).curves.empty());
}

TEST(Outline, ACylindersAreItsTwoOuterLines) {
    const Frame frame = Frame::fromAxis({3, 4, 5}, {0, 0, 1});
    const Cylinder c(frame, 2.0);
    const Outlines front = outlinesOf(c, whole(c, 1.0, 9.0), {0, -1, 0}, within(1e-6));
    ASSERT_EQ(front.curves.size(), 2u);
    std::vector<double> xs;
    for (const Outline& o : front.curves) {
        ASSERT_EQ(o.curve->kind(), CurveKind::Line);
        const Vec3 a = o.curve->evaluate(o.t0);
        const Vec3 b = o.curve->evaluate(o.t1);
        EXPECT_NEAR(a.z, 6.0, 1e-12);
        EXPECT_NEAR(b.z, 14.0, 1e-12);
        EXPECT_NEAR(a.y, 4.0, 1e-12);
        EXPECT_NEAR(b.y, 4.0, 1e-12);
        EXPECT_NEAR(a.x, b.x, 1e-12);
        xs.push_back(a.x);
    }
    std::sort(xs.begin(), xs.end());
    EXPECT_NEAR(xs[0], 1.0, 1e-12);
    EXPECT_NEAR(xs[1], 5.0, 1e-12);
    // Along its axis it is a circle, and has none.
    const Outlines top = outlinesOf(c, whole(c, 1.0, 9.0), {0, 0, 1}, within(1e-6));
    EXPECT_TRUE(top.edgeOn);
    EXPECT_TRUE(top.curves.empty());
}

TEST(Outline, AConesAreTwoLinesWhereItIsSeenFromTheSideAndNoneFromAbove) {
    // A right angle at the tip: seen from above 45 degrees none, from below two.
    const Cone cone(Frame{}, 1.0, kPi / 4.0);
    const UvBox box = whole(cone, 0.0, 4.0);
    const auto from = [&](double up) {
        return outlinesOf(cone, box, {std::cos(up), 0.0, std::sin(up)}, within(1e-6));
    };
    EXPECT_EQ(from(kPi / 4.0 + 0.01).curves.size(), 0u);
    EXPECT_EQ(from(-kPi / 4.0 - 0.01).curves.size(), 0u);
    const Outlines level = from(0.0);
    ASSERT_EQ(level.curves.size(), 2u);
    for (const Outline& o : level.curves) {
        EXPECT_EQ(o.curve->kind(), CurveKind::Line);
        EXPECT_NEAR(std::abs(o.curve->evaluate(0.0).y), 1.0, 1e-12);
        EXPECT_NEAR(std::abs(o.curve->evaluate(4.0).y), 5.0, 1e-12);
    }
    for (const double up : {-0.7, -0.3, 0.2, 0.75}) {
        const Outlines some = from(up);
        ASSERT_EQ(some.curves.size(), 2u);
        checkOn(cone, some, {std::cos(up), 0.0, std::sin(up)}, 1e-12, "cone");
    }
}

TEST(Outline, ABallsIsTheCircleSquareToTheWay) {
    const Sphere ball(Frame::fromAxis({1, 2, 3}, unit({1, 2, 2})), 4.0);
    const Vec3 w = unit({3, -1, 2});
    const Outlines o = outlinesOf(ball, whole(ball), w, within(1e-6));
    ASSERT_EQ(o.curves.size(), 1u);
    ASSERT_EQ(o.curves[0].curve->kind(), CurveKind::Circle);
    EXPECT_TRUE(o.curves[0].closed);
    const auto& circle = static_cast<const hz::geo::CircleCurve&>(*o.curves[0].curve);
    EXPECT_EQ(circle.radius(), 4.0);
    EXPECT_NEAR((circle.frame().origin - Vec3(1, 2, 3)).length(), 0.0, 1e-12);
    EXPECT_NEAR(std::abs(circle.frame().z.dot(w)), 1.0, 1e-12);
}

TEST(Outline, ARingsAreCirclesAlongItsAxisAndSquareToIt) {
    const Torus ring(Frame{}, 10.0, 2.0);
    const Outlines top = outlinesOf(ring, whole(ring), {0, 0, 1}, within(1e-6));
    ASSERT_EQ(top.curves.size(), 2u);
    std::vector<double> radii;
    for (const Outline& o : top.curves) {
        ASSERT_EQ(o.curve->kind(), CurveKind::Circle);
        radii.push_back(static_cast<const hz::geo::CircleCurve&>(*o.curve).radius());
    }
    std::sort(radii.begin(), radii.end());
    EXPECT_EQ(radii[0], 8.0);
    EXPECT_EQ(radii[1], 12.0);

    // From the side: both ends' tubes, each in two halves, and the top and the bottom circle, each
    // in two halves.
    const Outlines front = outlinesOf(ring, whole(ring), {0, -1, 0}, within(1e-6));
    ASSERT_EQ(front.curves.size(), 8u);
    checkOn(ring, front, {0, -1, 0}, 1e-12, "ring from the side");
    int small = 0;
    for (const Outline& o : front.curves) {
        ASSERT_EQ(o.curve->kind(), CurveKind::Circle);
        EXPECT_NEAR(o.t1 - o.t0, kPi, 1e-12);
        small += static_cast<const hz::geo::CircleCurve&>(*o.curve).radius() == 2.0 ? 1 : 0;
    }
    EXPECT_EQ(small, 4);
}

TEST(Outline, ARingsAtASlantAreFittedWithinATwentiethOfTheTolerance) {
    const Frame frame = Frame::fromAxis({5, -3, 1}, unit({1, 2, 3}));
    std::mt19937 rng(7);
    for (const double minor : {0.1, 2.0, 9.9}) {
        const Torus ring(frame, 10.0, minor);
        for (int k = 0; k < 20; ++k) {
            const Vec3 w = anyWay(rng);
            const Outlines o = outlinesOf(ring, whole(ring), w, within(1e-5));
            ASSERT_EQ(o.curves.size(), 2u);
            EXPECT_TRUE(o.curves[0].closed && o.curves[1].closed);
            checkOn(ring, o, w, 0.6e-6, "ring " + std::to_string(minor));
            checkComplete(ring, whole(ring), o, w, 0.05, 24, "ring " + std::to_string(minor));
        }
        // A hair off square to its axis, where they run round the ring in next to no turn.
        for (const double off : {1e-2, 1e-4, 1e-6, 1e-8}) {
            const Vec3 w = unit(frame.x + frame.z * off);
            const Outlines o = outlinesOf(ring, whole(ring), w, within(1e-5));
            ASSERT_GE(o.curves.size(), 2u);
            for (const Outline& c : o.curves) {
                for (int i = 0; i <= 500; ++i) {
                    const Vec3 p = c.curve->evaluate(c.t0 + (c.t1 - c.t0) * i / 500.0);
                    EXPECT_LE(std::abs(*hz::geo::signedDistance(ring, p)), 1e-6) << off;
                }
            }
        }
    }
}

TEST(Outline, ARingThatReachesItsAxisEndsThere) {
    std::mt19937 rng(8);
    for (const double major : {3.0, 1.0, 0.0, -1.0}) {
        const Torus ring(Frame{}, major, 3.0);
        ASSERT_TRUE(ring.reachesAxis());
        for (int k = 0; k < 20; ++k) {
            const Vec3 w = k == 0 ? Vec3(1, 0, 0) : anyWay(rng);
            const Outlines o = outlinesOf(ring, whole(ring), w, within(1e-5));
            const std::string what =
                "major " + std::to_string(major) + ", way " + std::to_string(k);
            for (const Outline& c : o.curves) {
                for (int i = 0; i <= 100; ++i) {
                    const Vec3 p = c.curve->evaluate(c.t0 + (c.t1 - c.t0) * i / 100.0);
                    EXPECT_LE(std::abs(*hz::geo::signedDistance(ring, p)), 1e-6) << what;
                }
            }
            checkComplete(ring, whole(ring), o, w, 0.05, 24, what);
        }
    }
}

TEST(Outline, ABSplineOfATypedSurfaceHasThatSurfaces) {
    std::mt19937 rng(9);
    const Frame frame = Frame::fromAxis({5, -3, 1}, unit({1, 2, 3}));
    const std::vector<std::pair<std::string, std::shared_ptr<const Surface>>> surfaces{
        {"cylinder", std::make_shared<Cylinder>(frame, 3.0)},
        {"cone", std::make_shared<Cone>(frame, 3.0, 0.3)},
        {"ball", std::make_shared<Sphere>(frame, 3.0)},
        {"ring", std::make_shared<Torus>(frame, 5.0, 2.0)}};
    for (const auto& [name, typed] : surfaces) {
        const UvBox box = whole(*typed, 0.0, 6.0);
        const auto spline = typed->toNurbs(box.u.min, box.u.max, box.v.min, box.v.max);
        for (int k = 0; k < 12; ++k) {
            // Straight at it too, along each of its axes.
            const Vec3 w = k == 0   ? frame.x
                           : k == 1 ? frame.y
                           : k == 2 ? unit(frame.x + frame.y)
                                    : anyWay(rng);
            const std::string what = name + ", way " + std::to_string(k);
            const Outlines exact = outlinesOf(*typed, box, w, within(1e-5));
            const Outlines found = outlinesOf(*spline, whole(*spline), w, within(1e-5));
            EXPECT_EQ(found.problem, "") << what;
            // Those of a ball seen square to its axis part at its poles.
            if (k > 2 || name == "cylinder" || name == "cone") {
                EXPECT_EQ(found.curves.size(), exact.curves.size()) << what;
            }
            EXPECT_LE(farthest(found, exact), 2e-6) << what;
            EXPECT_LE(farthest(exact, found), 2e-6) << what;
        }
    }
}

TEST(Outline, ABoxThatEndsAHairBesideAKnotAddsNone) {
    // As the box round a face is, taken from the courses of its edges: a span as wide as a hair,
    // which leans to the viewer as the rest of the surface there does.
    const Frame frame = Frame::fromAxis({5, -3, 1}, unit({1, 2, 3}));
    const Cylinder typed(frame, 30.0);
    for (const bool turned : {false, true}) {
        const auto spline = typed.toNurbs(0.0, 2.0 * kPi, 0.0, 200.0);
        UvBox all = whole(*spline);
        for (const double hair : {4e-10, -4e-10, 1e-8, -1e-8, 1e-7, -1e-7, 1e-6, -1e-6}) {
            for (const double at : {0.0, 0.5 * kPi, kPi, 2.0 * kPi}) {
                UvBox box = all;
                // From a hair before or past a knot, or to there.
                (turned ? box.u.min : box.u.max) = at + hair;
                if (!(box.u.max > box.u.min) || box.u.min < all.u.min || box.u.max > all.u.max) {
                    continue;
                }
                if (box.u.max - box.u.min < 0.1) continue;
                for (int k = 0; k < 8; ++k) {
                    const double angle = 0.3 + 0.77 * k;
                    const Vec3 w = frame.x * std::cos(angle) + frame.y * std::sin(angle);
                    const Outlines found = outlinesOf(*spline, box, w, within(2e-5));
                    // Where it turns away, square to the way, if that is in the box.
                    int in = 0;
                    for (int h = -4; h <= 4; ++h) {
                        const double u = angle + (h + 0.5) * kPi;
                        if (u > box.u.min && u < box.u.max) ++in;
                    }
                    EXPECT_EQ(static_cast<int>(found.curves.size()), in)
                        << hair << " beside " << at << ", way " << k;
                    for (const auto& curve : found.curves) {
                        const Vec2 uv = curve.at(*spline, 0.3 * curve.t0 + 0.7 * curve.t1);
                        EXPECT_LE(std::abs(facing(*spline, uv, w)), 1e-6);
                    }
                }
            }
        }
    }
}

TEST(Outline, NextToAlongTheirAxesNothingIsLostOrMadeUp) {
    std::mt19937 rng(11);
    const Frame frame = Frame::fromAxis({5, -3, 1}, unit({1, 2, 3}));
    const std::vector<std::pair<std::string, std::shared_ptr<const Surface>>> surfaces{
        {"cylinder", std::make_shared<Cylinder>(frame, 3.0)},
        {"cone", std::make_shared<Cone>(frame, 3.0, 0.3)},
        {"ball", std::make_shared<Sphere>(frame, 3.0)},
        {"ring", std::make_shared<Torus>(frame, 5.0, 2.0)}};
    for (const auto& [name, typed] : surfaces) {
        const UvBox box = whole(*typed, 0.0, 6.0);
        const auto spline = typed->toNurbs(box.u.min, box.u.max, box.v.min, box.v.max);
        for (int k = 2; k < 14; ++k) {
            for (const Vec3& along : {frame.x, frame.y, frame.z}) {
                const Vec3 w = unit(along + anyWay(rng) * std::pow(10.0, -k));
                const std::string what = name + ", 1e-" + std::to_string(k) + " off";
                const Outlines exact = outlinesOf(*typed, box, w, within(1e-5));
                const Outlines found = outlinesOf(*spline, whole(*spline), w, within(1e-5));
                EXPECT_EQ(found.problem, "") << what;
                EXPECT_EQ(found.edgeOn, exact.edgeOn) << what;
                // Where two outlines of a ring all but cross it is not where they are in space
                // but how they look that is within the tolerance.
                EXPECT_LE(farthest(found, exact, w), 1e-5) << what;
                EXPECT_LE(farthest(exact, found, w), 1e-5) << what;
            }
        }
    }
}

namespace {

/// A bumpy sheet of @p n by @p n control points, its weights uneven where @p rational.
std::shared_ptr<const NurbsSurface> bumpy(std::mt19937& rng, int degree, int n, double high,
                                          bool rational) {
    std::vector<std::vector<Vec3>> points;
    std::vector<std::vector<double>> weights;
    for (int i = 0; i < n; ++i) {
        points.emplace_back();
        weights.emplace_back();
        for (int j = 0; j < n; ++j) {
            const double x = i * 10.0 / (n - 1) + hz::test::Uniform(-0.5, 0.5)(rng);
            const double y = j * 10.0 / (n - 1) + hz::test::Uniform(-0.5, 0.5)(rng);
            const double z = hz::test::Uniform(-high, high)(rng);
            points.back().emplace_back(x, y, z);
            weights.back().push_back(rational ? hz::test::Uniform(0.5, 2.0)(rng) : 1.0);
        }
    }
    std::vector<double> knots(static_cast<std::size_t>(degree) + 1, 0.0);
    for (int k = 1; k < n - degree; ++k) knots.push_back(k);
    knots.insert(knots.end(), static_cast<std::size_t>(degree) + 1, n - degree);
    return std::make_shared<NurbsSurface>(points, weights, knots, knots, degree, degree);
}

}  // namespace

TEST(Outline, ABumpySheetsAreAllFound) {
    std::mt19937 rng(10);
    int curves = 0;
    int closed = 0;
    for (int k = 0; k < 60; ++k) {
        const int degree = 2 + k % 2;
        const auto sheet = bumpy(rng, degree, 5 + k % 4, 2.0 + k % 3, k % 5 == 0);
        const Vec3 w = anyWay(rng);
        const std::string what = "sheet " + std::to_string(k);
        const Outlines o = outlinesOf(*sheet, whole(*sheet), w, within(1e-6));
        checkOn(*sheet, o, w, 1.2e-7, what);
        checkComplete(*sheet, whole(*sheet), o, w, 0.03, 60, what);
        curves += static_cast<int>(o.curves.size());
        for (const Outline& c : o.curves) closed += c.closed ? 1 : 0;
    }
    EXPECT_GT(curves, 60);
    EXPECT_GT(closed, 0);
}

TEST(Outline, AFlatPartSeenEdgeOnHasOneWhereItEnds) {
    // A quarter round between two flats, drawn up: seen along the first flat, the round's start is
    // where the side turns from the viewer.
    const double r = std::sqrt(0.5);
    const std::vector<Vec3> profile{{-4, 0, 0}, {-2, 0, 0}, {0, 0, 0}, {2, 0, 0},
                                    {2, 2, 0},  {2, 4, 0},  {2, 6, 0}};
    std::vector<std::vector<Vec3>> points;
    std::vector<std::vector<double>> weights;
    for (std::size_t i = 0; i < profile.size(); ++i) {
        points.push_back({profile[i], profile[i] + Vec3(0, 0, 5)});
        const double w = i == 3 ? r : 1.0;
        weights.push_back({w, w});
    }
    const NurbsSurface side(points, weights, {0, 0, 0, 1, 1, 2, 2, 3, 3, 3}, {0, 0, 1, 1}, 2, 1);
    const Outlines o = outlinesOf(side, whole(side), {1, 0, 0}, within(1e-6));
    ASSERT_EQ(o.curves.size(), 1u);
    for (const double t : {o.curves[0].t0, o.curves[0].t1}) {
        const Vec3 p = o.curves[0].curve->evaluate(t);
        EXPECT_NEAR(p.x, 0.0, 1e-9);
        EXPECT_NEAR(p.y, 0.0, 1e-9);
    }
    // Drawn straight up, it is all seen edge on from above.
    EXPECT_TRUE(outlinesOf(side, whole(side), {0, 0, 1}, within(1e-6)).edgeOn);
}

TEST(Outline, ASharpBendInsideASurfaceIsOneWhereItsFacingChanges) {
    // A roof: two slopes that meet at a knot as often repeated as the degree.
    const std::vector<Vec3> profile{{0, 0, 0}, {5, 0, 3}, {10, 0, 0}};
    std::vector<std::vector<Vec3>> points;
    for (const Vec3& p : profile) points.push_back({p, p + Vec3(0, 8, 0)});
    const std::vector<std::vector<double>> weights(3, std::vector<double>(2, 1.0));
    const NurbsSurface roof(points, weights, {0, 0, 1, 2, 2}, {0, 0, 1, 1}, 1, 1);
    EXPECT_EQ(outlinesOf(roof, whole(roof), {0, 0, 1}, within(1e-6)).curves.size(), 0u);
    const Outlines side = outlinesOf(roof, whole(roof), {1, 0, 0}, within(1e-6));
    ASSERT_EQ(side.curves.size(), 1u);
    EXPECT_NEAR(side.curves[0].curve->evaluate(side.curves[0].t0).z, 3.0, 1e-12);
}

TEST(Outline, WhereASurfaceOnlyJustTurnsAlongTheWayThereIsNone) {
    // An S whose middle runs straight at the viewer and on: it faces the same way on both sides.
    const std::vector<Vec3> flat{{0, 0, -3}, {0, 0, -1}, {0, 0, 1}, {0, 0, 3}};
    // x = t^3 over z = 3 t, t from -1 to 1: control points of the cube, -1, 1, -1, 1.
    std::vector<std::vector<Vec3>> net;
    const double xs[] = {-1, 1, -1, 1};
    for (std::size_t i = 0; i < flat.size(); ++i) {
        const Vec3 p = flat[i] + Vec3(xs[i], 0, 0);
        net.push_back({p, p + Vec3(0, 5, 0)});
    }
    const std::vector<std::vector<double>> weights(4, std::vector<double>(2, 1.0));
    const NurbsSurface s(net, weights, {0, 0, 0, 0, 1, 1, 1, 1}, {0, 0, 1, 1}, 3, 1);
    const Outlines o = outlinesOf(s, whole(s), {0, 0, 1}, within(1e-6));
    EXPECT_EQ(o.problem, "");
    EXPECT_FALSE(o.edgeOn);
    EXPECT_TRUE(o.curves.empty());
}
