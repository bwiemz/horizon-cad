// A curve against a surface (exact kernel, stage 4): a line, circle or ellipse against each typed
// surface in closed form, and any curve against any surface by the general path.

#include <gtest/gtest.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <limits>
#include <memory>
#include <numbers>
#include <random>
#include <string>
#include <vector>

#include "../PortableRandom.h"
#include "../TimeLimits.h"
#include "horizon/geometry/Frame.h"
#include "horizon/geometry/curves/AnalyticCurves.h"
#include "horizon/geometry/curves/NurbsCurve.h"
#include "horizon/geometry/intersect/Intersect.h"
#include "horizon/geometry/surfaces/AnalyticSurfaces.h"
#include "horizon/geometry/surfaces/IsoCurve.h"
#include "horizon/geometry/surfaces/NurbsSurface.h"
#include "horizon/geometry/surfaces/SignedDistance.h"
#include "horizon/math/Mat4.h"
#include "horizon/math/ModelTolerance.h"
#include "horizon/math/Vec3.h"

namespace {

using hz::geo::CircleCurve;
using hz::geo::Cone;
using hz::geo::Curve3;
using hz::geo::Cylinder;
using hz::geo::EllipseCurve;
using hz::geo::Frame;
using hz::geo::Interval;
using hz::geo::isoCurve;
using hz::geo::LineCurve;
using hz::geo::NurbsCurve;
using hz::geo::NurbsSurface;
using hz::geo::Plane;
using hz::geo::signedDistance;
using hz::geo::Sphere;
using hz::geo::Surface;
using hz::geo::Torus;
using hz::geo::intersect::Contact;
using hz::geo::intersect::CurvePoint;
using hz::geo::intersect::CurveSurfaceIntersection;
using hz::geo::intersect::intersect;
using hz::geo::intersect::Options;
using hz::geo::intersect::UvBox;
using hz::math::ModelTolerance;
using hz::math::Vec3;

constexpr double kPi = std::numbers::pi;
constexpr double kTwoPi = 2.0 * std::numbers::pi;

Frame tilted() {
    return Frame::fromAxis({1.0, -2.0, 3.0}, Vec3{1.0, 2.0, 2.0} * (1.0 / 3.0), {0, 0, 1});
}

struct Case {
    const char* name;
    std::shared_ptr<const Surface> surface;
    UvBox box;
};

/// Each typed surface, over a box that holds every point a test line can reach.
std::vector<Case> cases() {
    const Frame f = tilted();
    return {{"plane", std::make_shared<Plane>(f, 2.5), {{-400.0, 400.0}, {-400.0, 400.0}}},
            {"cylinder", std::make_shared<Cylinder>(f, 1.5, 0.4), {{0.0, kTwoPi}, {-400.0, 400.0}}},
            {"cone", std::make_shared<Cone>(f, 2.0, 0.3, 0.4), {{0.0, kTwoPi}, {-400.0, 400.0}}},
            {"sphere", std::make_shared<Sphere>(f, 3.0), {{0.0, kTwoPi}, {-kPi / 2, kPi / 2}}},
            {"torus", std::make_shared<Torus>(f, 5.0, 1.0), {{0.0, kTwoPi}, {0.0, kTwoPi}}}};
}

double localX(const Frame& f, const Vec3& p) {
    return (p - f.origin).dot(f.x);
}
double localY(const Frame& f, const Vec3& p) {
    return (p - f.origin).dot(f.y);
}
double localZ(const Frame& f, const Vec3& p) {
    return (p - f.origin).dot(f.z);
}

/// The parameters t (|t| <= range) at which the line o + d t meets the quadric whose equation in
/// the surface's frame is a t^2 + b t + c = 0, by the quadratic formula. Lines whose roots are
/// nearly double, or sit nearly on the range's end, are marked ambiguous (not tested).
struct Expected {
    std::vector<double> roots;
    bool ambiguous = false;
};

Expected solveQuadratic(double a, double b, double c, double range) {
    Expected e;
    if (std::abs(a) < 1e-6) {
        e.ambiguous = true;  // parallel to a generator: a root runs off
        return e;
    }
    const double disc = b * b - 4.0 * a * c;
    if (std::abs(disc) < 1e-6 * (b * b + std::abs(4.0 * a * c))) {
        e.ambiguous = true;  // near tangent: at the tolerance's mercy
        return e;
    }
    if (disc > 0.0) {
        const double s = std::sqrt(disc);
        const double q = -0.5 * (b + (b >= 0.0 ? s : -s));
        std::vector<double> r = {q / a, c / q};
        std::sort(r.begin(), r.end());
        for (const double t : r) {
            if (std::abs(std::abs(t) - range) < 1e-4) e.ambiguous = true;
            if (std::abs(t) <= range) e.roots.push_back(t);
        }
    }
    return e;
}

}  // namespace

TEST(CurveSurface, ALineMeetsEachQuadricAsItsEquationSays) {
    const ModelTolerance tol;
    constexpr double kRange = 40.0;
    constexpr double kSize = 16.0;
    for (const Case& c : cases()) {
        std::mt19937 rng(20261130u);
        const hz::test::Uniform around(-6.0, 6.0);
        const hz::test::Uniform dir(-1.0, 1.0);
        const Frame f = tilted();
        int tested = 0;
        int hits = 0;
        for (int i = 0; i < 500; ++i) {
            const Vec3 o = f.origin + Vec3{around(rng), around(rng), around(rng)};
            Vec3 d{dir(rng), dir(rng), dir(rng)};
            if (d.length() < 0.2) continue;
            d = d * (1.0 / d.length());
            const LineCurve line(o, d);

            // The line in the surface's frame.
            const Vec3 lo{localX(f, o), localY(f, o), localZ(f, o)};
            const Vec3 ld{d.dot(f.x), d.dot(f.y), d.dot(f.z)};
            Expected e;
            std::string kind = c.name;
            if (kind == "plane") {
                if (std::abs(ld.z) < 1e-6) continue;
                const double t = -lo.z / ld.z;
                if (std::abs(std::abs(t) - kRange) < 1e-4) continue;
                if (std::abs(t) <= kRange) e.roots.push_back(t);
            } else if (kind == "cylinder") {
                const double r = 1.5;
                e = solveQuadratic(ld.x * ld.x + ld.y * ld.y, 2.0 * (lo.x * ld.x + lo.y * ld.y),
                                   lo.x * lo.x + lo.y * lo.y - r * r, kRange);
            } else if (kind == "cone") {
                const double k = std::tan(0.3);
                const double r = 2.0;
                e = solveQuadratic(
                    ld.x * ld.x + ld.y * ld.y - k * k * ld.z * ld.z,
                    2.0 * (lo.x * ld.x + lo.y * ld.y) - 2.0 * k * ld.z * (r + k * lo.z),
                    lo.x * lo.x + lo.y * lo.y - (r + k * lo.z) * (r + k * lo.z), kRange);
            } else if (kind == "sphere") {
                e = solveQuadratic(1.0, 2.0 * lo.dot(ld), lo.dot(lo) - 9.0, kRange);
            } else {
                // A torus: count where (|p|^2 + R^2 - r^2)^2 - 4 R^2 (x^2 + y^2) changes sign
                // along a fine sampling of the line.
                const auto g = [&](double t) {
                    const Vec3 p = lo + ld * t;
                    const double q = p.dot(p) + 25.0 - 1.0;
                    return q * q - 100.0 * (p.x * p.x + p.y * p.y);
                };
                constexpr int kSteps = 80000;
                double prev = g(-kRange);
                for (int s = 1; s <= kSteps; ++s) {
                    const double t = -kRange + 2.0 * kRange * s / kSteps;
                    const double cur = g(t);
                    if ((prev < 0.0) != (cur < 0.0)) e.roots.push_back(t);
                    prev = cur;
                }
            }
            if (e.ambiguous) continue;
            // The box holds every point a line in range can reach.
            const std::vector<double>& inside = e.roots;
            ++tested;

            const CurveSurfaceIntersection r =
                intersect(line, {-kRange, kRange}, c.surface, c.box, tol);
            ASSERT_TRUE(r.problem.empty()) << c.name << ": " << r.problem;
            ASSERT_TRUE(r.overlaps.empty()) << c.name;
            ASSERT_EQ(r.points.size(), inside.size()) << c.name << " line " << i;
            hits += static_cast<int>(r.points.size());
            for (std::size_t k = 0; k < r.points.size(); ++k) {
                const auto& p = r.points[k];
                EXPECT_EQ(p.contact, Contact::Crossing) << c.name;
                if (kind != "torus") {
                    EXPECT_NEAR(p.t, inside[k], 1e-9 * kSize) << c.name << " line " << i;
                }
                // On both operands.
                EXPECT_LE((p.point - line.evaluate(p.t)).length(), 1e-12 * kSize) << c.name;
                const auto sd = signedDistance(*c.surface, p.point);
                ASSERT_TRUE(sd.has_value());
                EXPECT_LE(std::abs(*sd), 1e-12 * kSize) << c.name << " line " << i;
                EXPECT_LE((p.point - c.surface->evaluate(p.uv.x, p.uv.y)).length(), 1e-12 * kSize)
                    << c.name << " line " << i;
                EXPECT_LE(p.tolerance, tol.linear);
                // In the box.
                EXPECT_GE(p.uv.x, c.box.u.min);
                EXPECT_LE(p.uv.x, c.box.u.max);
                EXPECT_GE(p.uv.y, c.box.v.min);
                EXPECT_LE(p.uv.y, c.box.v.max);
                if (k > 0) {
                    EXPECT_GT(p.t, r.points[k - 1].t) << "increasing order";
                }
            }
        }
        EXPECT_GT(tested, 300) << c.name;
        EXPECT_GT(hits, 100) << c.name << " (the lines must meet the surface)";
    }
}

TEST(CurveSurface, ALineThroughATorusMeetsItFourTimes) {
    const Frame f = Frame::fromAxis({0, 0, 0}, {0, 0, 1});
    const auto torus = std::make_shared<Torus>(f, 5.0, 1.0);
    const LineCurve line({0.0, 0.0, 0.2}, {1.0, 0.0, 0.0});
    const CurveSurfaceIntersection r =
        intersect(line, {-10.0, 10.0}, torus, {{0.0, kTwoPi}, {0.0, kTwoPi}}, ModelTolerance{});
    ASSERT_TRUE(r.problem.empty()) << r.problem;
    ASSERT_EQ(r.points.size(), 4u);
    const double s = std::sqrt(0.96);
    const double expected[4] = {-(5.0 + s), -(5.0 - s), 5.0 - s, 5.0 + s};
    for (int i = 0; i < 4; ++i) {
        EXPECT_NEAR(r.points[i].t, expected[i], 1e-12);
        EXPECT_NEAR(r.points[i].point.x, expected[i], 1e-12);
        EXPECT_EQ(r.points[i].contact, Contact::Crossing);
    }
}

TEST(CurveSurface, TouchingFollowsTheRule) {
    const Frame f = Frame::fromAxis({0, 0, 0}, {0, 0, 1});
    const double radius = 2.0;
    const auto sphere = std::make_shared<Sphere>(f, radius);
    const UvBox box{{0.0, kTwoPi}, {-kPi / 2, kPi / 2}};
    const ModelTolerance tol;  // linear 1e-7
    const auto run = [&](double distance) {
        const LineCurve line({distance, 0.0, 0.0}, {0.0, 0.0, 1.0});
        return intersect(line, {-5.0, 5.0}, sphere, box, tol);
    };

    for (const double offset : {0.0, 0.5 * tol.linear, -0.5 * tol.linear}) {
        const CurveSurfaceIntersection r = run(radius + offset);
        ASSERT_TRUE(r.problem.empty()) << r.problem;
        ASSERT_EQ(r.points.size(), 1u) << offset;
        EXPECT_EQ(r.points[0].contact, Contact::Touching) << offset;
        EXPECT_NEAR(r.points[0].t, 0.0, 1e-6);
        EXPECT_LE(r.points[0].tolerance, tol.linear);
    }
    {
        const CurveSurfaceIntersection r = run(radius - 100.0 * tol.linear);
        ASSERT_TRUE(r.problem.empty()) << r.problem;
        ASSERT_EQ(r.points.size(), 2u);
        EXPECT_EQ(r.points[0].contact, Contact::Crossing);
        EXPECT_EQ(r.points[1].contact, Contact::Crossing);
        EXPECT_LT(r.points[0].t, r.points[1].t);
    }
    {
        const CurveSurfaceIntersection r = run(radius + 100.0 * tol.linear);
        EXPECT_TRUE(r.problem.empty());
        EXPECT_TRUE(r.points.empty());
        EXPECT_TRUE(r.overlaps.empty());
    }
}

TEST(CurveSurface, ACurveOnItsSurfaceIsAnOverlap) {
    const ModelTolerance tol;
    const Frame f = tilted();
    struct Overlapping {
        const char* name;
        std::shared_ptr<const Surface> surface;
        UvBox box;
        std::shared_ptr<const Curve3> curve;
    };
    const auto sphere = std::make_shared<Sphere>(f, 3.0);
    const auto plane = std::make_shared<Plane>(f);
    const auto torus = std::make_shared<Torus>(f, 5.0, 1.0);
    const auto cylinder = std::make_shared<Cylinder>(f, 1.5, 0.4);
    const std::vector<Overlapping> list = {
        {"sphere parallel",
         sphere,
         {{0.0, kTwoPi}, {-kPi / 2, kPi / 2}},
         isoCurve(*sphere, false, 0.5)},
        {"circle in a plane",
         plane,
         {{-10.0, 10.0}, {-10.0, 10.0}},
         std::make_shared<CircleCurve>(f, 2.0)},
        {"torus tube circle", torus, {{0.0, kTwoPi}, {0.0, kTwoPi}}, isoCurve(*torus, true, 1.0)},
        {"cylinder generator",
         cylinder,
         {{0.0, kTwoPi}, {-10.0, 10.0}},
         isoCurve(*cylinder, true, 1.0)},
    };
    for (const Overlapping& o : list) {
        ASSERT_TRUE(o.curve != nullptr) << o.name;
        const Interval range = o.curve->periodic() ? Interval{0.0, kTwoPi} : Interval{-3.0, 3.0};
        const CurveSurfaceIntersection r = intersect(*o.curve, range, o.surface, o.box, tol);
        ASSERT_TRUE(r.problem.empty()) << o.name << ": " << r.problem;
        EXPECT_TRUE(r.points.empty()) << o.name;
        ASSERT_EQ(r.overlaps.size(), 1u) << o.name;
        const auto& ov = r.overlaps[0];
        EXPECT_DOUBLE_EQ(ov.t0, range.min) << o.name;
        EXPECT_DOUBLE_EQ(ov.t1, range.max) << o.name;
        ASSERT_TRUE(ov.pcurve.curve != nullptr) << o.name;
        EXPECT_TRUE(ov.pcurve.problem.empty()) << o.name << ": " << ov.pcurve.problem;
        EXPECT_LE(ov.tolerance, tol.linear) << o.name;
        // The pcurve starts where the curve does.
        const auto uv = ov.pcurve.curve->evaluate(ov.pcurve.start);
        EXPECT_LE((o.surface->evaluate(uv.x, uv.y) - o.curve->evaluate(ov.t0)).length(), 1e-9)
            << o.name;
    }
}

TEST(CurveSurface, TheRangeAndBoxLimitIt) {
    const Frame world = Frame::fromAxis({0, 0, 0}, {0, 0, 1});
    const auto cylinder = std::make_shared<Cylinder>(world, 1.0);
    // A circle of radius 2 in the xz plane meets the cylinder at x = +-1: four points.
    const Frame xz{{0, 0, 0}, {1, 0, 0}, {0, 0, 1}, {0, -1, 0}};
    const CircleCurve circle(xz, 2.0);
    const ModelTolerance tol;

    const CurveSurfaceIntersection all =
        intersect(circle, {0.0, kTwoPi}, cylinder, {{0.0, kTwoPi}, {-5.0, 5.0}}, tol);
    ASSERT_TRUE(all.problem.empty()) << all.problem;
    ASSERT_EQ(all.points.size(), 4u);

    // Windowed at u in [5, 8]: the seam's points, at u = 2 pi.
    const CurveSurfaceIntersection window =
        intersect(circle, {0.0, kTwoPi}, cylinder, {{5.0, 8.0}, {-5.0, 5.0}}, tol);
    ASSERT_TRUE(window.problem.empty()) << window.problem;
    ASSERT_EQ(window.points.size(), 2u);
    for (const auto& p : window.points) {
        EXPECT_GE(p.uv.x, 5.0);
        EXPECT_LE(p.uv.x, 8.0);
        EXPECT_NEAR(p.uv.x, kTwoPi, 1e-9);
    }
    // The points are the same ones, at t = pi/3 and 5 pi/3.
    EXPECT_NEAR(window.points[0].t, kPi / 3.0, 1e-12);
    EXPECT_NEAR(window.points[1].t, 5.0 * kPi / 3.0, 1e-12);

    // A range that stops short drops the points beyond it.
    const CurveSurfaceIntersection shortRange =
        intersect(circle, {0.0, 2.0}, cylinder, {{0.0, kTwoPi}, {-5.0, 5.0}}, tol);
    ASSERT_EQ(shortRange.points.size(), 1u);
    EXPECT_NEAR(shortRange.points[0].t, kPi / 3.0, 1e-12);

    // The box's v window limits the cylinder's height: |z| = sqrt(3) is beyond v in [-1, 1].
    const CurveSurfaceIntersection low =
        intersect(circle, {0.0, kTwoPi}, cylinder, {{0.0, kTwoPi}, {-1.0, 1.0}}, tol);
    EXPECT_TRUE(low.points.empty());
}

TEST(CurveSurface, ASphereParallelInAnUnwrappedWindowGivesOnlyThePiecesInside) {
    const Frame f = tilted();
    const auto sphere = std::make_shared<Sphere>(f, 3.0);
    const auto parallel = isoCurve(*sphere, false, 0.5);
    ASSERT_TRUE(parallel != nullptr);
    const CurveSurfaceIntersection r = intersect(
        *parallel, {0.0, kTwoPi}, sphere, {{5.0, 8.0}, {-kPi / 2, kPi / 2}}, ModelTolerance{});
    ASSERT_TRUE(r.problem.empty()) << r.problem;
    ASSERT_EQ(r.overlaps.size(), 2u);
    // t = u here: u in [5, 8] is t in [5, 2 pi] and, past the seam, t in [0, 8 - 2 pi].
    EXPECT_NEAR(r.overlaps[0].t0, 0.0, 1e-9);
    EXPECT_NEAR(r.overlaps[0].t1, 8.0 - kTwoPi, 1e-9);
    EXPECT_NEAR(r.overlaps[1].t0, 5.0, 1e-9);
    EXPECT_NEAR(r.overlaps[1].t1, kTwoPi, 1e-9);
    for (const auto& ov : r.overlaps) {
        ASSERT_TRUE(ov.pcurve.curve != nullptr);
        for (const double s :
             {ov.pcurve.start, 0.5 * (ov.pcurve.start + ov.pcurve.end), ov.pcurve.end}) {
            const double u = ov.pcurve.curve->evaluate(s).x;
            EXPECT_GE(u, 5.0 - 1e-9);
            EXPECT_LE(u, 8.0 + 1e-9);
        }
    }
}

TEST(CurveSurface, AnEllipseAndACircleMeetAQuadricAsTheirEquationsSay) {
    const Frame world = Frame::fromAxis({0, 0, 0}, {0, 0, 1});
    const ModelTolerance tol;
    // An ellipse a = 3, b = 1 in the xy plane meets the cylinder r = 2 where
    // 9 cos^2 + sin^2 = 4: cos^2 = 3/8 -> four points.
    const auto cylinder = std::make_shared<Cylinder>(world, 2.0);
    const EllipseCurve ellipse(world, 3.0, 1.0);
    const CurveSurfaceIntersection r =
        intersect(ellipse, {0.0, kTwoPi}, cylinder, {{0.0, kTwoPi}, {-1.0, 1.0}}, tol);
    ASSERT_TRUE(r.problem.empty()) << r.problem;
    ASSERT_EQ(r.points.size(), 4u);
    const double t0 = std::acos(std::sqrt(3.0 / 8.0));
    EXPECT_NEAR(r.points[0].t, t0, 1e-12);
    EXPECT_NEAR(r.points[1].t, kPi - t0, 1e-12);
    EXPECT_NEAR(r.points[2].t, kPi + t0, 1e-12);
    EXPECT_NEAR(r.points[3].t, kTwoPi - t0, 1e-12);

    // A circle through a sphere's centre in a plane that tilts: two points, a tangent one at
    // the sphere's own radius gives one touching point.
    const auto sphere = std::make_shared<Sphere>(world, 2.0);
    const CircleCurve around(world, 2.0);  // on the sphere's equator: an overlap
    const CurveSurfaceIntersection eq =
        intersect(around, {0.0, kTwoPi}, sphere, {{0.0, kTwoPi}, {-kPi / 2, kPi / 2}}, tol);
    EXPECT_TRUE(eq.points.empty());
    EXPECT_EQ(eq.overlaps.size(), 1u);
    const CircleCurve inside(world, 1.0);
    const CurveSurfaceIntersection none =
        intersect(inside, {0.0, kTwoPi}, sphere, {{0.0, kTwoPi}, {-kPi / 2, kPi / 2}}, tol);
    EXPECT_TRUE(none.points.empty());
    EXPECT_TRUE(none.overlaps.empty());
    EXPECT_TRUE(none.problem.empty());
}

TEST(CurveSurface, RandomCirclesAndEllipsesMeetEachSurfaceAsSamplingSays) {
    const ModelTolerance tol;
    for (const bool mirrored : {false, true}) {
        Frame f = tilted();
        if (mirrored) f = f.transformed(hz::math::Mat4::scale({-1.0, 1.0, 1.0}));
        const std::vector<Case> surfaces = {
            {"plane", std::make_shared<Plane>(f, 2.5), {{-400.0, 400.0}, {-400.0, 400.0}}},
            {"cylinder", std::make_shared<Cylinder>(f, 1.5, 0.4), {{0.0, kTwoPi}, {-400.0, 400.0}}},
            {"cone", std::make_shared<Cone>(f, 2.0, 0.3, 0.4), {{0.0, kTwoPi}, {-400.0, 400.0}}},
            {"sphere", std::make_shared<Sphere>(f, 3.0), {{0.0, kTwoPi}, {-kPi / 2, kPi / 2}}},
            {"torus", std::make_shared<Torus>(f, 5.0, 1.0), {{0.0, kTwoPi}, {0.0, kTwoPi}}}};
        for (const Case& c : surfaces) {
            std::mt19937 rng(20261201u);
            const hz::test::Uniform around(-4.0, 4.0);
            const hz::test::Uniform radius(0.5, 6.0);
            const hz::test::Uniform angle(0.0, kTwoPi);
            int tested = 0;
            int met = 0;
            for (int i = 0; i < 300; ++i) {
                Vec3 axis{around(rng), around(rng), around(rng)};
                if (axis.length() < 0.5) continue;
                const Frame cf = Frame::fromAxis(
                    f.origin + Vec3{around(rng), around(rng), around(rng)}, axis, {0.3, 0.5, 0.8});
                const double a = radius(rng);
                const bool ellipse = i % 2 == 1;
                std::shared_ptr<const Curve3> curve;
                if (ellipse) {
                    curve = std::make_shared<EllipseCurve>(cf, a, 0.3 + 0.5 * a);
                } else {
                    curve = std::make_shared<CircleCurve>(cf, a);
                }
                // A start anywhere on the curve, a full turn.
                const double start = angle(rng);
                const Interval range{start, start + kTwoPi};

                constexpr int kSamples = 6000;
                std::vector<double> d(kSamples);
                double nearest = 1e300;
                for (int k = 0; k < kSamples; ++k) {
                    d[k] =
                        *signedDistance(*c.surface, curve->evaluate(start + kTwoPi * k / kSamples));
                }
                // A near touching (a local least of |distance| that does not cross) is at the
                // tolerance's mercy, and a pair of roots closer than a sample may be missed.
                for (int k = 0; k < kSamples; ++k) {
                    const double before = d[(k + kSamples - 1) % kSamples];
                    const double after = d[(k + 1) % kSamples];
                    const bool sameSide =
                        (before < 0.0) == (d[k] < 0.0) && (after < 0.0) == (d[k] < 0.0);
                    if (sameSide && std::abs(d[k]) <= std::abs(before) &&
                        std::abs(d[k]) <= std::abs(after)) {
                        nearest = std::min(nearest, std::abs(d[k]));
                    }
                }
                if (nearest < 2e-3) continue;
                int changes = 0;
                for (int k = 0; k < kSamples; ++k) {
                    if ((d[k] < 0.0) != (d[(k + 1) % kSamples] < 0.0)) ++changes;
                }
                ++tested;
                const CurveSurfaceIntersection r = intersect(*curve, range, c.surface, c.box, tol);
                ASSERT_TRUE(r.problem.empty()) << c.name << ": " << r.problem;
                ASSERT_TRUE(r.overlaps.empty()) << c.name;
                ASSERT_EQ(static_cast<int>(r.points.size()), changes)
                    << c.name << (ellipse ? " ellipse " : " circle ") << i
                    << (mirrored ? " mirrored" : "");
                met += changes;
                for (std::size_t k = 0; k < r.points.size(); ++k) {
                    const auto& p = r.points[k];
                    EXPECT_GE(p.t, range.min);
                    EXPECT_LE(p.t, range.max);
                    if (k > 0) {
                        EXPECT_GT(p.t, r.points[k - 1].t);
                    }
                    EXPECT_LE(std::abs(*signedDistance(*c.surface, p.point)), 1e-12 * 16.0);
                    EXPECT_LE((p.point - curve->evaluate(p.t)).length(), 1e-12 * 16.0);
                    EXPECT_EQ(p.contact, Contact::Crossing);
                }
            }
            EXPECT_GT(tested, 100) << c.name;
            EXPECT_GT(met, 50) << c.name << " (the curves must meet the surface)";
        }
    }
}

TEST(CurveSurface, ACircleTouchingFollowsTheSameRule) {
    const Frame world = Frame::fromAxis({0, 0, 0}, {0, 0, 1});
    const auto plane = std::make_shared<Plane>(world);
    const UvBox box{{-10.0, 10.0}, {-10.0, 10.0}};
    const ModelTolerance tol;
    // A circle of radius 2 standing in the xz plane, its lowest point (t = 3 pi / 2) at height
    // `lift` above the plane z = 0.
    const auto run = [&](double lift, Interval range) {
        const Frame standing{{0.0, 0.0, 2.0 + lift}, {1, 0, 0}, {0, 0, 1}, {0, -1, 0}};
        const CircleCurve circle(standing, 2.0);
        return intersect(circle, range, plane, box, tol);
    };
    for (const Interval range : {Interval{0.0, kTwoPi}, Interval{1.5 * kPi, 3.5 * kPi}}) {
        for (const double lift : {0.0, 0.5 * tol.linear, -0.5 * tol.linear}) {
            const CurveSurfaceIntersection r = run(lift, range);
            ASSERT_TRUE(r.problem.empty()) << r.problem;
            ASSERT_EQ(r.points.size(), 1u) << lift;
            EXPECT_EQ(r.points[0].contact, Contact::Touching) << lift;
            EXPECT_NEAR(std::remainder(r.points[0].t - 1.5 * kPi, kTwoPi), 0.0, 1e-5);
            EXPECT_LE(r.points[0].tolerance, tol.linear);
        }
        const CurveSurfaceIntersection through = run(-100.0 * tol.linear, range);
        ASSERT_TRUE(through.problem.empty());
        ASSERT_EQ(through.points.size(), 2u);
        EXPECT_EQ(through.points[0].contact, Contact::Crossing);
        EXPECT_EQ(through.points[1].contact, Contact::Crossing);
        const CurveSurfaceIntersection apart = run(100.0 * tol.linear, range);
        EXPECT_TRUE(apart.problem.empty());
        EXPECT_TRUE(apart.points.empty());
        EXPECT_TRUE(apart.overlaps.empty());
    }
}

TEST(CurveSurface, ATangencyNearAClosedConicsSeamIsOnePoint) {
    const Frame world = Frame::fromAxis({0, 0, 0}, {0, 0, 1});
    const auto plane = std::make_shared<Plane>(world);
    const UvBox box{{-10.0, 10.0}, {-10.0, 10.0}};
    const ModelTolerance tol;
    // Circles of radius 2 touching the plane z = 0 (lowest point at t = lowest): one standing at
    // a quarter turn (a chunk join), one turned so that the tangency is mid-chunk.
    struct Touching {
        const char* name;
        CircleCurve circle;
        double lowest;
    };
    const double turn = 1.0 + kPi / 2;
    const hz::math::Vec3 x{std::cos(turn), 0.0, std::sin(turn)};
    const hz::math::Vec3 y{-std::sin(turn), 0.0, std::cos(turn)};
    const Frame rotated{{0.0, 0.0, 2.0}, x, y, x.cross(y)};
    double lowest = 0.0;
    double lowestZ = 1e9;
    {
        const CircleCurve probe(rotated, 2.0);
        for (int i = 0; i < 200000; ++i) {
            const double t = kTwoPi * i / 200000.0;
            if (probe.evaluate(t).z < lowestZ) {
                lowestZ = probe.evaluate(t).z;
                lowest = t;
            }
        }
    }
    const Frame standing{{0.0, 0.0, 2.0}, {1, 0, 0}, {0, 0, 1}, {0, -1, 0}};
    const std::vector<Touching> list = {{"at a join", CircleCurve(standing, 2.0), 1.5 * kPi},
                                        {"mid-chunk", CircleCurve(rotated, 2.0), lowest}};
    for (const Touching& c : list) {
        // The range starts `offset` before the tangency (negative: after it).
        for (const double offset : {1e-12, 1e-6, 1e-5, 1e-4, -1e-6, -1e-5, -1e-4}) {
            const double t0 = c.lowest - offset;
            const CurveSurfaceIntersection r =
                intersect(c.circle, {t0, t0 + kTwoPi}, plane, box, tol);
            ASSERT_TRUE(r.problem.empty()) << c.name << " " << offset << ": " << r.problem;
            ASSERT_EQ(r.points.size(), 1u) << c.name << " " << offset;
            EXPECT_EQ(r.points[0].contact, Contact::Touching) << c.name << " " << offset;
            EXPECT_NEAR(std::remainder(r.points[0].t - c.lowest, kTwoPi), 0.0, 1e-3);
        }
    }
    // A circle crossing the plane near its seam stays two crossings.
    const Frame low{{0.0, 0.0, 2.0 - 1e-5}, {1, 0, 0}, {0, 0, 1}, {0, -1, 0}};
    const CircleCurve crossing(low, 2.0);
    const CurveSurfaceIntersection two =
        intersect(crossing, {1.5 * kPi - 1e-4, 3.5 * kPi - 1e-4}, plane, box, tol);
    ASSERT_TRUE(two.problem.empty()) << two.problem;
    EXPECT_EQ(two.points.size(), 2u);
}

namespace {

/// Every sample of the pcurve (and its ends) lies in the box, to the rounding of a parameter.
void expectPcurveInBox(const hz::geo::intersect::CurveOnSurface& ov, const UvBox& box,
                       const std::string& what) {
    ASSERT_TRUE(ov.pcurve.curve != nullptr) << what;
    for (int i = 0; i <= 64; ++i) {
        const double s = ov.pcurve.start + (ov.pcurve.end - ov.pcurve.start) * i / 64.0;
        const auto uv = ov.pcurve.curve->evaluate(s);
        EXPECT_GE(uv.x, box.u.min - 1e-9) << what << " sample " << i;
        EXPECT_LE(uv.x, box.u.max + 1e-9) << what << " sample " << i;
        EXPECT_GE(uv.y, box.v.min - 1e-9) << what << " sample " << i;
        EXPECT_LE(uv.y, box.v.max + 1e-9) << what << " sample " << i;
    }
}

}  // namespace

TEST(CurveSurface, AnOverlapsPcurveNeverLeavesTheBox) {
    const ModelTolerance tol;
    const Frame f = tilted();
    // A circle's frame turned about z by `turn`: its t = 0 at u = turn.
    const auto turned = [](const Frame& base, double turn) {
        Frame r = base;
        r.x = base.x * std::cos(turn) + base.y * std::sin(turn);
        r.y = base.y * std::cos(turn) - base.x * std::sin(turn);
        return r;
    };
    struct Fixture {
        const char* name;
        std::shared_ptr<const Surface> surface;
        UvBox box;
        std::shared_ptr<const Curve3> curve;
    };
    const auto sphere = std::make_shared<Sphere>(f, 3.0);
    const auto cylinder = std::make_shared<Cylinder>(f, 1.5, 0.4);
    const auto torus = std::make_shared<Torus>(f, 5.0, 1.0);
    const auto plane = std::make_shared<Plane>(f);
    const Frame equator = turned(f, 1.0);
    const Frame lifted{f.origin + f.z * 0.6, equator.x, equator.y, equator.z};
    // A great circle through the poles: the xz plane of the sphere's frame.
    const Frame meridian{f.origin, f.x, f.z, f.x.cross(f.z)};
    const std::vector<Fixture> list = {
        {"sphere equator, t=0 at u=1",
         sphere,
         {{0.0, kTwoPi}, {-kPi / 2, kPi / 2}},
         std::make_shared<CircleCurve>(equator, 3.0)},
        {"cylinder circle, t=0 at u=1",
         cylinder,
         {{0.0, kTwoPi}, {-10.0, 10.0}},
         std::make_shared<CircleCurve>(lifted, 1.5)},
        {"meridian great circle",
         sphere,
         {{0.0, kTwoPi}, {-kPi / 2, kPi / 2}},
         std::make_shared<CircleCurve>(meridian, 3.0)},
        {"torus tube circle, offset",
         torus,
         {{0.0, kTwoPi}, {0.0, kTwoPi}},
         isoCurve(*torus, true, 2.0)},
        {"torus tube circle, window",
         torus,
         {{1.0, 1.0 + kTwoPi}, {2.0, 2.0 + kTwoPi}},
         isoCurve(*torus, true, 2.0)},
        {"plane circle",
         plane,
         {{-10.0, 10.0}, {-10.0, 10.0}},
         std::make_shared<CircleCurve>(turned(f, 1.0), 2.0)},
    };
    for (const Fixture& fx : list) {
        const Interval range{0.0, kTwoPi};
        const CurveSurfaceIntersection r = intersect(*fx.curve, range, fx.surface, fx.box, tol);
        ASSERT_TRUE(r.problem.empty()) << fx.name << ": " << r.problem;
        ASSERT_FALSE(r.overlaps.empty()) << fx.name;
        double covered = 0.0;
        for (const auto& ov : r.overlaps) {
            expectPcurveInBox(ov, fx.box, fx.name);
            covered += ov.t1 - ov.t0;
            // Each end of the pcurve is where the curve's end is.
            const auto a = ov.pcurve.curve->evaluate(ov.pcurve.start);
            const auto b = ov.pcurve.curve->evaluate(ov.pcurve.end);
            EXPECT_LE((fx.surface->evaluate(a.x, a.y) - fx.curve->evaluate(ov.t0)).length(), 1e-9)
                << fx.name;
            EXPECT_LE((fx.surface->evaluate(b.x, b.y) - fx.curve->evaluate(ov.t1)).length(), 1e-9)
                << fx.name;
        }
        EXPECT_NEAR(covered, kTwoPi, 1e-9) << fx.name << " (the whole curve is in the box)";
    }
}

namespace {

/// How long the overlaps are together, along the curve.
double lengthOf(const CurveSurfaceIntersection& r, const Curve3& c) {
    double length = 0.0;
    for (const auto& o : r.overlaps) {
        constexpr int kChords = 2000;
        for (int i = 0; i < kChords; ++i) {
            const auto at = [&](int k) { return c.evaluate(o.t0 + (o.t1 - o.t0) * k / kChords); };
            length += (at(i + 1) - at(i)).length();
        }
    }
    return length;
}

}  // namespace

// A large circle in a face's plane comes over the face's edge by a hair: the stretch over it is
// short beside the circle, and is found wherever along the circle it falls. So is the short stretch
// where a circle over the face leaves it.
TEST(CurveSurface, AShortStretchOverTheBoxIsFoundWhereverItFalls) {
    const ModelTolerance tol;
    const Frame f = tilted();
    const double scale = 2.5;
    const auto plane = std::make_shared<Plane>(f, scale);
    const double r = 1000.0;
    for (const double dip : {1e-5, 1e-3, 1e-1}) {
        const double stretch = 2.0 * r * std::acos(1.0 - dip / r);
        for (int i = 0; i < 20; ++i) {
            const double seam = 0.003 + 0.3 * i;
            // The circle's lowest place is dip below y = 0.
            const Vec3 centre = f.origin + f.x * 7.0 + f.y * (r - dip);
            const Vec3 toSeam = f.x * std::cos(seam) + f.y * std::sin(seam);
            const CircleCurve circle(Frame::fromAxis(centre, f.z, toSeam), r);
            const std::shared_ptr<const Curve3> net = circle.toNurbs(0.0, kTwoPi);
            for (const Curve3* c : {static_cast<const Curve3*>(&circle), net.get()}) {
                SCOPED_TRACE("dip " + std::to_string(dip) + ", seam " + std::to_string(seam) +
                             (c == net.get() ? ", a NURBS" : ""));
                const UvBox below{{-3e3 / scale, 3e3 / scale}, {-3e3 / scale, 0.0}};
                const auto in = intersect(*c, c->range(), plane, below, tol);
                ASSERT_EQ(in.problem, "");
                // A box's edge is met to the rounding of its bounds: 3e-8 of a box this large.
                EXPECT_NEAR(lengthOf(in, *c), stretch, 3e-3 * stretch);
                const UvBox above{{-3e3 / scale, 3e3 / scale}, {0.0, 3e3 / scale}};
                const auto out = intersect(*c, c->range(), plane, above, tol);
                ASSERT_EQ(out.problem, "");
                EXPECT_NEAR(kTwoPi * r - lengthOf(out, *c), stretch, 3e-3 * stretch + 1e-2);
                EXPECT_GE(out.overlaps.size(), 1u);
            }
        }
    }
}

// The same on faces that curve: a cylinder's, a thousandth of a radian wide, and one that an
// ellipse on the cylinder only just rises over; and a sphere's.
TEST(CurveSurface, AShortStretchOverACurvedFacesBoxIsFound) {
    const ModelTolerance tol;
    const Frame f = tilted();
    const auto cylinder = std::make_shared<Cylinder>(f, 5.0);
    const auto ball = std::make_shared<Sphere>(f, 5.0);
    for (int i = 0; i < 20; ++i) {
        const double u = 0.007 + 0.31 * i;
        SCOPED_TRACE("u " + std::to_string(u));
        const CircleCurve rim(f, 5.0);
        const auto across = intersect(rim, {0.0, kTwoPi}, cylinder, {{u, u + 1e-3}, {-1, 1}}, tol);
        ASSERT_EQ(across.problem, "");
        EXPECT_NEAR(lengthOf(across, rim), 5e-3, 1e-7);
        const auto round = intersect(rim, {0.0, kTwoPi}, ball, {{u, u + 1e-3}, {-1, 1}}, tol);
        ASSERT_EQ(round.problem, "");
        EXPECT_NEAR(lengthOf(round, rim), 5e-3, 1e-7);
        // The cylinder's cut by a plane at 45 degrees, highest (z = 5) at u: over z = 5 - 1e-6 for
        // the stretch within acos(1 - 2e-7) of there.
        const Vec3 up = f.x * std::cos(u) + f.y * std::sin(u);
        const Vec3 side = f.y * std::cos(u) - f.x * std::sin(u);
        const Frame cut{f.origin, (up + f.z) * std::sqrt(0.5), side,
                        ((up + f.z) * std::sqrt(0.5)).cross(side)};
        const EllipseCurve ellipse(cut, 5.0 * std::sqrt(2.0), 5.0);
        const auto top =
            intersect(ellipse, {0.0, kTwoPi}, cylinder, {{0.0, kTwoPi}, {5.0 - 1e-6, 6.0}}, tol);
        ASSERT_EQ(top.problem, "");
        EXPECT_NEAR(lengthOf(top, ellipse), 2.0 * 5.0 * std::acos(1.0 - 2e-7), 1e-5);
    }
}

// A line that starts over a face's plane and past the face's edge, each by less than the tolerance:
// it meets the face where it is within the tolerance of the face, and not where it is only that
// near the plane and the edge's line taken one at a time.
TEST(CurveSurface, AnEndPastTheBoxsEdgeMeetsItWithinTheToleranceOnly) {
    const ModelTolerance tol;
    const Frame f = tilted();
    const auto plane = std::make_shared<Plane>(f);
    const UvBox box{{0.0, 10.0}, {0.0, 10.0}};
    for (const double off : {0.0, 0.5, 0.7, 0.72, 0.8, 0.99}) {
        const double d = off * tol.linear;
        const bool within = std::hypot(d, d) <= tol.linear;
        for (const bool flip : {false, true}) {
            SCOPED_TRACE("off " + std::to_string(off) + (flip ? ", ending there" : ""));
            const Vec3 end = f.origin + f.x * -d + f.y * 5.0 + f.z * d;
            const Vec3 away = (f.z - f.x).normalized();
            const LineCurve line(end, flip ? away * -1.0 : away);
            const Interval range = flip ? Interval{-5.0, 0.0} : Interval{0.0, 5.0};
            const auto r = intersect(line, range, plane, box, tol);
            EXPECT_EQ(r.problem, "");
            ASSERT_EQ(r.points.size(), within ? 1u : 0u);
            for (const auto& p : r.points) EXPECT_LE(p.tolerance, tol.linear);
        }
    }
}

TEST(CurveSurface, ACurveWithinTheToleranceAllAlongIsAnOverlap) {
    const Frame world = Frame::fromAxis({0, 0, 0}, {0, 0, 1});
    const auto plane = std::make_shared<Plane>(world);
    const ModelTolerance tol;
    const Frame lifted{{0.0, 0.0, 0.5 * tol.linear}, {1, 0, 0}, {0, 1, 0}, {0, 0, 1}};
    const CircleCurve circle(lifted, 2.0);
    const CurveSurfaceIntersection r =
        intersect(circle, {0.0, kTwoPi}, plane, {{-10.0, 10.0}, {-10.0, 10.0}}, tol);
    ASSERT_TRUE(r.problem.empty()) << r.problem;
    EXPECT_TRUE(r.points.empty());
    ASSERT_EQ(r.overlaps.size(), 1u);
    EXPECT_LE(r.overlaps[0].tolerance, tol.linear);
    EXPECT_GE(r.overlaps[0].tolerance, 0.5 * tol.linear * 0.99);
}

TEST(CurveSurface, ALineEndingOnTheSurfaceMeetsItAtItsEnd) {
    const Frame world = Frame::fromAxis({0, 0, 0}, {0, 0, 1});
    const auto sphere = std::make_shared<Sphere>(world, 2.0);
    const LineCurve line({0.0, 0.0, 0.0}, {1.0, 0.0, 0.0});
    const CurveSurfaceIntersection r =
        intersect(line, {0.0, 2.0}, sphere, {{0.0, kTwoPi}, {-kPi / 2, kPi / 2}}, ModelTolerance{});
    ASSERT_TRUE(r.problem.empty()) << r.problem;
    ASSERT_EQ(r.points.size(), 1u);
    EXPECT_NEAR(r.points[0].t, 2.0, 1e-12);
    // A zero-length range.
    const CurveSurfaceIntersection single =
        intersect(line, {2.0, 2.0}, sphere, {{0.0, kTwoPi}, {-kPi / 2, kPi / 2}}, ModelTolerance{});
    ASSERT_TRUE(single.problem.empty()) << single.problem;
    EXPECT_EQ(single.points.size(), 1u);
}

TEST(CurveSurface, HostileInputsEndWithAProblemOrAResultNeverAnException) {
    const Frame world = Frame::fromAxis({0, 0, 0}, {0, 0, 1});
    const double inf = std::numeric_limits<double>::infinity();
    const double nan = std::nan("");
    const std::vector<double> numbers = {0.0, 1e-300, 1e-9, 1.0, 1e9, 1e154, 1e300, inf, nan, -1.0};
    const std::vector<std::shared_ptr<const Surface>> surfaces = {
        std::make_shared<Plane>(world), std::make_shared<Cylinder>(world, 2.0),
        std::make_shared<Cone>(world, 1.0, 0.4), std::make_shared<Sphere>(world, 2.0),
        std::make_shared<Torus>(world, 5.0, 1.0)};
    int calls = 0;
    for (const auto& surface : surfaces) {
        for (const double a : numbers) {
            for (const double b : numbers) {
                const UvBox box{{a, b}, {a, b}};
                const LineCurve line({a, 0.0, b}, {1.0, 1.0, 0.0}, 1.0);
                const CircleCurve circle(world,
                                         std::abs(a) > 0.0 && std::isfinite(a) ? std::abs(a) : 1.0);
                for (const Curve3* curve :
                     {static_cast<const Curve3*>(&line), static_cast<const Curve3*>(&circle)}) {
                    for (const ModelTolerance tol : {ModelTolerance{}, ModelTolerance{a, 1e-10}}) {
                        const auto r = intersect(*curve, {a, b}, surface, box, tol);
                        (void)r;
                        const auto q = intersect(*curve, {-3.0, 3.0}, surface, box, tol);
                        (void)q;
                        ++calls;
                    }
                }
            }
        }
    }
    EXPECT_EQ(calls, 5 * 10 * 10 * 2 * 2);
}

TEST(CurveSurface, WhatItCannotDoItSaysAndNeverThrows) {
    const Frame world = Frame::fromAxis({0, 0, 0}, {0, 0, 1});
    const ModelTolerance tol;
    const auto sphere = std::make_shared<Sphere>(world, 2.0);
    const UvBox box{{0.0, kTwoPi}, {-kPi / 2, kPi / 2}};
    const LineCurve line({0, 0, 0}, {1, 0, 0});
    const double nan = std::nan("");

    {
        // Without the closed forms, and against a NURBS sphere, the general path answers: the
        // line through the centre meets the sphere at x = -2 and 2.
        Options off;
        off.closedForms = false;
        const auto r = intersect(line, {-5.0, 5.0}, sphere, box, tol, off);
        EXPECT_TRUE(r.problem.empty()) << r.problem;
        ASSERT_EQ(r.points.size(), 2u);
        EXPECT_NEAR(r.points[0].t, -2.0, 1e-9);
        EXPECT_NEAR(r.points[1].t, 2.0, 1e-9);
        const auto nurbs = std::make_shared<NurbsSurface>(NurbsSurface::makeSphere({0, 0, 0}, 2.0));
        const UvBox domain{nurbs->uRange(), nurbs->vRange()};
        const auto n = intersect(line, {-5.0, 5.0}, nurbs, domain, tol);
        EXPECT_TRUE(n.problem.empty()) << n.problem;
        ASSERT_EQ(n.points.size(), 2u);
        EXPECT_NEAR(n.points[0].t, -2.0, 1e-9);
        EXPECT_NEAR(n.points[1].t, 2.0, 1e-9);
    }
    EXPECT_FALSE(intersect(line, {nan, 5.0}, sphere, box, tol).problem.empty());
    EXPECT_FALSE(intersect(line, {0.0, std::numeric_limits<double>::infinity()}, sphere, box, tol)
                     .problem.empty());
    EXPECT_FALSE(intersect(line, {5.0, -5.0}, sphere, box, tol).problem.empty());
    EXPECT_FALSE(intersect(line, {-5.0, 5.0}, sphere, {{0.0, nan}, box.v}, tol).problem.empty());
    EXPECT_FALSE(intersect(line, {-5.0, 5.0}, sphere, {{3.0, 1.0}, box.v}, tol).problem.empty());
    // A periodic direction wider than its period.
    EXPECT_FALSE(
        intersect(line, {-5.0, 5.0}, sphere, {{0.0, kTwoPi + 0.5}, box.v}, tol).problem.empty());
    EXPECT_FALSE(intersect(line, {-5.0, 5.0}, nullptr, box, tol).problem.empty());
    // A torus with no tube is refused.
    const auto none = std::make_shared<Torus>(world, 1.0, 0.0);
    EXPECT_FALSE(
        intersect(line, {-5.0, 5.0}, none, {{0.0, kTwoPi}, {0.0, kTwoPi}}, tol).problem.empty());
    // A curve that is not finite.
    const LineCurve bad({nan, 0, 0}, {1, 0, 0});
    EXPECT_FALSE(intersect(bad, {-5.0, 5.0}, sphere, box, tol).problem.empty());
    // A circle's range past its period.
    const CircleCurve circle(world, 2.0);
    EXPECT_FALSE(intersect(circle, {0.0, 20.0}, sphere, box, tol).problem.empty());
}

// ---- The general path ------------------------------------------------------------------------

namespace {

/// The general path only.
Options generalOnly() {
    Options o;
    o.closedForms = false;
    return o;
}

/// The closed form and the general path give the same points (in order, each within the
/// tolerance of the other's, with the same contact) and the same overlaps.
struct Agreement {
    int compared = 0;
    int points = 0;
    int touching = 0;
    int overlaps = 0;
};

/// With @p within, each point's t is within it of the closed form's too: a point on a closed
/// curve's seam reported at the same end of the range.
void expectAgreement(const Curve3& curve, Interval range, const std::shared_ptr<const Surface>& s,
                     const UvBox& box, const ModelTolerance& tol, const std::string& what,
                     Agreement& tally, double within = std::numeric_limits<double>::infinity()) {
    const CurveSurfaceIntersection closed = intersect(curve, range, s, box, tol);
    const CurveSurfaceIntersection general = intersect(curve, range, s, box, tol, generalOnly());
    ++tally.compared;
    ASSERT_TRUE(closed.problem.empty()) << what << ": the closed form: " << closed.problem;
    EXPECT_TRUE(general.problem.empty()) << what << ": " << general.problem;
    ASSERT_EQ(general.points.size(), closed.points.size()) << what;
    for (std::size_t k = 0; k < closed.points.size(); ++k) {
        const auto& g = general.points[k];
        const auto& c = closed.points[k];
        EXPECT_LE((g.point - c.point).length(), tol.linear)
            << what << " point " << k << ": t " << g.t << " against " << c.t;
        EXPECT_EQ(g.contact, c.contact) << what << " point " << k;
        EXPECT_LE(g.tolerance, tol.linear) << what << " point " << k;
        EXPECT_LE(std::abs(g.t - c.t), within) << what << " point " << k;
        if (k > 0) {
            EXPECT_GT(g.t, general.points[k - 1].t) << what << " (increasing t)";
        }
        ++tally.points;
        if (c.contact == Contact::Touching) ++tally.touching;
    }
    ASSERT_EQ(general.overlaps.size(), closed.overlaps.size()) << what;
    for (std::size_t k = 0; k < closed.overlaps.size(); ++k) {
        EXPECT_NEAR(general.overlaps[k].t0, closed.overlaps[k].t0, 1e-9) << what;
        EXPECT_NEAR(general.overlaps[k].t1, closed.overlaps[k].t1, 1e-9) << what;
        EXPECT_LE(general.overlaps[k].tolerance, tol.linear) << what;
        ASSERT_TRUE(general.overlaps[k].pcurve.curve != nullptr) << what;
        ++tally.overlaps;
    }
}

/// A bicubic height field over [0, 5] x [0, 5], its heights seeded, its weights not all one.
std::shared_ptr<NurbsSurface> bicubicPatch() {
    std::mt19937 rng(20261202u);
    const hz::test::Uniform height(-0.6, 0.6);
    const hz::test::Uniform weight(0.7, 1.4);
    std::vector<std::vector<Vec3>> points(6);
    std::vector<std::vector<double>> weights(6);
    for (int i = 0; i < 6; ++i) {
        for (int j = 0; j < 6; ++j) {
            points[i].push_back({static_cast<double>(i), static_cast<double>(j), height(rng)});
            weights[i].push_back(weight(rng));
        }
    }
    const std::vector<double> knots{0, 0, 0, 0, 1, 2, 3, 3, 3, 3};
    return std::make_shared<NurbsSurface>(std::move(points), std::move(weights), knots, knots, 3,
                                          3);
}

/// The patch's separation of @p p: the distance to its nearest point, signed by its normal there;
/// NaN where that nearest point is on its edge (the point is beside it, not above or below).
double projectedDistance(const NurbsSurface& s, const Vec3& p) {
    const auto uv = s.locate(p);
    const Vec3 q = s.evaluate(uv.first, uv.second);
    const Vec3 n = s.normal(uv.first, uv.second);
    const double d = (p - q).length();
    const double along = (p - q).dot(n);
    if (d > 1e-9 && std::abs(along) < 0.999 * d) return std::nan("");
    return along < 0.0 ? -d : d;
}

}  // namespace

TEST(CurveSurfaceGeneral, MatchesTheClosedForms) {
    const ModelTolerance tol;
    Agreement tally;

    // Task 2's random lines against each typed surface.
    for (const Case& c : cases()) {
        std::mt19937 rng(20261130u);
        const hz::test::Uniform around(-6.0, 6.0);
        const hz::test::Uniform dir(-1.0, 1.0);
        const Frame f = tilted();
        for (int i = 0; i < 500; ++i) {
            const Vec3 o = f.origin + Vec3{around(rng), around(rng), around(rng)};
            Vec3 d{dir(rng), dir(rng), dir(rng)};
            if (d.length() < 0.2) continue;
            d = d * (1.0 / d.length());
            if (i % 2 != 0) continue;  // half of them: the general path is the slower
            expectAgreement(LineCurve(o, d), {-40.0, 40.0}, c.surface, c.box, tol,
                            std::string(c.name) + " line " + std::to_string(i), tally);
        }
    }

    // Task 2's random circles and ellipses, in a frame and in its mirror.
    for (const bool mirrored : {false, true}) {
        Frame f = tilted();
        if (mirrored) f = f.transformed(hz::math::Mat4::scale({-1.0, 1.0, 1.0}));
        const std::vector<Case> surfaces = {
            {"plane", std::make_shared<Plane>(f, 2.5), {{-400.0, 400.0}, {-400.0, 400.0}}},
            {"cylinder", std::make_shared<Cylinder>(f, 1.5, 0.4), {{0.0, kTwoPi}, {-400.0, 400.0}}},
            {"cone", std::make_shared<Cone>(f, 2.0, 0.3, 0.4), {{0.0, kTwoPi}, {-400.0, 400.0}}},
            {"sphere", std::make_shared<Sphere>(f, 3.0), {{0.0, kTwoPi}, {-kPi / 2, kPi / 2}}},
            {"torus", std::make_shared<Torus>(f, 5.0, 1.0), {{0.0, kTwoPi}, {0.0, kTwoPi}}}};
        for (const Case& c : surfaces) {
            std::mt19937 rng(20261201u);
            const hz::test::Uniform around(-4.0, 4.0);
            const hz::test::Uniform radius(0.5, 6.0);
            const hz::test::Uniform angle(0.0, kTwoPi);
            for (int i = 0; i < 300; ++i) {
                Vec3 axis{around(rng), around(rng), around(rng)};
                if (axis.length() < 0.5) continue;
                const Frame cf = Frame::fromAxis(
                    f.origin + Vec3{around(rng), around(rng), around(rng)}, axis, {0.3, 0.5, 0.8});
                const double a = radius(rng);
                const bool ellipse = i % 2 == 1;
                const double start = angle(rng);
                if (i % 4 >= 2) continue;  // half of them, circles and ellipses alike
                const std::string what = std::string(c.name) +
                                         (ellipse ? " ellipse " : " circle ") + std::to_string(i) +
                                         (mirrored ? " mirrored" : "");
                if (ellipse) {
                    expectAgreement(EllipseCurve(cf, a, 0.3 + 0.5 * a), {start, start + kTwoPi},
                                    c.surface, c.box, tol, what, tally);
                } else {
                    expectAgreement(CircleCurve(cf, a), {start, start + kTwoPi}, c.surface, c.box,
                                    tol, what, tally);
                }
            }
        }
    }

    // Touching by the one rule: a line at r and r +- 0.5, 2, 100 and 1000 tolerances from a
    // sphere's centre, and a circle standing on a plane at those lifts, over both its windows.
    const Frame world = Frame::fromAxis({0, 0, 0}, {0, 0, 1});
    const auto sphere = std::make_shared<Sphere>(world, 2.0);
    const UvBox sphereBox{{0.0, kTwoPi}, {-kPi / 2, kPi / 2}};
    const auto plane = std::make_shared<Plane>(world);
    const UvBox planeBox{{-10.0, 10.0}, {-10.0, 10.0}};
    for (const double k : {0.0, 0.5, -0.5, 2.0, -2.0, 100.0, -100.0, 1000.0, -1000.0}) {
        const double off = k * tol.linear;
        expectAgreement(LineCurve({2.0 + off, 0.0, 0.0}, {0.0, 0.0, 1.0}), {-5.0, 5.0}, sphere,
                        sphereBox, tol, "sphere, line at r + " + std::to_string(k) + " tol", tally);
        for (const Interval range : {Interval{0.0, kTwoPi}, Interval{1.5 * kPi, 3.5 * kPi}}) {
            const Frame standing{{0.0, 0.0, 2.0 + off}, {1, 0, 0}, {0, 0, 1}, {0, -1, 0}};
            expectAgreement(CircleCurve(standing, 2.0), range, plane, planeBox, tol,
                            "circle on a plane lifted " + std::to_string(k) + " tol", tally);
        }
    }
    // A tangency near a closed conic's seam, at a join of the closed form's chunks.
    {
        const Frame standing{{0.0, 0.0, 2.0}, {1, 0, 0}, {0, 0, 1}, {0, -1, 0}};
        for (const double offset : {1e-12, 1e-6, 1e-5, 1e-4, -1e-6, -1e-5, -1e-4}) {
            const double t0 = 1.5 * kPi - offset;
            expectAgreement(CircleCurve(standing, 2.0), {t0, t0 + kTwoPi}, plane, planeBox, tol,
                            "seam tangency " + std::to_string(offset), tally);
        }
    }

    // Curves on their surfaces, whole and in unwrapped windows; a circle within the tolerance all
    // along; ranges and boxes that limit what is found.
    {
        const Frame f = tilted();
        const auto sphereT = std::make_shared<Sphere>(f, 3.0);
        const auto planeT = std::make_shared<Plane>(f);
        const auto torus = std::make_shared<Torus>(f, 5.0, 1.0);
        const auto cylinder = std::make_shared<Cylinder>(f, 1.5, 0.4);
        const UvBox whole{{0.0, kTwoPi}, {-kPi / 2, kPi / 2}};
        expectAgreement(*isoCurve(*sphereT, false, 0.5), {0.0, kTwoPi}, sphereT, whole, tol,
                        "sphere parallel", tally);
        expectAgreement(*isoCurve(*sphereT, false, 0.5), {0.0, kTwoPi}, sphereT,
                        {{5.0, 8.0}, {-kPi / 2, kPi / 2}}, tol, "sphere parallel in [5, 8]", tally);
        expectAgreement(CircleCurve(f, 2.0), {0.0, kTwoPi}, planeT, planeBox, tol,
                        "circle in a plane", tally);
        expectAgreement(*isoCurve(*torus, true, 1.0), {0.0, kTwoPi}, torus,
                        {{0.0, kTwoPi}, {0.0, kTwoPi}}, tol, "torus tube circle", tally);
        expectAgreement(*isoCurve(*torus, true, 2.0), {0.0, kTwoPi}, torus,
                        {{1.0, 1.0 + kTwoPi}, {2.0, 2.0 + kTwoPi}}, tol,
                        "torus tube circle, window", tally);
        expectAgreement(*isoCurve(*cylinder, true, 1.0), {-3.0, 3.0}, cylinder,
                        {{0.0, kTwoPi}, {-10.0, 10.0}}, tol, "cylinder generator", tally);
        const Frame meridian{f.origin, f.x, f.z, f.x.cross(f.z)};
        expectAgreement(CircleCurve(meridian, 3.0), {0.0, kTwoPi}, sphereT, whole, tol,
                        "meridian great circle", tally);
        const Frame lifted{{0.0, 0.0, 0.5 * tol.linear}, {1, 0, 0}, {0, 1, 0}, {0, 0, 1}};
        expectAgreement(CircleCurve(lifted, 2.0), {0.0, kTwoPi}, plane, planeBox, tol,
                        "circle within the tolerance all along", tally);

        const auto upright = std::make_shared<Cylinder>(world, 1.0);
        const Frame xz{{0, 0, 0}, {1, 0, 0}, {0, 0, 1}, {0, -1, 0}};
        const CircleCurve circle(xz, 2.0);
        expectAgreement(circle, {0.0, kTwoPi}, upright, {{0.0, kTwoPi}, {-5.0, 5.0}}, tol,
                        "circle through a cylinder", tally);
        expectAgreement(circle, {0.0, kTwoPi}, upright, {{5.0, 8.0}, {-5.0, 5.0}}, tol,
                        "circle through a cylinder in [5, 8]", tally);
        expectAgreement(circle, {0.0, 2.0}, upright, {{0.0, kTwoPi}, {-5.0, 5.0}}, tol,
                        "circle through a cylinder, a short range", tally);
        expectAgreement(circle, {0.0, kTwoPi}, upright, {{0.0, kTwoPi}, {-1.0, 1.0}}, tol,
                        "circle through a cylinder, a low box", tally);
        expectAgreement(LineCurve({0.0, 0.0, 0.2}, {1.0, 0.0, 0.0}), {-10.0, 10.0},
                        std::make_shared<Torus>(world, 5.0, 1.0), {{0.0, kTwoPi}, {0.0, kTwoPi}},
                        tol, "line through a torus", tally);
        expectAgreement(EllipseCurve(world, 3.0, 1.0), {0.0, kTwoPi},
                        std::make_shared<Cylinder>(world, 2.0), {{0.0, kTwoPi}, {-1.0, 1.0}}, tol,
                        "ellipse through a cylinder", tally);
        expectAgreement(LineCurve({0.0, 0.0, 0.0}, {1.0, 0.0, 0.0}), {0.0, 2.0}, sphere, sphereBox,
                        tol, "line ending on a sphere", tally);
        expectAgreement(LineCurve({0.0, 0.0, 0.0}, {1.0, 0.0, 0.0}), {2.0, 2.0}, sphere, sphereBox,
                        tol, "a single parameter on a sphere", tally);
    }
    EXPECT_GT(tally.compared, 2500);
    EXPECT_GT(tally.points, 2500);
    EXPECT_GE(tally.touching, 12);
    EXPECT_GT(tally.overlaps, 8);
}

TEST(CurveSurfaceGeneral, ANurbsCurveThroughABicubicPatch) {
    const ModelTolerance tol;
    const auto patch = bicubicPatch();
    const UvBox domain{patch->uRange(), patch->vRange()};
    // A rational cubic wandering over the patch, rising above it and falling below by turns.
    std::vector<Vec3> points;
    std::vector<double> weights;
    std::mt19937 rng(20261203u);
    const hz::test::Uniform across(0.6, 4.4);
    const hz::test::Uniform weight(0.6, 1.6);
    for (int i = 0; i < 12; ++i) {
        points.push_back({across(rng), across(rng), i % 2 == 0 ? 2.0 : -2.0});
        weights.push_back(weight(rng));
    }
    std::vector<double> knots{0, 0, 0, 0};
    for (int k = 1; k <= 8; ++k) knots.push_back(k);
    for (int k = 0; k < 4; ++k) knots.push_back(9);
    const NurbsCurve curve(points, weights, knots, 3);
    const Interval range{0.0, 9.0};

    const CurveSurfaceIntersection r = intersect(curve, range, patch, domain, tol);
    ASSERT_TRUE(r.problem.empty()) << r.problem;
    EXPECT_TRUE(r.overlaps.empty());
    for (std::size_t k = 0; k < r.points.size(); ++k) {
        const auto& p = r.points[k];
        EXPECT_LE((p.point - curve.evaluate(p.t)).length(), tol.linear) << "on the curve";
        EXPECT_LE((p.point - patch->evaluate(p.uv.x, p.uv.y)).length(), tol.linear)
            << "on the patch";
        EXPECT_LE(p.tolerance, tol.linear);
        EXPECT_EQ(p.contact, Contact::Crossing);
        if (k > 0) {
            EXPECT_GT(p.t, r.points[k - 1].t);
        }
    }

    // Completeness: every sign change of the patch's projected signed distance along 2000 samples
    // of the curve is within 10 tolerances of a point found.
    constexpr int kSamples = 2000;
    int changes = 0;
    double prevT = range.min;
    double prev = projectedDistance(*patch, curve.evaluate(prevT));
    for (int k = 1; k <= kSamples; ++k) {
        const double t = range.min + (range.max - range.min) * k / kSamples;
        const double d = projectedDistance(*patch, curve.evaluate(t));
        if (std::isfinite(prev) && std::isfinite(d) && (prev < 0.0) != (d < 0.0)) {
            ++changes;
            // Where it changes, to well below the tolerance.
            double lo = prevT;
            double hi = t;
            for (int b = 0; b < 60; ++b) {
                const double mid = 0.5 * (lo + hi);
                const double dm = projectedDistance(*patch, curve.evaluate(mid));
                if (std::isfinite(dm) && (dm < 0.0) == (prev < 0.0)) {
                    lo = mid;
                } else {
                    hi = mid;
                }
            }
            const Vec3 at = curve.evaluate(0.5 * (lo + hi));
            double nearest = std::numeric_limits<double>::infinity();
            for (const auto& p : r.points) nearest = std::min(nearest, (p.point - at).length());
            EXPECT_LE(nearest, 10.0 * tol.linear) << "the sign change at t = " << 0.5 * (lo + hi);
        }
        prevT = t;
        prev = d;
    }
    EXPECT_GE(changes, 4) << "the curve must cross the patch";
    EXPECT_EQ(static_cast<int>(r.points.size()), changes);
}

TEST(CurveSurfaceGeneral, AnIsoCurveIsAnOverlap) {
    const ModelTolerance tol;
    const auto patch = bicubicPatch();
    const UvBox domain{patch->uRange(), patch->vRange()};
    for (const bool alongV : {true, false}) {
        for (const double fixed : {1.3, 2.0, 0.0}) {
            const auto iso = isoCurve(*patch, alongV, fixed);
            ASSERT_TRUE(iso != nullptr);
            const Interval range = iso->range();
            const CurveSurfaceIntersection r = intersect(*iso, range, patch, domain, tol);
            const std::string what =
                std::string(alongV ? "along v" : "along u") + " at " + std::to_string(fixed);
            ASSERT_TRUE(r.problem.empty()) << what << ": " << r.problem;
            EXPECT_TRUE(r.points.empty()) << what;
            ASSERT_EQ(r.overlaps.size(), 1u) << what;
            const auto& ov = r.overlaps[0];
            EXPECT_DOUBLE_EQ(ov.t0, range.min) << what;
            EXPECT_DOUBLE_EQ(ov.t1, range.max) << what;
            EXPECT_LE(ov.tolerance, tol.linear) << what;
            ASSERT_TRUE(ov.pcurve.curve != nullptr) << what;
            EXPECT_TRUE(ov.pcurve.problem.empty()) << what << ": " << ov.pcurve.problem;
            for (const double s : {ov.pcurve.start, ov.pcurve.end}) {
                const auto uv = ov.pcurve.curve->evaluate(s);
                const double t = s == ov.pcurve.start ? ov.t0 : ov.t1;
                EXPECT_LE((patch->evaluate(uv.x, uv.y) - iso->evaluate(t)).length(), 1e-9) << what;
                EXPECT_NEAR(alongV ? uv.x : uv.y, fixed, 1e-6) << what;
            }
        }
    }
}

TEST(CurveSurfaceGeneral, ACurveLyingOnASurfaceForAStretchIsAnOverlapThere) {
    // A cubic B-spline whose middle span's control points all lie on the plane z = 0: it lies on
    // the plane over t in [1, 2] and rises from it as (1 - t)^3 and (t - 2)^3 on either side, so
    // it leaves the tolerance's band where those reach it.
    const ModelTolerance tol;
    const auto plane = std::make_shared<Plane>(Frame::fromAxis({0, 0, 0}, {0, 0, 1}));
    const NurbsCurve curve({{0, 0, 1}, {1, 0, 0}, {2, 0, 0}, {3, 0, 0}, {4, 0, 0}, {5, 0, 1}},
                           {1, 1, 1, 1, 1, 1}, {0, 0, 0, 0, 1, 2, 3, 3, 3, 3}, 3);
    const CurveSurfaceIntersection r =
        intersect(curve, {0.0, 3.0}, plane, {{-10.0, 10.0}, {-10.0, 10.0}}, tol);
    ASSERT_TRUE(r.problem.empty()) << r.problem;
    EXPECT_TRUE(r.points.empty());
    ASSERT_EQ(r.overlaps.size(), 1u);
    const double edge = std::cbrt(tol.linear);
    EXPECT_NEAR(r.overlaps[0].t0, 1.0 - edge, 1e-6);
    EXPECT_NEAR(r.overlaps[0].t1, 2.0 + edge, 1e-6);
    EXPECT_LE(r.overlaps[0].tolerance, tol.linear);
    ASSERT_TRUE(r.overlaps[0].pcurve.curve != nullptr);

    // The same curve lowered by half its rise crosses the plane twice, as two points.
    const NurbsCurve lowered(
        {{0, 0, 0.5}, {1, 0, -0.5}, {2, 0, -0.5}, {3, 0, -0.5}, {4, 0, -0.5}, {5, 0, 0.5}},
        {1, 1, 1, 1, 1, 1}, {0, 0, 0, 0, 1, 2, 3, 3, 3, 3}, 3);
    const CurveSurfaceIntersection two =
        intersect(lowered, {0.0, 3.0}, plane, {{-10.0, 10.0}, {-10.0, 10.0}}, tol);
    ASSERT_TRUE(two.problem.empty()) << two.problem;
    EXPECT_TRUE(two.overlaps.empty());
    ASSERT_EQ(two.points.size(), 2u);
    EXPECT_NEAR(two.points[0].t, 1.0 - std::cbrt(0.5), 1e-9);
    EXPECT_NEAR(two.points[1].t, 2.0 + std::cbrt(0.5), 1e-9);
}

TEST(CurveSurfaceGeneral, AHostileCurveEndsInTime) {
    HZ_SKIP_WITHOUT_TIME_LIMITS();
    // A degree-9 NURBS curve of 2000 control points zig-zagging through the plane z = 0: its
    // control points alternate 0.1 above and below it, 0.01 apart, and the curve swings about
    // 0.0022 either side, through the plane about 1990 times.
    constexpr int kCount = 2000;
    constexpr int kDegree = 9;
    std::vector<Vec3> points;
    for (int i = 0; i < kCount; ++i) points.push_back({0.01 * i, 0.0, i % 2 == 0 ? 0.1 : -0.1});
    const std::vector<double> weights(kCount, 1.0);
    std::vector<double> knots(kDegree + 1, 0.0);
    for (int k = 1; k < kCount - kDegree; ++k) knots.push_back(k);
    for (int k = 0; k <= kDegree; ++k) knots.push_back(kCount - kDegree);
    const NurbsCurve curve(points, weights, knots, kDegree);
    const auto plane = std::make_shared<Plane>(Frame::fromAxis({0, 0, 0}, {0, 0, 1}));
    const ModelTolerance tol;

    const auto start = std::chrono::steady_clock::now();
    const CurveSurfaceIntersection r =
        intersect(curve, curve.range(), plane, {{-1.0, 21.0}, {-1.0, 1.0}}, tol);
    const double seconds =
        std::chrono::duration<double>(std::chrono::steady_clock::now() - start).count();

    // A result or a problem; a result's points are on both.
    EXPECT_TRUE(r.points.size() > 1000 || !r.problem.empty()) << r.points.size();
    for (const auto& p : r.points) {
        EXPECT_LE(std::abs(p.point.z), tol.linear);
        EXPECT_LE((p.point - curve.evaluate(p.t)).length(), tol.linear);
    }
#ifdef NDEBUG
    // 0.05 s here (GCC 16 -O2, 2026-11-30); CI's runners are 2-7x slower, so its worst is about
    // 0.35 s and 2 s (the plan's bound) is more than twice that.
    constexpr double kLimit = 2.0;
#else
    // 0.24 s here (Debug, 2026-11-30): CI's worst, at 7x, is about 1.7 s, so the plan's 2 s is
    // raised to more than twice that (Ruling 3).
    constexpr double kLimit = 4.0 * HZ_UNOPTIMIZED_SLOWDOWN;
#endif
    EXPECT_LT(seconds, kLimit);
}

TEST(CurveSurfaceGeneral, HostileInputsEndWithAProblemOrAResultNeverAnException) {
    // Task 2's sweep, by the general path.
    const Frame world = Frame::fromAxis({0, 0, 0}, {0, 0, 1});
    const double inf = std::numeric_limits<double>::infinity();
    const double nan = std::nan("");
    const std::vector<double> numbers = {0.0, 1e-300, 1e-9, 1.0, 1e9, 1e154, 1e300, inf, nan, -1.0};
    const std::vector<std::shared_ptr<const Surface>> surfaces = {
        std::make_shared<Plane>(world), std::make_shared<Cylinder>(world, 2.0),
        std::make_shared<Cone>(world, 1.0, 0.4), std::make_shared<Sphere>(world, 2.0),
        std::make_shared<Torus>(world, 5.0, 1.0)};
    int calls = 0;
    for (const auto& surface : surfaces) {
        for (const double a : numbers) {
            for (const double b : numbers) {
                const UvBox box{{a, b}, {a, b}};
                const LineCurve line({a, 0.0, b}, {1.0, 1.0, 0.0}, 1.0);
                const CircleCurve circle(world,
                                         std::abs(a) > 0.0 && std::isfinite(a) ? std::abs(a) : 1.0);
                for (const Curve3* curve :
                     {static_cast<const Curve3*>(&line), static_cast<const Curve3*>(&circle)}) {
                    for (const ModelTolerance tol : {ModelTolerance{}, ModelTolerance{a, 1e-10}}) {
                        const auto r = intersect(*curve, {a, b}, surface, box, tol, generalOnly());
                        (void)r;
                        const auto q =
                            intersect(*curve, {-3.0, 3.0}, surface, box, tol, generalOnly());
                        (void)q;
                        ++calls;
                    }
                }
            }
        }
    }
    EXPECT_EQ(calls, 5 * 10 * 10 * 2 * 2);

    // A degree past the ceiling is refused, by name.
    const ModelTolerance tol;
    std::vector<Vec3> points;
    for (int i = 0; i < 41; ++i) points.push_back({0.1 * i, 0.0, i % 2 == 0 ? 1.0 : -1.0});
    std::vector<double> knots(41, 0.0);
    for (int k = 0; k < 41; ++k) knots.push_back(1.0);
    const NurbsCurve high(points, std::vector<double>(41, 1.0), knots, 40);
    const auto plane = std::make_shared<Plane>(world);
    const auto refused = intersect(high, {0.0, 1.0}, plane, {{-10.0, 10.0}, {-10.0, 10.0}}, tol);
    EXPECT_NE(refused.problem.find("degree"), std::string::npos) << refused.problem;
    EXPECT_TRUE(refused.points.empty());
    // A range past a NURBS curve's domain, a box past a NURBS surface's.
    EXPECT_FALSE(
        intersect(high, {0.0, 2.0}, plane, {{-10.0, 10.0}, {-10.0, 10.0}}, tol).problem.empty());
    const auto patch = bicubicPatch();
    const LineCurve down({2.5, 2.5, 5.0}, {0.0, 0.0, -1.0});
    EXPECT_FALSE(
        intersect(down, {0.0, 10.0}, patch, {{-1.0, 3.0}, {0.0, 3.0}}, tol).problem.empty());
    // A line straight down through the patch meets it once.
    const auto once = intersect(down, {0.0, 10.0}, patch, {patch->uRange(), patch->vRange()}, tol);
    EXPECT_TRUE(once.problem.empty()) << once.problem;
    EXPECT_EQ(once.points.size(), 1u);
}

TEST(CurveSurfaceGeneral, ACeilingReachedSaysSoAndKeepsWhatItFound) {
    // Twice the hostile curve, 4000 control points and some 4000 crossings, against a NURBS plane
    // patch (some 80 pairs a crossing): more pairs than the subdivision's ceiling. What was found
    // before it stops is kept, and the problem says so.
    constexpr int kCount = 4000;
    constexpr int kDegree = 9;
    std::vector<Vec3> points;
    for (int i = 0; i < kCount; ++i) points.push_back({0.01 * i, 0.0, i % 2 == 0 ? 0.1 : -0.1});
    std::vector<double> knots(kDegree + 1, 0.0);
    for (int k = 1; k < kCount - kDegree; ++k) knots.push_back(k);
    for (int k = 0; k <= kDegree; ++k) knots.push_back(kCount - kDegree);
    const NurbsCurve curve(points, std::vector<double>(kCount, 1.0), knots, kDegree);
    const auto plane = std::make_shared<NurbsSurface>(
        NurbsSurface::makePlane({-1.0, -1.0, 0.0}, {1, 0, 0}, {0, 1, 0}, 42.0, 2.0));
    const ModelTolerance tol;
    const CurveSurfaceIntersection r =
        intersect(curve, curve.range(), plane, {plane->uRange(), plane->vRange()}, tol);
    EXPECT_NE(r.problem.find("ceiling"), std::string::npos) << r.problem;
    EXPECT_GT(r.points.size(), 1000u);
    for (std::size_t k = 0; k < r.points.size(); ++k) {
        EXPECT_LE(std::abs(r.points[k].point.z), tol.linear);
        if (k > 0) {
            EXPECT_GT(r.points[k].t, r.points[k - 1].t);
        }
    }
}

// ---- The general path in general position (review round 1) ---------------------------------

namespace {

/// A line touching the typed surface @p s at (u, v), along a tangent direction at @p angle from
/// du, moved k tolerances along the normal; false where the surface bends too little along that
/// direction for the contact to be a plain tangency (a generator, an asymptotic direction).
bool tangentLine(const Surface& s, double u, double v, double angle, double k,
                 const ModelTolerance& tol, Vec3& origin, Vec3& direction) {
    const hz::geo::SurfaceDerivatives d = s.derivatives(u, v);
    Vec3 n = d.du.cross(d.dv);
    if (n.length() < 1e-9) return false;
    n = n * (1.0 / n.length());
    const Vec3 e1 = d.du * (1.0 / d.du.length());
    const Vec3 e2 = n.cross(e1);
    const Vec3 t = e1 * std::cos(angle) + e2 * std::sin(angle);
    // t = a du + b dv, and the normal curvature along it.
    const double g11 = d.du.dot(d.du);
    const double g12 = d.du.dot(d.dv);
    const double g22 = d.dv.dot(d.dv);
    const double det = g11 * g22 - g12 * g12;
    const double a = (t.dot(d.du) * g22 - t.dot(d.dv) * g12) / det;
    const double b = (t.dot(d.dv) * g11 - t.dot(d.du) * g12) / det;
    const double curvature = (d.duu * (a * a) + d.duv * (2.0 * a * b) + d.dvv * (b * b)).dot(n);
    if (std::abs(curvature) < 0.2) return false;
    origin = d.point + n * (k * tol.linear);
    direction = t;
    return true;
}

}  // namespace

TEST(CurveSurfaceGeneral, TangenciesInGeneralPositionMatchTheClosedForms) {
    const ModelTolerance tol;
    Agreement tally;
    const std::vector<double> ks = {0.5, -0.5, 0.9, -0.9, 1.1, -1.1,
                                    1.5, -1.5, 2.0, -2.0, 5.0, -5.0};

    // Lines through a tilted sphere, r + k tol from its centre: the cases the review found the
    // general path parting from the closed form on (a touching placed 3000 tolerances off, a
    // crossing at a near miss, the pair ceiling reached).
    {
        const Frame tilt = Frame::fromAxis({0.3, -0.2, 0.1}, {0.2, 0.3, 0.9}, {1, 0, 0});
        const auto sphere = std::make_shared<Sphere>(tilt, 2.0);
        const UvBox box{{0.0, kTwoPi}, {-kPi / 2, kPi / 2}};
        struct Regression {
            double k;
            Vec3 normal, direction;
        };
        const std::vector<Regression> found = {
            {-0.5,
             {-0.072107304299327948, -0.49446686824250941, -0.86620035377338023},
             {0.71035757724555604, 0.58416923014667044, -0.39260466502535341}},
            {-0.5,
             {-0.28272390092480315, -0.29632448738678824, -0.91228229952181972},
             {-0.95732923747103071, 0.027778477699027325, 0.28766141079376578}},
            {-0.5,
             {0.10902386613188267, 0.074420054483807618, 0.99124943990112013},
             {0.70792975747739839, 0.69421899635947948, -0.12998247409412048}},
            {-0.5,
             {-0.38421691981560391, -0.43244954867364038, -0.81569893121137182},
             {0.25495125647086164, 0.79946196559502225, -0.54393053085010079}},
            {-0.5,
             {0.23533672386356094, 0.018298689166718892, 0.97174162428906274},
             {0.6040130852141079, 0.78054732963570894, -0.16097844293165059}},
            {0.9,
             {-0.3072637200711747, -0.29801183526900876, -0.90375768454139294},
             {-0.76476692838291116, -0.48784764534574321, 0.42087554001436217}},
            {0.9,
             {-0.14515400786754429, -0.24848643974265047, -0.95769765754334535},
             {0.87543838402949015, 0.41876342539273176, -0.24133965550895467}},
            {-0.9,
             {0.22962153225686924, 0.48670805700576097, 0.84284590475939569},
             {-0.47507579072787576, 0.81186129643800731, -0.33938802042836086}},
            {-0.9,
             {0.12324856025590353, 0.22623943335961019, 0.96624298765267613},
             {0.87909564557306141, 0.42686407982054209, -0.21207994552395668}},
            {-0.9,
             {0.35949385411455365, 0.30413741276760253, 0.88219306447562429},
             {-0.73273203240583662, 0.67740077602002202, 0.065053495938988168}},
            {-1.5,
             {0.28896803476795058, -0.13706559965808882, 0.94747585524524947},
             {-0.0031766241102094356, -0.98982942889807801, -0.14222380513320271}},
            {-1.5,
             {-0.034755222061709931, -0.68347448754269835, -0.72914655551383301},
             {-0.44850842565913723, -0.64132335333145429, 0.62253076115519057}},
            {-1.5,
             {-0.71568201821483002, -0.21604791884764829, -0.66417056963219001},
             {-0.55091297452881294, -0.40988585407448702, 0.72697213228943214}},
            {-1.5,
             {-0.43302864105325473, -0.42993975354548636, -0.79223607867151435},
             {-0.22330261442426816, -0.80034858896909711, 0.55639741060366377}},
            {-1.5,
             {0.34121868328387955, 0.20694588280502474, 0.91692050460662311},
             {-0.56720451237731218, -0.73252815389144277, 0.37640609040663842}},
            {-1.5,
             {-0.38642076641847595, -0.27713021364779911, -0.87970326585962078},
             {0.84695530055023704, 0.27100426871456806, -0.45740945028315705}},
            {-1.5,
             {-0.41523309646553869, 0.10167005906106309, -0.90401585975587884},
             {-0.52156560814204855, -0.84079886661989345, 0.14500545608396076}},
            {-1.5,
             {0.39913300383029948, 0.54613385430412886, 0.7364989195079098},
             {-0.88978519473970397, 0.42458439363710782, 0.16736307807230541}},
            {-1.5,
             {0.42786780295878923, 0.20655505284747766, 0.87992281100923553},
             {0.68234280558372717, -0.71226163641550444, -0.16459543419802311}},
            {-1.5,
             {-0.042904944954021446, 0.22488884470795478, -0.97343935261751857},
             {0.39812441826090028, 0.89748281957583942, 0.18979340386488885}},
            {-1.5,
             {0.20653332469246885, 0.67668106077736134, 0.70671545035940764},
             {-0.61492848171200276, -0.4720452578908908, 0.6316931508905993}},
            {-1.5,
             {0.078317751418786025, -0.50563295832431521, -0.85918661609041991},
             {-0.46971875752493186, 0.74146013673306777, -0.47916714668789101}},
            {-1.5,
             {0.43625535661600945, 0.36257008362293841, 0.8235436832891706},
             {-0.77934102807937256, -0.30524216762761242, 0.54722461663761346}},
            {-1.5,
             {-0.48053316026103565, -0.38591154084323759, -0.78750248541419843},
             {0.3006382142198788, 0.77107050251351983, -0.56130824357409037}},
            {-1.5,
             {0.31614803176682671, -0.078191881613048089, 0.94548212656811903},
             {-0.81308063685609366, 0.49116824080585347, 0.31249581948143307}},
            {-3,
             {-0.072396307198942828, -0.48800250856081479, -0.86983465459954412},
             {-0.89123589351825672, -0.35984545274948121, 0.27606128348653958}},
            {-3,
             {0.15746792683705355, 0.17312093842872289, 0.97223093588673604},
             {-0.70336805220627696, -0.67138947831398144, 0.23347280686372859}},
            {-5,
             {-0.072107304299327948, -0.49446686824250941, -0.86620035377338023},
             {0.71035757724555604, 0.58416923014667044, -0.39260466502535341}},
            {1.5,
             {0.22962153225686924, 0.48670805700576097, 0.84284590475939569},
             {-0.47507579072787576, 0.81186129643800731, -0.33938802042836086}},
            {1.5,
             {-0.49157337303965798, 0.02410720557286903, -0.87050241904194658},
             {-0.72576542464411697, -0.56378136995442507, 0.39422723812980781}},
            {1.5,
             {-0.513668946228934, -0.21907178096879054, -0.82954913565334942},
             {-0.47731719894585878, -0.73045875607857913, 0.48846524672551056}},
            {1.5,
             {0.043281386426858998, -0.73465749831972804, -0.67705618803136847},
             {-0.67236693355369603, 0.47983134524381693, -0.56363515396496411}},
            {1.5,
             {0.53848732748191031, -0.061933611458043443, 0.84035446444530426},
             {0.63934111145979156, 0.67966005044102562, -0.35959026548540057}},
            {1.5,
             {0.12324856025590353, 0.22623943335961019, 0.96624298765267613},
             {0.87909564557306141, 0.42686407982054209, -0.21207994552395668}},
            {1.5,
             {0.35949385411455365, 0.30413741276760253, 0.88219306447562429},
             {-0.73273203240583662, 0.67740077602002202, 0.065053495938988168}},
            {1.5,
             {0.62824009573454287, 0.13572438943711385, 0.76608959803888144},
             {-0.77545359860669016, 0.029329385917819414, 0.63072300063468267}},
            {1.5,
             {-0.46397673034420045, -0.57207229601555776, -0.67635706681500218},
             {-0.7377873242493973, -0.17304039565543239, 0.65247749819309941}},
        };
        for (const Regression& r : found) {
            const Vec3 o = tilt.origin + r.normal * (2.0 + r.k * tol.linear);
            expectAgreement(LineCurve(o - r.direction * 0.37, r.direction), {-3.0, 3.0}, sphere,
                            box, tol, "sphere regression k = " + std::to_string(r.k), tally);
        }
    }

    // Each typed surface touched by lines in seeded directions, k tolerances off; the plane by
    // standing circles.
    std::mt19937 rng(20261204u);
    const hz::test::Uniform unit(0.0, 1.0);
    for (const Case& c : cases()) {
        const std::string name = c.name;
        for (const double k : ks) {
            int made = 0;
            for (int attempt = 0; attempt < 40 && made < 3; ++attempt) {
                const double angle = kTwoPi * unit(rng);
                if (name == "plane") {
                    const Frame f = tilted();
                    const Vec3 at =
                        f.origin + f.x * (4.0 * unit(rng) - 2.0) + f.y * (4.0 * unit(rng) - 2.0);
                    const Vec3 dir = f.x * std::cos(angle) + f.y * std::sin(angle);
                    // du x dv of the plane is along its frame's z.
                    const Frame standing{at + f.z * (1.0 + k * tol.linear), dir, f.z,
                                         dir.cross(f.z)};
                    const double start = kTwoPi * unit(rng);
                    expectAgreement(CircleCurve(standing, 1.0), {start, start + kTwoPi}, c.surface,
                                    c.box, tol, "plane, standing circle k = " + std::to_string(k),
                                    tally);
                    ++made;
                    continue;
                }
                // A point away from a cone's apex and a sphere's poles.
                const double u = kTwoPi * unit(rng);
                double v = 0.0;
                if (name == "sphere") v = (unit(rng) - 0.5) * 2.4;
                if (name == "cylinder") v = (unit(rng) - 0.5) * 10.0;
                if (name == "cone") v = 2.0 + 4.0 * unit(rng);
                if (name == "torus") v = kTwoPi * unit(rng);
                Vec3 o;
                Vec3 d;
                if (!tangentLine(*c.surface, u, v, angle, k, tol, o, d)) continue;
                expectAgreement(LineCurve(o, d), {-1.3, 0.9}, c.surface, c.box, tol,
                                name + " tangent line k = " + std::to_string(k), tally);
                ++made;
            }
            EXPECT_EQ(made, 3) << name << " k = " << k;
        }
    }

    // A torus touched along its top circle (parabolic contact: the line stays within the
    // tolerance over a long stretch) and at its outer equator.
    {
        const Frame f = tilted();
        const auto torus = std::make_shared<Torus>(f, 3.0, 1.0);
        const UvBox box{{0.0, kTwoPi}, {0.0, kTwoPi}};
        for (const double k : {0.0, 0.5, -0.5, 2.0, -2.0}) {
            for (const double a : {0.1, 2.3}) {
                const Vec3 radial = f.x * std::cos(a) + f.y * std::sin(a);
                const Vec3 along = f.z.cross(radial);
                expectAgreement(
                    LineCurve(f.origin + radial * 3.0 + f.z * (1.0 + k * tol.linear), along),
                    {-2.0, 2.0}, torus, box, tol, "torus top k = " + std::to_string(k), tally);
                expectAgreement(LineCurve(f.origin + radial * (4.0 + k * tol.linear), along),
                                {-2.0, 2.0}, torus, box, tol,
                                "torus outer k = " + std::to_string(k), tally);
            }
        }
    }
    EXPECT_GE(tally.touching, 60);
}

TEST(CurveSurfaceGeneral, NurbsFormsOfTheTypedSurfacesMatchTheClosedForms) {
    // Each typed surface made a NURBS by toNurbs over its box: the general path on the NURBS
    // against the typed closed form, point for point in space.
    const ModelTolerance tol;
    const Frame tilt = Frame::fromAxis({0.3, -0.2, 0.1}, {0.2, 0.3, 0.9}, {1, 0, 0});
    struct Typed {
        const char* name;
        std::shared_ptr<const Surface> surface;
        UvBox box;
    };
    const std::vector<Typed> list = {
        {"sphere", std::make_shared<Sphere>(tilt, 2.0), {{0.0, kTwoPi}, {-kPi / 2, kPi / 2}}},
        {"cylinder", std::make_shared<Cylinder>(tilt, 1.5), {{0.0, kTwoPi}, {-3.0, 3.0}}},
        {"cone", std::make_shared<Cone>(tilt, 1.0, 0.4), {{0.0, kTwoPi}, {0.5, 3.0}}},
        {"torus", std::make_shared<Torus>(tilt, 3.0, 1.0), {{0.0, kTwoPi}, {0.0, kTwoPi}}},
        {"plane", std::make_shared<Plane>(tilt), {{-5.0, 5.0}, {-5.0, 5.0}}}};
    int compared = 0;
    int met = 0;
    const auto compare = [&](const Curve3& curve, Interval range, const Typed& t,
                             const std::string& what) {
        const CurveSurfaceIntersection closed = intersect(curve, range, t.surface, t.box, tol);
        const std::shared_ptr<const NurbsSurface> nurbs =
            t.surface->toNurbs(t.box.u.min, t.box.u.max, t.box.v.min, t.box.v.max);
        const CurveSurfaceIntersection general =
            intersect(curve, range, nurbs, {nurbs->uRange(), nurbs->vRange()}, tol);
        ++compared;
        ASSERT_TRUE(closed.problem.empty()) << what << ": " << closed.problem;
        EXPECT_TRUE(general.problem.empty()) << what << ": " << general.problem;
        ASSERT_EQ(general.points.size(), closed.points.size()) << what;
        for (std::size_t k = 0; k < closed.points.size(); ++k) {
            EXPECT_LE((general.points[k].point - closed.points[k].point).length(), tol.linear)
                << what << " point " << k;
            EXPECT_EQ(general.points[k].contact, closed.points[k].contact)
                << what << " point " << k;
            EXPECT_LE(general.points[k].tolerance, tol.linear) << what << " point " << k;
            ++met;
        }
        EXPECT_EQ(general.overlaps.size(), closed.overlaps.size()) << what;
    };

    // The review's line through a NURBS cylinder that lost a crossing to a sign taken from a
    // nearest point on the far side (case 35 of its probe).
    compare(LineCurve({0.513220236171686, -0.69174716054216212, -0.76794728627857667},
                      {0.7364800760210547, 0.65124104348333522, 0.18298142229952716}),
            {-8.0, 8.0}, list[1], "cylinder, the review's case 35");

    std::mt19937 rng(20261205u);
    const hz::test::Uniform around(-2.4, 2.4);
    const hz::test::Uniform unit(-1.0, 1.0);
    for (const Typed& t : list) {
        for (int i = 0; i < 24; ++i) {
            const Vec3 o = tilt.origin + Vec3{around(rng), around(rng), around(rng)};
            Vec3 d{unit(rng), unit(rng), unit(rng)};
            if (d.length() < 0.2) continue;
            d = d * (1.0 / d.length());
            compare(LineCurve(o, d), {-8.0, 8.0}, t,
                    std::string(t.name) + " line " + std::to_string(i));
        }
    }
    // Tangencies of the sphere and of the torus's top, by the NURBS forms.
    const hz::test::Uniform angle(0.0, kTwoPi);
    for (const double k : {0.5, -0.5, 2.0, -2.0}) {
        for (int i = 0; i < 3; ++i) {
            Vec3 o;
            Vec3 d;
            if (!tangentLine(*list[0].surface, angle(rng), 0.8 * unit(rng), angle(rng), k, tol, o,
                             d))
                continue;
            compare(LineCurve(o, d), {-1.3, 0.9}, list[0],
                    "sphere tangent k = " + std::to_string(k));
        }
        const Vec3 radial = tilt.x * std::cos(0.1) + tilt.y * std::sin(0.1);
        compare(LineCurve(tilt.origin + radial * 3.0 + tilt.z * (1.0 + k * tol.linear),
                          tilt.z.cross(radial)),
                {-2.0, 2.0}, list[3], "torus top k = " + std::to_string(k));
    }
    EXPECT_GT(compared, 100);
    EXPECT_GT(met, 80);
}

TEST(CurveSurfaceGeneral, AnOverlapCutByTheBoxOrTheSurfacesEdgeEndsThere) {
    const ModelTolerance tol;
    const auto plane = std::make_shared<Plane>(Frame::fromAxis({0, 0, 0}, {0, 0, 1}));
    // A cubic along the plane z = 0 from x = 0 to 10, wiggling within the tolerance about a
    // height: an overlap, cut by a box that ends at x = 5 where x = 5 is.
    const auto wiggle = [](double amplitude, double base) {
        std::vector<Vec3> points;
        for (int i = 0; i < 40; ++i) {
            points.push_back({10.0 * i / 39.0, 0.0, base + (i % 2 != 0 ? amplitude : -amplitude)});
        }
        std::vector<double> knots(4, 0.0);
        for (int k = 1; k < 37; ++k) knots.push_back(k);
        for (int k = 0; k < 4; ++k) knots.push_back(37.0);
        return NurbsCurve(points, std::vector<double>(40, 1.0), knots, 3);
    };
    for (const double amplitude : {0.0, 0.05, 0.2, 0.4}) {
        for (const double base : {0.0, 0.3}) {
            const NurbsCurve c = wiggle(amplitude * tol.linear, base * tol.linear);
            const std::string what =
                "amplitude " + std::to_string(amplitude) + " base " + std::to_string(base);
            for (const bool cut : {false, true}) {
                const UvBox box{{-20.0, cut ? 5.0 : 20.0}, {-20.0, 20.0}};
                const CurveSurfaceIntersection r = intersect(c, c.range(), plane, box, tol);
                ASSERT_TRUE(r.problem.empty()) << what << ": " << r.problem;
                EXPECT_TRUE(r.points.empty()) << what << (cut ? ", cut" : "");
                ASSERT_EQ(r.overlaps.size(), 1u) << what << (cut ? ", cut" : "");
                const auto& ov = r.overlaps[0];
                EXPECT_DOUBLE_EQ(ov.t0, 0.0) << what;
                if (cut) {
                    EXPECT_NEAR(c.evaluate(ov.t1).x, 5.0, 1e-9) << what;
                } else {
                    EXPECT_DOUBLE_EQ(ov.t1, 37.0) << what;
                }
                EXPECT_LE(ov.tolerance, tol.linear) << what;
            }
        }
    }

    // The same curves against a NURBS plane patch [0, 5] x [-5, 5] that ends at x = 5, the curve
    // running on past its edge: an overlap of the part over the patch, cut at its edge.
    const auto patch = std::make_shared<NurbsSurface>(
        NurbsSurface::makePlane({0, -5, 0}, {1, 0, 0}, {0, 1, 0}, 5.0, 10.0));
    for (const double amplitude : {0.0, 0.05, 0.2}) {
        const NurbsCurve c = wiggle(amplitude * tol.linear, 0.3 * tol.linear);
        const CurveSurfaceIntersection r =
            intersect(c, c.range(), patch, {patch->uRange(), patch->vRange()}, tol);
        ASSERT_TRUE(r.problem.empty()) << amplitude << ": " << r.problem;
        EXPECT_TRUE(r.points.empty()) << amplitude;
        ASSERT_EQ(r.overlaps.size(), 1u) << amplitude;
        EXPECT_DOUBLE_EQ(r.overlaps[0].t0, 0.0) << amplitude;
        EXPECT_NEAR(c.evaluate(r.overlaps[0].t1).x, 5.0, 1e-9) << amplitude;
        EXPECT_LE(r.overlaps[0].tolerance, tol.linear) << amplitude;
    }

    // A line on that patch, running on past its edge at x = 5: the overlap ends at the edge, as
    // against a typed plane boxed to the patch.
    for (const double z : {0.0, 0.3 * tol.linear, -0.3 * tol.linear}) {
        const NurbsCurve line({{-2, 0.3, z}, {10, 0.7, z}}, {1, 1}, {0, 0, 1, 1}, 1);
        const CurveSurfaceIntersection typed =
            intersect(line, line.range(), plane, {{0.0, 5.0}, {-5.0, 5.0}}, tol);
        const CurveSurfaceIntersection nurbs =
            intersect(line, line.range(), patch, {patch->uRange(), patch->vRange()}, tol);
        ASSERT_TRUE(typed.problem.empty()) << typed.problem;
        ASSERT_TRUE(nurbs.problem.empty()) << z << ": " << nurbs.problem;
        ASSERT_EQ(nurbs.overlaps.size(), 1u) << z;
        ASSERT_EQ(typed.overlaps.size(), 1u) << z;
        EXPECT_NEAR(nurbs.overlaps[0].t0, 2.0 / 12.0, 1e-9) << z;
        EXPECT_NEAR(nurbs.overlaps[0].t1, 7.0 / 12.0, 1e-9) << z;
        EXPECT_NEAR(nurbs.overlaps[0].t0, typed.overlaps[0].t0, 1e-9) << z;
        EXPECT_NEAR(nurbs.overlaps[0].t1, typed.overlaps[0].t1, 1e-9) << z;
        EXPECT_LE(nurbs.overlaps[0].tolerance, std::abs(z) + 1e-9) << z;
    }
}

TEST(CurveSurfaceGeneral, ATouchingAtTheBoxsEdgeMatchesTheClosedForm) {
    // A line touching a sphere at u = pi + du, the box ending at u = pi: at the edge, a touching
    // point on it; outside by more than the margin, none.
    const ModelTolerance tol;
    const auto sphere = std::make_shared<Sphere>(Frame::fromAxis({0, 0, 0}, {0, 0, 1}), 2.0);
    const UvBox box{{0.0, kPi}, {-kPi / 2, kPi / 2}};
    Agreement tally;
    for (const double du : {0.0, 1e-5, 2e-4, 1e-3}) {
        const double u = kPi + du;
        const Vec3 at{2.0 * std::cos(u), 2.0 * std::sin(u), 0.0};
        const Vec3 along{-std::sin(u), std::cos(u), 0.0};
        for (const double k : {0.0, 0.5, -0.5, 2.0, -2.0}) {
            expectAgreement(LineCurve(at * (1.0 + k * tol.linear / 2.0), along), {-0.01, 0.01},
                            sphere, box, tol,
                            "du = " + std::to_string(du) + ", k = " + std::to_string(k), tally);
        }
    }
    // And a crossing at a plane's box edge, at the range's end and start.
    const auto plane = std::make_shared<Plane>(Frame::fromAxis({0, 0, 0}, {0, 0, 1}));
    const LineCurve slant({5.0, 0.3, 0.0}, Vec3{0.3, 0.1, -1.0});
    expectAgreement(slant, {-1.0, 1.0}, plane, {{0.0, 5.0}, {-1.0, 1.0}}, tol, "at the box's edge",
                    tally);
    expectAgreement(slant, {-1.0, 0.0}, plane, {{0.0, 10.0}, {-1.0, 1.0}}, tol,
                    "at the range's end", tally);
    expectAgreement(slant, {0.0, 1.0}, plane, {{0.0, 10.0}, {-1.0, 1.0}}, tol,
                    "at the range's start", tally);
    EXPECT_GE(tally.touching, 3);
}

// ---- Review round 2 --------------------------------------------------------------------------

namespace {

/// Lines along the top circle of a torus (a contact of the fourth order), tilted up by each of
/// @p tilts and moved k tolerances along the normal, at four azimuths: the general path, on the
/// typed torus and on its NURBS form, against the closed form, in count, contact and position.
/// At such a flat contact Newton's method for the separation's extremum can settle on a critical
/// point of the distance that is not the nearest point's, and where the tilt is small the
/// extremum is too flat to be placed inside the tolerance at all: the two paths must decide that
/// alike (both meet it at the touching stretch's centre).
void expectTorusTopAgreement(const std::vector<double>& tilts) {
    const ModelTolerance tol;
    const Frame tilt = Frame::fromAxis({0.3, -0.2, 0.1}, {0.2, 0.3, 0.9}, {1, 0, 0});
    const auto torus = std::make_shared<Torus>(tilt, 3.0, 1.0);
    const UvBox box{{0.0, kTwoPi}, {0.0, kTwoPi}};
    const std::shared_ptr<const NurbsSurface> nurbs = torus->toNurbs(0.0, kTwoPi, 0.0, kTwoPi);
    int compared = 0;
    for (const double eps : tilts) {
        for (const double k : {0.0, -0.5, 0.9, -1.5}) {
            for (const int i : {0, 3, 4, 5}) {
                const double a = 0.7 * i + 0.1;
                const Vec3 radial = tilt.x * std::cos(a) + tilt.y * std::sin(a);
                const Vec3 d = tilt.z.cross(radial) + tilt.z * eps;
                const LineCurve line(tilt.origin + radial * 3.0 + tilt.z * (1.0 + k * tol.linear),
                                     d * (1.0 / d.length()));
                char label[80];
                std::snprintf(label, sizeof label, "eps %g k %g azimuth %d", eps, k, i);
                const std::string what = label;
                const CurveSurfaceIntersection closed =
                    intersect(line, {-2.0, 2.0}, torus, box, tol);
                ASSERT_TRUE(closed.problem.empty()) << what << ": " << closed.problem;
                const CurveSurfaceIntersection typed =
                    intersect(line, {-2.0, 2.0}, torus, box, tol, generalOnly());
                const CurveSurfaceIntersection onNurbs =
                    intersect(line, {-2.0, 2.0}, nurbs, {nurbs->uRange(), nurbs->vRange()}, tol);
                for (const auto* r : {&typed, &onNurbs}) {
                    const std::string by = what + (r == &typed ? ", typed" : ", NURBS");
                    ++compared;
                    EXPECT_TRUE(r->problem.empty()) << by << ": " << r->problem;
                    ASSERT_EQ(r->points.size(), closed.points.size()) << by;
                    for (std::size_t q = 0; q < closed.points.size(); ++q) {
                        EXPECT_EQ(r->points[q].contact, closed.points[q].contact) << by;
                        EXPECT_LE((r->points[q].point - closed.points[q].point).length(),
                                  tol.linear)
                            << by << " point " << q << ": t " << r->points[q].t << " against "
                            << closed.points[q].t;
                    }
                }
            }
        }
    }
    EXPECT_EQ(compared, static_cast<int>(tilts.size()) * 4 * 4 * 2);
}

}  // namespace

// Split in three so that each ctest entry carries part of the cost: 6.4, 4.3 and 5.9 s here
// (Debug, 2026-11-30); MSVC's Debug is about 5x GCC's and CI's runners up to 7x slower, so the
// worst is about 225 s against CI's 900 s a test.
TEST(CurveSurfaceGeneral, LinesAlongATorussTopUntiltedOrTiltedByUpTo1e9MatchTheClosedForm) {
    // Untilted (the contact itself) and tilted by 1e-10 and 1e-9: the extremum is level to
    // rounding over more than the tolerance.
    expectTorusTopAgreement({0.0, 1e-10, 1e-9});
}

TEST(CurveSurfaceGeneral, LinesAlongATorussTopTiltedBy1e8Or3e8MatchTheClosedForm) {
    // Still too flat to place: a tilt of 1e-8 leaves the extremum uncertain by 0.027 tol.
    expectTorusTopAgreement({1e-8, 3e-8});
}

TEST(CurveSurfaceGeneral, LinesAlongATorussTopTiltedMatchTheClosedForm) {
    expectTorusTopAgreement({1e-6, 1e-5, 1e-4});
}

TEST(CurveSurfaceGeneral, ATouchingAtAKinkOrACreaseIsATouching) {
    // A curve with a corner that touches a surface at the corner, and a line that touches a
    // surface's crease: the root there lies at the end of a segment or the edge of a patch, where
    // the cones prove nothing, and the curve does not pass through.
    const ModelTolerance tol;
    const auto plane = std::make_shared<Plane>(Frame::fromAxis({0, 0, 0}, {0, 0, 1}));
    const UvBox box{{-5.0, 5.0}, {-5.0, 5.0}};
    const auto touchesAt = [&](const CurveSurfaceIntersection& r, double t,
                               const std::string& what) {
        EXPECT_TRUE(r.problem.empty()) << what << ": " << r.problem;
        ASSERT_EQ(r.points.size(), 1u) << what;
        EXPECT_EQ(r.points[0].contact, Contact::Touching) << what;
        EXPECT_NEAR(r.points[0].t, t, 1e-6) << what;
        EXPECT_LE(r.points[0].tolerance, tol.linear) << what;
    };
    for (const double z : {0.0, 1e-9, -1e-9, 0.5 * tol.linear}) {
        for (const double slope : {1.0, 0.1, 1e-3}) {
            const NurbsCurve v({{-1, 0.2, z + slope}, {0.3, 0.1, z}, {1, -0.3, z + slope}},
                               {1, 1, 1}, {0, 0, 1, 2, 2}, 1);
            touchesAt(intersect(v, v.range(), plane, box, tol), 1.0,
                      "a V's vertex, z " + std::to_string(z) + " slope " + std::to_string(slope));
        }
    }
    // A cubic with a triple knot: a corner at t = 1, on the plane.
    const NurbsCurve kinked({{-1, 0, 1},
                             {-0.6, 0, 0.5},
                             {-0.3, 0, 0.1},
                             {0, 0, 0},
                             {0.3, 0, 0.2},
                             {0.7, 0, 0.6},
                             {1, 0, 1}},
                            {1, 1, 1, 1, 1, 1, 1}, {0, 0, 0, 0, 1, 1, 1, 2, 2, 2, 2}, 3);
    touchesAt(intersect(kinked, kinked.range(), plane, box, tol), 1.0, "a cubic's corner");
    // A V's vertex on a sphere.
    const auto sphere = std::make_shared<Sphere>(Frame::fromAxis({0, 0, 0}, {0, 0, 1}), 2.0);
    const NurbsCurve onSphere({{-1, 0, 3}, {0, 0, 2}, {1, 0.5, 3}}, {1, 1, 1}, {0, 0, 1, 2, 2}, 1);
    touchesAt(
        intersect(onSphere, onSphere.range(), sphere, {{0.0, kTwoPi}, {-kPi / 2, kPi / 2}}, tol),
        1.0, "a V's vertex on a sphere");
    // A roof, degree 1 in u with its ridge at u = 1, and a line across the ridge on it, or the
    // tolerance's half above or below.
    const auto roof = std::make_shared<NurbsSurface>(
        std::vector<std::vector<Vec3>>{
            {{-1, -1, 0}, {-1, 1, 0}}, {{0, -1, 1}, {0, 1, 1}}, {{1, -1, 0}, {1, 1, 0}}},
        std::vector<std::vector<double>>{{1, 1}, {1, 1}, {1, 1}},
        std::vector<double>{0, 0, 1, 2, 2}, std::vector<double>{0, 0, 1, 1}, 1, 1);
    for (const double z : {1.0, 1.0 + 0.5 * tol.linear, 1.0 - 0.5 * tol.linear}) {
        const Vec3 d{0.3, 1.0, 0.0};
        const LineCurve ridge({0.0, -0.3, z}, d * (1.0 / d.length()));
        touchesAt(intersect(ridge, {-1.0, 1.0}, roof, {roof->uRange(), roof->vRange()}, tol), 0.0,
                  "across a roof's ridge, z " + std::to_string(z));
    }
}

TEST(CurveSurfaceGeneral, ACurveWithinTheToleranceForAStretchThenRisingIsAnOverlapThere) {
    // A cubic along the plane z = 0 within the tolerance (about a height, wiggling) from x = 0 to
    // about 4.4, then rising away: an overlap of that stretch, not a touching, wiggles or not.
    const ModelTolerance tol;
    const auto plane = std::make_shared<Plane>(Frame::fromAxis({0, 0, 0}, {0, 0, 1}));
    const auto patch = std::make_shared<NurbsSurface>(
        NurbsSurface::makePlane({-5, -5, 0}, {1, 0, 0}, {0, 1, 0}, 20.0, 10.0));
    for (const double base : {0.0, 0.3}) {
        for (const double amplitude : {0.0, 0.01, 0.05, 0.2, 0.4}) {
            std::vector<Vec3> points;
            for (int i = 0; i < 40; ++i) {
                double z = (base + (i % 2 != 0 ? amplitude : -amplitude)) * tol.linear;
                if (i >= 20) z += 0.01 * (i - 19) * (i - 19);  // rises away
                points.push_back({10.0 * i / 39.0, 0.0, z});
            }
            std::vector<double> knots(4, 0.0);
            for (int k = 1; k < 37; ++k) knots.push_back(k);
            for (int k = 0; k < 4; ++k) knots.push_back(37.0);
            const NurbsCurve c(points, std::vector<double>(40, 1.0), knots, 3);
            const std::string what =
                "base " + std::to_string(base) + " amplitude " + std::to_string(amplitude);
            for (const bool onNurbs : {false, true}) {
                const CurveSurfaceIntersection r =
                    onNurbs
                        ? intersect(c, c.range(), patch, {patch->uRange(), patch->vRange()}, tol)
                        : intersect(c, c.range(), plane, {{-20.0, 20.0}, {-20.0, 20.0}}, tol);
                const std::string by = what + (onNurbs ? ", NURBS" : ", typed");
                ASSERT_TRUE(r.problem.empty()) << by << ": " << r.problem;
                EXPECT_TRUE(r.points.empty()) << by;
                ASSERT_EQ(r.overlaps.size(), 1u) << by;
                EXPECT_DOUBLE_EQ(r.overlaps[0].t0, 0.0) << by;
                // It ends where the curve rises past the tolerance.
                EXPECT_NEAR(r.overlaps[0].t1, 17.04, 0.01) << by;
                EXPECT_LE(r.overlaps[0].tolerance, tol.linear) << by;
            }
        }
    }
}

TEST(CurveSurfaceGeneral, AContactOfTheSixthOrderIsAPoint) {
    // z = 1e-3 x^6 + k tol along a plane, an exact Bezier curve: it stays within the tolerance over
    // a stretch, its separation level for half of it (64^(-1/6) of the band about its least), but
    // it is a contact of finite order, one touching point, not an overlap, at any offset.
    const ModelTolerance tol;
    const auto plane = std::make_shared<Plane>(Frame::fromAxis({0, 0, 0}, {0, 0, 1}));
    const auto binomial = [](int n, int k) {
        double r = 1.0;
        for (int i = 1; i <= k; ++i) r = r * (n - k + i) / i;
        return r;
    };
    constexpr int kOrder = 6;
    for (const double k : {0.0, 0.5, -0.5, 0.9}) {
        // 1e-3 x^6 in Bernstein form on x = 2w - 1, w in [0, 1].
        std::vector<Vec3> points;
        for (int i = 0; i <= kOrder; ++i) {
            double b = 0.0;
            for (int j = 0; j <= i; ++j) {
                const double cj =
                    binomial(kOrder, j) * std::pow(2.0, j) * ((kOrder - j) % 2 != 0 ? -1.0 : 1.0);
                b += binomial(i, j) / binomial(kOrder, j) * cj;
            }
            points.push_back({-1.0 + 2.0 * i / kOrder, 0.3, 1e-3 * b + k * tol.linear});
        }
        std::vector<double> knots(kOrder + 1, 0.0);
        for (int i = 0; i <= kOrder; ++i) knots.push_back(1.0);
        const NurbsCurve c(points, std::vector<double>(kOrder + 1, 1.0), knots, kOrder);
        const CurveSurfaceIntersection r =
            intersect(c, c.range(), plane, {{-5.0, 5.0}, {-5.0, 5.0}}, tol);
        ASSERT_TRUE(r.problem.empty()) << k << ": " << r.problem;
        EXPECT_TRUE(r.overlaps.empty()) << k;
        ASSERT_EQ(r.points.size(), 1u) << k;
        EXPECT_EQ(r.points[0].contact, Contact::Touching) << k;
        EXPECT_NEAR(r.points[0].t, 0.5, 1e-2) << k;
    }
}

// ---- Review round 4 --------------------------------------------------------------------------

namespace {

/// The tilted cone, torus, sphere and cylinder of the review's sweeps of runs at the range's ends
/// and across a closed curve's seam, each over the box it was swept with.
std::vector<Case> sweptSurfaces() {
    const Frame tilt = Frame::fromAxis({0.3, -0.2, 0.1}, {0.2, 0.3, 0.9}, {1, 0, 0});
    return {{"cone", std::make_shared<Cone>(tilt, 1.0, 0.4), {{0.0, kTwoPi}, {-50.0, 50.0}}},
            {"torus", std::make_shared<Torus>(tilt, 3.0, 1.0), {{0.0, kTwoPi}, {0.0, kTwoPi}}},
            {"sphere", std::make_shared<Sphere>(tilt, 2.0), {{0.0, kTwoPi}, {-kPi / 2, kPi / 2}}},
            {"cylinder", std::make_shared<Cylinder>(tilt, 1.5), {{0.0, kTwoPi}, {-50.0, 50.0}}}};
}

/// A point of @p c's surface away from a cone's apex and a sphere's poles, with its unit normal
/// and a unit tangent at @p angle from du; false at a degenerate point.
bool touchAt(const Case& c, double u, double v, double angle, Vec3& at, Vec3& normal,
             Vec3& tangent) {
    const hz::geo::SurfaceDerivatives d = c.surface->derivatives(u, v);
    const Vec3 n = d.du.cross(d.dv);
    if (n.length() < 1e-9) return false;
    normal = n * (1.0 / n.length());
    const Vec3 e1 = d.du * (1.0 / d.du.length());
    tangent = e1 * std::cos(angle) + normal.cross(e1) * std::sin(angle);
    at = d.point;
    return true;
}

/// A parameter (u, v) of the swept surface @p name from two unit draws.
void sweptPlace(const std::string& name, double a, double b, double& u, double& v) {
    u = kTwoPi * a;
    v = 8.0 * b - 4.0;  // a cylinder's height
    if (name == "cone") v = 1.0 + 4.0 * b;
    if (name == "torus") v = kTwoPi * b;
    if (name == "sphere") v = 2.4 * b - 1.2;
}

}  // namespace

TEST(CurveSurfaceGeneral, ATouchingInARunTheRangeEndsInMatchesTheClosedForm) {
    // A line tangent to a surface at s = 0, k tolerances off along its normal, over [-1.5, delta],
    // and the same line run the other way over [-delta, 1.5]: the range ends inside the touching's
    // band. Both paths decide it by the one rule (a crossing at the range's end where the
    // separation has no extremum inside the range, or where the end is nearer the surface than
    // it, else a touching placed as an inner run's is), so they must agree. The review found 189 of
    // 3600 such cases parting, some in contact: the closed form met a touching at its implicit
    // equation's critical point, up to 1e-3 from the separation's own extremum on a cone or a
    // torus, and the general path dropped a found extremum whose foot lay a patch's width beside
    // its pair's patch and met the range's end instead. 1.8 s here (Debug, 2026-11-30): CI's worst,
    // about 35 times that, is about 65 s.
    const ModelTolerance tol;
    const std::vector<Case> surfaces = sweptSurfaces();
    Agreement tally;
    const auto bothWays = [&](const Case& c, const Vec3& origin, const Vec3& direction,
                              const std::string& what) {
        for (const double delta : {1e-5, 1e-4, 1e-3}) {
            expectAgreement(LineCurve(origin, direction), {-1.5, delta}, c.surface, c.box, tol,
                            what + ", to " + std::to_string(delta), tally);
            expectAgreement(LineCurve(origin, direction * -1.0), {-delta, 1.5}, c.surface, c.box,
                            tol, what + ", from " + std::to_string(-delta), tally);
        }
    };

    // The review's cases: each line's origin is k tolerances off the surface already.
    struct Regression {
        std::size_t surface;
        double k;
        Vec3 origin, direction;
    };
    const std::vector<Regression> found = {
        {0,
         0.9,
         {3.4778234724781822, -0.18533927363362224, 3.6133341651122324},
         {-0.37023175231705985, 0.17813831475173361, -0.91169906789118282}},
        {0,
         0.9,
         {-1.6697138916831937, 1.8438171112682962, 5.1094268134523038},
         {-0.19992466740463916, 0.24682179790600164, 0.9482136507357366}},
        {0,
         -0.5,
         {1.8871259996923211, 0.36999435928014657, 0.68983514002569901},
         {-0.5636042870660336, -0.33420202689323747, -0.7554198917299173}},
        {0,
         0.9,
         {-0.76011587751473642, 0.89948491009236675, 1.2345561153196274},
         {-0.34901715867689553, -0.93704987462394906, -0.01116043979187703}},
        {0,
         0.5,
         {-0.58219377085133028, -0.80481066224793951, 5.2212748285660826},
         {-0.11416509690051943, 0.070181833089033419, 0.99097973791291938}},
        {0,
         0.9,
         {-1.5104757397468831, 0.61405957123370969, 5.1563870094360036},
         {-0.17711244992706476, 0.21036588369671549, 0.96144546130154096}},
        {1,
         -0.5,
         {2.1441935381928832, -1.2078508123524949, -0.50648146535957028},
         {-0.063458980937713794, -0.94486601816475746, -0.3212493820318153}},
        {1,
         0.5,
         {1.1134129184672632, -2.1849613680320972, 1.4436668619164181},
         {0.66827998103853581, 0.43979630962790522, -0.59998422727669276}},
        {2,
         0.0,
         {0.60120201420294439, -0.16899746259774101, -1.8769461776474115},
         {0.7220243846780855, -0.68470917454916691, 0.099267991912954892}},
        {2,
         0.9,
         {-0.037131160384546169, 0.72332824815034868, 1.8417829620436026},
         {-0.24192487009560401, -0.87588671698828313, 0.41748630664096298}},
        {2,
         0.5,
         {-1.1497841626235321, -0.51312053245565981, -1.2416712018824394},
         {0.55946771113321336, -0.70196722777654408, -0.44072428039203504}},
        {3,
         0.9,
         {-0.97211117615227782, 0.30557872943041342, 1.2071441974147772},
         {-0.019344319446778637, -0.8050356342545103, 0.59291097551451977}},
        {3,
         0.0,
         {-0.95678831187917956, 0.41229035278945725, 1.1781220571707816},
         {-0.011017236857893716, -0.58448854915403892, 0.81132715744009443}},
    };
    for (const Regression& r : found) {
        const Case& c = surfaces[r.surface];
        bothWays(c, r.origin, r.direction,
                 std::string(c.name) + " regression k = " + std::to_string(r.k));
    }

    // Seeded: tangent lines at random places in random directions, a generator's among them.
    std::mt19937 rng(20261206u);
    const hz::test::Uniform unit(0.0, 1.0);
    const double ks[] = {0.0, 0.5, -0.5, 0.9};
    for (const Case& c : surfaces) {
        for (int i = 0; i < 12; ++i) {
            double u = 0.0;
            double v = 0.0;
            sweptPlace(c.name, unit(rng), unit(rng), u, v);
            const double angle = kTwoPi * unit(rng);
            Vec3 at;
            Vec3 normal;
            Vec3 tangent;
            if (!touchAt(c, u, v, angle, at, normal, tangent)) continue;
            const double k = ks[i % 4];
            bothWays(
                c, at + normal * (k * tol.linear), tangent,
                std::string(c.name) + " seeded " + std::to_string(i) + " k = " + std::to_string(k));
        }
    }
    EXPECT_GE(tally.touching, 200);
}

TEST(CurveSurfaceGeneral, ATouchingAcrossAClosedCurvesSeamMatchesTheClosedForm) {
    // A circle that touches a surface from outside (its centre on the surface's normal, k
    // tolerances farther) at the angle -pi/2, over a whole turn that starts there or a little
    // before or after it: its touching's run joins across the range's two ends. It is the inner run
    // it would be without the seam, so both paths place it alike, and report it at the same end of
    // the range: at t1's where its place falls before t0, else at t0's. The review found 24 of 1200
    // parting, by up to 2e-4 and in one torus case by a whole turn (the touching at t1 on one path
    // and t0 on the other). 2.0 s here (Debug, 2026-11-30): CI's worst about 70 s.
    const ModelTolerance tol;
    const std::vector<Case> surfaces = sweptSurfaces();
    Agreement tally;
    const auto aroundTheSeam = [&](const Case& c, const CircleCurve& circle,
                                   const std::string& what) {
        for (const double offset : {0.0, 1e-6, -1e-6, 1e-5, -1e-5, 1e-4, -1e-4}) {
            const double t0 = -kPi / 2 - offset;
            expectAgreement(circle, {t0, t0 + kTwoPi}, c.surface, c.box, tol,
                            what + ", seam " + std::to_string(offset), tally, 1e-3);
        }
    };

    // The review's cases.
    struct Regression {
        std::size_t surface;
        double k;
        Vec3 centre, x, y;
        double radius;
    };
    const std::vector<Regression> found = {
        {0,
         0.5,
         {27.673488612850054, -6.4394633640225702, -12.37822886169549},
         {0.51787543351888032, -0.084836330329480181, 0.85123899840988215},
         {0.81892848508373239, -0.23850443617619452, -0.5219882855416762},
         29.497497498966531},
        {0,
         0.0,
         {-4.6941323522182952, 6.5342667472539437, 1.6003847637716015},
         {0.28725522393107833, -0.35607731020168931, -0.88920941598919001},
         {-0.70113228818701845, 0.55433128384779695, -0.44847557593395088},
         5.6406152603405566},
        {0,
         0.5,
         {8.3472886512529385, -21.858647038735654, 1.642509667823302},
         {-0.03575811701513254, -0.18087829688721074, 0.9828552277841911},
         {0.27369718235637996, -0.94765421538139605, -0.16444251408941948},
         21.552713183385055},
        {0,
         0.5,
         {-14.876180663392276, -11.907080111754778, 4.0429416312853457},
         {0.265256468794557, -0.27047358518834452, -0.92546369214464885},
         {-0.77333859598625232, -0.63293153405635572, -0.036675457121625822},
         18.080436190380933},
        {1,
         0.5,
         {5.4752104647542374, 9.4107955568248567, 23.124735019033153},
         {-0.87996820769587458, -0.2981402925192172, 0.36982201046052676},
         {0.19578170132990491, 0.48170222956524245, 0.85418527700741975},
         24.871134880611216},
        {1,
         0.0,
         {3.7121441379934401, 2.3867268936668031, -2.5816465237936748},
         {-0.50642000799114895, 0.83616149517699256, 0.21064835506032548},
         {0.69871544415338604, 0.54107797241005828, -0.46800785877392753},
         7.0160334688227923},
        {1,
         0.0,
         {-13.210900544789236, 0.6389112509840037, 2.2726903876650253},
         {-0.017859828282344812, 0.88584328698406134, -0.46364069864389473},
         {-0.98718186894654991, 0.057932254061613037, 0.14871385800434747},
         9.7128352976478887},
        {1,
         -0.5,
         {2.5756349923815414, 8.9159061809703886, 15.643493734591974},
         {-0.97247811786362293, -0.13583369791899302, 0.1893027120409991},
         {0.065019383751720214, 0.62198915851064052, 0.78032170701049453},
         18.047822017837241},
        {1,
         0.5,
         {-14.883397842178866, -2.3685536637622451, -8.3937558102164758},
         {0.35003085003683443, 0.66577041373289858, -0.65895990790063719},
         {-0.7941813047177545, -0.16212151570746733, -0.58565576013689036},
         14.426352002586123},
        {2,
         0.5,
         {5.6782213956549787, -3.0099663150377189, -27.169087983246648},
         {-0.35099629560930706, -0.93598104821625339, 0.027222745059014244},
         {0.19251885694230778, -0.10058557713047976, -0.97612449584822725},
         25.936075828877012},
        {2,
         0.0,
         {-9.5083603191257069, 6.1136116076365052, 1.8391968948598456},
         {0.052230985126978491, 0.33981749144058571, -0.93903993349787451},
         {-0.83166377946178593, 0.53533943705371756, 0.14746879353390968},
         9.7936605649379391},
        {2,
         0.0,
         {7.712519150344054, -0.1309230042811183, 11.311352703037308},
         {0.65200610866886577, -0.62639385133491077, -0.42722216383083489},
         {0.55150986725040096, 0.0051395003461419415, 0.83415253512870002},
         11.440410753301286},
        {3,
         0.5,
         {14.566614452708349, -16.512126205732823, 2.9037043187590506},
         {-0.1612063128921066, -0.27349377345042286, -0.94826878076185794},
         {0.64835866692964772, -0.75375411926632485, 0.107171669326631},
         20.345693071860211},
        {3,
         0.0,
         {-8.6571950232947508, -5.9771998744888872, 6.5573250714047386},
         {-0.084737034296459443, -0.45753819341608376, -0.88514317292977318},
         {-0.77175070664460632, -0.53176243216865626, 0.34875430108835342},
         10.736839337342005},
        {3,
         0.0,
         {7.9221231195135742, -9.1537979186493477, -0.8957694776557612},
         {-0.6082377713725361, -0.6451722738140605, -0.4623846348846008},
         {0.69432640853679728, -0.71474649480913022, 0.083954074150421762},
         10.108338144017218},
        {3,
         0.5,
         {-18.691999966705556, 5.4364889961226543, 1.6465165030264339},
         {0.17495407493900519, 0.19476573336346684, 0.96512039703325492},
         {-0.94875592978771739, 0.29535049129306301, 0.11238448729958285},
         18.357316795405765},
    };
    for (const Regression& r : found) {
        const Case& c = surfaces[r.surface];
        aroundTheSeam(c, CircleCurve(Frame{r.centre, r.x, r.y, r.x.cross(r.y)}, r.radius),
                      std::string(c.name) + " regression k = " + std::to_string(r.k));
    }

    // Seeded: circles of radius 2 to 30 in random tangent planes.
    std::mt19937 rng(20261207u);
    const hz::test::Uniform unit(0.0, 1.0);
    const double ks[] = {0.0, 0.5, -0.5};
    for (const Case& c : surfaces) {
        for (int i = 0; i < 6; ++i) {
            double u = 0.0;
            double v = 0.0;
            sweptPlace(c.name, unit(rng), unit(rng), u, v);
            const double angle = kTwoPi * unit(rng);
            const double radius = 2.0 + 28.0 * unit(rng);
            Vec3 at;
            Vec3 normal;
            Vec3 tangent;
            if (!touchAt(c, u, v, angle, at, normal, tangent)) continue;
            const double k = ks[i % 3];
            // x along the tangent and y along the normal: the point at -pi/2 is the nearest.
            const Frame f{at + normal * (radius + k * tol.linear), tangent, normal,
                          tangent.cross(normal)};
            aroundTheSeam(
                c, CircleCurve(f, radius),
                std::string(c.name) + " seeded " + std::to_string(i) + " k = " + std::to_string(k));
        }
    }
    EXPECT_GE(tally.touching, 200);
}

TEST(CurveSurfaceGeneral, ATouchingWhoseBandEdgeReadsTheToleranceItselfIsOnePoint) {
    // Lines along a torus's top tilted by about 4.62e-8, 0.9 tolerances above it, on the torus's
    // NURBS form: about the edge of the touching's band the nodes' separations read 1e-7 + 2.2e-17
    // and 1e-7 - 3.5e-18 by turns, rounding of a separation that changes by 1.5e-6 per unit of t
    // there. A node that read above the tolerance among nodes that read below split a run of one
    // node off the touching: a second touching at t = -0.0301 where the closed form has one. A run
    // leaves the band only where the separation passes the tolerance by more than its rounding
    // (6.3e-14 there). 0.8 s here (Debug, 2026-11-30): CI's worst about 30 s.
    const ModelTolerance tol;
    const Frame tilt = Frame::fromAxis({0.3, -0.2, 0.1}, {0.2, 0.3, 0.9}, {1, 0, 0});
    const auto torus = std::make_shared<Torus>(tilt, 3.0, 1.0);
    const UvBox box{{0.0, kTwoPi}, {0.0, kTwoPi}};
    const std::shared_ptr<const NurbsSurface> nurbs = torus->toNurbs(0.0, kTwoPi, 0.0, kTwoPi);
    for (const double eps : {4.6e-8, 4.61e-8, 4.62e-8, 4.63e-8, 4.64e-8}) {
        for (const int i : {0, 3}) {
            const double a = 0.7 * i + 0.1;
            const Vec3 radial = tilt.x * std::cos(a) + tilt.y * std::sin(a);
            const Vec3 d = tilt.z.cross(radial) + tilt.z * eps;
            const LineCurve line(tilt.origin + radial * 3.0 + tilt.z * (1.0 + 0.9 * tol.linear),
                                 d * (1.0 / d.length()));
            char label[64];
            std::snprintf(label, sizeof label, "eps %g azimuth %d", eps, i);
            const std::string what = label;
            const CurveSurfaceIntersection closed = intersect(line, {-2.0, 2.0}, torus, box, tol);
            const CurveSurfaceIntersection onNurbs =
                intersect(line, {-2.0, 2.0}, nurbs, {nurbs->uRange(), nurbs->vRange()}, tol);
            ASSERT_TRUE(closed.problem.empty()) << what << ": " << closed.problem;
            EXPECT_TRUE(onNurbs.problem.empty()) << what << ": " << onNurbs.problem;
            ASSERT_EQ(closed.points.size(), 1u) << what;
            ASSERT_EQ(onNurbs.points.size(), 1u) << what;
            EXPECT_EQ(onNurbs.points[0].contact, Contact::Touching) << what;
            EXPECT_EQ(closed.points[0].contact, Contact::Touching) << what;
            EXPECT_LE((onNurbs.points[0].point - closed.points[0].point).length(), tol.linear)
                << what << ": t " << onNurbs.points[0].t << " against " << closed.points[0].t;
        }
    }
}

TEST(CurveSurfaceGeneral, ADipJustPastTheToleranceCrossesTwiceOnEveryPath) {
    // Lines through a tilted sphere whose deepest point is (1 + x) tolerances inside it, x from
    // 1e-8 to 6e-7: the separation passes the tolerance at the dip's bottom by 1e-15 to 6e-14,
    // within or about the rounding allowed a node at a run's edge (64 units in the last place of
    // the point's coordinates, about 5e-14 here). The curve leaves the band there, so it crosses
    // twice: the closed form's lone critical node at the bottom reads past the tolerance. The
    // general path, whose samples within the tolerance flank the bottom, must not take it into
    // the band and make one touching of the two (Ruling 24: a node past the tolerance by its
    // rounding is in the band only at a run's edge, never at a dip's bottom). Lines as far
    // outside meet it nowhere. 1.3 s here (Debug, 2026-11-30): CI's worst about 45 s.
    const ModelTolerance tol;
    const Frame tilt = Frame::fromAxis({0.3, -0.2, 0.1}, {0.2, 0.3, 0.9}, {1, 0, 0});
    const auto sphere = std::make_shared<Sphere>(tilt, 2.0);
    const UvBox box{{0.0, kTwoPi}, {-kPi / 2, kPi / 2}};
    const std::shared_ptr<const NurbsSurface> nurbs =
        sphere->toNurbs(0.0, kTwoPi, -kPi / 2, kPi / 2);
    std::mt19937 rng(20261208u);
    const hz::test::Uniform unit(-1.0, 1.0);
    Agreement tally;
    for (const double x : {1e-8, 1e-7, 3e-7, 6e-7}) {
        for (int i = 0; i < 6; ++i) {
            Vec3 normal{unit(rng), unit(rng), unit(rng)};
            Vec3 d = normal.cross(Vec3{unit(rng), unit(rng), unit(rng)});
            if (normal.length() < 0.2 || d.length() < 0.1) continue;
            normal = normal * (1.0 / normal.length());
            d = d * (1.0 / d.length());
            for (const double sign : {-1.0, 1.0}) {
                const double k = sign * (1.0 + x);
                const LineCurve line(tilt.origin + normal * (2.0 + k * tol.linear) - d * 0.37, d);
                char label[64];
                std::snprintf(label, sizeof label, "k = %s(1 + %g), line %d",
                              sign < 0.0 ? "-" : "+", x, i);
                const std::string what = label;
                expectAgreement(line, {-3.0, 3.0}, sphere, box, tol, what, tally);
                const CurveSurfaceIntersection closed =
                    intersect(line, {-3.0, 3.0}, sphere, box, tol);
                EXPECT_EQ(closed.points.size(), sign < 0.0 ? 2u : 0u) << what;
                const CurveSurfaceIntersection onNurbs =
                    intersect(line, {-3.0, 3.0}, nurbs, {nurbs->uRange(), nurbs->vRange()}, tol);
                EXPECT_TRUE(onNurbs.problem.empty()) << what << ", NURBS: " << onNurbs.problem;
                if (onNurbs.points.size() != closed.points.size()) {
                    ADD_FAILURE() << what << ", NURBS: " << onNurbs.points.size()
                                  << " points against " << closed.points.size();
                    continue;
                }
                for (std::size_t q = 0; q < closed.points.size(); ++q) {
                    EXPECT_EQ(onNurbs.points[q].contact, Contact::Crossing) << what << ", NURBS";
                    EXPECT_LE((onNurbs.points[q].point - closed.points[q].point).length(),
                              tol.linear)
                        << what << ", NURBS point " << q;
                }
            }
        }
    }
    EXPECT_GE(tally.points, 30);
}

// ---- A closed NURBS curve's seam (Ruling 27) ----------------------------------------------------

namespace {

/// A closed NURBS curve in the plane of @p f, its seam (its domain's ends, the one point) where its
/// tangent runs along f.x: a free-form convex loop, the cubic through control points that turn
/// left all round, its seam's neighbours on one line through it (tangent there from both sides).
std::shared_ptr<NurbsCurve> closedLoop(const Frame& f) {
    const std::vector<std::pair<double, double>> xy = {{0.0, 0.0},  {1.0, 0.0}, {2.0, 0.8},
                                                       {1.8, 2.2},  {0.0, 2.6}, {-1.8, 2.0},
                                                       {-1.0, 0.0}, {0.0, 0.0}};
    std::vector<Vec3> pts;
    for (const auto& p : xy) pts.push_back(f.origin + f.x * p.first + f.y * p.second);
    return std::make_shared<NurbsCurve>(
        pts, std::vector<double>{1, 1.2, 0.9, 1.1, 1, 0.8, 1.3, 1},
        std::vector<double>{0, 0, 0, 0, 0.2, 0.4, 0.6, 0.8, 1, 1, 1, 1}, 3);
}

}  // namespace

TEST(CurveSurfaceGeneral, AClosedNurbsCurveTouchingAtItsSeamIsOnePoint) {
    // A closed NURBS curve (a circle's toNurbs, and a free-form loop) meets a plane and a sphere
    // tangent to it within {0, +-1e-12, +-1e-9, +-1e-6, +-1e-3} of its seam, k tolerances off:
    // one touching, on both paths, where the typed circle's closed form has one too.
    const ModelTolerance tol;
    const Frame f = tilted();
    int touching = 0;
    for (const double eps : {0.0, 1e-12, -1e-12, 1e-9, -1e-9, 1e-6, -1e-6, 1e-3, -1e-3}) {
        for (const double k : {0.5, -0.5}) {
            for (int which = 0; which < 2; ++which) {
                // The curve, its seam's parameter, and the point and outward normal of contact.
                std::shared_ptr<const Curve3> curve;
                std::shared_ptr<const Curve3> typed;
                Interval range;
                Vec3 at;
                Vec3 out;
                if (which == 0) {
                    // A circle whose seam (its frame's x) is eps (in angle) from the contact.
                    Frame fc = f;
                    fc.x = f.x * std::cos(-eps) + f.y * std::sin(-eps);
                    fc.y = f.z.cross(fc.x);
                    const auto circle = std::make_shared<CircleCurve>(fc, 1.3);
                    typed = circle;
                    curve = circle->toNurbs(0.0, kTwoPi);
                    range = {0.0, kTwoPi};
                    at = f.origin + f.x * 1.3;
                    out = f.x;
                } else {
                    const auto loop = closedLoop(f);
                    curve = loop;
                    range = {0.0, 1.0};
                    const double t = eps >= 0.0 ? eps : 1.0 + eps;
                    const hz::geo::CurveDerivatives d = loop->derivatives(t);
                    at = d.point;
                    const Vec3 tangent = d.d1 * (1.0 / d.d1.length());
                    out = tangent.cross(f.z);  // the loop turns left: its outside is on the right
                }
                const Frame fp = Frame::fromAxis(at + out * (k * tol.linear), out, f.z);
                const auto plane = std::make_shared<Plane>(fp, 1.0);
                const UvBox planeBox{{-10.0, 10.0}, {-10.0, 10.0}};
                const Frame fs = Frame::fromAxis(at + out * (0.7 + k * tol.linear), f.z, f.x);
                const auto sphere = std::make_shared<Sphere>(fs, 0.7);
                const UvBox sphereBox{{0.0, kTwoPi}, {-kPi / 2, kPi / 2}};
                for (int s = 0; s < 2; ++s) {
                    const std::shared_ptr<const Surface> surface =
                        s == 0 ? std::shared_ptr<const Surface>(plane) : sphere;
                    const UvBox& box = s == 0 ? planeBox : sphereBox;
                    const std::string what = std::string(which == 0 ? "NURBS circle" : "loop") +
                                             (s == 0 ? " on a plane" : " on a sphere") + " eps " +
                                             std::to_string(eps) + " k " + std::to_string(k);
                    for (const Options& o : {Options{}, generalOnly()}) {
                        const CurveSurfaceIntersection r =
                            intersect(*curve, range, surface, box, tol, o);
                        ASSERT_TRUE(r.problem.empty()) << what << ": " << r.problem;
                        EXPECT_TRUE(r.overlaps.empty()) << what;
                        ASSERT_EQ(r.points.size(), 1u)
                            << what << (o.closedForms ? "" : " (general)");
                        EXPECT_EQ(r.points[0].contact, Contact::Touching) << what;
                        EXPECT_LE((r.points[0].point - at).length(), tol.linear) << what;
                        EXPECT_GE(r.points[0].t, range.min) << what;
                        EXPECT_LE(r.points[0].t, range.max) << what;
                        ++touching;
                    }
                    if (typed) {
                        const CurveSurfaceIntersection c =
                            intersect(*typed, range, surface, box, tol);
                        ASSERT_TRUE(c.problem.empty()) << what << " (typed): " << c.problem;
                        ASSERT_EQ(c.points.size(), 1u) << what << " (typed)";
                        EXPECT_EQ(c.points[0].contact, Contact::Touching) << what << " (typed)";
                        EXPECT_LE((c.points[0].point - at).length(), tol.linear) << what;
                    }
                }
            }
        }
    }
    EXPECT_EQ(touching, 9 * 2 * 2 * 2 * 2);
}

TEST(CurveSurfaceGeneral, AFlatTouchingIsTheSamePointHoweverTheCurveIsParametrised) {
    // Review round 2, Ruling 30 (pflat2): a touching too flat to place at its extremum is met at
    // the centre of its stretch in the band in space (bandCentre), the rule curve/curve has too,
    // never at the middle of the curve's parameters there. An ellipse against the cylinder whose
    // section is its osculating circle at its major vertex (contact of the fourth order), the
    // cylinder moved k tolerances, on both paths and the ellipse as a NURBS over a range
    // asymmetric about the vertex; a quartic NURBS y = x^4 + k tol against a plane through its
    // tangent, and the same curve reweighted (weights c^i: the same points, another parameter).
    // One Touching each, all at one point within the tolerance.
    const ModelTolerance tol;
    for (const double rot : {0.0, 0.7, 2.1}) {
        const Frame base = Frame::fromAxis({0.3, -0.2, 0.4}, Vec3{0.2, -0.3, 1.0},
                                           {std::cos(rot), std::sin(rot), 0.0});
        for (const double k : {0.0, 0.5, -0.5, 0.9}) {
            const EllipseCurve e(base, 2.0, 1.0);
            Frame fc = base;
            fc.origin = base.origin + base.x * (1.5 + k * tol.linear);
            const auto cylinder = std::make_shared<Cylinder>(fc, 0.5);
            const UvBox box{{-kPi, kPi}, {-5.0, 5.0}};
            const Interval re{-0.9, 0.4};
            const auto en = e.toNurbs(re.min, re.max);
            const std::string what =
                "ellipse rot " + std::to_string(rot) + " k " + std::to_string(k);
            const CurveSurfaceIntersection typed = intersect(e, re, cylinder, box, tol);
            ASSERT_TRUE(typed.problem.empty()) << what << ": " << typed.problem;
            ASSERT_EQ(typed.points.size(), 1u) << what;
            EXPECT_EQ(typed.points[0].contact, Contact::Touching) << what;
            int form = 0;
            for (const CurveSurfaceIntersection& r :
                 {intersect(e, re, cylinder, box, tol, generalOnly()),
                  intersect(*en, en->range(), cylinder, box, tol)}) {
                ++form;
                EXPECT_TRUE(r.problem.empty()) << what << " form " << form << ": " << r.problem;
                ASSERT_EQ(r.points.size(), 1u) << what << " form " << form;
                EXPECT_EQ(r.points[0].contact, Contact::Touching) << what << " form " << form;
                EXPECT_LE((r.points[0].point - typed.points[0].point).length(), tol.linear)
                    << what << " form " << form;
            }
        }
        Frame fp;
        fp.origin = base.origin;
        fp.x = base.x;
        fp.y = base.z;
        fp.z = base.x.cross(base.z);
        const auto plane = std::make_shared<Plane>(fp);
        const UvBox planeBox{{-10.0, 10.0}, {-10.0, 10.0}};
        for (const double k : {0.0, 0.5, -0.5}) {
            const double ys[5] = {1.0, -1.0, 1.0, -1.0, 1.0};
            const auto quartic = [&](double c) {
                std::vector<Vec3> cp;
                std::vector<double> w;
                for (int i = 0; i < 5; ++i) {
                    cp.push_back(base.origin + base.x * (-1.0 + 0.5 * i) +
                                 base.y * (ys[i] + k * tol.linear));
                    w.push_back(std::pow(c, static_cast<double>(i)));
                }
                return NurbsCurve(cp, w, {0, 0, 0, 0, 0, 1, 1, 1, 1, 1}, 4);
            };
            const NurbsCurve q = quartic(1.0);
            const std::string what =
                "quartic rot " + std::to_string(rot) + " k " + std::to_string(k);
            const CurveSurfaceIntersection first = intersect(q, {0.0, 1.0}, plane, planeBox, tol);
            ASSERT_TRUE(first.problem.empty()) << what << ": " << first.problem;
            ASSERT_EQ(first.points.size(), 1u) << what;
            EXPECT_EQ(first.points[0].contact, Contact::Touching) << what;
            for (const double cw : {2.0, 0.6}) {
                const NurbsCurve qw = quartic(cw);
                const CurveSurfaceIntersection r = intersect(qw, {0.0, 1.0}, plane, planeBox, tol);
                EXPECT_TRUE(r.problem.empty()) << what << " c " << cw << ": " << r.problem;
                ASSERT_EQ(r.points.size(), 1u) << what << " c " << cw;
                EXPECT_EQ(r.points[0].contact, Contact::Touching) << what << " c " << cw;
                EXPECT_LE((r.points[0].point - first.points[0].point).length(), tol.linear)
                    << what << " c " << cw;
            }
        }
    }
}

TEST(CurveSurface, ADipJustPastTheToleranceOfAConeOrATorusCrossesTwice) {
    // The closed form's nodes are the critical points of the surface's equation, not quite the
    // separation's own on a cone or a torus. Lines pushed 1e-6 to 1e-2 of a tolerance past the
    // tolerance into each, some so flat on it that the equation's critical point is out of the
    // range: each crosses twice, and says no problem.
    const ModelTolerance tol;
    const Frame frame = Frame::fromAxis({0.3, -0.2, 0.5}, {0.2, -0.3, 1.0}, {1.0, 0.4, 0.1});
    struct Case {
        std::shared_ptr<const Surface> surface;
        Interval v;
        double inside;  // the way in along du x dv
    };
    const Case cases[] = {{std::make_shared<Cone>(frame, 1.0, 0.4), {0.5, 1.5}, -1.0},
                          {std::make_shared<Cone>(frame, 1.0, 1.5), {0.5, 1.5}, -1.0},
                          {std::make_shared<Torus>(frame, 2.0, 0.5), {-1.2, 1.2}, -1.0}};
    std::mt19937 rng(20261222u);
    const hz::test::Uniform unit(0.0, 1.0);
    for (std::size_t k = 0; k < std::size(cases); ++k) {
        const Case& c = cases[k];
        const UvBox box{c.surface->uRange(), k < 2 ? Interval{0.001, 4.0} : c.surface->vRange()};
        for (int i = 0; i < 200; ++i) {
            const double u = kTwoPi * unit(rng);
            const double v = c.v.min + (c.v.max - c.v.min) * unit(rng);
            const hz::geo::SurfaceDerivatives d = c.surface->derivatives(u, v);
            const Vec3 n = d.du.cross(d.dv).normalized();
            const Vec3 x = d.du.normalized();
            const double turn = kTwoPi * unit(rng);
            const Vec3 along = x * std::cos(turn) + n.cross(x) * std::sin(turn);
            const double past = std::pow(10.0, -6.0 + 4.0 * unit(rng));
            // A line along a cone's own generator keeps its distance: it dips nowhere.
            const double level = std::abs(std::cos(turn));
            if (level < 0.01) continue;
            const LineCurve line(
                d.point + n * (c.inside * (1.0 + past) * tol.linear) - along * 0.05, along);
            const CurveSurfaceIntersection r = intersect(line, {0.0, 0.1}, c.surface, box, tol);
            const std::string what = "surface " + std::to_string(k) + ", line " + std::to_string(i);
            EXPECT_EQ(r.problem, "") << what;
            EXPECT_EQ(r.points.size(), 2u) << what;
            EXPECT_TRUE(r.overlaps.empty()) << what;
            for (const CurvePoint& p : r.points) {
                EXPECT_EQ(p.contact, Contact::Crossing) << what;
            }
        }
    }
}

// A circle through a cone's apex, in a plane through its axis, meets it there and again where the
// circle crosses a generator, and nowhere between. (At the apex the distance to the cone has a
// corner, its slope no zero, and the search for one ran on to the distance's next peak: a touching
// that far off the cone.)
TEST(CurveSurface, ACircleThroughAConesApexMeetsItThereOnce) {
    const ModelTolerance tol;
    const Vec3 apex{2.0, 3.0, 3.0};
    const Vec3 axis{0.0, 0.0, 1.0};
    const Vec3 across{1.0, 0.0, 0.0};
    for (const double slope : {0.5, 1.0, 2.0}) {
        const auto cone =
            std::make_shared<Cone>(Frame::fromAxis(apex, axis, across), 0.0, std::atan(slope));
        const UvBox box{{0.0, kTwoPi}, {0.0, 2.0}};
        for (const Vec3& centre : {axis, axis * -1.0, across, across * -1.0}) {
            for (const double radius : {1.0, 3.0}) {
                for (const double start : {0.0, 0.5 * kPi, kPi, 1.5 * kPi}) {
                    SCOPED_TRACE("slope " + std::to_string(slope) + ", centre toward " +
                                 std::to_string(centre.x) + " " + std::to_string(centre.z) +
                                 ", radius " + std::to_string(radius) + ", apex at " +
                                 std::to_string(start));
                    // The circle's x turned back from the apex by `start`.
                    const Vec3 toApex = centre * -1.0;
                    const Vec3 normal{0.0, 1.0, 0.0};
                    const Vec3 x =
                        toApex * std::cos(start) - normal.cross(toApex) * std::sin(start);
                    const CircleCurve circle(Frame::fromAxis(apex + centre * radius, normal, x),
                                             radius);
                    ASSERT_LT((circle.evaluate(start) - apex).length(), 1e-12);

                    // Where it meets the nappe above the apex again, by hand: along the generator
                    // (slope, 1) and its mirror, at 2 r (c . g) / (g . g) of it.
                    int expected = 1;
                    for (const double side : {1.0, -1.0}) {
                        const Vec3 generator = across * (side * slope) + axis;
                        const double v =
                            2.0 * radius * centre.dot(generator) / generator.dot(generator);
                        if (v > 1e-9 && v < 2.0) ++expected;
                    }
                    for (const bool closedForms : {true, false}) {
                        Options options;
                        options.closedForms = closedForms;
                        const CurveSurfaceIntersection got =
                            intersect(circle, {0.0, kTwoPi}, cone, box, tol, options);
                        EXPECT_EQ(got.problem, "");
                        EXPECT_EQ(static_cast<int>(got.points.size()), expected);
                        int atApex = 0;
                        for (const CurvePoint& p : got.points) {
                            EXPECT_LE(p.tolerance, tol.linear);
                            if ((p.point - apex).length() <= tol.linear) ++atApex;
                        }
                        EXPECT_EQ(atApex, 1);
                    }
                }
            }
        }
    }
}

// Lines and circles that pass a cone's apex by a few tolerances, the cone from a needle to one so
// flat that its two nappes are nearer one another than the tolerance for thousands of tolerances
// about the apex. A box on one nappe asks about that one: the curve goes through it as often as its
// side of it says, odd or even, and each place where the two meet is a point found or runs up to
// one within the tolerance. (The other nappe's crossing, a hair on, once was the same place, placed
// on that nappe and so in no box: the curve had passed through the cone and met nothing.)
TEST(CurveSurface, PastAConesApexOnlyTheNappeOfTheBoxCounts) {
    const ModelTolerance tol;
    std::mt19937 rng(20261224u);
    const hz::test::Uniform any(-1.0, 1.0);
    const hz::test::Uniform unit(0.0, 1.0);
    int through = 0;
    for (int i = 0; i < 2400; ++i) {
        // Half angles by how far they are from flat, or from a needle.
        const double narrow = std::pow(10.0, -5.0 * unit(rng));
        const double half = i % 3 == 0 ? narrow : 0.5 * kPi - narrow;
        const double t = std::tan(half);
        const Frame f = tilted();
        const double r = i % 2 == 0 ? 0.0 : 0.5;
        const auto cone = std::make_shared<Cone>(f, r, half);
        const double tip = -r / t;
        const Vec3 apex = f.origin + f.z * tip;
        // The nappe's far edge is about 2 from the apex.
        const double up = i % 4 < 2 ? 1.0 : -1.0;
        const double far = tip + up * 2.0 * std::cos(half);
        const UvBox box{{0.0, kTwoPi}, {std::min(tip, far), std::max(tip, far)}};

        const double beside = tol.linear * std::pow(10.0, -1.0 + 5.0 * unit(rng));
        const Vec3 at = apex + Vec3{any(rng), any(rng), any(rng)} * beside;
        const Vec3 along = Vec3{any(rng), any(rng), any(rng)}.normalized();
        std::shared_ptr<Curve3> curve = std::make_shared<LineCurve>(at - along * 0.5, along);
        if (i % 5 == 0) {
            const Vec3 bend = along.cross(Vec3{any(rng), any(rng), any(rng)}).normalized();
            curve = std::make_shared<CircleCurve>(
                Frame::fromAxis(at + bend, along.cross(bend),
                                bend * -std::cos(0.5) - along * std::sin(0.5)),
                1.0);
        }
        // Which side of the nappe a point is on: away from the axis, or within it.
        const auto side = [&](double at_t) {
            const Vec3 p = curve->evaluate(at_t) - apex;
            const double height = up * p.dot(f.z);
            return std::hypot(p.dot(f.x), p.dot(f.y)) * std::cos(half) - height * std::sin(half);
        };
        const auto off = [&](double at_t) {
            const Vec3 p = curve->evaluate(at_t) - apex;
            const double height = up * p.dot(f.z);
            const double radial = std::hypot(p.dot(f.x), p.dot(f.y));
            if (radial * std::sin(half) + height * std::cos(half) < 0.0) return p.length();
            return std::abs(side(at_t));
        };
        if (off(0.0) < 10 * tol.linear || off(1.0) < 10 * tol.linear) continue;
        // Where it meets the nappe: signs between places close together near the apex.
        std::vector<double> places{0.0, 1.0};
        for (int k = 0; k <= 400; ++k) {
            const double away = 0.5 * std::pow(10.0, -9.0 * k / 400.0);
            places.push_back(0.5 - away);
            places.push_back(0.5 + away);
        }
        std::sort(places.begin(), places.end());
        std::vector<double> meetings;
        for (std::size_t k = 0; k + 1 < places.size(); ++k) {
            double lo = places[k];
            double hi = places[k + 1];
            if ((side(lo) < 0.0) == (side(hi) < 0.0)) continue;
            for (int n = 0; n < 60; ++n) {
                const double mid = 0.5 * (lo + hi);
                ((side(mid) < 0.0) == (side(lo) < 0.0) ? lo : hi) = mid;
            }
            meetings.push_back(0.5 * (lo + hi));
        }
        // And where it comes nearest without passing through.
        const double nearest = *std::min_element(
            places.begin(), places.end(), [&](double l, double h) { return off(l) < off(h); });
        if (off(nearest) <= 0.9 * tol.linear) meetings.push_back(nearest);
        const bool passes = (side(0.0) < 0.0) != (side(1.0) < 0.0);
        if (passes) ++through;
        for (const bool closedForms : {true, false}) {
            SCOPED_TRACE("curve " + std::to_string(i) + ", narrow " + std::to_string(narrow) +
                         ", beside " + std::to_string(beside / tol.linear) + " tolerances" +
                         (closedForms ? "" : ", the general path"));
            Options options;
            options.closedForms = closedForms;
            const auto got = intersect(*curve, {0.0, 1.0}, cone, box, tol, options);
            EXPECT_EQ(got.problem, "");
            EXPECT_TRUE(got.overlaps.empty());
            int crossings = 0;
            for (const CurvePoint& p : got.points) {
                if (p.contact == Contact::Crossing) ++crossings;
                EXPECT_LE(off(p.t), 1.01 * tol.linear);
            }
            EXPECT_EQ(crossings % 2 != 0, passes) << crossings << " of " << meetings.size();
            for (const double m : meetings) {
                const bool found =
                    std::any_of(got.points.begin(), got.points.end(), [&](const CurvePoint& p) {
                        for (int k = 0; k <= 50; ++k) {
                            if (off(m + (p.t - m) * k / 50.0) > 1.01 * tol.linear) return false;
                        }
                        return true;
                    });
                EXPECT_TRUE(found) << "the meeting at " << m;
            }
        }
        if (::testing::Test::HasFailure() && i > 300) break;
    }
    EXPECT_GT(through, 500);
}

// A line or a circle that starts at a cone's apex but for its last digits, and leaves the cone at
// any angle: the separation comes to a corner there, and the end is where they meet.
TEST(CurveSurface, ACurveThatEndsAHairOffAConesApexMeetsItThere) {
    const ModelTolerance tol;
    std::mt19937 rng(3);
    const hz::test::Uniform any(-1.0, 1.0);
    for (const double half : {0.3, 0.25 * kPi, 1.1}) {
        const auto cone = std::make_shared<Cone>(tilted(), 0.5, half);
        const Frame& f = cone->frame();
        const double tip = -0.5 / std::tan(half);
        const Vec3 apex = f.origin + f.z * tip;
        const Vec3 generator = f.z * std::cos(half) + f.x * std::sin(half);
        const Vec3 normal = f.x * std::cos(half) - f.z * std::sin(half);
        for (const UvBox& box :
             {UvBox{{0.0, kTwoPi}, {tip, tip + 2.0}}, UvBox{{0.0, kTwoPi}, {tip - 2.0, tip}},
              UvBox{{0.0, kTwoPi}, {tip - 2.0, tip + 2.0}}}) {
            for (const double off : {0.1, -0.1, 0.5, -0.5, 1.0, -1.0}) {
                for (const double hair : {1e-16, 1e-13, 1e-12, 1e-11, 1e-10}) {
                    for (const double radius : {0.0, 0.5, 3.0}) {
                        for (const double way : {1.0, -1.0}) {
                            const Vec3 from = apex + Vec3{any(rng), any(rng), any(rng)} * hair;
                            const Vec3 along =
                                (generator * std::cos(off) + normal * std::sin(off)) * way;
                            const Vec3 bend = normal * std::cos(off) - generator * std::sin(off);
                            std::shared_ptr<Curve3> curve =
                                std::make_shared<LineCurve>(from, along);
                            if (radius > 0.0) {
                                curve = std::make_shared<CircleCurve>(
                                    Frame::fromAxis(from + bend * radius, along.cross(bend),
                                                    bend * -1.0),
                                    radius);
                            }
                            SCOPED_TRACE("half " + std::to_string(half) + ", from v " +
                                         std::to_string(box.v.min - tip) + ", off by " +
                                         std::to_string(off) + ", hair " +
                                         std::to_string(1e12 * hair) + "e-12, radius " +
                                         std::to_string(radius) + ", way " + std::to_string(way));
                            const auto got = intersect(*curve, {0.0, 1.0}, cone, box, tol);
                            EXPECT_EQ(got.problem, "");
                            double nearest = std::numeric_limits<double>::infinity();
                            for (const CurvePoint& p : got.points) {
                                nearest = std::min(nearest, (p.point - apex).length());
                            }
                            EXPECT_LE(nearest, 1.5 * tol.linear);
                        }
                    }
                }
            }
        }
    }
}
