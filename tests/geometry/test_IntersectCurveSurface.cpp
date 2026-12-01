// A line, circle or ellipse against each typed surface, in closed form (exact kernel, stage 4).

#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <limits>
#include <memory>
#include <numbers>
#include <random>
#include <string>
#include <vector>

#include "../PortableRandom.h"
#include "horizon/geometry/Frame.h"
#include "horizon/geometry/curves/AnalyticCurves.h"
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
using hz::geo::NurbsSurface;
using hz::geo::Plane;
using hz::geo::signedDistance;
using hz::geo::Sphere;
using hz::geo::Surface;
using hz::geo::Torus;
using hz::geo::intersect::Contact;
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
        Options off;
        off.closedForms = false;
        const auto r = intersect(line, {-5.0, 5.0}, sphere, box, tol, off);
        EXPECT_EQ(r.problem, "no closed form for line and sphere");
        EXPECT_TRUE(r.points.empty());
    }
    {
        const auto nurbs = std::make_shared<NurbsSurface>(NurbsSurface::makeSphere({0, 0, 0}, 2.0));
        const auto r = intersect(line, {-5.0, 5.0}, nurbs, box, tol);
        EXPECT_EQ(r.problem, "no closed form for line and NURBS surface");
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
    // A spindle torus is refused.
    const auto spindle = std::make_shared<Torus>(world, 1.0, 2.0);
    EXPECT_FALSE(
        intersect(line, {-5.0, 5.0}, spindle, {{0.0, kTwoPi}, {0.0, kTwoPi}}, tol).problem.empty());
    // A curve that is not finite.
    const LineCurve bad({nan, 0, 0}, {1, 0, 0});
    EXPECT_FALSE(intersect(bad, {-5.0, 5.0}, sphere, box, tol).problem.empty());
    // A circle's range past its period.
    const CircleCurve circle(world, 2.0);
    EXPECT_FALSE(intersect(circle, {0.0, 20.0}, sphere, box, tol).problem.empty());
}
