// A plane against each typed surface in closed form (exact kernel, stage 4), cut to both boxes.

#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <limits>
#include <memory>
#include <numbers>
#include <random>
#include <string>
#include <vector>

#include "IntersectOracle.h"
#include "horizon/geometry/Frame.h"
#include "horizon/geometry/curves/AnalyticCurves.h"
#include "horizon/geometry/curves/NurbsCurve.h"
#include "horizon/geometry/intersect/Intersect.h"
#include "horizon/geometry/surfaces/AnalyticSurfaces.h"
#include "horizon/math/ModelTolerance.h"
#include "horizon/math/Vec3.h"

namespace {

using hz::geo::CircleCurve;
using hz::geo::Cone;
using hz::geo::CurveKind;
using hz::geo::Cylinder;
using hz::geo::EllipseCurve;
using hz::geo::Frame;
using hz::geo::NurbsCurve;
using hz::geo::Plane;
using hz::geo::Sphere;
using hz::geo::Surface;
using hz::geo::Torus;
using hz::geo::intersect::Branch;
using hz::geo::intersect::Contact;
using hz::geo::intersect::intersect;
using hz::geo::intersect::SurfaceIntersection;
using hz::geo::intersect::UvBox;
using hz::math::ModelTolerance;
using hz::math::Vec2;
using hz::math::Vec3;
using hz::test::expectSound;

constexpr double kPi = std::numbers::pi;
constexpr double kTwoPi = 2.0 * std::numbers::pi;

/// The surfaces' scales: a plane's, and a cylinder's or cone's along its axis.
struct Scales {
    double plane, axial;
};
constexpr Scales kScales[] = {{1.0, 1.0}, {2.5, 0.4}};

Frame base() {
    return Frame::fromAxis({1.0, -2.0, 3.0}, {1.0, 2.0, 2.0}, {0.0, 0.0, 1.0});
}

Vec3 local(const Frame& f, double x, double y, double z) {
    return f.origin + f.x * x + f.y * y + f.z * z;
}
Vec3 localDir(const Frame& f, double x, double y, double z) {
    return f.x * x + f.y * y + f.z * z;
}

/// A plane through the local point @p at whose normal is the local direction @p n, with a box of
/// @p half around it in its own units.
struct Cutter {
    std::shared_ptr<const Plane> plane;
    UvBox box;
};
Cutter cutter(const Frame& f, const Vec3& at, const Vec3& n, double half, double scale,
              const Vec3& hint = {0.3, 0.2, 0.9}) {
    const Frame p = Frame::fromAxis(local(f, at.x, at.y, at.z), localDir(f, n.x, n.y, n.z),
                                    localDir(f, hint.x, hint.y, hint.z));
    const double h = half / scale;
    return {std::make_shared<Plane>(p, scale), {{-h, h}, {-h, h}}};
}

const Branch& only(const SurfaceIntersection& r) {
    return r.branches.front();
}

}  // namespace

TEST(IntersectPlane, WithAPlane) {
    const ModelTolerance tol;
    const Frame f = base();
    for (const Scales& s : kScales) {
        const auto a = std::make_shared<Plane>(f, s.plane);
        const UvBox box{{-4.0, 4.0}, {-4.0, 4.0}};
        // Crossing at 30 degrees: a line.
        const Cutter c =
            cutter(f, {0.5, 0.0, 0.0}, {std::sin(kPi / 6), 0.0, std::cos(kPi / 6)}, 6.0, s.plane);
        const SurfaceIntersection r = intersect(a, box, c.plane, c.box, tol);
        ASSERT_EQ(r.branches.size(), 1u);
        EXPECT_EQ(only(r).curve->kind(), CurveKind::Line);
        EXPECT_FALSE(only(r).closed);
        expectSound(r, *a, box, *c.plane, c.box, tol.linear);

        // Parallel: nothing.
        const Cutter off = cutter(f, {0.0, 0.0, 0.1}, {0.0, 0.0, 1.0}, 6.0, s.plane);
        const SurfaceIntersection none = intersect(a, box, off.plane, off.box, tol);
        EXPECT_TRUE(none.problem.empty()) << none.problem;
        EXPECT_TRUE(none.branches.empty() && none.points.empty() && none.overlaps.empty());

        // Coincident: an overlap, of the boxes' shared region, in either sense.
        for (const double side : {1.0, -1.0}) {
            Frame g = f;
            g.origin = f.origin + f.x * (3.0 * s.plane);
            g.y = f.y * side;
            g.z = f.z * side;
            const auto b = std::make_shared<Plane>(g, s.plane);
            const SurfaceIntersection same = intersect(a, box, b, box, tol);
            EXPECT_TRUE(same.problem.empty()) << same.problem;
            EXPECT_TRUE(same.branches.empty() && same.points.empty());
            ASSERT_EQ(same.overlaps.size(), 1u);
            EXPECT_EQ(same.overlaps[0].sameSense, side > 0.0);
            EXPECT_NEAR(same.overlaps[0].onA.u.min, -1.0, 1e-9);
            EXPECT_NEAR(same.overlaps[0].onA.u.max, 4.0, 1e-12);
            EXPECT_NEAR(same.overlaps[0].onB.u.min, -4.0, 1e-12);
            EXPECT_NEAR(same.overlaps[0].onB.u.max, 1.0, 1e-9);
            EXPECT_NEAR(same.overlaps[0].onA.v.min, -4.0, 1e-12);
            EXPECT_NEAR(same.overlaps[0].onA.v.max, 4.0, 1e-12);
        }

        // Coincident and turned: the bounds are the shared polygon's.
        Frame turned = f;
        turned.x = f.x * std::cos(0.7) + f.y * std::sin(0.7);
        turned.y = f.y * std::cos(0.7) - f.x * std::sin(0.7);
        const auto b = std::make_shared<Plane>(turned, s.plane);
        const UvBox small{{-0.5, 0.5}, {-0.5, 0.5}};
        const SurfaceIntersection poly = intersect(a, box, b, small, tol);
        ASSERT_EQ(poly.overlaps.size(), 1u);
        const double reach = 0.5 * (std::cos(0.7) + std::sin(0.7));
        EXPECT_NEAR(poly.overlaps[0].onA.u.max, reach, 1e-9);
        EXPECT_NEAR(poly.overlaps[0].onA.v.min, -reach, 1e-9);
    }
}

TEST(IntersectPlane, WithACylinder) {
    const ModelTolerance tol;
    const Frame f = base();
    constexpr double r = 1.5;
    for (const Scales& s : kScales) {
        const auto cyl = std::make_shared<Cylinder>(f, r, s.axial);
        const UvBox box{{0.0, kTwoPi}, {-10.0 / s.axial, 10.0 / s.axial}};
        const auto run = [&](const Cutter& c) {
            SurfaceIntersection out = intersect(cyl, box, c.plane, c.box, tol);
            expectSound(out, *cyl, box, *c.plane, c.box, tol.linear);
            // The operands' order changes nothing but the direction.
            const SurfaceIntersection swapped = intersect(c.plane, c.box, cyl, box, tol);
            EXPECT_EQ(out.branches.size(), swapped.branches.size());
            expectSound(swapped, *c.plane, c.box, *cyl, box, tol.linear);
            return out;
        };
        // Square to the axis: a circle.
        const SurfaceIntersection circle = run(cutter(f, {0, 0, 2}, {0, 0, 1}, 8.0, s.plane));
        ASSERT_EQ(circle.branches.size(), 1u);
        ASSERT_EQ(only(circle).curve->kind(), CurveKind::Circle);
        EXPECT_TRUE(only(circle).closed);
        EXPECT_NEAR(static_cast<const CircleCurve&>(*only(circle).curve).radius(), r, 1e-14);

        // At 40 degrees to it: an ellipse.
        const double angle = 40.0 * kPi / 180.0;
        const SurfaceIntersection ellipse =
            run(cutter(f, {0, 0, 1}, {std::cos(angle), 0, std::sin(angle)}, 8.0, s.plane));
        ASSERT_EQ(ellipse.branches.size(), 1u);
        ASSERT_EQ(only(ellipse).curve->kind(), CurveKind::Ellipse);
        EXPECT_TRUE(only(ellipse).closed);
        const auto& e = static_cast<const EllipseCurve&>(*only(ellipse).curve);
        EXPECT_NEAR(e.majorRadius(), r / std::sin(angle), 1e-12);
        EXPECT_NEAR(e.minorRadius(), r, 1e-12);

        // Parallel to it at half the radius: two generators.
        const SurfaceIntersection two = run(cutter(f, {0.5 * r, 0, 0}, {1, 0, 0}, 14.0, s.plane));
        ASSERT_EQ(two.branches.size(), 2u);
        for (const Branch& b : two.branches) {
            EXPECT_EQ(b.curve->kind(), CurveKind::Line);
            EXPECT_EQ(b.contact, Contact::Crossing);
        }

        // At the radius, within the tolerance: one generator, touching.
        for (const double k : {0.0, 0.5, -0.5, 1.0, -1.0}) {
            const SurfaceIntersection touch =
                run(cutter(f, {r + k * tol.linear, 0, 0}, {1, 0, 0}, 14.0, s.plane));
            ASSERT_EQ(touch.branches.size(), 1u) << k;
            EXPECT_EQ(only(touch).contact, Contact::Touching) << k;
            EXPECT_EQ(only(touch).curve->kind(), CurveKind::Line) << k;
        }
        const SurfaceIntersection none =
            run(cutter(f, {r + 100.0 * tol.linear, 0, 0}, {1, 0, 0}, 14.0, s.plane));
        EXPECT_TRUE(none.branches.empty() && none.points.empty());
        const SurfaceIntersection near =
            run(cutter(f, {r - 100.0 * tol.linear, 0, 0}, {1, 0, 0}, 14.0, s.plane));
        EXPECT_EQ(near.branches.size(), 2u);
    }
}

TEST(IntersectPlane, WithACylinderNearlyParallelToIt) {
    // A plane leaning from the axis by less and less: an ellipse too long to be built about its
    // centre, then two generators. Each is in the box from end to end, and exact.
    const ModelTolerance tol;
    const Frame f = base();
    constexpr double r = 1.5;
    const auto cyl = std::make_shared<Cylinder>(f, r);
    const UvBox box{{0.0, kTwoPi}, {-3.0, 3.0}};
    for (const double lean : {1e-2, 1e-3, 1e-4, 1e-5, 1e-6, 1e-7, 1e-8, 3e-9, 1e-9, 1e-10, 0.0}) {
        for (const double d : {0.0, 0.7, 1.45}) {
            const Cutter c = cutter(f, {d, 0, 0}, {std::cos(lean), 0, std::sin(lean)}, 9.0, 1.0);
            const SurfaceIntersection out = intersect(cyl, box, c.plane, c.box, tol);
            EXPECT_EQ(out.branches.size(), 2u) << lean << " at " << d;
            expectSound(out, *cyl, box, *c.plane, c.box, tol.linear);
            for (const Branch& b : out.branches) {
                EXPECT_NEAR(hz::test::lengthOf(b), 6.0, 0.02) << lean << " at " << d;
            }
        }
    }
}

namespace {

/// A cone of half-angle @p a with its apex at the local origin, over both nappes to the height
/// @p h, about the frame's axis.
struct Nappes {
    std::shared_ptr<const Cone> cone;
    UvBox box;
};
Nappes nappes(const Frame& f, double a, double h, double axial, bool both = true) {
    // The radius is 1 at v = 0, so the apex is 1 / tan(a) below the cone's own origin.
    Frame g = f;
    const double down = 1.0 / std::tan(a);
    g.origin = f.origin + f.z * down;
    const double apex = -down / axial;
    return {std::make_shared<Cone>(g, 1.0, a, axial),
            {{0.0, kTwoPi}, {both ? apex - h / axial : apex, apex + h / axial}}};
}

}  // namespace

TEST(IntersectPlane, WithACone) {
    const ModelTolerance tol;
    const Frame f = base();
    constexpr double a = 0.5;
    constexpr double h = 6.0;
    const double t = std::tan(a);
    for (const Scales& s : kScales) {
        const Nappes n = nappes(f, a, h, s.axial);
        const auto run = [&](const Cutter& c) {
            SurfaceIntersection out = intersect(n.cone, n.box, c.plane, c.box, tol);
            expectSound(out, *n.cone, n.box, *c.plane, c.box, tol.linear);
            return out;
        };
        // A plane at height z0 on the axis, its normal leaning by @p lean from the axis: the
        // conic's vertices on the two generators in the plane of the lean.
        const auto vertices = [&](double z0, double lean) {
            // -x sin(lean) + (z - z0) cos(lean) = 0 with x = -+z t: the lean is away from the
            // cone's seam, so an open conic is one branch.
            const double z1 = z0 * std::cos(lean) / (std::cos(lean) + t * std::sin(lean));
            const double z2 = z0 * std::cos(lean) / (std::cos(lean) - t * std::sin(lean));
            return std::pair<Vec3, Vec3>{local(f, -z1 * t, 0, z1), local(f, z2 * t, 0, z2)};
        };
        const auto plane = [&](double z0, double lean, double half = 14.0) {
            return cutter(f, {0, 0, z0}, {-std::sin(lean), 0, std::cos(lean)}, half, s.plane);
        };

        const SurfaceIntersection circle = run(plane(2.0, 0.0));
        ASSERT_EQ(circle.branches.size(), 1u);
        ASSERT_EQ(only(circle).curve->kind(), CurveKind::Circle);
        EXPECT_NEAR(static_cast<const CircleCurve&>(*only(circle).curve).radius(), 2.0 * t, 1e-13);

        const SurfaceIntersection ellipse = run(plane(2.0, 0.4));
        ASSERT_EQ(ellipse.branches.size(), 1u);
        ASSERT_EQ(only(ellipse).curve->kind(), CurveKind::Ellipse);
        EXPECT_TRUE(only(ellipse).closed);
        {
            const auto& e = static_cast<const EllipseCurve&>(*only(ellipse).curve);
            const std::pair<Vec3, Vec3> v = vertices(2.0, 0.4);
            const double major = 0.5 * (v.first - v.second).length();
            // The eccentricity is sin(lean) over cos(half-angle).
            const double ecc = std::sin(0.4) / std::cos(a);
            EXPECT_NEAR(e.majorRadius(), major, 1e-12);
            EXPECT_NEAR(e.minorRadius(), major * std::sqrt(1.0 - ecc * ecc), 1e-12);
            EXPECT_LE((e.frame().origin - (v.first + v.second) * 0.5).length(), 1e-12);
        }

        // Parallel to a generator: a parabola, its focal length half its vertex's radius of
        // curvature.
        const double toGenerator = kPi / 2 - a;
        const SurfaceIntersection parabola = run(plane(1.0, toGenerator));
        ASSERT_EQ(parabola.branches.size(), 1u);
        ASSERT_EQ(only(parabola).curve->kind(), CurveKind::Nurbs);
        EXPECT_FALSE(only(parabola).closed);
        {
            const auto& c = static_cast<const NurbsCurve&>(*only(parabola).curve);
            EXPECT_EQ(c.degree(), 2);
            const Vec3 vertex = vertices(1.0, toGenerator).first;
            EXPECT_LE(hz::test::distanceTo(only(parabola), vertex), 1e-12);
            // y^2 = 4 F x about the vertex: the same F at every point.
            const Vec3 inward = localDir(f, std::cos(toGenerator), 0.0, std::sin(toGenerator));
            double focal = 0.0;
            for (int i = 1; i < 20; ++i) {
                const Vec3 q = c.evaluate(c.tMin() + (c.tMax() - c.tMin()) * i / 20.0) - vertex;
                const double x = std::abs(q.dot(inward));
                const double y = q.dot(f.y);
                if (x < 1e-3) continue;
                const double k = y * y / (4.0 * x);
                if (focal == 0.0) focal = k;
                EXPECT_NEAR(k, focal, 1e-10);
            }
            EXPECT_GT(focal, 0.0);
        }

        // Steeper: a hyperbola, a branch on each nappe.
        // (between them they go all round the axis, so one of them is cut at the cone's seam).
        const SurfaceIntersection hyperbola = run(plane(1.0, 1.4));
        ASSERT_EQ(hyperbola.branches.size(), 3u);
        for (const Vec3& v : {vertices(1.0, 1.4).first, vertices(1.0, 1.4).second}) {
            double nearest = 1.0;
            for (const Branch& b : hyperbola.branches) {
                EXPECT_EQ(b.curve->kind(), CurveKind::Nurbs);
                nearest = std::min(nearest, hz::test::distanceTo(b, v));
            }
            EXPECT_LE(nearest, 1e-12);
        }

        // Through the apex: its point; one generator, touching; two generators, crossing there.
        const SurfaceIntersection apex = run(plane(0.0, 0.3));
        ASSERT_EQ(apex.points.size(), 1u);
        EXPECT_TRUE(apex.branches.empty());
        EXPECT_EQ(apex.points[0].contact, Contact::Touching);
        EXPECT_LE((apex.points[0].point - f.origin).length(), 1e-12);

        const SurfaceIntersection touching = run(plane(0.0, toGenerator));
        ASSERT_EQ(touching.branches.size(), 1u);
        EXPECT_EQ(only(touching).contact, Contact::Touching);
        EXPECT_EQ(only(touching).curve->kind(), CurveKind::Line);
        EXPECT_NEAR(hz::test::lengthOf(only(touching)), 2.0 * h / std::cos(a), 1e-9);

        const SurfaceIntersection crossing = run(plane(0.0, 1.3));
        ASSERT_EQ(crossing.points.size(), 1u);
        EXPECT_EQ(crossing.points[0].contact, Contact::Crossing);
        ASSERT_EQ(crossing.branches.size(), 4u);
        for (const Branch& b : crossing.branches) {
            EXPECT_EQ(b.curve->kind(), CurveKind::Line);
            EXPECT_EQ((b.startPoint == 0) + (b.endPoint == 0), 1);
        }
    }
}

TEST(IntersectPlane, BesideAConesApex) {
    // Review Focus 1: planes off the apex by a part in a billion of the part and up. No branch is
    // lost, nothing is NaN, and the results come to those through the apex.
    const ModelTolerance tol;
    const Frame f = base();
    constexpr double a = 0.5;
    constexpr double h = 5.0;
    const Nappes n = nappes(f, a, h, 1.0);
    for (const double lean : {0.3, kPi / 2 - a - 1e-3, kPi / 2 - a + 1e-3, 1.3, kPi / 2}) {
        const bool elliptic = lean < kPi / 2 - a;
        for (const double k : {0.0, 1e-9, 1e-8, 5e-8, 2e-7, 5e-7, 1e-6, 1e-5, 1e-3}) {
            for (const double side : {1.0, -1.0}) {
                const double off = side * k * h;
                const Cutter c = cutter(f, Vec3{std::sin(lean), 0, std::cos(lean)} * off,
                                        {std::sin(lean), 0, std::cos(lean)}, 12.0, 1.0);
                const SurfaceIntersection out = intersect(n.cone, n.box, c.plane, c.box, tol);
                SCOPED_TRACE("lean " + std::to_string(lean) + " off " + std::to_string(off / 1e-7) +
                             " tolerances");
                expectSound(out, *n.cone, n.box, *c.plane, c.box, tol.linear);
                double length = 0.0;
                for (const Branch& b : out.branches) length += hz::test::lengthOf(b);
                if (elliptic) {
                    // The apex, or a small ellipse beside it.
                    EXPECT_EQ(out.branches.size() + out.points.size(), 1u);
                    EXPECT_LE(length, 100.0 * std::abs(off) / (kPi / 2 - a - lean));
                } else {
                    // Four generators from the apex, or the two branches beside them (one of them
                    // cut where it passes the cone's seam).
                    if (out.points.empty()) {
                        EXPECT_GE(out.branches.size(), 2u);
                        EXPECT_LE(out.branches.size(), 4u);
                    } else {
                        EXPECT_EQ(out.branches.size(), 4u);
                    }
                    // Each arm reaches the box's end, as a generator does: its length is within
                    // the offset's order of the generators' (over the angle between them).
                    const double arms = 4.0 * h / std::cos(a);
                    EXPECT_NEAR(length, arms,
                                10.0 * std::abs(off) / std::min(1.0, lean - (kPi / 2 - a)) + 1e-6);
                }
            }
        }
    }
}

TEST(IntersectPlane, WithASphere) {
    const ModelTolerance tol;
    const Frame f = base();
    constexpr double r = 3.0;
    const auto sphere = std::make_shared<Sphere>(f, r);
    const UvBox box{{0.0, kTwoPi}, {-kPi / 2, kPi / 2}};
    const Vec3 n{0.6, 0.48, 0.64};
    for (const Scales& s : kScales) {
        const auto at = [&](double d) { return cutter(f, n * d, n, 5.0, s.plane); };
        for (const double d : {0.0, 1.0, -2.5, 2.999}) {
            const Cutter c = at(d);
            const SurfaceIntersection out = intersect(sphere, box, c.plane, c.box, tol);
            expectSound(out, *sphere, box, *c.plane, c.box, tol.linear);
            ASSERT_GE(out.branches.size(), 1u) << d;
            for (const Branch& b : out.branches) {
                ASSERT_EQ(b.curve->kind(), CurveKind::Circle);
                EXPECT_NEAR(static_cast<const CircleCurve&>(*b.curve).radius(),
                            std::sqrt(r * r - d * d), 1e-12);
            }
        }
        for (const double k : {0.0, 0.5, -0.5}) {
            for (const double side : {1.0, -1.0}) {
                const Cutter c = at(side * (r + k * tol.linear));
                const SurfaceIntersection out = intersect(sphere, box, c.plane, c.box, tol);
                expectSound(out, *sphere, box, *c.plane, c.box, tol.linear);
                EXPECT_TRUE(out.branches.empty());
                ASSERT_EQ(out.points.size(), 1u) << k;
                EXPECT_EQ(out.points[0].contact, Contact::Touching);
            }
        }
        const Cutter c = at(r + 100.0 * tol.linear);
        const SurfaceIntersection out = intersect(sphere, box, c.plane, c.box, tol);
        EXPECT_TRUE(out.branches.empty() && out.points.empty() && out.problem.empty());
    }
}

TEST(IntersectPlane, ThroughASpheresPoles) {
    // A circle through a pole is cut there: u jumps by half a turn, and v stays in its range.
    const ModelTolerance tol;
    const Frame f = base();
    constexpr double r = 3.0;
    const auto sphere = std::make_shared<Sphere>(f, r);
    const UvBox box{{0.0, kTwoPi}, {-kPi / 2, kPi / 2}};
    // Through the axis: a great circle, a half on either side.
    const Cutter through = cutter(f, {0, 0, 0}, {std::sin(0.8), -std::cos(0.8), 0}, 5.0, 1.0);
    const SurfaceIntersection two = intersect(sphere, box, through.plane, through.box, tol);
    EXPECT_EQ(two.branches.size(), 2u);
    expectSound(two, *sphere, box, *through.plane, through.box, tol.linear);
    // Through one pole, leaning: one branch from the pole round to it, and past the seam.
    const Vec3 n{std::cos(0.9), 0.0, std::sin(0.9)};
    const Cutter one = cutter(f, {0, 0, r}, n, 7.0, 1.0);
    const SurfaceIntersection round = intersect(sphere, box, one.plane, one.box, tol);
    expectSound(round, *sphere, box, *one.plane, one.box, tol.linear);
    // Just beside it, within and past the tolerance.
    for (const double k : {0.3, 2.0, 100.0, 1e4}) {
        const Cutter c = cutter(f, {0, 0, r - k * tol.linear}, n, 7.0, 1.0);
        const SurfaceIntersection beside = intersect(sphere, box, c.plane, c.box, tol);
        SCOPED_TRACE(k);
        expectSound(beside, *sphere, box, *c.plane, c.box, tol.linear);
    }
}

TEST(IntersectPlane, WithATorus) {
    const ModelTolerance tol;
    const Frame f = base();
    constexpr double major = 5.0;
    constexpr double minor = 1.0;
    const auto torus = std::make_shared<Torus>(f, major, minor);
    const UvBox box{{0.0, kTwoPi}, {0.0, kTwoPi}};
    for (const Scales& s : kScales) {
        const auto run = [&](const Cutter& c) {
            SurfaceIntersection out = intersect(torus, box, c.plane, c.box, tol);
            expectSound(out, *torus, box, *c.plane, c.box, tol.linear);
            return out;
        };
        for (const double z : {0.0, 0.5}) {
            const SurfaceIntersection out = run(cutter(f, {0, 0, z}, {0, 0, 1}, 8.0, s.plane));
            ASSERT_EQ(out.branches.size(), 2u);
            const double w = std::sqrt(1.0 - z * z);
            std::vector<double> radii;
            for (const Branch& b : out.branches) {
                ASSERT_EQ(b.curve->kind(), CurveKind::Circle);
                EXPECT_TRUE(b.closed);
                radii.push_back(static_cast<const CircleCurve&>(*b.curve).radius());
            }
            std::sort(radii.begin(), radii.end());
            EXPECT_NEAR(radii[0], major - w, 1e-12);
            EXPECT_NEAR(radii[1], major + w, 1e-12);
        }
        for (const double z : {minor, -minor, minor + 0.5 * tol.linear, minor - 0.5 * tol.linear}) {
            const SurfaceIntersection out = run(cutter(f, {0, 0, z}, {0, 0, 1}, 8.0, s.plane));
            ASSERT_EQ(out.branches.size(), 1u) << z;
            EXPECT_EQ(only(out).contact, Contact::Touching);
            EXPECT_TRUE(only(out).closed);
        }
        const SurfaceIntersection none =
            run(cutter(f, {0, 0, minor + 100.0 * tol.linear}, {0, 0, 1}, 8.0, s.plane));
        EXPECT_TRUE(none.branches.empty());
        // Through the axis: the tube's circle on either side, each closed within the box.
        const SurfaceIntersection two =
            run(cutter(f, {0, 0, 0.7}, {std::sin(1.1), -std::cos(1.1), 0}, 8.0, s.plane));
        ASSERT_EQ(two.branches.size(), 2u);
        for (const Branch& b : two.branches) {
            ASSERT_EQ(b.curve->kind(), CurveKind::Circle);
            EXPECT_NEAR(static_cast<const CircleCurve&>(*b.curve).radius(), minor, 1e-14);
            EXPECT_TRUE(b.closed);
        }
    }
}

TEST(IntersectPlane, DirectionFollowsTheNormals) {
    const ModelTolerance tol;
    const Frame f = base();
    Frame mirrored = f;
    mirrored.y = f.y * -1.0;
    const UvBox round{{0.0, kTwoPi}, {-4.0, 4.0}};
    const std::vector<std::pair<std::shared_ptr<const Surface>, UvBox>> surfaces = {
        {std::make_shared<Plane>(f, 2.0), {{-4, 4}, {-4, 4}}},
        {std::make_shared<Cylinder>(f, 1.5), round},
        {std::make_shared<Cylinder>(mirrored, 1.5, -0.7), round},
        {std::make_shared<Cone>(f, 1.0, 0.4), round},
        {std::make_shared<Sphere>(f, 2.0), {{0.0, kTwoPi}, {-kPi / 2, kPi / 2}}}};
    int checked = 0;
    for (const auto& [s, box] : surfaces) {
        for (const Vec3& n : {Vec3{0.3, 0.1, 0.9}, Vec3{0.9, 0.3, 0.2}, Vec3{-0.4, 0.5, -0.8}}) {
            const Cutter c = cutter(f, {0.2, 0.1, 0.3}, n, 12.0, 1.5);
            for (const bool swap : {false, true}) {
                const SurfaceIntersection out = swap ? intersect(c.plane, c.box, s, box, tol)
                                                     : intersect(s, box, c.plane, c.box, tol);
                const Surface& a = swap ? static_cast<const Surface&>(*c.plane) : *s;
                const Surface& b = swap ? *s : static_cast<const Surface&>(*c.plane);
                for (const Branch& br : out.branches) {
                    const auto d = br.curve->derivatives(0.5 * (br.t0 + br.t1));
                    const Vec2 ua = a.invert(d.point);
                    const Vec2 ub = b.invert(d.point);
                    const Vec3 along = a.normal(ua.x, ua.y).cross(b.normal(ub.x, ub.y));
                    EXPECT_GT(d.d1.dot(along), 0.0);
                    ++checked;
                }
            }
        }
    }
    EXPECT_GE(checked, 30);
}

TEST(IntersectPlane, APeriodicWindowPastTheSeam) {
    // Review Focus 3: an ellipse on a cylinder's face over u in [5, 8]: one branch, its u in that
    // window and continuous where it passes 2 pi.
    const ModelTolerance tol;
    const Frame f = base();
    const auto cyl = std::make_shared<Cylinder>(f, 1.5, 0.4);
    const UvBox box{{5.0, 8.0}, {-20.0, 20.0}};
    const Cutter c = cutter(f, {0, 0, 1}, {std::cos(0.9), 0.1, std::sin(0.9)}, 8.0, 2.5);
    const SurfaceIntersection out = intersect(cyl, box, c.plane, c.box, tol);
    expectSound(out, *cyl, box, *c.plane, c.box, tol.linear);
    ASSERT_EQ(out.branches.size(), 1u);
    const auto& pc = only(out).onA;
    double least = 1e9;
    double most = -1e9;
    double before = pc.curve->evaluate(pc.start).x;
    for (int i = 0; i <= 200; ++i) {
        const double u = pc.curve->evaluate(pc.start + (pc.end - pc.start) * i / 200.0).x;
        EXPECT_LE(std::abs(u - before), 0.05);
        before = u;
        least = std::min(least, u);
        most = std::max(most, u);
    }
    EXPECT_NEAR(least, 5.0, 1e-6);
    EXPECT_NEAR(most, 8.0, 1e-6);
    // Over the whole turn the same ellipse closes once, wherever the window starts.
    for (const double start : {0.0, 1.0, 5.0, -3.0}) {
        const UvBox whole{{start, start + kTwoPi}, {-20.0, 20.0}};
        const SurfaceIntersection all = intersect(cyl, whole, c.plane, c.box, tol);
        expectSound(all, *cyl, whole, *c.plane, c.box, tol.linear);
        ASSERT_EQ(all.branches.size(), 1u) << start;
        EXPECT_TRUE(only(all).closed) << start;
    }
}

TEST(IntersectPlane, TheBoxesCutIt) {
    // A circle leaving and coming back into a plane's small face: a branch for each stretch.
    const ModelTolerance tol;
    const Frame f = base();
    const auto cyl = std::make_shared<Cylinder>(f, 2.0);
    const UvBox box{{0.0, kTwoPi}, {-5.0, 5.0}};
    Frame p = f;
    p.origin = f.origin + f.z;
    const auto plane = std::make_shared<Plane>(p, 0.5);
    const UvBox square{{-3.6, 3.6}, {-3.6, 3.6}};  // +-1.8: the circle passes outside each side
    const SurfaceIntersection out = intersect(plane, square, cyl, box, tol);
    expectSound(out, *plane, square, *cyl, box, tol.linear);
    // Four corners' arcs, one of them cut at the cylinder's seam? The seam is at the middle of a
    // side, outside the square.
    EXPECT_EQ(out.branches.size(), 4u);
    // A face the curve only grazes at a corner, or misses.
    const UvBox away{{4.5, 6.0}, {-1.0, 1.0}};
    const SurfaceIntersection none = intersect(plane, away, cyl, box, tol);
    EXPECT_TRUE(none.problem.empty() && none.branches.empty());
}

TEST(IntersectPlane, OneThatTouchesABoxEdgeWhereItPassesTheSeam) {
    // The curve grazes the box's edge on both sides of the seam, all within a hundredth of the
    // tolerance or a little more: whichever of the three places are taken for one, it is parted at
    // the seam.
    const ModelTolerance tol{1e-3};
    const Frame f = base();
    const auto check = [&](const Surface& s, const std::shared_ptr<const Surface>& surface,
                           const UvBox& box, const Vec3& normal, double reach, std::size_t pieces) {
        // Through the edge, a unit circle at height 0, at y = +-reach.
        const double x = std::sqrt((1.0 - reach) * (1.0 + reach));
        const Cutter c = cutter(f, {x, 0.0, 0.0}, normal, 4.0, 1.0);
        const SurfaceIntersection r = intersect(surface, box, c.plane, c.box, tol);
        ASSERT_EQ(r.branches.size(), pieces);
        expectSound(r, s, box, *c.plane, c.box, tol.linear);
        const SurfaceIntersection other = intersect(c.plane, c.box, surface, box, tol);
        ASSERT_EQ(other.branches.size(), pieces);
        expectSound(other, *c.plane, c.box, s, box, tol.linear);
    };
    for (const double reach : {1e-7, 4e-6, 5.5e-6, 7e-6, 9e-6, 1.1e-5, 3e-5}) {
        for (const double seam : {-1.4e-5, -4e-6, -2e-6, -1e-7, 0.0, 1e-7, 2e-6, 4e-6, 1.4e-5}) {
            SCOPED_TRACE("reach " + std::to_string(reach * 1e6) + "e-6, seam " +
                         std::to_string(seam * 1e6) + "e-6");
            Frame g = f;
            g.x = f.x * std::cos(seam) + f.y * std::sin(seam);
            g.y = f.y * std::cos(seam) - f.x * std::sin(seam);
            const auto cone = std::make_shared<Cone>(g, 1.0, kPi / 4);
            check(*cone, cone, {{0.0, kTwoPi}, {0.0, 1.0}}, {1.0, 0.0, 0.0}, reach, 2);
            const auto cylinder = std::make_shared<Cylinder>(g, 1.0);
            check(*cylinder, cylinder, {{0.0, kTwoPi}, {0.0, 3.0}}, {1.0, 0.0, 1.0}, reach, 1);
            const auto ball = std::make_shared<Sphere>(g, 1.0);
            check(*ball, ball, {{0.0, kTwoPi}, {0.0, 0.5 * kPi}}, {1.0, 0.0, 0.5}, reach, 2);
        }
    }
}

TEST(IntersectPlane, OneThatTouchesABoxEdgeFromOutsideIsNotThere) {
    // A plane that stands against a cone's rim, whichever way the two lie: what rounding leaves of
    // the hyperbola inside the box is no piece of it.
    for (unsigned seed = 0; seed < 400; ++seed) {
        SCOPED_TRACE(seed);
        std::mt19937 rng(seed);
        const auto any = [&] { return static_cast<double>(rng() % 2001) / 1000.0 - 1.0; };
        const auto vector = [&] {
            const double x = any();
            const double y = any();
            const double z = any();
            return Vec3{x, y, z};
        };
        const Vec3 at = vector();
        const Vec3 axis = vector();
        const Vec3 aside = vector();
        if (axis.length() < 0.1 || axis.cross(aside).length() < 0.1) continue;
        const Frame f = Frame::fromAxis(at * 5.0, axis, aside);
        const double tip = seed % 2;  // the cone runs from this radius to 3, in a height of 1
        const auto cone = std::make_shared<Cone>(f, tip, std::atan(3.0 - tip));
        const double turn = seed % 3 == 0 ? 0.0 : kPi * any();
        const Vec3 out{std::cos(turn), std::sin(turn), 0.0};
        for (const double off : {0.0, 1e-3}) {
            const Cutter c =
                cutter(f, out * (3.0 + off), seed % 5 < 2 ? out * -1.0 : out, 9.0, 1.0);
            const SurfaceIntersection r =
                intersect(cone, {{0.0, kTwoPi}, {0.0, 1.0}}, c.plane, c.box, ModelTolerance{});
            EXPECT_EQ(r.problem, "");
            EXPECT_TRUE(r.branches.empty());
        }
        // A hair further in it is there, on either side of the place.
        const Cutter c = cutter(f, out * (3.0 - 1e-6), out, 9.0, 1.0);
        const SurfaceIntersection r =
            intersect(cone, {{0.0, kTwoPi}, {0.0, 1.0}}, c.plane, c.box, ModelTolerance{});
        EXPECT_EQ(r.problem, "");
        double length = 0.0;
        for (const Branch& b : r.branches) length += hz::test::lengthOf(b);
        EXPECT_NEAR(length, 2.0 * std::sqrt(6e-6), 1e-6);
    }
}

TEST(IntersectPlane, ALineThatLeavesBesideACornerOrAlongAnEdge) {
    // Two rectangles whose planes cross along a line that leaves one at a slant, from square across
    // its edge to all but along it, within a few tolerances of where it leaves the other.
    const ModelTolerance tol;
    const double unit = tol.linear;
    std::mt19937 rng(20261223);
    std::uniform_real_distribution<double> any(-1.0, 1.0);
    int cut = 0;
    for (int turn = 0; turn < 3000; ++turn) {
        SCOPED_TRACE(turn);
        const Frame f = Frame::fromAxis(Vec3{any(rng), any(rng), any(rng)} * 5.0,
                                        {any(rng), any(rng), 1.5}, {1.5, any(rng), any(rng)});
        // Each: the line's angle to its edge v = v0, and how far before that the line leaves it.
        const auto rectangle = [&](const Vec3& normal, double leaves) {
            const double angle = std::pow(10.0, -4.0 * (1.0 + any(rng))) * 1.5;
            const Vec3 across = normal.cross(f.x);
            Frame g;
            g.origin = f.origin;
            g.x = f.x * std::cos(angle) - across * std::sin(angle);
            g.y = f.x * std::sin(angle) + across * std::cos(angle);
            g.z = normal;
            // The line runs along x: at s it is at v = s sin(angle), which it leaves by growing.
            const double v = leaves * std::sin(angle);
            return Cutter{std::make_shared<Plane>(g), {{-10.0, 10.0}, {v - 20.0, v}}};
        };
        const double tilt = 0.6 + 0.9 * std::abs(any(rng));
        const Cutter a = rectangle(f.z, 5.0 * unit * any(rng));
        const Cutter b = rectangle(f.z * std::cos(tilt) + f.y * std::sin(tilt),
                                   turn % 2 == 0 ? 5.0 * unit * any(rng) : 3.0 * any(rng));
        const SurfaceIntersection r = intersect(a.plane, a.box, b.plane, b.box, tol);
        ASSERT_EQ(r.problem, "");
        ASSERT_EQ(r.branches.size(), 1u);
        expectSound(r, *a.plane, a.box, *b.plane, b.box, unit);
        // It covers where the line is in both, and nothing farther out than the tolerance.
        const auto isIn = [&](const Cutter& c, double s, double margin) {
            const Vec2 uv = c.plane->invert(f.origin + f.x * s);
            return uv.x > c.box.u.min - margin && uv.x < c.box.u.max + margin &&
                   uv.y > c.box.v.min - margin && uv.y < c.box.v.max + margin;
        };
        const Branch& branch = r.branches.front();
        double from = (branch.curve->evaluate(branch.t0) - f.origin).dot(f.x);
        double to = (branch.curve->evaluate(branch.t1) - f.origin).dot(f.x);
        if (from > to) std::swap(from, to);
        for (const Cutter* c : {&a, &b}) {
            EXPECT_TRUE(isIn(*c, from, 2.0 * unit));
            EXPECT_TRUE(isIn(*c, to, 2.0 * unit));
        }
        for (const double past : {from - 3.0 * unit, to + 3.0 * unit}) {
            EXPECT_FALSE(isIn(a, past, 0.0) && isIn(b, past, 0.0)) << past;
        }
        cut += to < 9.0 ? 1 : 0;
    }
    EXPECT_GT(cut, 2000);
}

TEST(IntersectPlane, AnEdgeAlongATangentOfAnOpenConic) {
    // The plane's box ends along a tangent of the hyperbola, or of the parabola: all of it is on
    // the one side, in one piece, and none on the other.
    const ModelTolerance tol;
    for (unsigned seed = 0; seed < 15; ++seed) {
        std::mt19937 rng(seed);
        const auto any = [&] { return static_cast<double>(rng() % 2001) / 1000.0 - 1.0; };
        const double x = any();
        const double y = any();
        const double z = any();
        const Frame f = Frame::fromAxis(Vec3{y, z, x} * 5.0, Vec3{x, y, z + 1.5}, {1.0, 0.1, 0.2});
        // From its apex up: x^2 + y^2 = z^2.
        const auto cone = std::make_shared<Cone>(f, 0.0, kPi / 4);
        const UvBox coneBox{{0.0, kTwoPi}, {0.0, 30.0}};
        for (const double t : {-2.0, -0.7, 0.0, 0.3, 1.5}) {
            for (const bool parabola : {false, true}) {
                SCOPED_TRACE("seed " + std::to_string(seed) + ", at " + std::to_string(t));
                // On x = 1, z^2 = 1 + y^2; on z = x + 2, y^2 = 4 (x + 1).
                const Vec3 on = parabola ? Vec3{t * t / 4.0 - 1.0, t, t * t / 4.0 + 1.0}
                                         : Vec3{1.0, t, std::hypot(1.0, t)};
                const Vec3 way =
                    parabola ? Vec3{t / 2.0, 1.0, t / 2.0} : Vec3{0.0, 1.0, t / std::hypot(1.0, t)};
                const Vec3 inward = parabola ? Vec3{1.0, 0.0, 1.0} : Vec3{0.0, 0.0, 1.0};
                Frame g;
                g.origin = local(f, on.x, on.y, on.z);
                g.x = localDir(f, way.x, way.y, way.z);
                g.x = g.x / g.x.length();
                g.z = g.x.cross(localDir(f, inward.x, inward.y, inward.z));
                g.z = g.z / g.z.length();
                g.y = g.z.cross(g.x);
                const auto plane = std::make_shared<Plane>(g);
                const UvBox inside{{-9.0, 9.0}, {0.0, 40.0}};
                const SurfaceIntersection r = intersect(cone, coneBox, plane, inside, tol);
                // (The cone's seam cuts it where it passes that.)
                ASSERT_EQ(r.branches.size(), parabola ? 1u : 2u);
                expectSound(r, *cone, coneBox, *plane, inside, tol.linear);
                const SurfaceIntersection none =
                    intersect(cone, coneBox, plane, {{-9.0, 9.0}, {-40.0, 0.0}}, tol);
                EXPECT_EQ(none.problem, "");
                EXPECT_TRUE(none.branches.empty());
            }
        }
    }
}

TEST(IntersectPlane, WhatCannotBeIntersectedSaysSo) {
    const ModelTolerance tol;
    const Frame f = base();
    const auto plane = std::make_shared<Plane>(f);
    const UvBox box{{-1, 1}, {-1, 1}};
    const double nan = std::numeric_limits<double>::quiet_NaN();
    const double inf = std::numeric_limits<double>::infinity();
    EXPECT_FALSE(intersect(nullptr, box, plane, box, tol).problem.empty());
    EXPECT_FALSE(intersect(plane, {{nan, 1}, {-1, 1}}, plane, box, tol).problem.empty());
    EXPECT_FALSE(intersect(plane, {{-inf, 1}, {-1, 1}}, plane, box, tol).problem.empty());
    EXPECT_FALSE(intersect(plane, {{1, -1}, {-1, 1}}, plane, box, tol).problem.empty());
    EXPECT_FALSE(intersect(plane, {{1, 1}, {-1, 1}}, plane, box, tol).problem.empty());
    const auto cyl = std::make_shared<Cylinder>(f, 1.0);
    EXPECT_FALSE(intersect(cyl, {{0, 7}, {-1, 1}}, plane, box, tol).problem.empty());
    // A torus with no tube, and one across the axis from itself.
    for (const Torus& none : {Torus(f, 1.0, 0.0), Torus(f, -1.5, 1.5)}) {
        const auto torus = std::make_shared<Torus>(none);
        const SurfaceIntersection s = intersect(torus, {{0, kTwoPi}, {0, 1}}, plane, box, tol);
        EXPECT_NE(s.problem.find("degenerate"), std::string::npos) << s.problem;
    }
    Frame bad = f;
    bad.origin.x = nan;
    EXPECT_FALSE(intersect(std::make_shared<Plane>(bad), box, plane, box, tol).problem.empty());
}
