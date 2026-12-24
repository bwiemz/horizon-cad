// Coaxial surfaces of revolution, two spheres and parallel cylinders in closed form (exact kernel,
// stage 4), cut to both boxes.

#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <memory>
#include <numbers>
#include <string>
#include <vector>

#include "IntersectOracle.h"
#include "horizon/geometry/Frame.h"
#include "horizon/geometry/curves/AnalyticCurves.h"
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
using hz::geo::Interval;
using hz::geo::Sphere;
using hz::geo::Surface;
using hz::geo::Torus;
using hz::geo::intersect::Branch;
using hz::geo::intersect::Contact;
using hz::geo::intersect::intersect;
using hz::geo::intersect::SurfaceIntersection;
using hz::geo::intersect::UvBox;
using hz::math::ModelTolerance;
using hz::math::Vec3;
using hz::test::expectSound;

constexpr double kPi = std::numbers::pi;
constexpr double kTwoPi = 2.0 * std::numbers::pi;

Frame base() {
    return Frame::fromAxis({1.0, -2.0, 3.0}, {1.0, 2.0, 2.0}, {0.0, 0.0, 1.0});
}

/// The base frame moved by @p z along its axis and @p x across it, turned about the axis by
/// @p turn, and upside down where @p flip.
Frame placed(double z, bool flip = false, double turn = 0.0, double x = 0.0) {
    Frame f = base();
    f.origin = f.origin + f.z * z + f.x * x;
    const Vec3 fx = f.x * std::cos(turn) + f.y * std::sin(turn);
    f.y = f.y * std::cos(turn) - f.x * std::sin(turn);
    f.x = fx;
    if (flip) {
        f.y = f.y * -1.0;
        f.z = f.z * -1.0;
    }
    return f;
}

struct Face {
    std::shared_ptr<const Surface> s;
    UvBox box;
};
Face cylinder(const Frame& f, double r, double h = 8.0, double axial = 1.0) {
    return {std::make_shared<Cylinder>(f, r, axial), {{0.0, kTwoPi}, {-h / axial, h / axial}}};
}
Face cone(const Frame& f, double r, double a, double h = 8.0, double axial = 1.0) {
    return {std::make_shared<Cone>(f, r, a, axial), {{0.0, kTwoPi}, {-h / axial, h / axial}}};
}
Face sphere(const Frame& f, double r) {
    return {std::make_shared<Sphere>(f, r), {{0.0, kTwoPi}, {-kPi / 2, kPi / 2}}};
}
Face torus(const Frame& f, double major, double minor) {
    return {std::make_shared<Torus>(f, major, minor), {{0.0, kTwoPi}, {0.0, kTwoPi}}};
}

SurfaceIntersection run(const Face& a, const Face& b, const ModelTolerance& tol = {}) {
    SurfaceIntersection out = intersect(a.s, a.box, b.s, b.box, tol);
    expectSound(out, *a.s, a.box, *b.s, b.box, tol.linear);
    const SurfaceIntersection swapped = intersect(b.s, b.box, a.s, a.box, tol);
    expectSound(swapped, *b.s, b.box, *a.s, a.box, tol.linear);
    EXPECT_EQ(out.branches.size(), swapped.branches.size());
    EXPECT_EQ(out.points.size(), swapped.points.size());
    EXPECT_EQ(out.overlaps.size(), swapped.overlaps.size());
    return out;
}

/// The whole circles of a result, each once however the seams cut it, by radius.
std::vector<double> circles(const SurfaceIntersection& r, Contact contact = Contact::Crossing) {
    std::vector<std::pair<Vec3, double>> found;
    for (const Branch& b : r.branches) {
        if (b.contact != contact) continue;
        EXPECT_EQ(b.curve->kind(), CurveKind::Circle);
        const auto& c = static_cast<const CircleCurve&>(*b.curve);
        const auto same = [&](const std::pair<Vec3, double>& o) {
            return (o.first - c.frame().origin).length() < 1e-9 &&
                   std::abs(o.second - c.radius()) < 1e-9;
        };
        if (std::none_of(found.begin(), found.end(), same)) {
            found.emplace_back(c.frame().origin, c.radius());
        }
    }
    std::vector<double> radii;
    for (const auto& f : found) radii.push_back(f.second);
    std::sort(radii.begin(), radii.end());
    return radii;
}

}  // namespace

TEST(IntersectCoaxial, EachPairOfRevolutions) {
    // Placed coaxially, B turned and upside down too: the circles are where the meridians meet.
    for (const bool flip : {false, true}) {
        const double turn = 1.1;
        SCOPED_TRACE(flip ? "upside down" : "upright");
        // Cylinder and cone: x = 2 where 1 + z tan(0.5) = +-2.
        EXPECT_EQ(
            circles(run(cylinder(placed(0), 2.0, 8.0, 0.5), cone(placed(0, flip, turn), 1.0, 0.5))),
            (std::vector<double>{2.0, 2.0}));
        // Cylinder and sphere.
        const auto cs = circles(run(cylinder(placed(0), 2.0), sphere(placed(1, flip, turn), 3.0)));
        ASSERT_EQ(cs.size(), 2u);
        EXPECT_NEAR(cs[0], 2.0, 1e-13);
        // Cylinder and torus: through its tube, and through its middle.
        EXPECT_EQ(
            circles(run(cylinder(placed(0), 5.3), torus(placed(1, flip, turn), 5.0, 1.0))).size(),
            2u);
        // Cone and cone: the generators cross once on each side.
        EXPECT_EQ(circles(run(cone(placed(0), 1.0, 0.5),
                              cone(placed(1, flip, turn), 1.5, 0.2, 12.0, 0.4)))
                      .size(),
                  2u);
        // Cone through a sphere: two circles on the nappe that passes its middle.
        EXPECT_EQ(
            circles(run(cone(placed(0), 1.0, 0.3), sphere(placed(2, flip, turn), 3.0))).size(), 2u);
        // Cone and torus.
        EXPECT_EQ(
            circles(run(cone(placed(0), 4.0, 0.3), torus(placed(2, flip, turn), 5.0, 1.0))).size(),
            2u);
        // Sphere and torus.
        EXPECT_EQ(
            circles(run(sphere(placed(0.2), 5.2), torus(placed(0, flip, turn), 5.0, 1.0))).size(),
            2u);
        // Torus and torus.
        EXPECT_EQ(circles(run(torus(placed(0), 5.0, 1.0), torus(placed(0.8, flip, turn), 5.5, 1.2)))
                      .size(),
                  2u);
    }
    // A torus inside a cylinder, touching it along its outer equator.
    const SurfaceIntersection equator =
        run(cylinder(placed(0), 6.0), torus(placed(1, false, 0.4), 5.0, 1.0));
    EXPECT_TRUE(circles(equator).empty());
    EXPECT_EQ(circles(equator, Contact::Touching).size(), 1u);
    // A cone whose apex is a sphere's pole: the apex, and one circle.
    Frame top = placed(3.0);
    const double a = 0.6;
    top.origin = top.origin - top.z * (1.0 / std::tan(a)) * -1.0;
    const SurfaceIntersection pole = run(cone(top, 1.0, a), sphere(placed(0, false, 0.7), 3.0));
    EXPECT_EQ(circles(pole).size(), 1u);
    ASSERT_EQ(pole.points.size(), 1u);
    EXPECT_LE((pole.points[0].point - placed(3.0).origin).length(), 1e-12);
    // Two cones with one apex meet there only.
    Frame other = placed(3.0);
    other.origin = other.origin + other.z * (1.0 / std::tan(0.3));
    const SurfaceIntersection apexes = run(cone(top, 1.0, a), cone(other, 1.0, 0.3));
    EXPECT_TRUE(apexes.branches.empty());
    EXPECT_EQ(apexes.points.size(), 1u);
}

TEST(IntersectCoaxial, TouchingCircles) {
    // Review Focus 4: a sphere in a cylinder its own size.
    const ModelTolerance tol;
    for (const double r : {1.0, 3.0}) {
        for (const double k : {0.0, 0.5, -0.5, 1.0, -1.0}) {
            const SurfaceIntersection t =
                run(cylinder(placed(0), r + k * tol.linear), sphere(placed(0.5), r));
            EXPECT_EQ(circles(t, Contact::Touching).size(), 1u) << k;
            EXPECT_TRUE(circles(t).empty()) << k;
        }
        EXPECT_TRUE(run(cylinder(placed(0), r + 100.0 * tol.linear), sphere(placed(0.5), r))
                        .branches.empty());
        EXPECT_EQ(circles(run(cylinder(placed(0), r - 100.0 * tol.linear), sphere(placed(0.5), r)))
                      .size(),
                  2u);
    }
    // A cone resting on a torus: its generator tangent to the tube.
    const double a = 0.4;
    for (const double k : {0.0, 0.5, -0.5}) {
        // The tube's centre at (5, 0), radius 1: the generator at the distance 1 + k tol inside it.
        const double off = (1.0 + k * tol.linear) / std::cos(a);
        const SurfaceIntersection t =
            run(cone(placed(0), 5.0 - off, a), torus(placed(0), 5.0, 1.0));
        EXPECT_EQ(circles(t, Contact::Touching).size(), 1u) << k;
        EXPECT_TRUE(circles(t).empty()) << k;
    }
}

TEST(IntersectCoaxial, TwoSpheres) {
    const ModelTolerance tol;
    const auto at = [](double d) { return placed(0.6 * d, false, 0.3, 0.8 * d); };
    const Face a = sphere(placed(0), 3.0);
    // Crossing: a circle, cut where the two spheres' seams and poles part it.
    const SurfaceIntersection c = run(a, sphere(at(3.0), 2.0));
    ASSERT_EQ(circles(c).size(), 1u);
    const double x = (9.0 + 9.0 - 4.0) / 6.0;
    EXPECT_NEAR(circles(c)[0], std::sqrt(9.0 - x * x), 1e-12);
    for (const double k : {0.0, 0.5, -0.5}) {
        for (const double d : {5.0, 1.0}) {  // outside, and inside
            const SurfaceIntersection t = run(a, sphere(at(d + k * tol.linear), 2.0));
            EXPECT_TRUE(t.branches.empty()) << d << " " << k;
            ASSERT_EQ(t.points.size(), 1u) << d << " " << k;
            EXPECT_EQ(t.points[0].contact, Contact::Touching);
        }
    }
    EXPECT_TRUE(run(a, sphere(at(5.0 + 100.0 * tol.linear), 2.0)).points.empty());
    EXPECT_TRUE(run(a, sphere(at(0.5), 2.0)).branches.empty());
    EXPECT_EQ(run(a, sphere(at(5.0 - 100.0 * tol.linear), 2.0)).points.size(), 0u);
    // The same sphere, in either sense and turned any way.
    for (const double side : {1.0, -1.0}) {
        Frame f = placed(0);
        f.z = f.x;
        f.x = f.y;
        f.y = f.z.cross(f.x) * side;  // a mirrored frame turns the normal in
        const SurfaceIntersection same = run(a, sphere(f, 3.0));
        EXPECT_TRUE(same.branches.empty() && same.points.empty());
        ASSERT_EQ(same.overlaps.size(), 1u);
        EXPECT_EQ(same.overlaps[0].sameSense, side > 0.0);
        EXPECT_NEAR(same.overlaps[0].onA.u.max - same.overlaps[0].onA.u.min, kTwoPi, 1e-9);
        EXPECT_NEAR(same.overlaps[0].onA.v.max - same.overlaps[0].onA.v.min, kPi, 1e-9);
    }
}

TEST(IntersectCoaxial, ParallelCylinders) {
    const ModelTolerance tol;
    constexpr double r1 = 2.0;
    constexpr double r2 = 1.2;
    const auto pair = [&](double d, bool flip = false) {
        return run(cylinder(placed(0), r1, 5.0, 0.5), cylinder(placed(1, flip, 0.9, d), r2, 3.0));
    };
    for (const bool flip : {false, true}) {
        const SurfaceIntersection two = pair(0.5 * (r1 + r2), flip);
        EXPECT_EQ(two.branches.size(), 2u);
        for (const Branch& b : two.branches) {
            EXPECT_EQ(b.curve->kind(), CurveKind::Line);
            EXPECT_NEAR(hz::test::lengthOf(b), 6.0, 1e-9);
        }
    }
    for (const double d : {r1 + r2, r1 - r2}) {
        for (const double k : {0.0, 0.5, -0.5}) {
            const SurfaceIntersection t = pair(d + k * tol.linear);
            ASSERT_EQ(t.branches.size(), 1u) << d << " " << k;
            EXPECT_EQ(t.branches[0].contact, Contact::Touching) << d << " " << k;
        }
    }
    EXPECT_TRUE(pair(r1 + r2 + 100.0 * tol.linear).branches.empty());
    EXPECT_TRUE(pair(r1 - r2 - 100.0 * tol.linear).branches.empty());
    EXPECT_EQ(pair(r1 + r2 - 100.0 * tol.linear).branches.size(), 2u);
    // Coaxial with equal radii: one cylinder, over the heights both have.
    const SurfaceIntersection same =
        run(cylinder(placed(0), r1, 5.0, 0.5), cylinder(placed(4, true, 0.9), r1, 3.0));
    ASSERT_EQ(same.overlaps.size(), 1u);
    EXPECT_TRUE(same.overlaps[0].sameSense);
    EXPECT_NEAR(same.overlaps[0].onA.v.min, 2.0, 1e-9);
    EXPECT_NEAR(same.overlaps[0].onA.v.max, 10.0, 1e-9);
    // Over parts of the turn that meet twice: a region for each.
    Face half = cylinder(placed(0), r1);
    half.box.u = {0.0, 1.5 * kPi};
    Face past = cylinder(placed(0), r1);
    past.box.u = {kPi, 2.5 * kPi};
    const SurfaceIntersection twice = run(half, past);
    ASSERT_EQ(twice.overlaps.size(), 2u);
    double wide = 0.0;
    for (const auto& o : twice.overlaps) wide += o.onA.u.max - o.onA.u.min;
    EXPECT_NEAR(wide, kPi, 1e-9);
}

/// Of one radius, their axes crossing: an ellipse in each plane midway between those, and the two
/// cross where the surfaces touch.
TEST(IntersectCoaxial, EqualCylindersThatCross) {
    constexpr double r = 1.3;
    const Frame at = placed(2);
    for (const double angle : {0.02, 0.1, 0.4, 1.0, kPi / 2, 2.5, kPi - 0.02}) {
        SCOPED_TRACE(angle);
        // Long enough for both of the ellipses, the longer of which is r / sin of half the angle.
        const double sharp = std::min(angle, kPi - angle);
        const double reach = 3.0 * r / std::sin(sharp / 2);
        const Vec3 way = at.z * std::cos(angle) + at.x * std::sin(angle);
        const Frame other = Frame::fromAxis(at.origin + way * 0.7, way, at.x + at.y * 0.3);
        const ModelTolerance tol = ModelTolerance::forExtent(reach);
        const Face a = cylinder(at, r, reach);
        const Face b = cylinder(other, r, reach, 0.5);
        const SurfaceIntersection whole = run(a, b, tol);
        ASSERT_EQ(whole.points.size(), 2u);
        for (const auto& p : whole.points) {
            EXPECT_EQ(p.contact, Contact::Crossing);
            EXPECT_NEAR(std::abs((p.point - at.origin).dot(at.y)), r, 1e-12 * reach);
        }
        double length = 0.0;
        for (const Branch& branch : whole.branches) {
            ASSERT_EQ(branch.curve->kind(), CurveKind::Ellipse);
            const auto& ellipse = static_cast<const EllipseCurve&>(*branch.curve);
            const double major = ellipse.majorRadius();
            EXPECT_NEAR(ellipse.minorRadius(), r, 1e-12 * reach);
            EXPECT_LE(std::min(std::abs(major * std::sin(sharp / 2) - r),
                               std::abs(major * std::cos(sharp / 2) - r)),
                      1e-9);
            length += hz::test::lengthOf(branch);
        }
        // What bounds a mitre: from a touching generator of the one to its other, a quarter round.
        Face partA = a;
        Face partB = b;
        const auto window = [&](const Face& of, const Vec3& from, const Vec3& to) {
            const double u0 = of.s->invert(from).x;
            const double turn = std::remainder(of.s->invert(to).x - u0, kTwoPi);
            return Interval{std::min(u0, u0 + turn), std::max(u0, u0 + turn)};
        };
        const Vec3 top = at.origin + at.y * r;
        const auto side = [&](const Frame& f) {
            const Vec3 out = f.z.cross(at.y);
            return at.origin + out * (r * (out.dot(at.x) < 0.0 ? -1.0 : 1.0));
        };
        partA.box.u = window(a, top, side(at));
        partB.box.u = window(b, top, side(other));
        const SurfaceIntersection part = run(partA, partB, tol);
        EXPECT_EQ(part.points.size(), 1u);
        if (sharp < 0.3) continue;
        // As the general path has it.
        hz::geo::intersect::Options general;
        general.closedForms = false;
        const SurfaceIntersection marched = intersect(a.s, a.box, b.s, b.box, tol, general);
        EXPECT_EQ(marched.problem, "");
        ASSERT_EQ(marched.points.size(), 2u);
        double same = 0.0;
        for (const Branch& branch : marched.branches) same += hz::test::lengthOf(branch);
        EXPECT_NEAR(same, length, 1e-3 * length);
    }
    // Their axes a little apart, or one a little thicker, they do not cross in one place.
    const ModelTolerance tol;
    for (const double by : {1e-5, 1e-3}) {
        const Frame up = placed(2);
        const Frame flat = Frame::fromAxis(up.origin, up.x, up.y);
        Frame beside = flat;
        beside.origin = up.origin + up.y * by;
        EXPECT_TRUE(run(cylinder(up, r), cylinder(beside, r), tol).points.empty());
        EXPECT_TRUE(run(cylinder(up, r), cylinder(flat, r + by), tol).points.empty());
    }
}

TEST(IntersectCoaxial, TheSameSurface) {
    const Face one = cone(placed(0), 2.0, 0.4, 3.0);
    // The same cone from another origin on its axis, upside down.
    Face two = cone(placed(1, true, 0.3), 2.0 + std::tan(0.4), -0.4, 3.0);
    const SurfaceIntersection cones = run(one, two);
    ASSERT_EQ(cones.overlaps.size(), 1u);
    EXPECT_NEAR(cones.overlaps[0].onA.v.min, -2.0, 1e-9);
    EXPECT_NEAR(cones.overlaps[0].onA.v.max, 3.0, 1e-9);
    const SurfaceIntersection tori =
        run(torus(placed(0), 5.0, 1.0), torus(placed(0, true, 0.6), 5.0, 1.0));
    EXPECT_EQ(tori.overlaps.size(), 1u);
}

TEST(IntersectCoaxial, ATorusWindowPastBothSeams) {
    // Review Focus 3: u in [5, 8] and v in [-1, 2].
    const ModelTolerance tol;
    const Face c = cylinder(placed(0, false, 0.2), 5.4);
    Face t = torus(placed(0.3), 5.0, 1.0);
    t.box = {{5.0, 8.0}, {-1.0, 2.0}};
    const SurfaceIntersection out = run(t, c);
    // Both circles are at v = +-acos(0.4), one in the window; the other cylinder's seam may cut it.
    EXPECT_EQ(circles(out).size(), 1u);
    for (const Branch& b : out.branches) {
        for (int i = 0; i <= 10; ++i) {
            const auto uv =
                b.onA.curve->evaluate(b.onA.start + (b.onA.end - b.onA.start) * i / 10.0);
            EXPECT_GE(uv.x, 5.0 - 1e-7);
            EXPECT_LE(uv.x, 8.0 + 1e-7);
            EXPECT_NEAR(uv.y, std::acos(0.4), 1e-9);
        }
    }
}
