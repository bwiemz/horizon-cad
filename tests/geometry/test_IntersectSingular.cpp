// Where two surfaces are tangent as they meet (exact kernel, stage 4): branches cross there, or the
// surfaces touch at a point. All by the general path.

#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <memory>
#include <string>
#include <vector>

#include "IntersectCases.h"

namespace {

using hz::geo::intersect::intersect;
using namespace hz::test;

/// The branch's point at the fraction @p f of its parameters.
Vec3 along(const Branch& b, double f) {
    return b.curve->evaluate(b.t0 + (b.t1 - b.t0) * f);
}

/// Every named end is exactly at its point.
void expectEndsAtPoints(const SurfaceIntersection& r) {
    for (const Branch& b : r.branches) {
        ASSERT_GE(b.startPoint, 0);
        ASSERT_GE(b.endPoint, 0);
        const Vec3 start = b.curve->evaluate(b.t0);
        const Vec3 end = b.curve->evaluate(b.t1);
        const Vec3& s = r.points[static_cast<std::size_t>(b.startPoint)].point;
        const Vec3& e = r.points[static_cast<std::size_t>(b.endPoint)].point;
        EXPECT_TRUE(start.x == s.x && start.y == s.y && start.z == s.z);
        EXPECT_TRUE(end.x == e.x && end.y == e.y && end.z == e.z);
    }
}

/// Unit cylinders about z and about x, @p offset apart along y, their seams along +y.
std::vector<Face> crossed(double offset, bool nurbs) {
    Face a = cylinder(Frame::fromAxis({0, 0, 0}, {0, 0, 1}, {0, 1, 0}), 1.0);
    Face b = cylinder(Frame::fromAxis({0, offset, 0}, {1, 0, 0}, {0, 1, 0}), 1.0);
    if (nurbs) return {asNurbs(a), asNurbs(b)};
    return {a, b};
}

}  // namespace

TEST(IntersectSingular, Steinmetz) {
    // Review Focus 2: two ellipses, in the planes x = z and x = -z, that cross at (0, +-1, 0).
    for (const bool nurbs : {false, true}) {
        SCOPED_TRACE(nurbs);
        const std::vector<Face> c = crossed(0.0, nurbs);
        const SurfaceIntersection r = run(c[0], c[1]);
        ASSERT_EQ(r.points.size(), 2u);
        for (const auto& p : r.points) {
            EXPECT_EQ(p.contact, Contact::Crossing);
            EXPECT_LE((p.point - Vec3{0.0, p.point.y > 0.0 ? 1.0 : -1.0, 0.0}).length(), 1e-9);
        }
        EXPECT_LT(r.points[0].point.y * r.points[1].point.y, 0.0);
        ASSERT_EQ(r.branches.size(), 4u);
        expectEndsAtPoints(r);
        for (const Branch& b : r.branches) {
            EXPECT_NE(b.startPoint, b.endPoint);
            EXPECT_EQ(b.contact, Contact::Crossing);
            const double side = along(b, 0.5).x * along(b, 0.5).z > 0.0 ? 1.0 : -1.0;
            for (int i = 0; i <= 200; ++i) {
                const Vec3 p = along(b, i / 200.0);
                // On the ellipse (sin t, cos t, side sin t).
                const double t = std::atan2(p.x, p.y);
                const Vec3 on{std::sin(t), std::cos(t), side * std::sin(t)};
                EXPECT_LE((p - on).length(), 1e-7) << i;
            }
        }
    }
}

TEST(IntersectSingular, NearlySteinmetz) {
    // Review Focus 2: a hair from Steinmetz's the four arcs join otherwise, and pass each other at
    // less than a thousandth. None is lost, and none is traced twice.
    for (const bool nurbs : {false, true}) {
        for (const double offset : {1e-8, -1e-8, 1e-6, 1e-4}) {
            // Axes apart: neither pipe goes through the other, and the curve is one loop. One of
            // the seams, along +y, parts it at both its passes there.
            SCOPED_TRACE(offset);
            SCOPED_TRACE(nurbs);
            const std::vector<Face> c = crossed(offset, nurbs);
            const SurfaceIntersection r = run(c[0], c[1]);
            EXPECT_TRUE(r.points.empty());
            ASSERT_EQ(r.branches.size(), 2u);
            EXPECT_GT(hausdorff(r.branches[0], r.branches[1]), 0.5);
            for (int i = 0; i < 2; ++i) {
                const Branch& one = r.branches[static_cast<std::size_t>(i)];
                const Branch& other = r.branches[static_cast<std::size_t>(1 - i)];
                EXPECT_FALSE(one.closed);
                EXPECT_LE((along(one, 1.0) - along(other, 0.0)).length(), 1e-7);
                EXPECT_NEAR(lengthOf(one), 7.640396, 0.05);
            }
        }
        for (const double thinner : {1e-8, 1e-6, 1e-4}) {
            // One pipe thinner: it goes through the other, in at one loop and out at another.
            SCOPED_TRACE(thinner);
            SCOPED_TRACE(nurbs);
            const Face a =
                cylinder(Frame::fromAxis({0, 0, 0}, {0, 0, 1}, {0, 1, 0}), 1.0 - thinner);
            const Face b = cylinder(Frame::fromAxis({0, 0, 0}, {1, 0, 0}, {0, 1, 0}), 1.0);
            const SurfaceIntersection r = nurbs ? run(asNurbs(a), asNurbs(b)) : run(a, b);
            EXPECT_TRUE(r.points.empty());
            ASSERT_EQ(r.branches.size(), 2u);
            EXPECT_TRUE(r.branches[0].closed);
            EXPECT_TRUE(r.branches[1].closed);
            EXPECT_GT(hausdorff(r.branches[0], r.branches[1]), 0.5);
            EXPECT_NEAR(lengthOf(r.branches[0]), 7.640396, 0.05);
            EXPECT_NEAR(lengthOf(r.branches[1]), 7.640396, 0.05);
        }
    }
}

TEST(IntersectSingular, Viviani) {
    // A sphere of radius 2 and a cylinder of radius 1 through its centre, touching it inside: one
    // figure of eight, (1 + cos t, sin t, 2 sin(t / 2)), that crosses itself where they touch. With
    // the sphere's axis across, with a pole of it at that place, and with its poles on the curve.
    const Face pipe = cylinder(Frame::fromAxis({1, 0, 0}, {0, 0, 1}, {1, 0, 0}), 1.0);
    struct Turn {
        std::string name;
        Frame frame;
        std::size_t branches;
    };
    const std::vector<Turn> turns = {
        {"across", Frame::fromAxis({0, 0, 0}, {0, 1, 0}, {1, 0, 0}), 2u},
        {"a pole at the crossing", Frame::fromAxis({0, 0, 0}, {1, 0, 0}, {0, 0, -1}), 3u},
        {"poles on the curve", Frame::fromAxis({0, 0, 0}, {0, 0, 1}, {1, 0, 0}), 4u},
    };
    for (const Turn& turn : turns) {
        for (const bool nurbs : {false, true}) {
            SCOPED_TRACE(turn.name);
            SCOPED_TRACE(nurbs);
            const Face ball = sphere(turn.frame, 2.0);
            const SurfaceIntersection r =
                nurbs ? run(asNurbs(ball), asNurbs(pipe)) : run(ball, pipe);
            ASSERT_EQ(r.points.size(), 1u);
            EXPECT_EQ(r.points[0].contact, Contact::Crossing);
            EXPECT_LE((r.points[0].point - Vec3{2, 0, 0}).length(), 1e-9);
            ASSERT_EQ(r.branches.size(), turn.branches);
            double length = 0.0;
            int ends = 0;
            for (const Branch& b : r.branches) {
                length += lengthOf(b);
                ends += (b.startPoint == 0 ? 1 : 0) + (b.endPoint == 0 ? 1 : 0);
                for (int i = 0; i <= 200; ++i) {
                    const Vec3 p = along(b, i / 200.0);
                    // z = 2 sin(t / 2), and x + i y = 2 cos(t / 2) e^(i t / 2).
                    const double cosine = (p.y * p.z < 0.0 ? -0.5 : 0.5) * std::hypot(p.x, p.y);
                    const double t = 2.0 * std::atan2(0.5 * p.z, cosine);
                    const Vec3 on{1.0 + std::cos(t), std::sin(t), 2.0 * std::sin(0.5 * t)};
                    EXPECT_LE((p - on).length(), 2e-7) << i;
                }
            }
            EXPECT_EQ(ends, 4);
            EXPECT_NEAR(length, 15.280792, 1e-3);
        }
    }
}

TEST(IntersectSingular, TouchingPoints) {
    const double tol = ModelTolerance{}.linear;
    for (const bool nurbs : {false, true}) {
        SCOPED_TRACE(nurbs);
        for (const double off : {0.0, 0.5, -0.5}) {
            SCOPED_TRACE(off);
            const std::vector<Face> c = crossed(2.0 + off * tol, nurbs);
            const SurfaceIntersection r = run(c[0], c[1]);
            EXPECT_TRUE(r.branches.empty());
            ASSERT_EQ(r.points.size(), 1u);
            EXPECT_EQ(r.points[0].contact, Contact::Touching);
            EXPECT_LE((r.points[0].point - Vec3{0, 1.0 + 0.5 * off * tol, 0}).length(), 1e-9);
        }
        for (const double off : {-100.0, -2.0}) {
            SCOPED_TRACE(off);
            const std::vector<Face> c = crossed(2.0 + off * tol, nurbs);
            const SurfaceIntersection r = run(c[0], c[1]);
            EXPECT_TRUE(r.points.empty());
            // One small loop, x^2 + z^2 = 2 x depth, which a seam may part.
            double length = 0.0;
            for (const Branch& b : r.branches) length += lengthOf(b);
            const double radius = std::sqrt(-2.0 * off * tol);
            EXPECT_NEAR(length, kTwoPi * radius, 0.02 * radius);
        }
        const std::vector<Face> apart = crossed(2.0 + 2.0 * tol, nurbs);
        const SurfaceIntersection none = run(apart[0], apart[1]);
        EXPECT_TRUE(none.branches.empty() && none.points.empty());

        // A ball on a torus's outer equator, from outside.
        const Frame ring = Frame::fromAxis({0, 0, 0}, {0, 0, 1}, {0.6, 0.8, 0});
        const Face a = sphere(at({7, 0, 0}, {0.3, 0.2, 1}), 1.0);
        const Face b = torus(ring, 5.0, 1.0);
        const SurfaceIntersection r = nurbs ? run(asNurbs(a), asNurbs(b)) : run(a, b);
        EXPECT_TRUE(r.branches.empty());
        ASSERT_EQ(r.points.size(), 1u);
        EXPECT_EQ(r.points[0].contact, Contact::Touching);
        EXPECT_LE((r.points[0].point - Vec3{6, 0, 0}).length(), 1e-9);
    }
}

TEST(IntersectSingular, APlaneOverATorussSaddle) {
    // Tangent to the tube's inside, a plane cuts a torus in a figure of eight about its tangent
    // point (Villarceau's plane is another: tangent at two, it cuts two circles).
    const Frame f = Frame::fromAxis({1.0, -2.0, 3.0}, {1.0, 2.0, 2.0}, {0.0, 0.3, 1.0});
    const Face ring = torus(f, 5.0, 1.0);
    const auto local = [&](double x, double y, double z) {
        return f.origin + f.x * x + f.y * y + f.z * z;
    };
    const SurfaceIntersection eight = run(ring, plane(at(local(0, 4, 0), f.y)));
    ASSERT_EQ(eight.points.size(), 1u);
    EXPECT_EQ(eight.points[0].contact, Contact::Crossing);
    EXPECT_LE((eight.points[0].point - local(0, 4, 0)).length(), 1e-9);
    EXPECT_GE(eight.branches.size(), 2u);

    const double tilt = std::asin(1.0 / 5.0);
    const Vec3 normal = f.z * std::cos(tilt) + f.y * std::sin(tilt);
    for (const bool nurbs : {false, true}) {
        SCOPED_TRACE(nurbs);
        const Face p = plane(at(f.origin, normal));
        const SurfaceIntersection circles = run(nurbs ? asNurbs(ring) : ring, p);
        ASSERT_EQ(circles.points.size(), 2u);
        double length = 0.0;
        for (const Branch& b : circles.branches) length += lengthOf(b);
        EXPECT_NEAR(length, 2.0 * kTwoPi * 5.0, 2e-3);  // two circles of the major radius
    }
}

TEST(IntersectSingular, NoProblemsLeft) {
    // The placements of IntersectGeneral's random tests report no problem, by that suite; here
    // their NURBS forms do not either.
    Placing place(11);
    int met = 0;
    for (int i = 0; i < 100; ++i) {
        SCOPED_TRACE(i);
        const Face a = asNurbs(cylinder(place.frame(1.0), 1.0 + 0.5 * place.unit()));
        const Face b = asNurbs(cylinder(place.frame(1.0), 1.0 + 0.5 * place.unit()));
        const Face c = asNurbs(torus(place.frame(1.0), 2.5, 0.7 + 0.3 * place.unit()));
        for (const Face& other : {b, c}) {
            const SurfaceIntersection r =
                intersect(a.s, a.box, other.s, other.box, ModelTolerance{}, general());
            EXPECT_TRUE(r.problem.empty()) << r.problem;
            met += r.branches.empty() ? 0 : 1;
        }
    }
    EXPECT_GT(met, 150);
}
