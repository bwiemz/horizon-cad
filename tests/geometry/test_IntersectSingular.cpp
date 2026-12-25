// Where two surfaces are tangent as they meet (exact kernel, stage 4): branches cross there, or the
// surfaces touch at a point. All by the general path.

#include <gtest/gtest.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <functional>
#include <memory>
#include <random>
#include <string>
#include <vector>

#include "IntersectCases.h"
#include "horizon/geometry/curves/AnalyticCurves.h"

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

TEST(IntersectSingular, TubesTouchingWhereTheyChangeSides) {
    // Two tubes with a circle in common touch all along it, and part from it by their bends across
    // it: the one is outside the other on one side of the circle's plane line and inside on the
    // other. Where that changes a branch runs through the circle, at the two places where neither
    // tube bends across it: straight above and below the tubes' middle.
    const Vec3 x{1, 0, 0};
    const Vec3 y{0, 1, 0};
    const Vec3 z{0, 0, 1};
    const auto ring = [](const Vec3& o, const Vec3& axis, const Vec3& start, double major) {
        return torus(Frame::fromAxis(o, axis, start), major, 1.0);
    };
    const auto part = [](Face f, double from, double to) {
        f.box.u = {from, to};
        return f;
    };
    const auto pipe = [](const Vec3& o, const Vec3& axis, const Vec3& start, double length) {
        return Face{std::make_shared<Cylinder>(Frame::fromAxis(o, axis, start), 1.0),
                    {{0.0, kTwoPi}, {0.0, length}}};
    };
    struct Pair {
        const char* name;
        Face a, b;
        Vec3 middle, off;  ///< the circle's middle, and from it to the places
    };
    const double half = std::sqrt(0.5);
    const std::vector<Pair> pairs = {
        // Seen as one surface over a small region about each place.
        {"equal rings square to one another",
         ring({0, 4, 2}, z * -1.0, x * -1.0, 2),
         ring({2, 4, 4}, x, z, 2),
         {2, 4, 2},
         (x - z) * half},
        {"the two halves of an S, whole",
         ring({0, 0, 0}, z, x * -1.0, 5),
         ring({10, 0, 0}, z, x, 5),
         {5, 0, 0},
         z},
        {"the same, their seams turned",
         ring({0, 4, 2}, z, (x + y) * half, 2),
         ring({2, 4, 4}, x, (y + z) * half, 2),
         {2, 4, 2},
         (x - z) * half},
        {"a ring and a pipe",
         ring({0, 0, 0}, z, x * -1.0, 5),
         pipe({5, -3, 0}, y, x, 6),
         {5, 0, 0},
         z},
        {"their seams on the places",
         ring({0, 0, 0}, z, x, 5),
         pipe({5, -3, 0}, y, z, 6),
         {5, 0, 0},
         z},
        {"an elbow that runs into its pipe",
         part(ring({0, 0, 0}, z, y * -1.0, 5), 0.8, 1.9),
         pipe({5, -1, 0}, y, x, 4),
         {5, 0, 0},
         z},
        {"a ring in a wider one",
         ring({0, 0, 0}, z, x * -1.0, 5),
         ring({2, 0, 0}, z, x * -1.0, 3),
         {5, 0, 0},
         z},
    };
    for (const Pair& p : pairs) {
        for (const bool nurbs : {false, true}) {
            SCOPED_TRACE(std::string(p.name) + (nurbs ? ", as NURBS" : ""));
            const SurfaceIntersection r = nurbs ? run(asNurbs(p.a), asNurbs(p.b)) : run(p.a, p.b);
            EXPECT_TRUE(r.overlaps.empty());
            ASSERT_EQ(r.points.size(), 2u);
            double touching = 0.0;
            std::vector<int> crossings(2, 0);
            std::vector<int> touchings(2, 0);
            for (const Branch& b : r.branches) {
                const bool touches = b.contact == Contact::Touching;
                if (touches) touching += lengthOf(b);
                for (const int end : {b.startPoint, b.endPoint}) {
                    if (end >= 0)
                        ++(touches ? touchings : crossings)[static_cast<std::size_t>(end)];
                }
                // None runs through a place.
                for (const double f : {0.25, 0.5, 0.75}) {
                    for (const auto& at : r.points) {
                        EXPECT_GT((along(b, f) - at.point).length(), 1e-3);
                    }
                }
            }
            EXPECT_NEAR(touching, kTwoPi, 1e-4);
            // They leave the places the way they go on: there is no kink next to one.
            for (const Branch& b : r.branches) {
                const double run = b.t1 - b.t0;
                for (const auto& [end, beside] :
                     {std::pair{b.t0, b.t0 + 0.001 * run}, std::pair{b.t1, b.t1 - 0.001 * run}}) {
                    const Vec3 there = b.curve->derivatives(end).d1.normalized();
                    EXPECT_GT(there.dot(b.curve->derivatives(beside).d1.normalized()), 0.999);
                }
            }
            EXPECT_EQ(crossings, (std::vector<int>{2, 2}));
            EXPECT_EQ(touchings, (std::vector<int>{2, 2}));
            for (const double side : {-1.0, 1.0}) {
                const Vec3 at = p.middle + p.off * side;
                EXPECT_LE(
                    std::min((r.points[0].point - at).length(), (r.points[1].point - at).length()),
                    1e-6);
            }
        }
    }
}

TEST(IntersectSingular, ATouchingThatChangesSidesAslant) {
    // z = y^2 (x + y) touches the plane along y = 0, above it for x > 0 and below for x < 0; the
    // branch through where that changes is x = -y, at half a right angle to it.
    const Face patch = graph([](double x, double y) { return y * y * (x + y); }, {-1, 1}, {-1, 1});
    const Face flat{std::make_shared<Plane>(Frame::fromAxis({0, 0, 0}, {0, 0, 1}, {1, 0, 0})),
                    {{-2.0, 2.0}, {-2.0, 2.0}}};
    for (const bool swapped : {false, true}) {
        SCOPED_TRACE(swapped);
        const SurfaceIntersection r = swapped ? run(flat, patch) : run(patch, flat);
        ASSERT_EQ(r.points.size(), 1u);
        EXPECT_LE(r.points[0].point.length(), 1e-9);
        ASSERT_EQ(r.branches.size(), 4u);
        for (const Branch& b : r.branches) {
            const Vec3 middle = along(b, 0.5);
            const bool starts = b.startPoint == 0;
            EXPECT_NE(starts, b.endPoint == 0);
            const Vec3 way = b.curve->derivatives(starts ? b.t0 : b.t1).d1.normalized();
            if (b.contact == Contact::Touching) {
                EXPECT_NEAR(lengthOf(b), 1.0, 1e-6);
                EXPECT_NEAR(middle.y, 0.0, 1e-6);
                EXPECT_NEAR(std::abs(way.x), 1.0, 1e-6);
            } else {
                EXPECT_NEAR(lengthOf(b), std::sqrt(2.0), 1e-6);
                EXPECT_NEAR(middle.x + middle.y, 0.0, 1e-6);
                EXPECT_NEAR(way.x + way.y, 0.0, 1e-4);
            }
        }
    }
}

/// Two tubes through one circle, a ring and another or a pipe, bent and turned at random by
/// @p seed, their circles @p apart. @p radius is the tubes'.
std::pair<Face, Face> tubesThroughOneCircle(unsigned seed, double apart, double& radius) {
    std::mt19937 random(seed);
    const Uniform unit(0.0, 1.0);
    const auto between = [&](double lo, double hi) { return lo + (hi - lo) * unit(random); };
    const auto direction = [&] {
        const double z = between(-1.0, 1.0);
        const double turn = between(0.0, kTwoPi);
        const double rho = std::sqrt(1.0 - z * z);
        return Vec3{rho * std::cos(turn), rho * std::sin(turn), z};
    };
    const double r = radius = between(0.4, 2.5);
    const Vec3 along = direction();
    // One draw to a statement: the order of a call's arguments is the compiler's.
    const Vec3 hint = direction();
    const Vec3 out = direction();
    const Frame circle = Frame::fromAxis(out * between(0.0, 5.0), along, hint);
    const auto toward = [&](double way) {
        return circle.x * std::cos(way) + circle.y * std::sin(way);
    };
    const auto ring = [&](const Vec3& middle) {
        const double major = r * between(1.3, 6.0);
        const Vec3 to = toward(between(0.0, kTwoPi));
        const double seam = between(0.0, kTwoPi);
        return torus(Frame::fromAxis(middle + to * major, along.cross(to),
                                     to * std::cos(seam) + along * std::sin(seam)),
                     major, r);
    };
    const Face a = ring(circle.origin);
    const Vec3 middle = circle.origin + direction() * apart;
    if (unit(random) < 0.6) return {a, ring(middle)};
    const double length = r * between(1.0, 5.0);
    const Vec3 end = middle - along * (length * between(0.2, 0.8));
    const Vec3 seam = toward(between(0.0, kTwoPi));
    return {a,
            {std::make_shared<Cylinder>(Frame::fromAxis(end, along, seam), r),
             {{0.0, kTwoPi}, {0.0, length}}}};
}

TEST(IntersectSingular, TubesThroughOneCircleAnyWay) {
    // Each of these was once refused, or had a piece of the circle twice.
    const auto expectTwoPlaces = [](unsigned seed, double apart) {
        SCOPED_TRACE("seed " + std::to_string(seed) + ", apart " + std::to_string(apart * 1e10) +
                     "e-10");
        double r = 0.0;
        const auto [a, b] = tubesThroughOneCircle(seed, apart, r);
        const SurfaceIntersection q = run(a, b);
        EXPECT_EQ(q.points.size(), 2u);
        EXPECT_TRUE(q.overlaps.empty());
        double touching = 0.0;
        for (const Branch& br : q.branches) {
            if (br.contact == Contact::Touching) touching += lengthOf(br);
        }
        EXPECT_NEAR(touching, kTwoPi * r, 1e-3 * r);
    };
    for (const unsigned seed : {6u, 17u, 20u, 26u, 40u, 71u, 95u, 238u}) expectTwoPlaces(seed, 0.0);
    // Placed parts' circles are apart by rounding, or by a little more.
    for (const unsigned seed : {1u, 2u}) expectTwoPlaces(seed, 1e-12);
    for (const unsigned seed : {3u, 4u, 5u, 9u}) expectTwoPlaces(seed, 1e-10);
}

/// The frame with this origin, axis and start in @p f's coordinates, the origin in units.
Frame within(const Frame& f, double unit, const Vec3& o, const Vec3& axis, const Vec3& start) {
    const auto turned = [&](const Vec3& v) { return f.x * v.x + f.y * v.y + f.z * v.z; };
    return Frame::fromAxis(f.origin + turned(o) * unit, turned(axis), turned(start));
}

TEST(IntersectSingular, EachCurveIsFoundOnce) {
    // Where a curve is found at a place it touches an edge of the parameters at, or leaves a point
    // the way another does, it is followed from there once.
    const Vec3 x{1, 0, 0};
    const Vec3 y{0, 1, 0};
    const Vec3 z{0, 0, 1};
    const double steep = std::atan(1.0);
    struct Pair {
        const char* name;
        std::function<Face(const Frame&, double)> a, b;
        std::size_t branches;
    };
    // Each in the placed frame's coordinates, lengths in units.
    const auto ring = [&](const Vec3& o, const Vec3& axis, const Vec3& start, double major,
                          double minor) {
        return [=](const Frame& f, double unit) {
            return torus(within(f, unit, o, axis, start), major * unit, minor * unit);
        };
    };
    const auto flat = [&](const Vec3& o, const Vec3& axis, const Vec3& start, double half) {
        return [=](const Frame& f, double unit) {
            return plane(within(f, unit, o, axis, start), half * unit);
        };
    };
    const auto pipe = [&](const Vec3& o, const Vec3& axis, const Vec3& start, double r, double h) {
        return [=](const Frame& f, double unit) {
            return Face{std::make_shared<Cylinder>(within(f, unit, o, axis, start), r * unit),
                        {{0.0, kTwoPi}, {0.0, h * unit}}};
        };
    };
    const auto funnel = [&](const Vec3& o, const Vec3& axis, const Vec3& start) {
        return [=](const Frame& f, double unit) {
            return cone(within(f, unit, o, axis, start), unit, steep, 0.0, unit);
        };
    };
    const std::vector<Pair> pairs = {
        {"a plane over a ring's middle circle, its seam where the curve is level with it",
         flat({3, 3, 0}, y, x, 5), ring({4, 1, 4}, z * -1.0, y * -1.0, 2, 1), 2},
        {"the same, cut off by the plane's edge", flat({1, 2, 4}, z, x, 4),
         ring({4, 4, 2}, x, y * -1.0, 2, 1), 2},
        {"a pipe whose end touches a ring's circle where two curves leave it",
         pipe({2, 3, 0}, x, z * -1.0, 1, 4), ring({2, 0, 1}, z * -1.0, x, 3, 2), 2},
        {"a curve that touches a pipe's end on a ring's seam", pipe({2, 1, 4}, y, x * -1.0, 2, 3),
         ring({2, 4, 2}, z * -1.0, y, 2, 1), 2},
        {"a curve that touches a cone's end on a ring's seam",
         ring({2, 4, 4}, x * -1.0, y * -1.0, 3, 1), funnel({0, 1, 4}, z * -1.0, y * -1.0), 1},
        {"the same, one curve all the way round the cone", ring({1, 2, 2}, y, z * -1.0, 2, 1),
         funnel({1, 2, 4}, y, x * -1.0), 1},
    };
    // Which way rounding falls is the placement's.
    Placing place(29);
    for (const double unit : {1.0, 1e-3, 1e4}) {
        const ModelTolerance tol{1.3e-6 * unit};
        for (int i = 0; i < 12; ++i) {
            const Frame f = place.frame(5.0 * unit);
            for (const Pair& p : pairs) {
                SCOPED_TRACE(std::string(p.name) + ", unit " + std::to_string(unit) +
                             ", placement " + std::to_string(i));
                const Face a = p.a(f, unit);
                const Face b = p.b(f, unit);
                const SurfaceIntersection r = intersect(a.s, a.box, b.s, b.box, tol, general());
                expectSound(r, *a.s, a.box, *b.s, b.box, tol.linear);
                EXPECT_EQ(r.branches.size(), p.branches);
            }
        }
    }
}

/// What a pipe's wall and a ring that touch at a point two curves run through the same way have in
/// common, the pipe's end @p end units along it from the point. They part by their bends alone, as
/// the square of the distance.
struct Tacnode {
    Face pipe, ring;
    SurfaceIntersection found;
};

Tacnode tacnode(const Frame& f, double unit, double end, const Vec3& pipeSeam, const Vec3& ringSeam,
                const ModelTolerance& tol) {
    Tacnode t;
    t.pipe = {std::make_shared<Cylinder>(within(f, unit, {2, 3, 0}, {1, 0, 0}, pipeSeam), unit),
              {{0.0, kTwoPi}, {end * unit, 4.0 * unit}}};
    t.ring = torus(within(f, unit, {2, 0, 1}, {0, 0, -1}, ringSeam), 3.0 * unit, 2.0 * unit);
    t.found = intersect(t.pipe.s, t.pipe.box, t.ring.s, t.ring.box, tol, general());
    return t;
}

/// The two are there all the way, each once, and end at the point in pairs if they do.
void expectTwoCurves(const Tacnode& t, double unit, double end, const ModelTolerance& tol) {
    const SurfaceIntersection& r = t.found;
    expectSound(r, *t.pipe.s, t.pipe.box, *t.ring.s, t.ring.box, tol.linear);
    EXPECT_LE(r.points.size(), 1u);
    int ends = 0;
    for (const Branch& b : r.branches) ends += (b.startPoint >= 0) + (b.endPoint >= 0);
    if (!r.points.empty()) {
        EXPECT_EQ(ends, r.points[0].onA.y > end * unit + tol.linear ? 4 : 2);
    }
    // Each passes every place along the pipe once.
    std::vector<double> places;
    for (const double at : {-1.5, -0.2, -5e-3, -2e-4, 3e-4, 6e-3, 0.3, 1.0, 2.2, 3.7}) {
        if (at > end) places.push_back(at * unit);
    }
    std::vector<int> passed(places.size(), 0);
    for (const Branch& b : r.branches) {
        constexpr int kSteps = 200;
        const auto along = [&](int i) {
            const double f = static_cast<double>(i) / kSteps;
            return b.onA.curve->evaluate(b.onA.start + (b.onA.end - b.onA.start) * f).y;
        };
        double before = along(0);
        for (int i = 1; i <= kSteps; ++i) {
            const double after = along(i);
            for (std::size_t k = 0; k < places.size(); ++k) {
                passed[k] += (before < places[k]) != (after < places[k]) ? 1 : 0;
            }
            before = after;
        }
    }
    for (std::size_t k = 0; k < places.size(); ++k) {
        EXPECT_EQ(passed[k], 2) << "at " << places[k];
    }
}

TEST(IntersectSingular, TwoCurvesThatTouchAtAPoint) {
    // Over a thousandth of the size to either side of the point rounding hides how the surfaces
    // stand to one another, and with it where the point is. The pipe's end or a seam may be there.
    const Vec3 x{1, 0, 0};
    const Vec3 y{0, 1, 0};
    const Vec3 down{0, 0, -1};
    struct Seams {
        const char* name;
        Vec3 pipe, ring;
    };
    const std::array<Seams, 3> seams = {{{"the pipe's seam along them", down, x},
                                         {"no seam by them", y, x},
                                         {"the ring's seam across them", down, y}}};
    const auto check = [&](unsigned seed, double unit, double end, const Seams& s,
                           bool may = false) {
        SCOPED_TRACE("seed " + std::to_string(seed) + ", unit " + std::to_string(unit) +
                     ", end at " + std::to_string(end * 1e6) + "e-6, " + s.name);
        const ModelTolerance tol{1.3e-6 * unit};
        const Frame f = Placing(seed).frame(5.0 * unit);
        const Tacnode t = tacnode(f, unit, end, s.pipe, s.ring, tol);
        if (may && !t.found.problem.empty()) {
            EXPECT_NE(t.found.problem.find("cannot be"), std::string::npos) << t.found.problem;
            return;
        }
        expectTwoCurves(t, unit, end, tol);
    };
    // Each of these once had a curve twice, or one cut short, or a bit past the pipe's end.
    for (const unsigned seed : {10u, 44u, 1030u, 1489u, 2332u}) check(seed, 1.0, 0.0, seams[0]);
    check(57, 1.0, -2.0, seams[2]);  // the point a little off the seam, for all one can tell
    for (unsigned seed = 1; seed <= 6; ++seed) {
        const double unit = std::array{1.0, 1e-3, 1e4}[seed % 3];
        for (const double end : {-2.0, -1e-3, -1e-5, -3e-6, 0.0, 3e-6, 1e-4, 1e-3, 0.01}) {
            for (const Seams& s : {seams[0], seams[1]}) check(seed, unit, end, s);
        }
        for (const double end : {-2.0, 0.0}) check(seed, unit, end, seams[2]);
        // The end so near that the two are hardly apart there: right, or refused.
        for (const double end : {-0.01, -3e-3}) {
            for (const Seams& s : {seams[0], seams[1]}) check(seed, unit, end, s, true);
        }
    }
}

TEST(IntersectSingular, TwoCurvesThatTouchByAnEdgeOfATightModel) {
    // At a tolerance their own bends clear within that stretch, an edge beside the point parts them
    // or not, by which side of it the point is on.
    const ModelTolerance tol{1e-7};
    for (const unsigned seed : {1u, 2u, 3u, 4u, 11u, 57u}) {
        SCOPED_TRACE("seed " + std::to_string(seed));
        for (const double end : {-2.0, -3e-3, 0.0, 1e-3}) {
            SCOPED_TRACE("end at " + std::to_string(end * 1e6) + "e-6");
            const Tacnode t =
                tacnode(Placing(seed).frame(5.0), 1.0, end, {0, 0, -1}, {1, 0, 0}, tol);
            expectTwoCurves(t, 1.0, end, tol);
            EXPECT_EQ(t.found.points.size(), end > 0.0 ? 0u : 1u);
        }
    }
}

TEST(IntersectSingular, CurvesThatCrossAtASmallAngle) {
    for (const double lean : {0.3, 0.03, 9e-3, 3e-3, 1e-3}) {
        SCOPED_TRACE(lean);
        const auto height = [&](double x, double y) { return y * y - lean * lean * x * x; };
        const Face ground = plane(Frame{});
        // Whole, and halved across them at the point.
        for (const bool half : {false, true}) {
            SCOPED_TRACE(half);
            const Face patch = graph(height, {half ? 0.0 : -1.0, 1.0}, {-0.5, 0.4});
            const SurfaceIntersection r = run(patch, ground);
            ASSERT_EQ(r.points.size(), 1u);
            EXPECT_LE(r.points[0].point.length(), 1e-6);
            EXPECT_EQ(r.branches.size(), half ? 2u : 4u);
            for (const Branch& b : r.branches) {
                EXPECT_NE(b.startPoint == 0, b.endPoint == 0);
                EXPECT_NEAR(lengthOf(b), std::sqrt(1.0 + lean * lean), 1e-6);
            }
        }
    }
}

TEST(IntersectSingular, ACuspIsNoCrossing) {
    // Two curves come to a cusp and end there: beyond it there is nothing. On these patches the
    // spine between them has a place at it, where they are as one.
    struct Patch {
        double back, side;
    };
    std::vector<Patch> patches = {{0.28, 0.7},  {0.205, 0.75}, {0.28, 0.75},
                                  {0.32, 0.75}, {0.14, 0.9},   {0.305, 0.9}};
    for (int i = 0; i < 8; ++i) patches.push_back({0.1 + 0.04 * i, i % 2 == 0 ? 0.75 : 0.9});
    int refused = 0;
    for (const Patch& p : patches) {
        for (const double way : {1.0, -1.0}) {
            SCOPED_TRACE(std::to_string(p.back) + ", " + std::to_string(way));
            const Interval along = way > 0.0 ? Interval{-p.back, 1.0} : Interval{-1.0, p.back};
            const auto height = [&](double x, double y) { return y * y - way * 0.5 * x * x * x; };
            const Face patch = graph(height, along, {-p.side, 0.9});
            const Face ground = plane(Frame{});
            const SurfaceIntersection r =
                intersect(patch.s, patch.box, ground.s, ground.box, ModelTolerance{}, general());
            // Which way rounding falls it cannot always be followed to.
            if (r.problem.starts_with("a branch cannot be followed")) {
                ++refused;
                continue;
            }
            expectSound(r, *patch.s, patch.box, *ground.s, ground.box, ModelTolerance{}.linear);
            ASSERT_EQ(r.points.size(), 1u);
            EXPECT_NEAR(r.points[0].point.x, 0.0, 1e-3);
            EXPECT_EQ(r.branches.size(), 2u);
            for (const Branch& b : r.branches) {
                EXPECT_NE(b.startPoint == 0, b.endPoint == 0);
                // A narrow patch ends at its side before it ends at x = 1.
                const Vec3 end = b.curve->evaluate(b.startPoint == 0 ? b.t1 : b.t0);
                const double far = std::min(1.0, std::cbrt(2.0 * p.side * p.side));
                EXPECT_NEAR(end.x, way * (end.y < 0.0 ? far : 1.0), 1e-6);
            }
        }
    }
    EXPECT_LE(refused, 2);
}

TEST(IntersectSingular, TwoCurvesBetweenTheSameTwoPoints) {
    // A patch over a plane that is nought along a line and along a shallow bend across it: the two
    // cross twice, and each of the short stretches between is one step.
    for (const double half : {0.3, 0.1, 0.03}) {
        SCOPED_TRACE(half);
        const Face patch =
            graph([&](double x, double y) { return y * (y - 0.5 * (x * x - half * half)); },
                  {-1, 1}, {-1, 1});
        const Face ground = plane(Frame{});
        const SurfaceIntersection r = run(patch, ground);
        EXPECT_EQ(r.points.size(), 2u);
        EXPECT_EQ(r.branches.size(), 6u);
        int between = 0;
        for (const Branch& b : r.branches) {
            if (b.startPoint < 0 || b.endPoint < 0) continue;
            ++between;
            EXPECT_NE(b.startPoint, b.endPoint);
        }
        EXPECT_EQ(between, 2);
    }
}

TEST(IntersectSingular, RingsOfOneSizeThatCrossOnTop) {
    // Two rings of one size that lie in a plane and overlap (a pattern of them): their curves cross
    // where the one's highest line crosses the other's, and there the separation curves as much one
    // way as the other. The branches were lost at the crossing ("a branch cannot be followed
    // past"), each of these in its own place.
    struct Pair {
        const char* name;
        Face one, other;
        double tolerance;
        std::size_t branches, points;
    };
    const auto ring = [](const Vec3& centre, const Vec3& x, double major, double minor,
                         const UvBox& range) {
        Face f = torus(Frame::fromAxis(centre, {0, 0, 1}, x), major, minor);
        f.box = range;
        return f;
    };
    const UvBox whole{0.0, kTwoPi, 0.0, kTwoPi};
    const Vec3 x{1, 0, 0};
    const std::vector<Pair> pairs = {
        {"two of four, 7.5 apart",
         ring(
             {72.5, 22.5, 30}, x, 4, 1,
             {3.4970138552455556, 9.0693567591136173, -1.4831004081147917e-10, 3.1415926536913013}),
         ring({72.5, 30, 30}, x, 4, 1, whole), 1.2596130358169527e-05, 7u, 2u},
        {"two of eight, 10.8 apart",
         ring({11.953471045168461, 14.688610566397355, 32.113828141529723}, x, 12.349223016646004,
              2.738847591486846,
              {-0.11705844665156638, 0.45357583092068826, 4.1210677291658451, 6.2831853073100108}),
         ring({33.598329295766455, 25.51103969169635, 32.113828141529723}, x, 12.349223016646004,
              2.738847591486846, whole),
         7.2341981577029231e-06, 4u, 1u},
        {"two of seven round a middle",
         ring({0, 20, 24}, x, 12.5, 2,
              {-0.34294639762110268, 3.8495982431166489, 6.7062526841935242, 12.98943799137311}),
         ring({23.212453570253842, 28.511314012945782, 24},
              {-0.22252093395631478, -0.97492791218182362, 0}, 12.5, 2, whole),
         8.8239194331326547e-06, 16u, 4u},
    };
    for (const Pair& pair : pairs) {
        SCOPED_TRACE(pair.name);
        ModelTolerance tolerance;
        tolerance.linear = pair.tolerance;
        const SurfaceIntersection r = run(pair.one, pair.other, tolerance);
        EXPECT_TRUE(r.problem.empty()) << r.problem;
        EXPECT_EQ(r.branches.size(), pair.branches);
        EXPECT_EQ(r.points.size(), pair.points);
        for (const auto& p : r.points) EXPECT_EQ(p.contact, Contact::Crossing);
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

TEST(IntersectSingular, ASeamPassedJustBeforeAPole) {
    // A small circle through a ball's pole comes to it beside the seam, and across it a hundredth
    // of the way out or nearer: two branches that meet there, neither of which runs on past it.
    const Face ball = sphere(at({0, 0, 0}, {0, 0, 1}), 1.5);
    const Frame& f = static_cast<const Sphere&>(*ball.s).frame();
    const Vec3 pole = f.origin + f.z * 1.5;
    for (const double round : {0.3, 0.7}) {  // the circle's angle at the ball's centre
        for (int i = -12; i <= 12; ++i) {
            SCOPED_TRACE(std::to_string(round) + ", " + std::to_string(i));
            const double aside = 0.005 * i;
            // The circle's centre is a quarter turn from the way it leaves the pole.
            const Vec3 to = f.x * -std::sin(aside) + f.y * std::cos(aside);
            const Vec3 centre = f.z * std::cos(round) + to * std::sin(round);
            const SurfaceIntersection r = run(ball, plane(at(pole, centre), 6.0));
            EXPECT_TRUE(r.problem.empty()) << r.problem;
            double length = 0.0;
            for (const Branch& b : r.branches) length += lengthOf(b);
            EXPECT_NEAR(length, kTwoPi * 1.5 * std::sin(round), 1e-3);
        }
    }
}

// ---- Where a wall and the round edge of the next one cross

namespace {

/// An upright wall of radius @p wall, and a round of radius @p ball that runs off level from the
/// wall's edge at @p corner, along it there, a quarter down over the wall's side: their middles are
/// on the far side, turned by @p turned. They cross at the corner, where both boxes end but for
/// what each goes on past it.
std::array<Face, 2> wallAndRound(const Vec3& corner, double turned, double wall, double ball,
                                 double wallPast, double roundPast) {
    const Vec3 out(-std::sin(turned), std::cos(turned), 0.0);
    const Vec3 on(std::cos(turned), std::sin(turned), 0.0);
    const Vec3 up = Vec3::UnitZ;
    Face a{std::make_shared<Cylinder>(Frame::fromAxis(corner - out * wall, up, out), wall), {}};
    a.box = {{-wallPast / wall, std::min(0.4, 3.0 / wall)}, {-5.0, 2.0}};
    const Vec3 middle = (out + up) * -std::sqrt(0.5);
    Face b{std::make_shared<Cylinder>(Frame::fromAxis(corner - out * ball, on, middle), ball), {}};
    // The wall runs on against `on`, as the round does along it.
    const double at = b.s->invert(corner).x;
    b.box = {{at, at + 0.5 * kPi}, {-roundPast, 2.0}};
    return {a, b};
}

}  // namespace

TEST(IntersectSingular, ACrossingAtTheCornerOfBothBoxes) {
    // The boxes share the corner and no more, but for what rounding makes of either's edges.
    Placing place(21);
    for (int i = 0; i < 150; ++i) {
        SCOPED_TRACE(i);
        const Vec3 corner(10 * place.unit(), 10 * place.unit(), 5 * place.unit());
        const double wall = std::pow(10.0, 1.0 + 1.5 * place.unit());
        const double ball = std::pow(10.0, -0.8 + 1.2 * place.unit());
        const auto rounding = [&] {
            const double sign = place.unit();
            return sign < -0.5 ? 0.0 : std::copysign(std::pow(10.0, -13 + 4 * place.unit()), sign);
        };
        const auto [a, b] =
            wallAndRound(corner, kPi * place.unit(), wall, ball, rounding(), rounding());
        for (const bool swapped : {false, true}) {
            const SurfaceIntersection r = swapped ? run(b, a) : run(a, b);
            EXPECT_EQ(r.problem, "");
            EXPECT_TRUE(r.branches.empty());
            for (const auto& p : r.points) EXPECT_LE((p.point - corner).length(), 1e-6);
        }
    }
}

TEST(IntersectSingular, BranchesInANarrowStripOfBothBoxes) {
    // They share a strip beside the corner, down to ten tolerances wide: the branch in it is there.
    for (const double strip : {1e-2, 1e-3, 1e-4, 1e-5}) {
        for (const double ball : {0.25, 1.0, 2.0}) {
            for (int i = 0; i < 8; ++i) {
                SCOPED_TRACE(std::to_string(strip) + ", " + std::to_string(ball) + ", " +
                             std::to_string(i));
                const Vec3 corner(3, -2, 1);
                const auto [a, b] = wallAndRound(
                    corner, 0.7 * i, 5.0, ball, i % 3 == 0 ? 0.0 : strip, i % 3 == 1 ? 0.0 : strip);
                const SurfaceIntersection r = run(a, b);
                EXPECT_EQ(r.problem, "");
                double length = 0.0;
                for (const Branch& branch : r.branches) length += lengthOf(branch);
                // z^2 / ball is x^2 / wall on it.
                const double wide = i % 3 == 2 ? 2.0 * strip : strip;
                EXPECT_NEAR(length, wide * std::hypot(1.0, std::sqrt(ball / 5.0)),
                            0.02 * wide + 2e-6);
            }
        }
    }
}

TEST(IntersectSingular, BoxesThatMeetAtOneCornerWhereTheSurfacesAreNearlyTangent) {
    // A leaning cylinder and one along y, that part by a hair's angle at the one corner their boxes
    // share, moved by what rounding leaves.
    const Vec3 lean(-0.099014754297667443, -0.099014754297667443, 0.9901475429766744);
    const Vec3 from(8.0294361527212459, 8.0294361527212459, -5.3941127694561146);
    const Vec3 seam(-0.70014004201400493, -0.70014004201400504, -0.140028008402801);
    const Vec3 corner(9.0900496, 7.0999752, 4.0995043);
    Face b = cylinder(Frame::fromAxis({8.0950124378879114, -7.0099256195800228, 4}, {0, 1, 0},
                                      {-0.67100532076094643, 0, -0.74145253355187846}),
                      1.0);
    b.box = {{2.4060288164379258, 3.8771564907729852}, {-0.090049628100911328, 14.10990086725784}};
    Placing place(5);
    for (int i = 0; i < 120; ++i) {
        SCOPED_TRACE(i);
        const double by = i % 6 == 0 ? 0.0 : std::pow(10.0, -15.0 + i % 6);
        const double x = by * place.unit();
        const double y = by * place.unit();
        const double z = by * place.unit();
        Face a = cylinder(Frame::fromAxis(from + Vec3(x, y, z), lean, seam), 2.0);
        a.box = {{2.3611450660313889, 3.9220402411481956},
                 {0.11519167366297932, 10.296551664191693}};
        const ModelTolerance tol{3e-6};
        const SurfaceIntersection r = i % 2 == 0 ? run(a, b, tol) : run(b, a, tol);
        EXPECT_EQ(r.problem, "");
        for (const Branch& branch : r.branches) EXPECT_LE(lengthOf(branch), 1e-4);
        for (const auto& p : r.points) EXPECT_LE((p.point - corner).length(), 1e-4);
    }
}

TEST(IntersectSingular, ACurveOfTouchingFoundJustPastItsBox) {
    // As in a pocket's floor rounded by a ball a fifth as round as its corner: the place that is
    // found first is past the wall's box, by less than the tolerance.
    const Face wall{
        std::make_shared<Cylinder>(
            Frame::fromAxis({3.1171648690594655, -0.39823347319726554, 3.0}, {0.0, 0.0, 1.0},
                            {0.81720227816358137, -0.57635096648158102, 0.0}),
            0.90550514607254939),
        {{0.0, 0.7245433986026244}, {0.0, 7.0}}};
    const Face round{
        std::make_shared<Cylinder>(
            Frame::fromAxis({1.5877390252532506, -3.8577185504170548, 3.1614778621290158},
                            {0.57635096648158068, 0.81720227816358182, 0.0},
                            {-0.57784927249056406, 0.40754167674254627, 0.70710678118654757}),
            0.16147786212901569),
        {{2.3561944901923448, 3.9269908169872427}, {-1.2797562265056254e-16, 3.7085851496165469}}};
    for (const double tolerance : {1e-6, 2e-6, 5.7e-6, 5.744562646538028e-6, 6e-6, 1e-5}) {
        SCOPED_TRACE(tolerance);
        ModelTolerance tol;
        tol.linear = tolerance;
        EXPECT_EQ(run(wall, round, tol).problem, "");
        EXPECT_EQ(run(round, wall, tol).problem, "");
    }
}

// The surface between a wall and the band of a ball that rolls round its foot: a saddle and its
// tangent plane, which meet at a corner of both boxes only. The saddle's box is to start at a knot,
// and starts beside it by what the place it was found from is off. A box that starts a few hundred
// roundings before the knot once left a piece that runs any way at all for all the subdivision
// knows, and took all that is allowed.
TEST(IntersectSingular, ABoxThatStartsJustBesideAKnot) {
    const Frame f = Frame::fromAxis({9.0, 19.0, 5.0}, {1.0, 2.0, 2.0}, {0.0, 0.3, 1.0});
    // z = (v^2 - u^2) / 2 for u and v from -1 to 1, with a knot at u = 0.
    const std::vector<double> u{-1.0, -0.5, 0.5, 1.0};
    const std::vector<double> uu{1.0, 0.0, 0.0, 1.0};
    const std::vector<double> v{-1.0, 0.0, 1.0};
    const std::vector<double> vv{1.0, -1.0, 1.0};
    std::vector<std::vector<Vec3>> points;
    for (std::size_t i = 0; i < u.size(); ++i) {
        points.emplace_back();
        for (std::size_t j = 0; j < v.size(); ++j) {
            points.back().push_back(f.origin + f.x * u[i] + f.y * v[j] +
                                    f.z * ((vv[j] - uu[i]) / 2));
        }
    }
    const auto saddle = std::make_shared<NurbsSurface>(
        points, std::vector<std::vector<double>>(4, std::vector<double>(3, 1.0)),
        std::vector<double>{-1, -1, -1, 0, 1, 1, 1}, std::vector<double>{-1, -1, -1, 1, 1, 1}, 2,
        2);
    const Face flat = plane(f);
    const ModelTolerance tol;
    for (double gap = 1e-15; gap < 1e-7; gap *= std::sqrt(10.0)) {
        for (const bool after : {false, true}) {
            SCOPED_TRACE(std::to_string(std::log10(gap)) + (after ? " after" : " before"));
            const SurfaceIntersection r =
                intersect(saddle, {{after ? gap : -gap, 1.0}, {0.0, 1.0}}, flat.s,
                          {{-5.0, 0.0}, {-5.0, 5.0}}, tol, general());
            EXPECT_EQ(r.problem, "");
            EXPECT_TRUE(r.branches.empty());
            ASSERT_EQ(r.points.size(), 1u);
            EXPECT_LT(r.points[0].point.distanceTo(f.origin), tol.linear);
        }
    }
}

// So far from the origin that a strip a few hundred roundings wide is wider than the tolerance:
// what crosses the surface in it is still found.
TEST(IntersectSingular, AStripBesideAKnotFarFromTheOrigin) {
    const Frame f = Frame::fromAxis({3e5, 2e5, -1e5}, {1.0, 2.0, 2.0}, {0.0, 0.3, 1.0});
    const std::vector<double> u{-1.0, -0.5, 0.5, 1.0};
    std::vector<std::vector<Vec3>> points;
    for (const double x : u) points.push_back({f.origin + f.x * x - f.y, f.origin + f.x * x + f.y});
    const auto sheet = std::make_shared<NurbsSurface>(
        points, std::vector<std::vector<double>>(4, std::vector<double>(2, 1.0)),
        std::vector<double>{-1, -1, -1, 0, 1, 1, 1}, std::vector<double>{-1, -1, 1, 1}, 2, 1);
    const ModelTolerance tol{1e-8, 1e-10};
    const double strip = 4e-7;
    const UvBox box{{-strip, 1.0}, {-1.0, 1.0}};
    const Vec3 through = f.origin - f.x * (strip / 2);
    const auto line = std::make_shared<hz::geo::LineCurve>(through, f.z);
    const auto with = intersect(*line, {-1.0, 1.0}, sheet, box, tol, general());
    EXPECT_EQ(with.problem, "");
    EXPECT_EQ(with.points.size(), 1u);
    const Face wall = plane(at(through, f.x), 5.0);
    const SurfaceIntersection r = intersect(sheet, box, wall.s, wall.box, tol, general());
    EXPECT_EQ(r.problem, "");
    EXPECT_EQ(r.branches.size(), 1u);
}
