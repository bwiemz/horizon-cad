// Surfaces placed as models place them, on round numbers and along the axes (exact kernel, stage
// 4): there the seams, the poles and the apexes lie on the intersection itself, and a touching
// starts or ends just where a face does. The general path against the closed forms where there is
// one, and what is known of the curve where there is none.

#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <memory>
#include <numbers>
#include <random>
#include <string>
#include <vector>

#include "IntersectCases.h"
#include "horizon/geometry/surfaces/IsoCurve.h"

namespace {

using hz::geo::intersect::intersect;
using namespace hz::test;

/// How many branches of the contact there are, and their length.
struct Total {
    std::size_t branches = 0;
    double length = 0.0;
};

Total totalOf(const SurfaceIntersection& r, Contact contact) {
    Total t;
    for (const Branch& b : r.branches) {
        if (b.contact != contact) continue;
        ++t.branches;
        t.length += lengthOf(b);
    }
    return t;
}

/// The surface over a window of its turns: u from @p from for @p turn.
Face window(Face f, double from, double turn) {
    f.box.u = {from, from + turn};
    return f;
}

const Vec3 kX{1, 0, 0};
const Vec3 kY{0, 1, 0};
const Vec3 kZ{0, 0, 1};

}  // namespace

TEST(IntersectAligned, ABranchAlongASeamIsFoundOnce) {
    // A plane through a torus's axis cuts it in the circle its u seam runs along, and one square
    // to the axis through its middle in the circle of its v seam; a plane through a cylinder's
    // axis cuts it along its seam. The seam's two ends in the box are one curve.
    const ModelTolerance tol;
    const Frame f = Frame::fromAxis({-1, 1, 0.5}, kZ, kX);
    const std::vector<Case> cases = {
        {"along the torus's u seam", plane(Frame::fromAxis({-1, 1, 1.5}, kY * -1.0, kZ), 3.0),
         torus(f, 1.0, 0.5)},
        {"cut short by the plane's edge",
         plane(Frame::fromAxis({0, -1, 2}, (kX + kY) * std::sqrt(0.5), kZ * -1.0), 3.0),
         torus(
             Frame::fromAxis({0, -1, 0.5}, (kX + kY) * std::sqrt(0.5), (kX - kY) * std::sqrt(0.5)),
             2.0, 1.0)},
        {"along the torus's v seam", plane(Frame::fromAxis({0, 0, 0.5}, kZ, kX), 4.0),
         torus(f, 1.0, 0.5)},
        {"along the cylinder's seam", plane(Frame::fromAxis({-1, 1, 0}, kY, kX), 4.0),
         cylinder(f, 1.0, 2.0)},
    };
    for (const Case& c : cases) {
        SCOPED_TRACE(c.name);
        const SurfaceIntersection want = intersect(c.a.s, c.a.box, c.b.s, c.b.box, tol);
        ASSERT_TRUE(want.problem.empty()) << want.problem;
        ASSERT_FALSE(want.branches.empty());
        expectSame(run(c.a, c.b), want, tol.linear);
        expectSame(run(asNurbs(c.a), asNurbs(c.b)), want, tol.linear);
    }
}

TEST(IntersectAligned, ALoopThatOnlyTouchesASeamCloses) {
    // Each loop meets a seam at one place and does not pass it: it is one closed branch, and
    // marching it ends.
    const Face ring = torus(Frame::fromAxis({0, -0.5, 1}, kX * -1.0, kZ), 1.0, 0.5);
    const Face pipe = cylinder(Frame::fromAxis({0.5, 1, 1}, kZ, kX * -1.0), 0.5, 2.0);
    const SurfaceIntersection one = run(ring, pipe);
    ASSERT_EQ(one.branches.size(), 1u);
    EXPECT_TRUE(one.branches[0].closed);
    EXPECT_NEAR(lengthOf(one.branches[0]), 4.47632, 1e-2);

    const Face larger = torus(Frame::fromAxis({0.5, 1, 1.5}, kX, kZ), 1.5, 0.5);
    const Face across = cylinder(Frame::fromAxis({0, 1.5, 1.5}, kZ * -1.0, kX * -1.0), 0.5, 2.0);
    const SurfaceIntersection two = run(larger, across);
    ASSERT_EQ(two.branches.size(), 2u);
    for (const Branch& b : two.branches) {
        EXPECT_TRUE(b.closed);
        EXPECT_NEAR(lengthOf(b), 4.72752, 1e-2);
    }

    const Face ball = asNurbs(sphere(Frame::fromAxis({1, -1, 0.5}, kY, kX), 1.0));
    const Face round =
        asNurbs(cylinder(Frame::fromAxis({2, 0, -0.5}, kY, (kX + kZ) * std::sqrt(0.5)), 1.0, 2.0));
    const SurfaceIntersection bite = run(ball, round);
    ASSERT_EQ(bite.branches.size(), 1u);
    EXPECT_TRUE(bite.branches[0].closed);
}

TEST(IntersectAligned, ACurveThatCrossesItselfAtAPole) {
    // Viviani's figure of eight at a B-spline sphere's pole, moved about: whether the pole is
    // found to be the place it crosses itself must not hang on the last places of a number.
    std::mt19937 random(20);
    const Uniform along(-3.0, 3.0);
    for (int i = 0; i < 24; ++i) {
        SCOPED_TRACE(i);
        const Vec3 z = Vec3{along(random), along(random), along(random) + 0.1};
        const Frame f = at({along(random), along(random), along(random)}, z / z.length());
        const Face ball = asNurbs(sphere(Frame::fromAxis(f.origin, f.x, f.z * -1.0), 2.0));
        const Face pipe = asNurbs(cylinder(Frame::fromAxis(f.origin + f.x, f.z, f.x), 1.0));
        const SurfaceIntersection r = run(ball, pipe);
        ASSERT_EQ(r.points.size(), 1u);
        EXPECT_EQ(r.points[0].contact, Contact::Crossing);
        EXPECT_LE((r.points[0].point - (f.origin + f.x * 2.0)).length(), 1e-9);
        int ends = 0;
        for (const Branch& b : r.branches) {
            ends += (b.startPoint == 0 ? 1 : 0) + (b.endPoint == 0 ? 1 : 0);
        }
        EXPECT_EQ(ends, 4);
        EXPECT_NEAR(totalOf(r, Contact::Crossing).length, 15.280792, 1e-3);
    }
}

TEST(IntersectAligned, APoleOnTheOtherFacesEdge) {
    // A cylinder that ends in a plane through a ball's centre and touches its poles' line: the
    // curve passes the pole just where the cylinder ends.
    for (const bool nurbs : {false, true}) {
        SCOPED_TRACE(nurbs);
        const Face ball = sphere(Frame::fromAxis({-0.5, 0, 0.5}, kZ, kY), 2.0);
        const Face pipe = cylinder(Frame::fromAxis({1.5, 0, -0.5}, kX, kY), 1.0, 2.0);
        const SurfaceIntersection r = run(nurbs ? asNurbs(ball) : ball, pipe);
        const Total crossing = totalOf(r, Contact::Crossing);
        EXPECT_NEAR(crossing.length, 5.52418 + 2.11619, 1e-2);
        double least = 1e300;
        for (const Branch& b : r.branches) {
            least = std::min(least, distanceTo(b, Vec3{-0.5, 0, -1.5}));
        }
        EXPECT_LE(least, ModelTolerance{}.linear);
    }
}

TEST(IntersectAligned, ASphereThroughAConesApex) {
    // Out of the apex and back to it on one nappe, and from it round the other and back.
    const Face horn = cone(Frame::fromAxis({-0.5, 0, 0}, kZ, kY), 1.0, kPi / 4, -1.5, 2.0);
    const Face ball = sphere(Frame::fromAxis({0, 1, 0}, (kY + kZ) * std::sqrt(0.5), kX), 1.5);
    const SurfaceIntersection r = run(horn, ball);
    ASSERT_EQ(r.points.size(), 1u);
    EXPECT_LE((r.points[0].point - Vec3{-0.5, 0, -1}).length(), 1e-9);
    int ends = 0;
    for (const Branch& b : r.branches) {
        ends += (b.startPoint == 0 ? 1 : 0) + (b.endPoint == 0 ? 1 : 0);
    }
    EXPECT_EQ(ends, 4);
    EXPECT_NEAR(totalOf(r, Contact::Crossing).length, 3.78554 + 5.75099 + 0.35422, 2e-2);
}

TEST(IntersectAligned, ATouchingCircleThatOtherBranchesRunBeside) {
    // An elbow and the pipe it leaves touch along the pipe's end circle, and past it cross in two
    // branches that come close to that circle: neither the touching nor the crossings hide the
    // other.
    const Face elbow = window(
        torus(Frame::fromAxis({2, 2, -0.5}, kY * -1.0, (kX + kZ) * std::sqrt(0.5)), 2.0, 1.0), 0.0,
        kPi);
    const Face pipe = cylinder(Frame::fromAxis({0, 2, 0}, kZ * -1.0, kY * -1.0), 1.0, 2.0);
    const SurfaceIntersection r = run(elbow, pipe);
    const Total touching = totalOf(r, Contact::Touching);
    const Total crossing = totalOf(r, Contact::Crossing);
    EXPECT_NEAR(touching.length, kTwoPi, 1e-3);
    EXPECT_EQ(r.points.size(), 2u);
    EXPECT_EQ(crossing.branches, 4u);  // each of the two in two, from where it meets the circle
    EXPECT_NEAR(crossing.length, 2 * 4.25137, 1e-2);
}

TEST(IntersectAligned, ABranchThatGrazesAnEdgeRunsForward) {
    // A curve that touches a box's edge to the fourth order is within the tolerance of it for a
    // hundredth of the size on either side, and one runs into an edge where the surfaces are
    // tangent. What is cut off there keeps to both surfaces, and does not turn back.
    const double half = std::numbers::pi / 4.0;
    const auto pipe = [](const Frame& f, double radius, double length) {
        return Face{std::make_shared<Cylinder>(f, radius), {{0.0, kTwoPi}, {0.0, length}}};
    };
    struct Pair {
        const char* name;
        Face a, b;
        double tolerance;
    };
    const std::vector<Pair> pairs = {
        {"a box's side through a ring's top, touched by the side's edge",
         {std::make_shared<Plane>(Frame::fromAxis({1, 6, 3}, kX * -1.0, kY)),
          {{-3.0, 0.0}, {-3.0, 0.0}}},
         torus(Frame::fromAxis({3, 2, 4}, kY * -1.0, kX * -1.0), 2.0, 1.0),
         9.8488578017961034e-07},
        {"the same, by its other edge",
         {std::make_shared<Plane>(Frame::fromAxis({0, 4, 1}, kX * -1.0, kY)),
          {{-3.0, 0.0}, {-2.0, 0.0}}},
         torus(Frame::fromAxis({2, 3, 0}, kZ, kX), 2.0, 1.0),
         9.3808315196468587e-07},
        {"a pin's end through a rod's side", pipe(Frame::fromAxis({3, 1, 3}, kZ, kX), 1.0, 4.0),
         pipe(Frame::fromAxis({1, 2, 0}, kX, kZ), 3.0, 3.0), 1.2041594578792296e-06},
        {"a rod's side through a cone's end",
         pipe(Frame::fromAxis({4, 1, 1}, kX * -1.0, kZ), 1.0, 3.0),
         {std::make_shared<Cone>(Frame::fromAxis({3, 0, 2}, kZ, kX * -1.0), 1.0, half),
          {{0.0, kTwoPi}, {0.0, 1.0}}},
         6.4031242374328485e-07},
        {"a rod whose end is where it is tangent to a ring",
         pipe(Frame::fromAxis({2, 4, 3}, kX, kZ * -1.0), 4.0, 4.0),
         torus(Frame::fromAxis({2, 2, 0}, kY * -1.0, kX), 3.0, 2.0), 1.7549928774784244e-06},
    };
    for (const Pair& p : pairs) {
        SCOPED_TRACE(p.name);
        ModelTolerance tolerance;
        tolerance.linear = p.tolerance;
        const SurfaceIntersection r = run(p.a, p.b, tolerance);
        ASSERT_FALSE(r.branches.empty());
        for (const Branch& b : r.branches) {
            const Vec3 chord = b.curve->evaluate(b.t1) - b.curve->evaluate(b.t0);
            if (b.closed || chord.length() > 0.1) continue;
            EXPECT_GT(b.curve->derivatives(b.t0).d1.dot(chord), 0.0);
            EXPECT_GT(b.curve->derivatives(b.t1).d1.dot(chord), 0.0);
        }
    }
}

TEST(IntersectAligned, ACircleThatTouchesASeamMidway) {
    // Two balls' circle touches the seam of the one at just the middle of the piece it is cut into:
    // the side of the seam it is on is that of the rest of it.
    ModelTolerance tolerance;
    tolerance.linear = 7e-7;
    const Face a = sphere(Frame::fromAxis({0, 4, 1}, kX * -1.0, kY * -1.0), 2.0);
    const Face b = sphere(Frame::fromAxis({0, 1, 3}, kX, kY), 3.0);
    for (const bool closed : {false, true}) {
        SCOPED_TRACE(closed);
        Options options = general();
        options.closedForms = closed;
        const SurfaceIntersection r =
            hz::geo::intersect::intersect(a.s, a.box, b.s, b.box, tolerance, options);
        expectSound(r, *a.s, a.box, *b.s, b.box, tolerance.linear);
        EXPECT_NEAR(totalOf(r, Contact::Crossing).length, kTwoPi * std::sqrt(4.0 - 16.0 / 13.0),
                    1e-2);
    }
}

TEST(IntersectAligned, APipeEndToEndWithItsElbow) {
    // They share the one circle, where each ends.
    const Face pipe = {std::make_shared<Cylinder>(Frame::fromAxis({0, 0, 0}, kZ, kX), 1.0),
                       {{0.0, kTwoPi}, {-4.0, 0.0}}};
    const Face elbow =
        window(torus(Frame::fromAxis({3, 0, 0}, kY, kX * -1.0), 3.0, 1.0), 0.0, 0.5 * kPi);
    for (const bool nurbs : {false, true}) {
        SCOPED_TRACE(nurbs);
        const SurfaceIntersection r = nurbs ? run(asNurbs(pipe), asNurbs(elbow)) : run(pipe, elbow);
        EXPECT_NEAR(totalOf(r, Contact::Touching).length, kTwoPi, 1e-3);
        EXPECT_EQ(totalOf(r, Contact::Crossing).branches, 0u);
        for (const Branch& b : r.branches) {
            for (int i = 0; i <= 16; ++i) {
                const Vec3 p = b.curve->evaluate(b.t0 + (b.t1 - b.t0) * i / 16.0);
                EXPECT_LE(std::abs(p.z), 1e-6);
                EXPECT_LE(std::abs(std::hypot(p.x, p.y) - 1.0), 1e-6);
            }
        }
    }
}

TEST(IntersectAligned, ABallInATubeWithItsPolesOnTheSeam) {
    // A ball as wide as the elbow it sits in touches it all round. The elbow ends where the ball's
    // poles are, so only half of that circle is on it.
    const Face elbow =
        window(torus(Frame::fromAxis({1, -0.5, 0}, kZ * -1.0, kX), 2.0, 1.0), 1.5 * kPi, kPi);
    const Face ball = asNurbs(sphere(Frame::fromAxis({1, 1.5, 0}, kZ, kY), 1.0));
    const SurfaceIntersection r = run(elbow, ball);
    EXPECT_TRUE(r.points.empty());
    EXPECT_NEAR(totalOf(r, Contact::Touching).length, kTwoPi, 1e-3);
    EXPECT_EQ(totalOf(r, Contact::Crossing).branches, 0u);
}

TEST(IntersectAligned, TouchingAtTheCornerOfAWindow) {
    // The torus's window ends just where it touches the other: one point, whichever path.
    const Face a =
        window(torus(Frame::fromAxis({0, 0, 0}, (kX + kY) * std::sqrt(0.5), kZ * -1.0), 1.0, 0.5),
               kPi, 0.5 * kPi);
    const Face b = window(torus(Frame::fromAxis({2, 2, 0}, kZ * -1.0, kX), 1.5, 1.0), 0.0, kPi);
    for (const bool nurbs : {false, true}) {
        SCOPED_TRACE(nurbs);
        const SurfaceIntersection r = run(a, nurbs ? asNurbs(b) : b);
        EXPECT_TRUE(r.branches.empty());
        ASSERT_EQ(r.points.size(), 1u);
        EXPECT_EQ(r.points[0].contact, Contact::Touching);
    }
}

TEST(IntersectAligned, ACurveThatCrossesItselfOnASeam) {
    // A pipe against a ring from within, touching it at two places on the pipe's seam: the curve
    // crosses itself at both, and four of its branches end at each.
    const Face ring = torus(Frame::fromAxis({0.5, 1, 0.5}, kX, kY), 1.0, 0.5);
    const Face pipe = cylinder(Frame::fromAxis({0, 2, 0}, kY * -1.0, kX), 1.0, 2.0);
    const SurfaceIntersection r = run(ring, pipe);
    ASSERT_EQ(r.points.size(), 2u);
    for (std::size_t i = 0; i < r.points.size(); ++i) {
        const Vec3 p = r.points[i].point;
        EXPECT_EQ(r.points[i].contact, Contact::Crossing);
        EXPECT_LE(
            (p - Vec3{1, p.y < 1.0 ? 1.0 - std::sqrt(0.75) : 1.0 + std::sqrt(0.75), 0}).length(),
            1e-8);
        int ends = 0;
        for (const Branch& b : r.branches) {
            ends += (b.startPoint == static_cast<int>(i) ? 1 : 0) +
                    (b.endPoint == static_cast<int>(i) ? 1 : 0);
        }
        EXPECT_EQ(ends, 4);
    }
}

TEST(IntersectAligned, AnArcFromPoleToPoleIsFoundOnce) {
    // The plane ends just at the sphere's axis: half a circle, from one pole to the other.
    const ModelTolerance tol;
    const Face wall = plane(Frame::fromAxis({0, 0, -1}, kX * -1.0, kZ * -1.0), 3.0);
    const Face ball = sphere(Frame::fromAxis({0, 1, 2}, kY, kX), 0.5);
    const SurfaceIntersection want = intersect(wall.s, wall.box, ball.s, ball.box, tol);
    ASSERT_EQ(want.branches.size(), 1u);
    expectSame(run(wall, ball), want, tol.linear);
    expectSame(run(wall, asNurbs(ball)), want, tol.linear);
}

TEST(IntersectAligned, TwoPolesAtOnePoint) {
    // The two spheres' curve passes a pole of each at the same place; a cone's apex is on a
    // sphere's pole.
    const ModelTolerance tol;
    const Face a = sphere(Frame::fromAxis({1.5, 0, 0}, kX * -1.0, kZ), 1.0);
    const Face b = sphere(Frame::fromAxis({0.5, 0, -1}, kZ * -1.0, kX * -1.0), 1.0);
    const SurfaceIntersection want = intersect(a.s, a.box, b.s, b.box, tol);
    ASSERT_EQ(want.branches.size(), 1u);
    expectSame(run(a, b), want, tol.linear);
    expectSame(run(asNurbs(a), asNurbs(b)), want, tol.linear);

    const Face horn =
        cone(Frame::fromAxis({2, 0, -1}, kY * -1.0, kX * -1.0), 1.0, kPi / 4, -1.0, 2.0);
    const Face ball = sphere(Frame::fromAxis({2, 1, 0}, kZ * -1.0, kY * -1.0), 1.0);
    for (const bool nurbs : {false, true}) {
        SCOPED_TRACE(nurbs);
        const SurfaceIntersection r = run(horn, nurbs ? asNurbs(ball) : ball);
        ASSERT_EQ(r.points.size(), 1u);
        EXPECT_LE((r.points[0].point - Vec3{2, 1, -1}).length(), 1e-9);
        EXPECT_FALSE(r.branches.empty());
    }
}

TEST(IntersectAligned, ATouchingCircleThatEndsAtAPole) {
    // Three quarters of a ball in its tube, cut where its poles are: the touching circle runs from
    // one to the other round the part that is there, and past them leaves the ball at once.
    const Face ball =
        window(sphere(Frame::fromAxis({0, -1, 0.5}, kY * -1.0, (kX + kZ) * std::sqrt(0.5)), 1.5),
               0.0, 1.5 * kPi);
    const Face tube = cylinder(Frame::fromAxis({0, -1, 0}, kZ * -1.0, kX), 1.5, 2.0);
    const SurfaceIntersection half = run(ball, tube);
    EXPECT_NEAR(totalOf(half, Contact::Touching).length, 1.5 * kPi, 1e-3);
    EXPECT_EQ(totalOf(half, Contact::Crossing).branches, 0u);

    // A tube's own end round a ball, through both poles of its B-spline form.
    const Face round = asNurbs(sphere(Frame::fromAxis({0, 0, 0}, kY * -1.0, kX * -1.0), 1.0));
    const Face open =
        window(cylinder(Frame::fromAxis({2, 0, 0}, kX, (kY + kZ) * std::sqrt(0.5)), 1.0, 2.0),
               1.5 * kPi, 1.5 * kPi);
    const SurfaceIntersection rim = run(round, open);
    EXPECT_NEAR(totalOf(rim, Contact::Touching).length, 1.5 * kPi, 1e-3);
}

TEST(IntersectAligned, AnApexOnAnEdge) {
    // The cone's apex is on the cylinder's end circle: a point, not a stretch of the circle as
    // long as the tolerance.
    const Face pipe = asNurbs(cylinder(Frame::fromAxis({0, 0, 0}, kY * -1.0, kZ), 2.0, 2.0));
    const Face horn = asNurbs(
        window(cone(Frame::fromAxis({1, 2, 0}, kX * -1.0, kZ * -1.0), 1.0, kPi / 4, -1.0, 2.0),
               0.5 * kPi, kPi));
    const SurfaceIntersection r = run(pipe, horn);
    ASSERT_EQ(r.points.size(), 1u);
    EXPECT_LE((r.points[0].point - Vec3{2, 2, 0}).length(), 1e-7);
}

TEST(IntersectAligned, ABallInTheEndOfAnElbow) {
    // The elbow's end circle lies on the ball and passes both its poles, at places that divide it
    // evenly: it is cut there and nowhere beside. The ball touches the elbow along that circle.
    const ModelTolerance tol;
    const Face ball = sphere(Frame::fromAxis({0, 0, 0}, kZ, kX), 0.5);
    const Face elbow =
        window(torus(Frame::fromAxis({-1, 0, 0}, kZ, kX * -1.0), 1.0, 0.5), kPi, kPi);
    for (const Face& b : {ball, asNurbs(ball)}) {
        for (const Face& e : {elbow, asNurbs(elbow)}) {
            const auto end = hz::geo::isoCurve(*e.s, true, kPi);
            ASSERT_TRUE(end);
            const auto r = intersect(*end, e.box.v, b.s, b.box, tol);
            EXPECT_TRUE(r.problem.empty()) << r.problem;
            EXPECT_TRUE(r.points.empty());
            double length = 0.0;
            for (const auto& o : r.overlaps) {
                EXPECT_GT(o.t1 - o.t0, 0.1);
                length += o.t1 - o.t0;
            }
            EXPECT_NEAR(length, kTwoPi, 1e-9);
            EXPECT_NEAR(totalOf(run(b, e), Contact::Touching).length, kPi, 1e-4);
        }
    }
}

TEST(IntersectAligned, ACornerTheCurveGrazes) {
    // The small pipe's window ends where it touches the plane of the large one's end: their curve
    // passes the corner there within the tolerance of both edges. What is given of it, if any, is
    // no farther from either surface than it says, where a B-spline surface ends too.
    const Face large = asNurbs(cylinder(Frame::fromAxis({1, 1.5, -0.5}, kZ * -1.0, kY), 2.0, 2.0));
    const Face small =
        asNurbs(window(cylinder(Frame::fromAxis({-1, 2, 2}, (kX + kY) * std::sqrt(0.5),
                                                (kY - kX) * std::sqrt(0.5)),
                                0.5, 2.0),
                       0.5 * kPi, kPi));
    const SurfaceIntersection r = run(large, small);
    EXPECT_LE(r.branches.size(), 1u);
    for (const Branch& b : r.branches) EXPECT_LE(lengthOf(b), 1e-6);
}

TEST(IntersectAligned, ACirclesPcurveBesideAPoleKeepsToTheTolerance) {
    // Two spheres whose circle passes a pole of one of them.
    const ModelTolerance tol;
    const std::vector<Case> cases = {
        {"at its lowest",
         sphere(Frame::fromAxis({0, 0, -1}, (kX + kY) * std::sqrt(0.5), (kY - kX) * std::sqrt(0.5)),
                1.5),
         sphere(Frame::fromAxis({0.5, -1, 1.5}, kZ, kY), 1.5)},
        {"aside", sphere(Frame::fromAxis({-1, 1.5, 0}, kX, (kY + kZ) * std::sqrt(0.5)), 1.0),
         sphere(Frame::fromAxis({0, 1.5, 2}, (kX + kY) * std::sqrt(0.5), kZ * -1.0), 2.0)},
    };
    for (const Case& c : cases) {
        SCOPED_TRACE(c.name);
        const SurfaceIntersection r = intersect(c.a.s, c.a.box, c.b.s, c.b.box, tol);
        expectSound(r, *c.a.s, c.a.box, *c.b.s, c.b.box, tol.linear);
        EXPECT_FALSE(r.branches.empty());
        for (const Branch& b : r.branches) EXPECT_LE(b.tolerance, tol.linear);
    }
}

TEST(IntersectAligned, AConesWholeEdgeInsideATorus) {
    // The cone's end circle touches the torus from within at two places and is deepest in it half
    // way between, where its polynomial has a triple critical point: that is no place they meet.
    const Face ring =
        torus(Frame::fromAxis({2, -0.5, 0}, kX * -1.0, (kY + kZ) * std::sqrt(0.5)), 1.0, 0.5);
    const Face horn = cone(Frame::fromAxis({2, 0, 0}, kY, kZ * -1.0), 1.0, kPi / 4);
    // Whichever way the height was rounded.
    for (const double height : {-1.5, -1.5000000000000002, -1.5000000000000004}) {
        SCOPED_TRACE(height);
        const auto circle = hz::geo::isoCurve(*horn.s, false, height);
        ASSERT_TRUE(circle);
        const auto r = intersect(*circle, {0.0, kTwoPi}, ring.s, ring.box, ModelTolerance{});
        EXPECT_TRUE(r.problem.empty()) << r.problem;
        ASSERT_EQ(r.points.size(), 2u);
        for (const auto& p : r.points) {
            EXPECT_EQ(p.contact, Contact::Touching);
            EXPECT_NEAR(std::abs(p.point.x - 2.0), 0.5, 1e-9);
        }
    }
}
