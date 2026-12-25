// Surfaces that touch along a curve, and surfaces that are one over a part of them, by the general
// path (exact kernel, stage 4).

#include <gtest/gtest.h>

#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <memory>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#include "../TimeLimits.h"
#include "IntersectCases.h"
#include "intersect/TouchingRule.h"

namespace {

using hz::geo::Interval;
using hz::geo::intersect::intersect;
using hz::geo::intersect::Overlap;
using namespace hz::test;

const double kTol = ModelTolerance{}.linear;

/// A frame turned @p turn about @p z from one with the origin @p o.
Frame turned(const Vec3& o, const Vec3& z, double turn) {
    const Frame f = at(o, z);
    return Frame::fromAxis(o, z, f.x * std::cos(turn) + f.y * std::sin(turn));
}

/// The pair by its closed form, checked too.
SurfaceIntersection closedForm(const Face& a, const Face& b) {
    SurfaceIntersection r = intersect(a.s, a.box, b.s, b.box, ModelTolerance{});
    expectSound(r, *a.s, a.box, *b.s, b.box, kTol);
    return r;
}

double length(const SurfaceIntersection& r) {
    double sum = 0.0;
    for (const Branch& b : r.branches) sum += lengthOf(b);
    return sum;
}

/// Every branch of either lies within @p tol of the other's, and they are as long: the same curves,
/// wherever the operands' seams part them.
void expectSameCurves(const SurfaceIntersection& r, const SurfaceIntersection& want, double tol) {
    ASSERT_FALSE(r.branches.empty());
    ASSERT_FALSE(want.branches.empty());
    EXPECT_NEAR(length(r), length(want), 1e-5 * length(want));
    const auto near = [&](const SurfaceIntersection& from, const SurfaceIntersection& to) {
        for (const Branch& b : from.branches) {
            for (int i = 0; i <= 64; ++i) {
                const Vec3 p = b.curve->evaluate(b.t0 + (b.t1 - b.t0) * i / 64.0);
                double least = 1e300;
                for (const Branch& w : to.branches) least = std::min(least, distanceTo(w, p));
                EXPECT_LE(least, tol) << i;
            }
        }
    };
    near(r, want);
    near(want, r);
}

/// A bicubic patch over x in [0, 1] and y in [-1, 1], @p across y^2 / 2 high, level along x up to
/// 0.5 and past it off by @p beyond (x - 0.5)^3.
Face trough(double across, double beyond, double lift) {
    const std::array<double, 5> xs = {0.0, 1.0 / 6.0, 0.5, 5.0 / 6.0, 1.0};
    std::vector<std::vector<Vec3>> net;
    std::vector<std::vector<double>> weights;
    for (std::size_t i = 0; i < xs.size(); ++i) {
        net.emplace_back();
        weights.emplace_back(4, 1.0);
        for (int j = 0; j < 4; ++j) {
            const double squared = j == 0 || j == 3 ? 1.0 : -1.0 / 3.0;  // y^2's ordinates
            const double cubed = i == 4 ? 0.125 : 0.0;
            net.back().push_back(
                {xs[i], -1.0 + 2.0 * j / 3.0, 0.5 * across * squared + beyond * cubed + lift});
        }
    }
    const std::vector<double> ku = {0, 0, 0, 0, 0.5, 1, 1, 1, 1};
    const std::vector<double> kv = {0, 0, 0, 0, 1, 1, 1, 1};
    return {std::make_shared<NurbsSurface>(net, weights, ku, kv, 3, 3), {{0.0, 1.0}, {0.0, 1.0}}};
}

}  // namespace

TEST(IntersectTouching, ANurbsCylinderOnAPlane) {
    // One line, midway between the two, wherever the cylinder's seam is: at the line itself too.
    const Vec3 axis{0.2, -0.3, 1.0};
    for (const double turn : {0.4, 0.0}) {
        const Frame f = turned({0.5, 1.0, -2.0}, axis, turn);
        const Frame base = turned({0.5, 1.0, -2.0}, axis, 0.0);
        for (const double off : {0.0, 0.5, -0.5}) {
            SCOPED_TRACE(turn);
            SCOPED_TRACE(off);
            const Face pipe = cylinder(f, 1.0);
            const Face flat = plane(at(f.origin + base.x * (1.0 + off * kTol), base.x));
            const SurfaceIntersection want = closedForm(flat, pipe);
            ASSERT_EQ(want.branches.size(), 1u);
            for (const bool nurbs : {true, false}) {
                SCOPED_TRACE(nurbs);
                const SurfaceIntersection r = run(flat, nurbs ? asNurbs(pipe) : pipe);
                ASSERT_EQ(r.branches.size(), 1u);
                EXPECT_TRUE(r.points.empty());
                EXPECT_EQ(r.branches[0].contact, Contact::Touching);
                EXPECT_LE(hausdorff(r.branches[0], want.branches[0]), kTol);
                EXPECT_NEAR(lengthOf(r.branches[0]), 10.0, 1e-6);
            }
        }
    }
}

TEST(IntersectTouching, ASphereInsideACylinderAsNurbs) {
    // One circle, parted where the seams of the two cross it, and at the sphere's poles where it
    // runs through them.
    const Frame axis = turned({1.0, 2.0, 3.0}, {1.0, 0.5, -0.4}, 0.3);
    const std::vector<Frame> balls = {turned(axis.origin, axis.z, 1.1),
                                      turned(axis.origin, {0.3, 0.2, 1.0}, 0.0),
                                      Frame::fromAxis(axis.origin, axis.x, axis.z)};
    for (std::size_t i = 0; i < balls.size(); ++i) {
        for (const double off : {0.0, 0.5, -0.5}) {
            SCOPED_TRACE(i);
            SCOPED_TRACE(off);
            const Face pipe = cylinder(axis, 2.0);
            const Face ball = sphere(balls[i], 2.0 + off * kTol);
            const SurfaceIntersection want = closedForm(ball, pipe);
            for (const bool nurbs : {true, false}) {
                SCOPED_TRACE(nurbs);
                const SurfaceIntersection r =
                    nurbs ? run(asNurbs(ball), asNurbs(pipe)) : run(ball, pipe);
                for (const Branch& b : r.branches) EXPECT_EQ(b.contact, Contact::Touching);
                EXPECT_TRUE(r.points.empty());
                expectSameCurves(r, want, kTol);
                EXPECT_NEAR(length(r), 2.0 * kTwoPi, 1e-4);
            }
        }
    }
}

TEST(IntersectTouching, ATorusOnAPlaneAndInItsCylinder) {
    const Frame f = turned({1.0, 2.0, 3.0}, {1.0, 0.5, -0.4}, 0.3);
    const Face ring = torus(f, 5.0, 1.0);
    for (const Face& other :
         {plane(at(f.origin + f.z, f.z)), cylinder(turned(f.origin, f.z, 2.0), 6.0, 3.0),
          cylinder(turned(f.origin, f.z, 2.0), 4.0, 3.0)}) {
        const SurfaceIntersection want = closedForm(ring, other);
        const SurfaceIntersection r = run(ring, other);
        for (const Branch& b : r.branches) EXPECT_EQ(b.contact, Contact::Touching);
        expectSameCurves(r, want, kTol);
    }
}

TEST(IntersectTouching, TwoRingsThatTouchAlongTwoCircles) {
    // Two tori with tubes and holes of one size, linked. The circles cross, and the surfaces do
    // not change sides there: they part as the square of the distance from both. Where a seam ends
    // the one at that place, or runs along the other, both are found, and touch.
    const Vec3 middle{0.5, -1.0, 2.0};
    for (const double first : {0.0, 45.0, 90.0, 180.0}) {
        for (const double second : {0.0, 60.0, 180.0}) {
            const Face one = torus(turned(middle, {1, 0, 0}, first * kTwoPi / 360.0), 2.0, 1.0);
            const Face two =
                torus(turned(middle + Vec3{0, 2, 0}, {0, 0, 1}, second * kTwoPi / 360.0), 2.0, 1.0);
            for (const bool swapped : {false, true}) {
                SCOPED_TRACE(first);
                SCOPED_TRACE(second);
                SCOPED_TRACE(swapped);
                const SurfaceIntersection r = swapped ? run(two, one) : run(one, two);
                EXPECT_EQ(r.problem, "");
                for (const Branch& b : r.branches) EXPECT_EQ(b.contact, Contact::Touching);
                EXPECT_TRUE(r.points.empty());
                EXPECT_NEAR(length(r), 2.0 * kTwoPi, 1e-3);
            }
        }
    }
}

TEST(IntersectTouching, NearTangentCrossing) {
    // Four tolerances into the cylinder the plane crosses it: the touching rule is not for that.
    const Frame f = turned({0.5, 1.0, -2.0}, {0.2, -0.3, 1.0}, 0.4);
    const Face pipe = cylinder(f, 1.0);
    for (const Vec3& way : {f.x, f.y, (f.x + f.y) * std::sqrt(0.5)}) {
        const Face flat = plane(at(f.origin + way * (1.0 - 4.0 * kTol), way));
        const SurfaceIntersection want = closedForm(flat, pipe);
        ASSERT_EQ(want.branches.size(), 2u);
        const SurfaceIntersection r = run(flat, asNurbs(pipe));
        ASSERT_EQ(r.branches.size(), 2u);
        for (const Branch& b : r.branches) EXPECT_EQ(b.contact, Contact::Crossing);
        expectSame(r, want, kTol);
    }
}

TEST(IntersectTouching, ATiltedPlaneCrosses) {
    // A plane turned about a tangent across the cylinder cuts a long ellipse from it. Its end turns
    // round a circle of the tilt times the radius: smaller than the tolerance, two branches end at
    // it. Tilted less than the tolerance over the whole box, it touches.
    const Face pipe = cylinder(Frame::fromAxis({0, 0, 0}, {0, 0, 1}, {0.8, 0.6, 0.0}), 1.0);
    for (const double tilt : {1e-2, 1e-4, 1e-6, 4e-7, 1e-7, 3e-8, 1e-8}) {
        SCOPED_TRACE(tilt);
        const SurfaceIntersection r = run(plane(at({0, 1, 0}, {0, 1, tilt})), pipe);
        if (tilt <= 1e-8) {
            ASSERT_EQ(r.branches.size(), 1u);
            EXPECT_EQ(r.branches[0].contact, Contact::Touching);
            continue;
        }
        ASSERT_EQ(r.branches.size(), tilt >= 1e-6 ? 1u : 2u);
        for (const Branch& b : r.branches) EXPECT_EQ(b.contact, Contact::Crossing);
        EXPECT_NEAR(length(r), 10.0, 0.05);
        EXPECT_EQ(r.points.size(), tilt >= 1e-6 ? 0u : 1u);
    }
}

TEST(IntersectTouching, CylindersAtASmallAngle) {
    // One inside another, their axes a little turned: two branches cross where they are tangent.
    const Face outer = cylinder(Frame::fromAxis({0, 0, 0}, {0, 0, 1}, {0.8, 0.6, 0.0}), 1.0);
    for (const double turn : {1e-1, 1e-2, 1e-3, 1e-4}) {
        SCOPED_TRACE(turn);
        const Frame f =
            Frame::fromAxis({0, 0.5, 0}, {std::sin(turn), 0, std::cos(turn)}, {0, -1, 0});
        const SurfaceIntersection r = run(cylinder(f, 0.5), outer);
        ASSERT_EQ(r.points.size(), 1u);
        EXPECT_EQ(r.points[0].contact, Contact::Crossing);
        EXPECT_LE((r.points[0].point - Vec3{0, 1, 0}).length(), 1e-7);
        int ends = 0;
        for (const Branch& b : r.branches) {
            ends += (b.startPoint == 0 ? 1 : 0) + (b.endPoint == 0 ? 1 : 0);
        }
        EXPECT_EQ(ends, 4);
    }
    // Outside one another they touch at a point, however long the region it stands for.
    for (const double turn : {1e-1, 1e-2, 1e-3}) {
        SCOPED_TRACE(turn);
        const Frame f = Frame::fromAxis({0, 2, 0}, {std::sin(turn), 0, std::cos(turn)}, {0, 1, 0});
        const SurfaceIntersection r = run(cylinder(f, 1.0), outer);
        EXPECT_TRUE(r.branches.empty());
        ASSERT_EQ(r.points.size(), 1u);
        EXPECT_EQ(r.points[0].contact, Contact::Touching);
        EXPECT_LE((r.points[0].point - Vec3{0, 1, 0}).length(), 1e-7);
    }
}

TEST(IntersectTouching, ToriWhoseTopCirclesTouch) {
    // Both surfaces are flat along their top circles, in one plane. Where those touch, the two
    // branches of the section touch each other: each bends its own way out of the place, and the
    // surfaces part from one another as slowly as its fourth power. Moved together or apart by a
    // little, the circles cross at two places close together, or nowhere.
    struct Rings {
        const char* what;
        double major, minor, other, tube;
        bool inside;
    };
    const std::vector<Rings> rings = {
        {"inside", 3.0, 0.5, 4.0, 0.75, true},
        {"inside, fat", 3.0, 2.0, 5.0, 1.0, true},
        {"inside, nearly one", 4.0, 1.0, 4.2, 1.1, true},
        {"outside", 2.0, 1.0, 3.0, 2.0, false},
    };
    int crossings = 0;
    for (const Rings& r : rings) {
        SCOPED_TRACE(r.what);
        const double apart = r.inside ? r.other - r.major : r.major + r.other;
        for (const double miss : {0.0, 6.0, -6.0, 100.0, -100.0, 1e4, -1e4}) {
            SCOPED_TRACE(miss);
            const double d = apart + miss * kTol;
            for (const double turn : {0.0, 1.1}) {
                SCOPED_TRACE(turn);
                const SurfaceIntersection s =
                    run(torus(turned({0, 0, 0}, {0, 0, 1}, turn), r.major, r.minor),
                        torus(turned({d, 0, r.minor - r.tube}, {0, 0, 1}, 1.7 * turn), r.other,
                              r.tube));
                EXPECT_EQ(s.problem, "");
                const double x = (d * d + r.major * r.major - r.other * r.other) / (2.0 * d);
                const double y = std::sqrt(std::max(0.0, r.major * r.major - x * x));
                const bool cross = miss == 0.0 || (miss > 0.0) == r.inside;
                std::vector<Vec3> want;
                if (cross) want.emplace_back(x, y, r.minor);
                if (cross && miss != 0.0) want.emplace_back(x, -y, r.minor);
                ASSERT_EQ(s.points.size(), want.size());
                // Along a branch the place is as hard to tell as the fourth root of rounding.
                const double within = miss == 0.0 ? 1e-3 : 0.05 * y;
                for (const Vec3& p : want) {
                    const auto near = std::min_element(
                        s.points.begin(), s.points.end(), [&](const auto& one, const auto& two) {
                            return (one.point - p).length() < (two.point - p).length();
                        });
                    EXPECT_LE((near->point - p).length(), within);
                    EXPECT_EQ(near->contact, Contact::Crossing);
                    const int index = static_cast<int>(near - s.points.begin());
                    int ends = 0;
                    for (const Branch& b : s.branches) {
                        ends += (b.startPoint == index ? 1 : 0) + (b.endPoint == index ? 1 : 0);
                    }
                    EXPECT_EQ(ends, 4);
                    ++crossings;
                }
            }
        }
    }
    EXPECT_EQ(crossings, 4 * 2 * (1 + 2 * 3));
}

TEST(IntersectTouching, ATroughThatLeavesThePlane) {
    // It touches a plane along its bottom to x = 0.5. Past that it rises from it, or goes through
    // it, and two branches leave the touching's end.
    const Face flat = plane(Frame::fromAxis({0, 0, 0}, {0, 0, 1}, {1, 0.4, 0}));
    const SurfaceIntersection up = run(trough(1.0, 1.0, 0.0), flat);
    ASSERT_EQ(up.branches.size(), 1u);
    EXPECT_TRUE(up.points.empty());
    EXPECT_EQ(up.branches[0].contact, Contact::Touching);
    // To where they are a tolerance apart.
    EXPECT_NEAR(lengthOf(up.branches[0]), 0.5 + std::cbrt(kTol), 1e-5);

    const SurfaceIntersection down = run(trough(1.0, -1.0, 0.0), flat);
    ASSERT_EQ(down.branches.size(), 3u);
    ASSERT_EQ(down.points.size(), 1u);
    int touching = 0;
    for (const Branch& b : down.branches) {
        touching += b.contact == Contact::Touching ? 1 : 0;
        EXPECT_TRUE(b.startPoint == 0 || b.endPoint == 0);
    }
    EXPECT_EQ(touching, 1);

    const SurfaceIntersection level = run(trough(1.0, 0.0, 0.3 * kTol), flat);
    ASSERT_EQ(level.branches.size(), 1u);
    EXPECT_EQ(level.branches[0].contact, Contact::Touching);
    EXPECT_NEAR(lengthOf(level.branches[0]), 1.0, 1e-9);
}

TEST(IntersectTouching, CoincidentNurbs) {
    const auto expectBounds = [](const Interval& r, double min, double max) {
        EXPECT_NEAR(r.min, min, 1e-7);
        EXPECT_NEAR(r.max, max, 1e-7);
    };
    // A patch against its own half.
    std::mt19937 random(5);
    const Face whole = bumps(random, 6, 3.0, 0.4, 0.0);
    const auto& s = static_cast<const NurbsSurface&>(*whole.s);
    const auto halves = s.splitU(0.4);
    const Face half = {std::make_shared<NurbsSurface>(halves.second), {{0.4, 1.0}, {0.0, 1.0}}};
    const SurfaceIntersection r = run(whole, half);
    EXPECT_TRUE(r.branches.empty());
    EXPECT_TRUE(r.points.empty());
    ASSERT_EQ(r.overlaps.size(), 1u);
    EXPECT_TRUE(r.overlaps[0].sameSense);
    expectBounds(r.overlaps[0].onA.u, 0.4, 1.0);
    expectBounds(r.overlaps[0].onA.v, 0.0, 1.0);
    expectBounds(r.overlaps[0].onB.u, 0.4, 1.0);
    expectBounds(r.overlaps[0].onB.v, 0.0, 1.0);

    // A cylinder's NURBS form against the cylinder, and against one with its axis the other way
    // round, whose normals still point out: v runs back. The sense is the normals', so the same.
    const Frame f = turned({1, 2, 3}, {0.3, 0.2, 1.0}, 0.4);
    const Face pipe = cylinder(f, 1.5);
    const Face back = cylinder(Frame::fromAxis(f.origin, f.z * -1.0, f.x), 1.5);
    for (const Face& b : {pipe, back}) {
        for (const double thicker : {0.0, 0.5}) {
            const Face a = cylinder(f, 1.5 + thicker * kTol);
            const SurfaceIntersection o = run(asNurbs(a), b);
            EXPECT_TRUE(o.branches.empty());
            EXPECT_TRUE(o.points.empty());
            ASSERT_EQ(o.overlaps.size(), 1u);
            EXPECT_TRUE(o.overlaps[0].sameSense);
            expectBounds(o.overlaps[0].onA.u, 0.0, kTwoPi);
            expectBounds(o.overlaps[0].onA.v, -5.0, 5.0);
            expectBounds(o.overlaps[0].onB.u, 0.0, kTwoPi);
            expectBounds(o.overlaps[0].onB.v, -5.0, 5.0);
        }
    }
}

TEST(IntersectTouching, SideBySideOnOneSurface) {
    // Boxes that share an edge and no more have no region in common and nothing crosses there: the
    // edge is one of each box's own, not a branch. The closed forms say the same.
    std::mt19937 random(5);
    const Face whole = bumps(random, 6, 3.0, 0.4, 0.0);
    const auto halves = static_cast<const NurbsSurface&>(*whole.s).splitU(0.4);
    const Face first = {std::make_shared<NurbsSurface>(halves.first), {{0.0, 0.4}, {0.0, 1.0}}};
    const Face second = {std::make_shared<NurbsSurface>(halves.second), {{0.4, 1.0}, {0.0, 1.0}}};
    Face below = cylinder(turned({1, 2, 3}, {0.3, 0.2, 1.0}, 0.4), 1.5);
    Face above = below;
    below.box.v = {-5.0, 1.0};
    above.box.v = {1.0, 5.0};
    const auto expectNothing = [](const SurfaceIntersection& r) {
        EXPECT_EQ(r.problem, "");
        EXPECT_TRUE(r.branches.empty());
        EXPECT_TRUE(r.points.empty());
        EXPECT_TRUE(r.overlaps.empty());
    };
    const ModelTolerance tol;
    expectNothing(intersect(first.s, first.box, second.s, second.box, tol, general()));
    expectNothing(intersect(below.s, below.box, above.s, above.box, tol));
    expectNothing(intersect(below.s, below.box, above.s, above.box, tol, general()));
    const Face a = asNurbs(below);
    const Face b = asNurbs(above);
    expectNothing(intersect(a.s, a.box, b.s, b.box, tol, general()));
}

TEST(IntersectTouching, ANurbsTheOtherWayRound) {
    // The net transposed has its normals the other way: one surface, in the opposite sense.
    const Face pipe = cylinder(turned({1, 2, 3}, {0.3, 0.2, 1.0}, 0.4), 1.5);
    const std::shared_ptr<NurbsSurface> n =
        pipe.s->toNurbs(pipe.box.u.min, pipe.box.u.max, pipe.box.v.min, pipe.box.v.max);
    const auto& points = n->controlPoints();
    const auto& weights = n->weights();
    std::vector<std::vector<Vec3>> net(points[0].size());
    std::vector<std::vector<double>> ws(points[0].size());
    for (std::size_t i = 0; i < points.size(); ++i) {
        for (std::size_t j = 0; j < points[i].size(); ++j) {
            net[j].push_back(points[i][j]);
            ws[j].push_back(weights[i][j]);
        }
    }
    const Face swapped = {std::make_shared<NurbsSurface>(net, ws, n->knotsV(), n->knotsU(),
                                                         n->degreeV(), n->degreeU()),
                          {pipe.box.v, pipe.box.u}};
    const SurfaceIntersection r = run(swapped, pipe);
    EXPECT_TRUE(r.branches.empty());
    ASSERT_EQ(r.overlaps.size(), 1u);
    EXPECT_FALSE(r.overlaps[0].sameSense);
}

TEST(IntersectTouching, PartlyCoincidentIsRefused) {
    // Flat to x = 0.5 and off the plane past it: no edge of either box bounds what they share.
    const Face lifts = trough(0.0, 1.0, 0.0);
    for (const Vec3& x : {Vec3{1, 0, 0}, Vec3{1, 0.4, 0}}) {
        const Face flat = plane(Frame::fromAxis({0, 0, 0}, {0, 0, 1}, x));
        for (const bool swapped : {false, true}) {
            const Face& a = swapped ? flat : lifts;
            const Face& b = swapped ? lifts : flat;
            const SurfaceIntersection r =
                intersect(a.s, a.box, b.s, b.box, ModelTolerance{}, general());
            EXPECT_EQ(r.problem,
                      "the surfaces coincide over part of the boxes, bounded by a curve");
            EXPECT_TRUE(r.branches.empty());
            EXPECT_TRUE(r.points.empty());
            EXPECT_TRUE(r.overlaps.empty());
        }
    }
}

// What a pair cost is counted, the same each time: also where all that is found is that they share
// a region, which the search for its bounds took most of. In closed form it costs nothing.
TEST(IntersectTouching, TheStepsAreCounted) {
    const Face lifts = trough(0.0, 1.0, 0.0);
    const Face flat = plane(Frame::fromAxis({0, 0, 0}, {0, 0, 1}, {1, 0, 0}));
    const auto stepsOf = [](const Face& a, const Face& b, const Options& options) {
        return intersect(a.s, a.box, b.s, b.box, ModelTolerance{}, options).steps;
    };
    const std::size_t steps = stepsOf(lifts, flat, general());
    EXPECT_GT(steps, 500u);  // it looks at more places than that
    EXPECT_EQ(stepsOf(lifts, flat, general()), steps);
    const Face upright = plane(Frame::fromAxis({0, 0, 0}, {1, 0, 0}, {0, 1, 0}));
    EXPECT_EQ(stepsOf(flat, upright, Options{}), 0u);
    EXPECT_GT(stepsOf(flat, upright, general()), 0u);
}

/// Two rings a part of the tolerance from sharing a circle of their tubes: they lie within it of
/// one another along more than can be traced. Boxed to @p reach to either side of the circle.
std::pair<Face, Face> ringsThatAllButShareACircle(double reach) {
    const auto one =
        std::make_shared<Torus>(Frame::fromAxis({0, -2, 0}, {0, 0, 1}, {0, 1, 0}), 2.0, 0.5);
    const auto two = std::make_shared<Torus>(
        Frame::fromAxis(Vec3{0, 0, 3} + Vec3{0.6, 0.48, 0.64} * 3e-7, {0, 1, 0}, {0, 0, -1}), 3.0,
        0.5);
    const UvBox box{{-reach, reach}, {0.0, kTwoPi}};
    return {Face{one, box}, Face{two, box}};
}

// It is said in the time a person waits, not a minute and a half: a step along a trace does not go
// over all of it, and no more are taken than any pair that comes out needs.
TEST(IntersectTouching, SurfacesTooNearToTraceAreRefusedInTime) {
#ifndef NDEBUG
    GTEST_SKIP() << "its limit holds in a Release build";
#else
    HZ_SKIP_WITHOUT_TIME_LIMITS();
    const auto [one, two] = ringsThatAllButShareACircle(0.02);
    ModelTolerance tol;
    tol.linear = 7e-7;
    const auto start = std::chrono::steady_clock::now();
    const auto met = intersect(one.s, one.box, two.s, two.box, tol);
    const std::chrono::duration<double> took = std::chrono::steady_clock::now() - start;
    EXPECT_NE(met.problem, "");
    EXPECT_LT(took.count(), 20.0);
#endif
}

// A search that fails at a hundred places says why once, and of many reasons the first three.
TEST(IntersectTouching, AReasonIsSaidOnce) {
    using hz::geo::intersect::detail::addProblem;
    std::string problem;
    for (int i = 0; i < 100; ++i) addProblem(problem, "a distance is not finite");
    EXPECT_EQ(problem, "a distance is not finite");
    addProblem(problem, "a distance");  // a part of the other, but not said
    EXPECT_EQ(problem, "a distance is not finite; a distance");
    for (const char* more : {"a third", "a distance", "a fourth", "a fifth", "a third"}) {
        addProblem(problem, more);
    }
    EXPECT_EQ(problem, "a distance is not finite; a distance; a third; and more");
}

// And it stops when told to.
TEST(IntersectTouching, StopsWhenCancelled) {
    const auto [one, two] = ringsThatAllButShareACircle(0.05);
    std::atomic<bool> cancelled{true};
    Options options;
    options.cancelled = &cancelled;
    const auto before = intersect(one.s, one.box, two.s, two.box, ModelTolerance{}, options);
    EXPECT_EQ(before.problem, "cancelled");
    EXPECT_TRUE(before.branches.empty());

    cancelled = false;
    std::chrono::steady_clock::time_point told;
    std::thread other([&] {
        std::this_thread::sleep_for(std::chrono::milliseconds(100));
        told = std::chrono::steady_clock::now();
        cancelled = true;
    });
    const auto stopped = intersect(one.s, one.box, two.s, two.box, ModelTolerance{}, options);
    const auto done = std::chrono::steady_clock::now();
    other.join();
    EXPECT_EQ(stopped.problem, "cancelled");
    if (HZ_TIME_LIMITS) {
        EXPECT_LT(std::chrono::duration<double>(done - told).count(),
                  0.5 * HZ_UNOPTIMIZED_SLOWDOWN);
    }
}
