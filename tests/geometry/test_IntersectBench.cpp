// How long the intersection library takes (exact kernel, stage 4). Disabled, so ctest passes over
// them: a time is only worth reading in a Release build on an idle machine. Run them with
//
//   hz_geometry_tests --gtest_also_run_disabled_tests --gtest_filter='IntersectBench*'
//
// Each prints the median of ten runs back to back beside the plan's target. Where stage 4 landed
// over a target, the case has a limit of its own, about half as much again as it took, and the
// ruling is in docs/superpowers/notes/2026-12-22-exact-kernel-stage4-rulings.md. A test fails past
// its limit. The numbers are in the design's stage 4 note
// (docs/superpowers/specs/2026-11-24-exact-kernel-design.md); stage 5 runs them again.

#include <gtest/gtest.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <cstdio>
#include <functional>
#include <memory>
#include <numbers>
#include <string>
#include <vector>

#include "IntersectCases.h"
#include "horizon/geometry/curves/AnalyticCurves.h"

namespace {

using hz::geo::Interval;
using hz::geo::LineCurve;
using hz::geo::intersect::intersect;
using namespace hz::test;

/// The median time of ten runs of @p work, in microseconds, each of @p times calls.
double medianMicroseconds(const std::function<void()>& work, int times) {
    std::vector<double> runs;
    for (int i = 0; i < 10; ++i) {
        const auto start = std::chrono::steady_clock::now();
        for (int k = 0; k < times; ++k) work();
        const std::chrono::duration<double, std::micro> took =
            std::chrono::steady_clock::now() - start;
        runs.push_back(took.count() / times);
    }
    std::sort(runs.begin(), runs.end());
    return 0.5 * (runs[4] + runs[5]);
}

/// The time of @p work held to @p limit: the plan's @p target, or more where a ruling says so.
void expectWithin(const std::string& name, double target, double limit, int times,
                  const std::function<void()>& work) {
    const double took = medianMicroseconds(work, times);
    std::printf("%-44s %9.1f us   target %6.0f   limit %6.0f\n", name.c_str(), took, target, limit);
    EXPECT_LE(took, limit) << name;
}

/// Two faces, over and over, that must meet in @p branches curves.
void expectPair(const std::string& name, double target, double limit, int times, const Face& a,
                const Face& b, std::size_t branches) {
    const ModelTolerance tol;
    const Options options;
    const SurfaceIntersection once = intersect(a.s, a.box, b.s, b.box, tol, options);
    EXPECT_EQ(once.problem, "") << name;
    EXPECT_EQ(once.branches.size(), branches) << name;
    expectWithin(name, target, limit, times,
                 [&] { (void)intersect(a.s, a.box, b.s, b.box, tol, options); });
}

/// An 8 x 8 bicubic over [0, 7]^2, @p height(x, y) high at its control points.
Face bicubic(const std::function<double(double, double)>& height) {
    std::vector<std::vector<Vec3>> points;
    for (int i = 0; i < 8; ++i) {
        points.emplace_back();
        for (int j = 0; j < 8; ++j) {
            const double x = i;
            const double y = j;
            points.back().push_back({x, y, height(x, y)});
        }
    }
    const std::vector<double> knots = {0, 0, 0, 0, 1, 2, 3, 4, 5, 5, 5, 5};
    const std::vector<std::vector<double>> weights(8, std::vector<double>(8, 1.0));
    Face f;
    f.s = std::make_shared<NurbsSurface>(points, weights, knots, knots, 3, 3);
    f.box = {f.s->uRange(), f.s->vRange()};
    return f;
}

const Frame kFrame = Frame::fromAxis({0.3, -0.2, 0.5}, {0.2, -0.3, 1.0}, {1.0, 0.4, 0.1});

/// kFrame moved by (x, y, z) in its own axes.
Frame moved(double x, double y, double z) {
    Frame f = kFrame;
    f.origin = f.origin + f.x * x + f.y * y + f.z * z;
    return f;
}

}  // namespace

TEST(IntersectBench, DISABLED_ClosedForms) {
    const Face pipe = cylinder(kFrame, 1.0);
    const Face ball = sphere(kFrame, 1.5);
    const Face ring = torus(kFrame, 2.0, 0.5);
    const Face funnel = cone(kFrame, 1.0, 0.4, -2.0, 4.0);
    const Face across = plane(at(kFrame.origin, kFrame.z));
    const Face slanted = plane(at(kFrame.origin, kFrame.z + kFrame.x * 0.4));
    const Face along = plane(at(kFrame.origin + kFrame.x * 0.3, kFrame.x));
    const double target = 20.0;
    // Two curves, each measured on both surfaces.
    const double two = 60.0;
    // An image of the curve in a surface's (u, v) that has no exact form is fitted, by a hundred
    // cubics and more.
    const double fitted = 160.0;
    // Two circles past the poles of two spheres: four such images, some 270 cubics each.
    const double fourFitted = 750.0;
    const auto pair = [&](const std::string& name, double limit, const Face& a, const Face& b,
                          std::size_t branches) {
        expectPair(name, target, limit, 200, a, b, branches);
    };
    pair("two planes", target, across, slanted, 1);
    pair("plane square to a cylinder", 1.5 * target, across, pipe, 1);
    pair("plane along a cylinder, two lines", 1.5 * target, along, pipe, 2);
    pair("plane square to a cone", 1.5 * target, across, funnel, 1);
    pair("parallel cylinders, two lines", 1.5 * target, pipe, cylinder(moved(1.2, 0.0, 0.0), 0.8),
         2);
    pair("plane square to a torus, two circles", two, across, ring, 2);
    pair("sphere on a cylinder's axis, two circles", two, ball, pipe, 2);
    pair("torus on a cylinder's axis, two circles", two, ring, cylinder(kFrame, 2.0), 2);
    pair("plane across a cylinder, an ellipse", fitted, slanted, pipe, 1);
    pair("plane across a cone, an ellipse", fitted, slanted, funnel, 1);
    pair("plane and sphere, a circle", fitted, slanted, ball, 1);
    pair("two spheres, a circle cut by a seam", fourFitted, ball, sphere(moved(1.0, 0.0, 0.0), 1.5),
         2);
}

TEST(IntersectBench, DISABLED_LineAndTorus) {
    const Face ring = torus(kFrame, 2.0, 0.5);
    const LineCurve line(kFrame.origin - kFrame.x * 4.0 + kFrame.y * 0.3, kFrame.x);
    const Interval range{0.0, 8.0};
    const ModelTolerance tol;
    EXPECT_EQ(intersect(line, range, ring.s, ring.box, tol).points.size(), 4u);
    expectWithin("a line through a torus, four points", 5.0, 9.0, 1000,
                 [&] { (void)intersect(line, range, ring.s, ring.box, tol); });
}

TEST(IntersectBench, DISABLED_GeneralPath) {
    // A small pipe through a large one, square to it: two loops, cut where they pass a seam.
    const Face large = cylinder(kFrame, 1.5);
    const Face small = cylinder(Frame::fromAxis(kFrame.origin, kFrame.y, kFrame.z), 1.0);
    const std::size_t pipes =
        intersect(large.s, large.box, small.s, small.box, ModelTolerance{}).branches.size();
    EXPECT_GE(pipes, 2u);
    expectPair("perpendicular pipes", 5000.0, 5000.0, 5, large, small, pipes);

    // Two hills through a gently waved sheet: two loops.
    const Face hills = bicubic([](double x, double y) {
        const auto hill = [&](double cx, double cy) {
            return 2.0 * std::exp(-0.6 * ((x - cx) * (x - cx) + (y - cy) * (y - cy)));
        };
        return hill(2.0, 2.0) + hill(5.0, 5.0);
    });
    const Face sheet = bicubic(
        [](double x, double y) { return 0.6 + 0.05 * std::sin(1.3 * x) * std::cos(1.1 * y); });
    expectPair("two 8 x 8 bicubics, two loops", 20000.0, 20000.0, 3, hills, sheet, 2);
}
