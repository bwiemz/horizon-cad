// Profiles of many points (Phase 168): an outline traced from a scan, a DXF
// contour, a spline flattened finely. Each step from the sketch to the cut
// solid took time in the square of the point count, or worse, and memory with
// it: a profile of 50,000 points took minutes to extrude, and a prism of
// 30,000 sides could not be cut at all before memory ran out.

#include <gtest/gtest.h>

#include <chrono>
#include <cmath>
#include <memory>
#include <numbers>
#include <string>
#include <vector>

#include "../FaceMeshes.h"
#include "../Solids.h"
#include "../TimeLimits.h"
#include "horizon/drafting/DraftPolyline.h"
#include "horizon/drafting/SketchPlane.h"
#include "horizon/modeling/ExactBoolean.h"
#include "horizon/modeling/ExactExtrude.h"
#include "horizon/modeling/MassProperties.h"
#include "horizon/topology/Solid.h"

using hz::math::Vec2;
using hz::model::BooleanType;
using hz::model::MassPropertiesCalculator;

namespace {

/// A wavy ring of @p n points: bent one way and the other, as a traced
/// outline is, so it is not convex and its curvature passes through nothing.
std::vector<Vec2> wavyOutline(int n) {
    std::vector<Vec2> points;
    points.reserve(static_cast<size_t>(n));
    for (int i = 0; i < n; ++i) {
        const double t = 2.0 * std::numbers::pi * i / n;
        const double r = 10.0 + 0.5 * std::sin(7.0 * t);
        points.emplace_back(r * std::cos(t), r * std::sin(t));
    }
    return points;
}

double areaOf(const std::vector<Vec2>& loop) {
    double twice = 0.0;
    for (size_t i = 0; i < loop.size(); ++i) {
        const Vec2& a = loop[i];
        const Vec2& b = loop[(i + 1) % loop.size()];
        twice += a.x * b.y - b.x * a.y;
    }
    return 0.5 * twice;
}

std::unique_ptr<hz::topo::Solid> prism(const std::vector<Vec2>& outline, double height) {
    const auto profile = std::make_shared<hz::draft::DraftPolyline>(outline, true);
    const hz::draft::SketchPlane plane;
    std::string why;
    auto solid =
        hz::model::exact::extrude({profile}, plane, plane.normal(), height, "extrude_1", &why);
    EXPECT_NE(solid, nullptr) << why;
    return solid;
}

double secondsSince(std::chrono::steady_clock::time_point start) {
    return std::chrono::duration<double>(std::chrono::steady_clock::now() - start).count();
}

}  // namespace

// 50,000 points extruded: each step of building the prism looked for the
// half-edge it needed by walking the whole face, and the profile's checks
// compared every segment with every other. 221 s in a build with some
// optimisation; well under one now.
TEST(LargeProfileTest, FiftyThousandPointsExtrudeQuickly) {
    const auto outline = wavyOutline(50'000);
    const auto start = std::chrono::steady_clock::now();
    const auto solid = prism(outline, 5.0);
    const double seconds = secondsSince(start);
    ASSERT_NE(solid, nullptr);
    EXPECT_TRUE(solid->isValid()) << solid->validationReport();
    EXPECT_EQ(solid->faceCount(), 50'002u);
    EXPECT_NEAR(MassPropertiesCalculator::compute(*solid).volume, 5.0 * areaOf(outline), 1e-6);
#if HZ_TIME_LIMITS
#ifdef NDEBUG
    EXPECT_LT(seconds, 3.0);
#else
    EXPECT_LT(seconds, 30.0 * HZ_UNOPTIMIZED_SLOWDOWN) << "unoptimized: a generous bound";
#endif
#else
    (void)seconds;
#endif
}

// A face of 30,000 corners is meshed corner for corner, in seconds, where it was minutes once.
TEST(LargeProfileTest, ALargeFaceIsMeshedWhole) {
    const auto outline = wavyOutline(30'000);
    const auto solid = prism(outline, 5.0);
    ASSERT_NE(solid, nullptr);
    const auto start = std::chrono::steady_clock::now();
    const hz::test::FaceMeshes mesh = hz::test::meshed(*solid);
    const double seconds = secondsSince(start);
    EXPECT_EQ(mesh.problem, "");
    std::size_t caps = 0;
    for (const hz::model::FaceMesh& face : mesh.faces) {
        if (face.points.size() < outline.size()) continue;  // a side
        ++caps;
        EXPECT_EQ(face.triangles.size(), outline.size() - 2);
    }
    EXPECT_EQ(caps, 2u);
    EXPECT_NEAR(mesh.volume(), 5.0 * areaOf(outline), 1e-9 * areaOf(outline));
#if HZ_TIME_LIMITS
#ifdef NDEBUG
    EXPECT_LT(seconds, 5.0);
#else
    EXPECT_LT(seconds, 60.0 * HZ_UNOPTIMIZED_SLOWDOWN) << "unoptimized: a generous bound";
#endif
#else
    (void)seconds;
#endif
}

// A prism of 10,000 sides cut by a box. Each new node of the cut's tree
// checked whether what it was given was convex, at a cost in the square of
// its size, and the side faces' planes cut through every sliver of the
// triangulated cap: 291 s in a build with some optimisation, about two now.
TEST(LargeProfileTest, APrismOfTenThousandSidesIsCut) {
    const auto outline = wavyOutline(10'000);
    const auto solid = prism(outline, 5.0);
    ASSERT_NE(solid, nullptr);
    const auto box = hz::test::makeBox(4.0, 4.0, 20.0);
    const auto start = std::chrono::steady_clock::now();
    std::string why;
    const auto cut = hz::test::combined(*solid, *box, BooleanType::Subtract, &why);
    const double seconds = secondsSince(start);
    ASSERT_NE(cut, nullptr) << why;
    EXPECT_TRUE(cut->isValid()) << cut->validationReport();
    EXPECT_NEAR(MassPropertiesCalculator::compute(*cut).volume, 5.0 * areaOf(outline) - 80.0, 1e-6);
#if HZ_TIME_LIMITS
#ifdef NDEBUG
    EXPECT_LT(seconds, 6.0);
#else
    EXPECT_LT(seconds, 60.0 * HZ_UNOPTIMIZED_SLOWDOWN) << "unoptimized: a generous bound";
#endif
#else
    (void)seconds;
#endif
}

// Finer still: 25,000 sides. Its facets turn so little near where the
// outline bends from one way to the other that the merged cap's outline ran
// straight through their corners, within the tolerance, and dropped them:
// the side faces met the cap in the middle of its edges, and the result did
// not sew. A corner another face keeps is kept.
TEST(LargeProfileTest, AFinelyFacetedPrismsCapMeetsItsSidesCornerToCorner) {
    const auto outline = wavyOutline(25'000);
    const auto solid = prism(outline, 5.0);
    ASSERT_NE(solid, nullptr);
    const auto box = hz::test::makeBox(4.0, 4.0, 20.0);
    std::string why;
    const auto cut = hz::test::combined(*solid, *box, BooleanType::Subtract, &why);
    ASSERT_NE(cut, nullptr) << why;
    EXPECT_TRUE(cut->isValid()) << cut->validationReport();
    EXPECT_TRUE(cut->checkManifold());
    EXPECT_NEAR(MassPropertiesCalculator::compute(*cut).volume, 5.0 * areaOf(outline) - 80.0, 1e-6);
}
