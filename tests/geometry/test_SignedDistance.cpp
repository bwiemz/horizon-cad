// The true signed distance to each typed surface (exact kernel, stage 4).

#include <gtest/gtest.h>

#include <cmath>
#include <memory>
#include <numbers>
#include <random>
#include <string>
#include <vector>

#include "horizon/geometry/Frame.h"
#include "horizon/geometry/surfaces/AnalyticSurfaces.h"
#include "horizon/geometry/surfaces/NurbsSurface.h"
#include "horizon/geometry/surfaces/SignedDistance.h"
#include "horizon/math/Mat4.h"
#include "horizon/math/Vec2.h"
#include "horizon/math/Vec3.h"

namespace {

using hz::geo::Cone;
using hz::geo::Cylinder;
using hz::geo::Frame;
using hz::geo::NurbsSurface;
using hz::geo::Plane;
using hz::geo::signedDistance;
using hz::geo::Sphere;
using hz::geo::Surface;
using hz::geo::Torus;
using hz::math::Mat4;
using hz::math::Vec2;
using hz::math::Vec3;

Frame tilted(bool mirrored) {
    const Frame f = Frame::fromAxis({1.0, -2.0, 3.0}, Vec3{1.0, 2.0, 2.0} * (1.0 / 3.0), {0, 0, 1});
    return mirrored ? f.transformed(Mat4::scale({-1.0, 1.0, 1.0})) : f;
}

struct Case {
    const char* name;
    std::shared_ptr<Surface> surface;
};

std::vector<Case> cases(bool mirrored) {
    const Frame f = tilted(mirrored);
    return {{"plane", std::make_shared<Plane>(f, 2.5)},
            {"cylinder", std::make_shared<Cylinder>(f, 1.5, 0.4)},
            {"cone", std::make_shared<Cone>(f, 2.0, 0.3, 0.4)},
            {"sphere", std::make_shared<Sphere>(f, 3.0)},
            {"torus", std::make_shared<Torus>(f, 5.0, 1.0)}};
}

}  // namespace

TEST(SignedDistance, EachKindMeasuresTheTrueDistance) {
    constexpr double kSize = 16.0;
    constexpr int kPoints = 1000;
    for (const bool mirrored : {false, true}) {
        for (const Case& c : cases(mirrored)) {
            std::mt19937 rng(20261129u);
            std::uniform_real_distribution<double> around(-8.0, 8.0);
            int secondNappe = 0;
            for (int i = 0; i < kPoints; ++i) {
                const Vec3 p = Vec3{1.0, -2.0, 3.0} + Vec3{around(rng), around(rng), around(rng)};
                const Vec2 uv = c.surface->invert(p);
                const Vec3 foot = c.surface->evaluate(uv.x, uv.y);
                const auto d = signedDistance(*c.surface, p);
                ASSERT_TRUE(d.has_value()) << c.name;
                ASSERT_LE(std::abs(std::abs(*d) - (p - foot).length()), 1e-12 * kSize)
                    << c.name << " point " << i;
                const double side = (p - foot).dot(c.surface->normal(uv.x, uv.y));
                if (std::abs(side) > 1e-9) {
                    ASSERT_EQ(*d > 0.0, side > 0.0) << c.name << " point " << i;
                }
                // The foot is on the other nappe where the radius there is negative.
                if (std::string(c.name) == "cone" && 2.0 + uv.y * 0.4 * std::tan(0.3) < 0.0) {
                    ++secondNappe;
                }
            }
            if (std::string(c.name) == "cone") {
                EXPECT_GT(secondNappe, 50) << "points were not measured on the second nappe";
            }
        }
    }
}

TEST(SignedDistance, KnownValues) {
    const Frame f = Frame::fromAxis({0, 0, 0}, {0, 0, 1});
    EXPECT_NEAR(*signedDistance(Plane(f), {3.0, 4.0, 2.0}), 2.0, 1e-15);
    EXPECT_NEAR(*signedDistance(Plane(f), {3.0, 4.0, -2.0}), -2.0, 1e-15);
    EXPECT_NEAR(*signedDistance(Cylinder(f, 2.0), {3.0, 4.0, 9.0}), 3.0, 1e-14);
    EXPECT_NEAR(*signedDistance(Sphere(f, 2.0), {0.0, 0.0, 0.5}), -1.5, 1e-15);
    EXPECT_NEAR(*signedDistance(Torus(f, 5.0, 1.0), {5.0, 0.0, 3.0}), 2.0, 1e-14);
    EXPECT_NEAR(*signedDistance(Torus(f, 5.0, 1.0), {0.0, 0.0, 0.0}), 4.0, 1e-14);
}

TEST(SignedDistance, NoDistanceWhereNoneIsGiven) {
    const Frame f = Frame::fromAxis({0, 0, 0}, {0, 0, 1});
    EXPECT_FALSE(signedDistance(Torus(f, 1.0, 0.0), {3, 0, 0}).has_value());   // no tube
    EXPECT_FALSE(signedDistance(Torus(f, -2.0, 2.0), {3, 0, 0}).has_value());  // across its axis
    EXPECT_FALSE(signedDistance(Plane(f), {std::nan(""), 0, 0}).has_value());
    EXPECT_FALSE(signedDistance(NurbsSurface::makeSphere({0, 0, 0}, 1.0), {3, 0, 0}).has_value());
}

TEST(SignedDistance, OnAConesAxis) {
    // On the axis every ruling is as near as the next: past the apex too the point is inside the
    // nappe it stands in, as the points beside it are. In a frame along the axes a point is on the
    // axis exactly.
    const Frame straight = Frame::fromAxis({1.0, 2.0, 0.0}, {0.0, 0.0, 1.0}, {1.0, 0.0, 0.0});
    for (const Frame& f : {straight, tilted(false)}) {
        const Cone cone(f, 2.0, 0.3);
        const double apex = -2.0 / std::tan(0.3);
        for (const double h : {apex - 4.0, apex - 0.5, apex + 0.5, 0.0, 3.0}) {
            const Vec3 on = f.origin + f.z * h;
            const double d = signedDistance(cone, on).value();
            EXPECT_NEAR(d, -std::abs(h - apex) * std::sin(0.3), 1e-12) << h;
            EXPECT_NEAR(signedDistance(cone, on + f.x * 1e-9).value(), d, 2e-9) << h;
        }
    }
}
