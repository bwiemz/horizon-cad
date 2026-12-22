// Exact iso-curves of a surface (exact kernel, stage 4): each is the surface's own line or circle
// at the surface's own parameter, or for a NURBS surface its exact rational curve.

#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <memory>
#include <numbers>
#include <vector>

#include "horizon/geometry/Frame.h"
#include "horizon/geometry/curves/AnalyticCurves.h"
#include "horizon/geometry/curves/NurbsCurve.h"
#include "horizon/geometry/surfaces/AnalyticSurfaces.h"
#include "horizon/geometry/surfaces/IsoCurve.h"
#include "horizon/geometry/surfaces/NurbsSurface.h"
#include "horizon/math/Mat4.h"
#include "horizon/math/Vec3.h"

namespace {

using hz::geo::CircleCurve;
using hz::geo::Cone;
using hz::geo::CurveKind;
using hz::geo::Cylinder;
using hz::geo::Frame;
using hz::geo::Interval;
using hz::geo::isoCurve;
using hz::geo::LineCurve;
using hz::geo::NurbsCurve;
using hz::geo::NurbsSurface;
using hz::geo::Plane;
using hz::geo::Sphere;
using hz::geo::Surface;
using hz::geo::Torus;
using hz::math::Mat4;
using hz::math::Vec3;

constexpr double kPi = std::numbers::pi;

/// A tilted frame away from the origin, so nothing is axis-aligned; mirrored, it is left-handed.
Frame tilted(bool mirrored) {
    const Frame f = Frame::fromAxis({1.0, -2.0, 3.0}, Vec3{1.0, 2.0, 2.0} * (1.0 / 3.0), {0, 0, 1});
    return mirrored ? f.transformed(Mat4::scale({-1.0, 1.0, 1.0})) : f;
}

/// A bicubic rational patch with a wavy, non-uniform net and weights that are not all 1.
std::shared_ptr<NurbsSurface> bicubicRational() {
    std::vector<std::vector<Vec3>> points(5);
    std::vector<std::vector<double>> weights(5);
    for (int i = 0; i < 5; ++i) {
        for (int j = 0; j < 5; ++j) {
            points[static_cast<size_t>(i)].push_back(
                {2.0 * i + 0.3 * j, 1.7 * j - 0.4 * i,
                 std::sin(1.3 * i) + 0.5 * std::cos(0.9 * j * i)});
            weights[static_cast<size_t>(i)].push_back(1.0 + 0.25 * ((i * 3 + j * 5) % 4));
        }
    }
    const std::vector<double> knotsU = {0, 0, 0, 0, 0.35, 1, 1, 1, 1};
    const std::vector<double> knotsV = {0, 0, 0, 0, 0.6, 1, 1, 1, 1};
    return std::make_shared<NurbsSurface>(std::move(points), std::move(weights), knotsU, knotsV, 3,
                                          3);
}

struct Case {
    const char* name;
    std::shared_ptr<Surface> surface;
    Interval u, v;                // where the parameters are sampled
    double fixedU[3], fixedV[3];  // the fixed values tried
};

std::vector<Case> cases() {
    std::vector<Case> all;
    for (const bool mirrored : {false, true}) {
        const Frame f = tilted(mirrored);
        const Interval line{-1.5, 2.0};
        const Interval turn{0.0, 2.0 * kPi};
        const Interval lat{-kPi / 2, kPi / 2};
        all.push_back({"plane",
                       std::make_shared<Plane>(f, 2.5),
                       line,
                       line,
                       {-0.7, 0.3, 1.9},
                       {-1.1, 0.2, 1.4}});
        all.push_back({"cylinder",
                       std::make_shared<Cylinder>(f, 1.5, 0.4),
                       turn,
                       line,
                       {0.4, 2.5, 5.5},
                       {-0.7, 0.3, 1.9}});
        all.push_back({"cone",
                       std::make_shared<Cone>(f, 2.0, 0.3, 0.4),
                       turn,
                       line,
                       {0.4, 2.5, 5.5},
                       {-0.7, 0.3, 1.9}});
        all.push_back({"sphere",
                       std::make_shared<Sphere>(f, 3.0),
                       turn,
                       lat,
                       {0.4, 2.5, 5.5},
                       {-1.2, 0.1, 1.4}});
        all.push_back({"torus",
                       std::make_shared<Torus>(f, 5.0, 1.0),
                       turn,
                       turn,
                       {0.4, 2.5, 5.5},
                       {0.3, 2.9, 4.8}});
    }
    all.push_back(
        {"nurbs", bicubicRational(), {0.0, 1.0}, {0.0, 1.0}, {0.0, 0.5, 0.97}, {0.0, 0.45, 1.0}});
    return all;
}

}  // namespace

TEST(IsoCurve, EachKindIsItsSurfacesLine) {
    constexpr double kSize = 10.0;
    for (const Case& c : cases()) {
        for (const bool alongV : {true, false}) {
            for (const double fixed : alongV ? c.fixedU : c.fixedV) {
                const auto iso = isoCurve(*c.surface, alongV, fixed);
                ASSERT_NE(iso, nullptr) << c.name << " alongV " << alongV << " at " << fixed;
                const Interval along = alongV ? c.v : c.u;
                double worst = 0.0;
                for (int i = 0; i < 50; ++i) {
                    const double t = along.min + (along.max - along.min) * i / 49.0;
                    const Vec3 expected =
                        alongV ? c.surface->evaluate(fixed, t) : c.surface->evaluate(t, fixed);
                    worst = std::max(worst, (iso->evaluate(t) - expected).length());
                }
                EXPECT_LE(worst, 1e-12 * kSize)
                    << c.name << " alongV " << alongV << " at " << fixed;
            }
        }
    }
}

TEST(IsoCurve, TypedSurfacesGiveTypedCurves) {
    const Frame f = tilted(false);
    EXPECT_EQ(isoCurve(Plane(f, 2.5), true, 0.3)->kind(), CurveKind::Line);
    EXPECT_EQ(isoCurve(Cylinder(f, 1.5), true, 0.3)->kind(), CurveKind::Line);
    EXPECT_EQ(isoCurve(Cylinder(f, 1.5), false, 0.3)->kind(), CurveKind::Circle);
    EXPECT_EQ(isoCurve(Cone(f, 2.0, 0.3), true, 0.3)->kind(), CurveKind::Line);
    EXPECT_EQ(isoCurve(Cone(f, 2.0, 0.3), false, 0.3)->kind(), CurveKind::Circle);
    EXPECT_EQ(isoCurve(Sphere(f, 3.0), true, 0.3)->kind(), CurveKind::Circle);
    EXPECT_EQ(isoCurve(Torus(f, 5.0, 1.0), true, 0.3)->kind(), CurveKind::Circle);
    EXPECT_EQ(isoCurve(*bicubicRational(), true, 0.3)->kind(), CurveKind::Nurbs);
}

// Past the apex a cone's radius is negative: the parallel there is the circle of its size, half a
// turn round, at the surface's own parameter.
TEST(IsoCurve, AConesParallelPastItsApexIsACircle) {
    const Frame f = Frame::fromAxis({1.0, -2.0, 0.5}, {1.0, 2.0, 2.0}, {0.0, 0.3, 1.0});
    const Cone cone(f, 2.0, 0.3, 0.4);
    const double apexV = -2.0 / (0.4 * std::tan(0.3));
    const auto past = isoCurve(cone, false, apexV - 3.0);
    const auto* circle = dynamic_cast<const CircleCurve*>(past.get());
    ASSERT_NE(circle, nullptr);
    EXPECT_NEAR(circle->radius(), 3.0 * 0.4 * std::tan(0.3), 1e-12);
    for (const double u : {0.0, 0.7, 2.5, 4.0, 6.0}) {
        EXPECT_LE((past->evaluate(u) - cone.evaluate(u, apexV - 3.0)).length(), 1e-12) << u;
        EXPECT_LE((past->derivatives(u).d1 - cone.derivatives(u, apexV - 3.0).du).length(), 1e-12);
    }
}

// At a pole or an apex the parallel has no radius: it is a CircleCurve of radius exactly 0,
// which evaluates to the point at every parameter.
TEST(IsoCurve, AParallelAtAPoleOrApexIsAPointAsACircleOfRadiusZero) {
    const Frame f = tilted(false);
    const Sphere sphere(f, 3.0);
    const auto pole = isoCurve(sphere, false, kPi / 2);
    const auto* circle = dynamic_cast<const CircleCurve*>(pole.get());
    ASSERT_NE(circle, nullptr);
    EXPECT_EQ(circle->radius(), 0.0);
    for (const double t : {0.0, 1.0, 4.0}) {
        EXPECT_LE((pole->evaluate(t) - sphere.evaluate(0.7, kPi / 2)).length(), 1e-12);
    }

    const Cone cone(f, 2.0, 0.3, 0.4);
    const double apexV = -2.0 / (0.4 * std::tan(0.3));
    const auto apex = isoCurve(cone, false, apexV);
    const auto* point = dynamic_cast<const CircleCurve*>(apex.get());
    ASSERT_NE(point, nullptr);
    EXPECT_EQ(point->radius(), 0.0);
    EXPECT_LE((apex->evaluate(2.0) - cone.evaluate(1.0, apexV)).length(), 1e-12);
}

TEST(IsoCurve, ANurbsSurfaceGivesItsOtherDirectionsKnotsAndDegree) {
    const auto s = bicubicRational();
    const auto along = isoCurve(*s, true, 0.4);
    const auto* nurbs = dynamic_cast<const NurbsCurve*>(along.get());
    ASSERT_NE(nurbs, nullptr);
    EXPECT_EQ(nurbs->degree(), s->degreeV());
    EXPECT_EQ(nurbs->knots(), s->knotsV());
    EXPECT_EQ(nurbs->controlPointCount(), s->controlPointCountV());
}

TEST(IsoCurve, ANonFiniteParameterGivesNothing) {
    const Plane plane(tilted(false));
    EXPECT_EQ(isoCurve(plane, true, std::nan("")), nullptr);
}
