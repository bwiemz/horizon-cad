// Profiles of ellipses and splines: what an extrude, a revolve, a sweep and a loft make of one,
// each by formula.

#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <map>
#include <memory>
#include <set>
#include <string>
#include <utility>
#include <vector>

#include "ExactBooleanResults.h"
#include "ExactShapes.h"
#include "ExactSweepCases.h"
#include "SketchSplines.h"
#include "horizon/drafting/DraftArc.h"
#include "horizon/drafting/DraftEllipse.h"
#include "horizon/drafting/DraftLine.h"
#include "horizon/drafting/DraftSpline.h"
#include "horizon/modeling/ExactBlend.h"
#include "horizon/modeling/ExactLoft.h"
#include "horizon/modeling/ExactReface.h"
#include "horizon/modeling/ExactSweep.h"
#include "horizon/modeling/Extrude.h"
#include "horizon/modeling/MassProperties.h"
#include "horizon/modeling/ProfileValidator.h"
#include "horizon/modeling/Revolve.h"

using namespace hz::swept_cases;
using hz::boolean_cases::measure;
using hz::draft::DraftEllipse;
using hz::draft::DraftLine;
using hz::draft::DraftSpline;
using hz::draft::SketchPlane;
using hz::model::Extrude;
using hz::model::ProfileValidator;
using hz::model::Revolve;
using hz::model::exact::Between;
using hz::model::exact::BooleanOutcome;
using hz::model::exact::BooleanResult;
namespace topo = hz::topo;

namespace {

using SolidPtr = std::unique_ptr<topo::Solid>;

void add(Entities& to, std::shared_ptr<hz::draft::DraftEntity> entity) {
    entity->setId(to.size() + 1);
    to.push_back(std::move(entity));
}

Entities ellipse(Vec2 middle, double major, double minor, double turned = 0.0) {
    Entities one;
    add(one, std::make_shared<DraftEllipse>(middle, major, minor, turned));
    return one;
}

/// Half an ellipse from the angle @p from on, and the line that closes it.
Entities halfEllipse(Vec2 middle, double major, double minor, double from, double turned = 0.0) {
    auto half = std::make_shared<DraftEllipse>(middle, major, minor, turned);
    half->setPart(from, kPi);
    Entities both;
    const Vec2 start = half->startPoint(), end = half->endPoint();
    add(both, std::move(half));
    add(both, std::make_shared<DraftLine>(end, start));
    return both;
}

/// A closed uniform spline with no corner.
const std::vector<Vec2> kBean = {{10, 0}, {8, 7}, {0, 5}, {-7, 8}, {-10, -1}, {-3, -9}, {6, -7}};

Entities closedSpline(const std::vector<Vec2>& points) {
    Entities one;
    add(one, std::make_shared<DraftSpline>(points, true));
    return one;
}

/// What a uniform cubic B-spline of four points is at @p t of its span.
Vec2 onSpan(const Vec2& a, const Vec2& b, const Vec2& c, const Vec2& d, double t) {
    const double s = 1.0 - t;
    return (a * (s * s * s) + b * (3 * t * t * t - 6 * t * t + 4) +
            c * (-3 * t * t * t + 3 * t * t + 3 * t + 1) + d * (t * t * t)) /
           6.0;
}

/// Twice what the spline of @p points sweeps about the origin, span for span.
double twiceSwept(const std::vector<Vec2>& points, bool isClosed) {
    const std::size_t n = points.size(), spans = isClosed ? n : n - 3;
    double sum = 0.0;
    for (std::size_t i = 0; i < spans; ++i) {
        const auto at = [&](double t) {
            return onSpan(points[i], points[(i + 1) % n], points[(i + 2) % n], points[(i + 3) % n],
                          t);
        };
        // Of p(t) cross p'(t), p' as the exact difference of a cubic over two steps each way.
        sum += byGauss([&](double t) {
            constexpr double h = 0.25;
            const Vec2 way = (at(t + h) - at(t - h)) * (8.0 / (12.0 * h)) -
                             (at(t + 2 * h) - at(t - 2 * h)) * (1.0 / (12.0 * h));
            return at(t).cross(way);
        });
    }
    return sum;
}

BooleanResult asResult(SolidPtr solid) {
    BooleanResult result;
    result.outcome = BooleanOutcome::Made;
    result.bodies.push_back(std::move(solid));
    return result;
}

/// Expects @p solid to be sound, exact all over, and of @p volume.
void expectSolid(SolidPtr solid, double volume, std::size_t faces, double within = 1e-9) {
    ASSERT_TRUE(solid);
    EXPECT_EQ(solid->faceCount(), faces);
    EXPECT_NEAR(measure(*solid).volume, volume, within * volume);
    hz::boolean_cases::expectSound(asResult(std::move(solid)), 1);
}

SolidPtr extruded(const Entities& profile, double by, const SketchPlane& on = {},
                  Vec3 way = {0, 0, 0}) {
    std::string why;
    if (!(way.length() > 0.0)) way = on.normal();
    SolidPtr made = Extrude::exact(profile, on, way, by, "x", &why);
    EXPECT_TRUE(made) << why;
    return made;
}

SolidPtr turned(const Entities& profile, double by = 2.0 * kPi, Vec3 axis = {0, 1, 0},
                Vec3 at = {0, 0, 0}) {
    std::string why;
    SolidPtr made = Revolve::exact(profile, {}, at, axis, by, "r", &why);
    EXPECT_TRUE(made) << why;
    return made;
}

std::set<std::string> facesOf(const topo::Solid& solid) {
    std::set<std::string> names;
    for (const topo::Face& face : solid.faces()) names.insert(face.topoId.tag());
    return names;
}

SketchPlane tilted() {
    return SketchPlane({3, -2, 5}, Vec3(0.3, -0.4, 0.8).normalized(),
                       Vec3(0.8, 0.6, 0.0).normalized());
}

}  // namespace

// ---- Extrudes

TEST(FreeProfiles, AnEllipseIsExtruded) {
    SolidPtr solid = extruded(ellipse({3, 4}, 12, 5, 0.4), 7);
    ASSERT_TRUE(solid);
    EXPECT_EQ(facesOf(*solid), (std::set<std::string>{"x/cap_bottom", "x/cap_top", "x/side:e1"}));
    expectSolid(std::move(solid), kPi * 12 * 5 * 7, 3);
    expectSolid(extruded(ellipse({3, 4}, 12, 5, 0.4), 7, tilted()), kPi * 12 * 5 * 7, 3);
    // Not square to the sketch: what stands on it counts for as high as that rises.
    const Vec3 way = Vec3(0.3, 0.2, 0.9).normalized();
    expectSolid(extruded(ellipse({3, 4}, 12, 5, 0.4), 7, {}, way), kPi * 12 * 5 * 7 * way.z, 3);
    // Long and thin, and with its long axis called its short one.
    expectSolid(extruded(ellipse({0, 0}, 100, 0.5), 2), kPi * 100, 3);
    expectSolid(extruded(ellipse({0, 0}, 0.5, 100, 1.0), 2), kPi * 100, 3);
}

TEST(FreeProfiles, PartOfAnEllipseIsExtruded) {
    for (const double from : {0.0, 0.7, 3.0, 5.5}) {
        for (const bool isFlipped : {false, true}) {
            SCOPED_TRACE(from);
            Entities half = halfEllipse({1, 2}, 9, 4, from, 0.3);
            // Whichever comes first, and either way round.
            if (isFlipped) std::swap(half[0], half[1]);
            expectSolid(extruded(half, 3), 0.5 * kPi * 9 * 4 * 3, 4);
        }
    }
}

TEST(FreeProfiles, AClosedSplineIsExtruded) {
    const double area = std::abs(0.5 * twiceSwept(kBean, true));
    expectSolid(extruded(closedSpline(kBean), 4), area * 4, 3);
    std::vector<Vec2> back = kBean;
    std::reverse(back.begin(), back.end());
    expectSolid(extruded(closedSpline(back), 4, tilted()), area * 4, 3);
    const Vec3 way = Vec3(-0.5, 0.1, 0.7).normalized();
    expectSolid(extruded(closedSpline(kBean), 4, {}, way), area * 4 * way.z, 3);
}

TEST(FreeProfiles, ASplineAmongLinesIsExtruded) {
    const std::vector<Vec2> points = {{0, 0}, {10, 8}, {20, -6}, {30, 5}, {40, 2}, {50, 0}};
    const Vec2 start = onSpan(points[0], points[1], points[2], points[3], 0.0);
    const Vec2 end = onSpan(points[2], points[3], points[4], points[5], 1.0);
    const std::vector<Vec2> rest = {end, {40, -20}, {10, -20}, start};
    double twice = twiceSwept(points, false);
    for (std::size_t i = 0; i + 1 < rest.size(); ++i) twice += rest[i].cross(rest[i + 1]);
    Entities profile;
    add(profile, std::make_shared<DraftSpline>(points));
    for (std::size_t i = 0; i + 1 < rest.size(); ++i) {
        // Drawn in no one direction.
        add(profile, i % 2 == 0 ? std::make_shared<DraftLine>(rest[i], rest[i + 1])
                                : std::make_shared<DraftLine>(rest[i + 1], rest[i]));
    }
    expectSolid(extruded(profile, 6), std::abs(0.5 * twice) * 6, 6);
    std::reverse(profile.begin(), profile.end());
    expectSolid(extruded(profile, 6, tilted()), std::abs(0.5 * twice) * 6, 6);
}

TEST(FreeProfiles, ASplineWithCornersSweepsAFaceFromEachToTheNext) {
    // Three points on one another are a corner, and straight on both sides of it.
    const Vec2 a{0, 0}, b{30, 0}, c{12, 25};
    const std::vector<Vec2> points = {a, a, a, {10, -6}, {20, 6}, b, b, b, {28, 15}, c, c, c};
    SolidPtr solid = extruded(closedSpline(points), 5);
    ASSERT_TRUE(solid);
    // Curved, curved, and straight from the third back to the first.
    EXPECT_EQ(facesOf(*solid), (std::set<std::string>{"x/cap_bottom", "x/cap_top", "x/side:e1.0",
                                                      "x/side:e1.1", "x/side:e1.2"}));
    expectSolid(std::move(solid), std::abs(0.5 * twiceSwept(points, true)) * 5, 5);
}

TEST(FreeProfiles, OnesWithHolesAreExtruded) {
    Entities plate = outline({{-40, -30}, {40, -30}, {40, 30}, {-40, 30}});
    add(plate, std::make_shared<DraftEllipse>(Vec2(-20, 0), 12, 5, 0.6));
    std::vector<Vec2> bean = kBean;
    for (Vec2& p : bean) p += Vec2(18, 4);
    add(plate, std::make_shared<DraftSpline>(bean, true));
    const double hole = std::abs(0.5 * twiceSwept(kBean, true));
    expectSolid(extruded(plate, 3), (80 * 60 - kPi * 12 * 5 - hole) * 3, 8);
    // An ellipse in an ellipse.
    Entities ring = ellipse({0, 0}, 20, 10);
    add(ring, std::make_shared<DraftEllipse>(Vec2(1, 0), 15, 6, 0.1));
    expectSolid(extruded(ring, 3), kPi * (200 - 90) * 3, 4);
}

// A part from before the exact kernel is built of facets, by the names of its time.
TEST(FreeProfiles, FacetsLieOnWhatIsMade) {
    using hz::model::NamingScheme;
    const double area = std::abs(0.5 * twiceSwept(kBean, true));
    for (const NamingScheme naming :
         {NamingScheme::Positional, NamingScheme::FromGeometry, NamingScheme::Stable}) {
        SCOPED_TRACE(static_cast<int>(naming));
        const auto expectIn = [](const SolidPtr& solid, const std::string& why, double volume) {
            ASSERT_TRUE(solid) << why;
            EXPECT_TRUE(solid->isValid()) << solid->validationReport();
            const auto found = hz::model::MassPropertiesCalculator::compute(*solid);
            ASSERT_TRUE(found.valid) << found.problem;
            EXPECT_NEAR(found.volume, volume, 0.01 * volume);
        };
        std::string why;
        const Vec3 up(0, 0, 1);
        expectIn(
            Extrude::execute(ellipse({3, 4}, 12, 5, 0.4), {}, up, 7, "x", 64, 0.0, &why, naming),
            why, kPi * 12 * 5 * 7);
        expectIn(Extrude::execute(closedSpline(kBean), {}, up, 7, "x", 64, 0.0, &why, naming), why,
                 area * 7);
        expectIn(Revolve::execute(ellipse({20, 3}, 9, 4, 0.5), {}, {0, 0, 0}, {0, 1, 0}, 2 * kPi,
                                  "r", 64, 0.0, &why, naming),
                 why, 2 * kPi * 20 * kPi * 9 * 4);
        expectIn(Revolve::execute(halfEllipse({0, 3}, 4, 9, -kPi / 2), {}, {0, 0, 0}, {0, 1, 0},
                                  2 * kPi, "r", 64, 0.0, &why, naming),
                 why, 4.0 / 3.0 * kPi * 9 * 4 * 4);
    }
}

// ---- Revolves

TEST(FreeProfiles, HalfAnEllipseMakesAnEllipsoid) {
    // About its long axis, which lies along y, and about its short one.
    expectSolid(turned(halfEllipse({0, 3}, 9, 4, kPi, kPi / 2)), 4.0 / 3.0 * kPi * 9 * 4 * 4, 1);
    expectSolid(turned(halfEllipse({0, 3}, 4, 9, -kPi / 2)), 4.0 / 3.0 * kPi * 9 * 4 * 4, 1);
    expectSolid(turned(halfEllipse({0, 3}, 9, 4, -kPi / 2)), 4.0 / 3.0 * kPi * 9 * 9 * 4, 1);
    expectSolid(turned(halfEllipse({0, 3}, 9, 4, -kPi / 2), 1.0), 4.0 / 6.0 * 9 * 9 * 4, 3);
}

TEST(FreeProfiles, AnEllipseOrASplineBesideTheAxisMakesARing) {
    expectSolid(turned(ellipse({20, 3}, 9, 4, 0.5)), 2 * kPi * 20 * kPi * 9 * 4, 1);
    expectSolid(turned(ellipse({20, 3}, 9, 4, 0.5), 2.0), 2.0 * 20 * kPi * 9 * 4, 3);
    expectSolid(turned(ellipse({-20, 3}, 9, 4, 0.5), 2.0), 2.0 * 20 * kPi * 9 * 4, 3);
    // Of a spline and its mirror image, the two rings are as large: together they turn about the
    // middle of both.
    std::vector<Vec2> one = kBean, other = kBean;
    for (Vec2& p : one) p = Vec2(30 + p.x, p.y);
    for (Vec2& p : other) p = Vec2(30 - p.x, p.y);
    const double area = std::abs(0.5 * twiceSwept(kBean, true));
    SolidPtr first = turned(closedSpline(one)), second = turned(closedSpline(other));
    ASSERT_TRUE(first && second);
    EXPECT_NEAR(measure(*first).volume + measure(*second).volume, 2 * 2 * kPi * 30 * area,
                1e-9 * 4 * kPi * 30 * area);
    hz::boolean_cases::expectSound(asResult(std::move(first)), 1);
    hz::boolean_cases::expectSound(asResult(std::move(second)), 1);
}

TEST(FreeProfiles, OneThatTouchesTheAxisComesToAPointThere) {
    // A ring with no hole. Started off its touching place, which is nowhere special of it.
    const double major = 9, minor = 4, turnedBy = 0.5;
    const double reach = std::hypot(major * std::cos(turnedBy), minor * std::sin(turnedBy));
    expectSolid(turned(ellipse({reach, 3}, major, minor, turnedBy)),
                2 * kPi * reach * kPi * major * minor, 1);
    // An open part of one that does, and the line across from end to end.
    auto most = std::make_shared<DraftEllipse>(Vec2(reach, 3), major, minor, turnedBy);
    const double touches = std::atan2(minor * std::sin(turnedBy), -major * std::cos(turnedBy));
    most->setPart(touches - 1.0, 2.0);
    const Vec2 start = most->startPoint(), end = most->endPoint();
    Entities profile;
    add(profile, std::move(most));
    add(profile, std::make_shared<DraftLine>(end, start));
    SolidPtr solid = turned(profile);
    ASSERT_TRUE(solid);
    EXPECT_EQ(facesOf(*solid), (std::set<std::string>{"r/revolved:e1/piece:0",
                                                      "r/revolved:e1/piece:1", "r/revolved:e2"}));
    hz::boolean_cases::expectSound(asResult(std::move(solid)), 1);
}

TEST(FreeProfiles, ASplineToTheAxisIsAVase) {
    // From the axis at its foot to the axis at its top; each end a point of it.
    const auto spline = DraftSpline::onKnots({{0, 0}, {12, 0}, {2, 10}, {9, 20}, {0, 24}}, {}, 3,
                                             {0, 0, 0, 0, 0.5, 1, 1, 1, 1});
    ASSERT_TRUE(spline);
    const auto curve = spline->curve();
    double volume = 0.0;
    for (const double from : {0.0, 0.5}) {
        volume += 0.5 * byGauss([&](double u) {
                      const double t = from + 0.5 * u;
                      const Vec3 at = curve->evaluate(t);
                      return kPi * at.x * at.x * curve->derivative(t).y;
                  });
    }
    Entities profile;
    add(profile, spline);
    add(profile, std::make_shared<DraftLine>(Vec2(0, 24), Vec2(0, 0)));
    expectSolid(turned(profile), volume, 1);
    expectSolid(turned(profile, 1.5), volume * 1.5 / (2 * kPi), 3);
}

// What comes to the axis more than once is, all round, an outside and a void between each two
// places, each a shell of its own, that meet at a point: and is cut as any other. (It was one
// shell, no valid solid, and the next cut was refused for it.)
TEST(FreeProfiles, WhatTouchesTheAxisTwiceHasAVoidBetween) {
    const auto line = [](double a, double b, double c, double d) {
        return std::make_shared<DraftLine>(Vec2(a, b), Vec2(c, d));
    };
    // A disc of radius 20, 20 high, less what is between it and the axis: two half circles of
    // radius 5, or a parabola's x = 5 (1 - 2t)^2, y = 10t - 10, twice.
    Entities arcs, spline;
    add(arcs, std::make_shared<hz::draft::DraftArc>(Vec2(5, -5), 5, kPi / 2, 3 * kPi / 2));
    add(arcs, std::make_shared<hz::draft::DraftArc>(Vec2(5, 5), 5, kPi / 2, 3 * kPi / 2));
    add(spline, DraftSpline::onKnots({{5, -10}, {-5, -5}, {5, 0}, {-5, 5}, {5, 10}}, {}, 2,
                                     {0, 0, 0, 1, 1, 2, 2, 2}));
    for (Entities* one : {&arcs, &spline}) {
        add(*one, line(5, 10, 20, 10));
        add(*one, line(20, 10, 20, -10));
        add(*one, line(20, -10, 5, -10));
    }
    const double underArcs = 2 * (500 - 250.0 / 3 - 125 * kPi);  // of x^2 along y
    for (const auto& [profile, under] : {std::pair{arcs, underArcs}, {spline, 100.0}}) {
        SCOPED_TRACE(under);
        for (const double by : {2 * kPi, 1.0}) {
            SCOPED_TRACE(by);
            const bool isWhole = by > 6.0;
            const double volume = by / 2 * (400 * 20 - under);
            SolidPtr solid = turned(profile, by);
            ASSERT_TRUE(solid);
            EXPECT_TRUE(solid->isValid());
            EXPECT_EQ(solid->shells().size(), isWhole ? 2u : 1u);
            EXPECT_NEAR(measure(*solid).volume, volume, 1e-9 * volume);
            const auto bite = hz::boolean_cases::renamed(
                hz::model::exact::makeBlock({12, -3, -3}, {30, 3, 3}), "bite");
            const BooleanResult cut =
                hz::model::exact::combine(*solid, *bite, hz::model::BooleanType::Subtract);
            ASSERT_EQ(cut.outcome, BooleanOutcome::Made) << cut.reason;
            ASSERT_EQ(cut.bodies.size(), 1u);
            EXPECT_TRUE(cut.bodies.front()->isValid());
            // The bite is within the rim, from x = 12 to the circle of radius 20, of which a turn
            // of less than one has the half on one side of the profile.
            const double deep = byGauss([](double t) {
                                    const double z = 3 * t;
                                    return 3 * (std::sqrt(400 - z * z) - 12);
                                }) *
                                6 * (isWhole ? 2 : 1);
            EXPECT_NEAR(measure(*cut.bodies.front()).volume, volume - deep, 1e-9 * volume);
        }
    }
}

// So does one closed spline by itself, wherever it starts, and a hole through what stands on the
// axis.
TEST(FreeProfiles, AClosedSplineMayTouchTheAxisTwice) {
    // Of two parabolas x = 6 (1 - 2t)^2 beside the axis and a wide round back.
    const std::vector<Vec2> points = {{6, -10}, {-6, -5}, {6, 0},    {-6, 5}, {6, 10},
                                      {18, 15}, {30, 0},  {18, -15}, {6, -10}};
    const std::vector<double> knots = {0, 0, 0, 1, 1, 2, 2, 3, 3, 4, 4, 4};
    const auto spline = DraftSpline::onKnots(points, {}, 2, knots);
    ASSERT_TRUE(spline);
    const auto curve = spline->curve();
    double volume = 0.0;
    for (int span = 0; span < 4; ++span) {
        volume += byGauss([&](double t) {
            const Vec3 at = curve->evaluate((span + t) / 4.0 * curve->tMax());
            return kPi * at.x * at.x * curve->derivative((span + t) / 4.0 * curve->tMax()).y *
                   curve->tMax() / 4.0;
        });
    }
    Entities profile;
    add(profile, spline);
    SolidPtr solid = turned(profile);
    ASSERT_TRUE(solid);
    EXPECT_TRUE(solid->isValid());
    EXPECT_EQ(solid->shells().size(), 2u);
    EXPECT_NEAR(measure(*solid).volume, std::abs(volume), 1e-9 * std::abs(volume));
}

// A shape that crosses itself in a loop far smaller than a chord of it does so still, and one whose
// spline has two knots all but at one place does not.
TEST(FreeProfiles, ASplinesCrossingIsSeenHoweverSmall) {
    for (const double e : {0.3, 0.03, 0.01, 0.005}) {
        SCOPED_TRACE(e);
        // x = 100 t^2 and y = 100 (t^3 - e^2 t) for t from -0.863 to 1.137, by its blossom.
        const double a = -0.863, b = 1.137;
        const auto at = [e](double p, double q, double r) {
            return Vec2(100 * (p * q + q * r + p * r) / 3,
                        100 * (p * q * r - e * e * (p + q + r) / 3));
        };
        const Vec2 from = at(a, a, a), to = at(b, b, b);
        Entities profile;
        add(profile, DraftSpline::onKnots({from, at(a, a, b), at(a, b, b), to}, {}, 3,
                                          {0, 0, 0, 0, 1, 1, 1, 1}));
        add(profile, std::make_shared<DraftLine>(to, Vec2(300, to.y)));
        add(profile, std::make_shared<DraftLine>(Vec2(300, to.y), Vec2(300, from.y)));
        add(profile, std::make_shared<DraftLine>(Vec2(300, from.y), from));
        const auto read = ProfileValidator::regions(profile);
        EXPECT_FALSE(read.ok());
        EXPECT_EQ(read.errorMessage.rfind("the profile crosses itself at (", 0), 0u)
            << read.errorMessage;
    }
    double area = 0.0;
    for (const double apart : {1e-3, 1e-6, 1e-7, 1e-8, 1e-12}) {
        SCOPED_TRACE(apart);
        Entities profile;
        add(profile, DraftSpline::onKnots({{0, 0}, {5, 10}, {12, 10}, {20, 5}, {25, -5}, {30, 0}},
                                          {}, 3, {0, 0, 0, 0, 0.5, 0.5 + apart, 1, 1, 1, 1}));
        add(profile, DraftSpline::onKnots({{30, 0}, {15, -20}, {0, 0}}, {}, 2, {0, 0, 0, 1, 1, 1}));
        const auto read = ProfileValidator::regions(profile);
        EXPECT_TRUE(read.ok()) << read.errorMessage;
        SolidPtr solid = extruded(profile, 10);
        ASSERT_TRUE(solid);
        const double now = measure(*solid).volume;
        if (area > 0.0) {
            EXPECT_NEAR(now, area, 100 * 1e-3);
        }
        area = now;
        hz::boolean_cases::expectSound(asResult(std::move(solid)), 1);
    }
}

// A large profile's curves are joined over what a model of its size does not tell apart, by
// whatever is made of it; and over no more. (A millionth was all, whatever the size.)
TEST(FreeProfiles, EndsAsNearAsTheSizeTellsApartAreJoined) {
    // A half circle of radius 100 on a rectangle 200 by 50, beside the axis; one end of it, and
    // of an ellipse's half in its place, is off the rectangle's corner.
    for (const bool isRound : {true, false}) {
        SCOPED_TRACE(isRound);
        const double high = isRound ? 100.0 : 60.0;
        const auto drawn = [&](double off) {
            Entities profile;
            if (isRound) {
                add(profile, std::make_shared<hz::draft::DraftArc>(Vec2(300, 50), 100, 0, kPi));
            } else {
                auto half = std::make_shared<DraftEllipse>(Vec2(300, 50), 100, 60, 0.0);
                half->setPart(0.0, kPi);
                add(profile, half);
            }
            add(profile, std::make_shared<DraftLine>(Vec2(200, 50 - off), Vec2(200, 0)));
            add(profile, std::make_shared<DraftLine>(Vec2(200, 0), Vec2(400, 0)));
            add(profile, std::make_shared<DraftLine>(Vec2(400, 0), Vec2(400 + off, 50)));
            return profile;
        };
        const Entities open = drawn(1e-4);
        EXPECT_FALSE(ProfileValidator::regions(open).ok());
        EXPECT_FALSE(ProfileValidator::validate(open).isClosed);
        EXPECT_NE(ProfileValidator::regions(open).errorMessage.find("do not meet"),
                  std::string::npos)
            << ProfileValidator::regions(open).errorMessage;

        const Entities profile = drawn(1.5e-5);
        EXPECT_TRUE(ProfileValidator::validate(profile).isClosed);
        const double area = 200 * 50 + kPi / 2 * 100 * high;
        expectSolid(extruded(profile, 10), area * 10, 6, 1e-6);
        expectSolid(turned(profile), 2 * kPi * 300 * area, 4, 1e-6);
        expectSolid(turned(profile, 1.0), 300 * area, 6, 1e-6);
        std::string why;
        Entities path;
        add(path, std::make_shared<DraftLine>(Vec2(0, 0), Vec2(0, 500)));
        const SketchPlane upright({300, 0, 0}, {0, -1, 0}, {1, 0, 0});
        SolidPtr swept = hz::model::exact::sweep(profile, {}, {path, upright}, "s", &why);
        ASSERT_TRUE(swept) << why;
        expectSolid(std::move(swept), area * 500, 6, 1e-6);
        SolidPtr lofted = hz::model::exact::loft(
            {{profile, {}}, {profile, SketchPlane({0, 0, 40}, {0, 0, 1}, {1, 0, 0})}},
            Between::Straight, "l", &why);
        ASSERT_TRUE(lofted) << why;
        expectSolid(std::move(lofted), area * 40, 6, 1e-6);
    }
}

// ---- Sweeps

namespace {

SolidPtr sweptAlong(const Walk& walk, const Entities& profile, const SketchPlane& plane) {
    std::string why;
    SolidPtr made = hz::model::exact::sweep(profile, plane, {walk.drawn(), walk.plane}, "s", &why);
    EXPECT_TRUE(made) << why;
    return made;
}

/// So many places along each curve of @p profile, all but its end.
std::vector<Vec2> placesOn(const Entities& profile, int places) {
    std::vector<Vec2> found;
    for (const auto& entity : profile) {
        const auto* line = dynamic_cast<const DraftLine*>(entity.get());
        const auto* round = dynamic_cast<const hz::draft::DraftCircle*>(entity.get());
        const auto* oval = dynamic_cast<const DraftEllipse*>(entity.get());
        const auto* spline = dynamic_cast<const DraftSpline*>(entity.get());
        const auto curve = spline != nullptr ? spline->curve() : nullptr;
        for (int i = 0; i < places; ++i) {
            const double f = static_cast<double>(i) / places;
            if (line != nullptr) {
                found.push_back(line->start() + (line->end() - line->start()) * f);
            } else if (round != nullptr) {
                found.push_back(round->center() +
                                Vec2(std::cos(2 * kPi * f), std::sin(2 * kPi * f)) *
                                    round->radius());
            } else if (oval != nullptr) {
                found.push_back(oval->pointAt(oval->start() + oval->sweep() * f));
            } else {
                const Vec3 at =
                    curve->evaluate(curve->tMin() + (curve->tMax() - curve->tMin()) * f);
                found.push_back({at.x, at.y});
            }
        }
    }
    return found;
}

/// Paths with every kind of joint and leg.
std::vector<Walk> walks() {
    const std::vector<Vec2> bends = {{-10, 0}, {0, 0},   {10, 0}, {20, 6},
                                     {30, 2},  {40, 12}, {50, 12}};
    return {onFloor({go(20)}),
            onFloor({go(20), bend(10, 1.2), go(5)}),
            onFloor({go(20), corner(0.8), go(15)}),
            onFloor({bend(12, 1.0), corner(0.6), bend(14, -0.7)}),
            onFloor({bend(12, 1.0), corner(-0.6), go(10)}),
            onFloor({wave(bends)}),
            onFloor({go(12), corner(0.4), wave(bends)})};
}

}  // namespace

TEST(FreeProfiles, AnEllipseSweepsAsMuchAsItsMiddleGoes) {
    const Entities oval = ellipse({0, 0}, 3, 1.5, 0.4);
    const double area = kPi * 3 * 1.5;
    SolidPtr solid = sweptAlong(onFloor({go(20), bend(10, 1.2), go(5)}), oval, across());
    ASSERT_TRUE(solid);
    EXPECT_EQ(facesOf(*solid),
              (std::set<std::string>{"s/cap_bottom", "s/cap_top", "s/swept:e1/along:e101",
                                     "s/swept:e1/along:e102", "s/swept:e1/along:e103"}));
    expectSolid(std::move(solid), area * (25 + 12), 5);
    expectSolid(sweptAlong(onFloor({go(20)}), oval, across()), area * 20, 3);
    expectSolid(sweptAlong(onFloor({go(20), corner(0.8), go(15)}), oval, across()), area * 35, 4);
    expectSolid(sweptAlong(onFloor({go(20)}), oval, across(0.3)), area * 20 * std::cos(0.3), 3);
}

/// The area of the outline through @p corners.
double areaOf(const std::vector<Vec2>& corners) {
    double twice = 0.0;
    for (std::size_t i = 0; i < corners.size(); ++i) {
        twice += corners[i].cross(corners[(i + 1) % corners.size()]);
    }
    return std::abs(0.5 * twice);
}

TEST(FreeProfiles, WhatIsSweptIsWhatAFinePolygonSweeps) {
    std::vector<Vec2> bean = kBean;
    for (Vec2& p : bean) p = p * 0.2 + Vec2(0.5, 1.0);
    for (const Entities& profile : {ellipse({0.4, -0.3}, 3, 1.5, 0.4), closedSpline(bean)}) {
        // It is less by what its chords leave out, which goes round the same way.
        const std::vector<Vec2> corners = placesOn(profile, 96);
        const double more = areaOf(placesOn(profile, 4096)) / areaOf(corners);
        for (const Walk& walk : walks()) {
            for (const SketchPlane& plane : {across(), across(0.2), across(-0.1, 0.15)}) {
                SCOPED_TRACE(&walk - &walks().front());
                SolidPtr solid = sweptAlong(walk, profile, plane);
                if (!solid) continue;
                const double volume = sizesOf(outline(corners), plane, walk).volume * more;
                EXPECT_NEAR(measure(*solid).volume, volume, 2e-5 * volume);
                hz::boolean_cases::expectSound(asResult(std::move(solid)), 1);
            }
        }
    }
}

// ---- Lofts

namespace {

SolidPtr lofted(const std::vector<LoftSection>& sections, Between between = Between::Straight) {
    std::string why;
    SolidPtr made = hz::model::exact::loft(sections, between, "l", &why);
    EXPECT_TRUE(made) << why;
    return made;
}

/// A circle of @p radius about the origin drawn as a spline: its four quarters.
Entities drawnRound(double radius) {
    const double w = std::sqrt(0.5), r = radius;
    Entities one;
    add(one, DraftSpline::onKnots(
                 {{r, 0}, {r, r}, {0, r}, {-r, r}, {-r, 0}, {-r, -r}, {0, -r}, {r, -r}, {r, 0}},
                 {1, w, 1, w, 1, w, 1, w, 1}, 2, {0, 0, 0, 1, 1, 2, 2, 3, 3, 4, 4, 4}));
    return one;
}

}  // namespace

TEST(FreeProfiles, AnEllipseIsLofted) {
    // Alike, from one to the other each half axis grows evenly.
    const auto between = [](double a0, double b0, double a1, double b1, double height) {
        return height *
               byGauss([&](double s) { return kPi * (a0 + (a1 - a0) * s) * (b0 + (b1 - b0) * s); });
    };
    expectSolid(lofted({{ellipse({0, 0}, 10, 4), level(0)}, {ellipse({0, 0}, 6, 5), level(12)}}),
                between(10, 4, 6, 5, 12), 3);
    // To a circle, which starts wherever is best.
    expectSolid(lofted({{ellipse({0, 0}, 10, 4), level(0)}, {circle({0, 0}, 5), level(12)}}),
                between(10, 4, 5, 5, 12), 3, 1e-3);
}

TEST(FreeProfiles, ASplineIsLofted) {
    std::vector<Vec2> less = kBean;
    for (Vec2& p : less) p = p * 0.5;
    const double area = std::abs(0.5 * twiceSwept(kBean, true));
    // A frustum of a cone over it.
    expectSolid(lofted({{closedSpline(kBean), level(0)}, {closedSpline(less), level(12)}}),
                12.0 / 3.0 * area * (1 + 0.5 + 0.25), 3);
    // One drawn the other way round is no other shape.
    std::reverse(less.begin(), less.end());
    expectSolid(lofted({{closedSpline(kBean), level(0)}, {closedSpline(less), level(12)}}),
                12.0 / 3.0 * area * (1 + 0.5 + 0.25), 3);
}

TEST(FreeProfiles, OnesOfEveryKindAreLoftedTogether) {
    const Entities square = outline({{-8, -8}, {8, -8}, {8, 8}, {-8, 8}});
    const std::vector<Entities> all = {ellipse({0, 0}, 10, 6, 0.3), closedSpline(kBean),
                                       circle({0, 0}, 7), square, halfEllipse({0, -3}, 9, 8, 0.0)};
    for (std::size_t i = 0; i < all.size(); ++i) {
        for (std::size_t j = 0; j < all.size(); ++j) {
            if (i == j) continue;
            SCOPED_TRACE(std::to_string(i) + " to " + std::to_string(j));
            SolidPtr two = lofted({{all[i], level(0)}, {all[j], level(15)}});
            if (two) hz::boolean_cases::expectSound(asResult(std::move(two)), 1);
            const std::size_t k = (j + 1) % all.size();
            SolidPtr three = lofted({{all[i], level(0)}, {all[j], level(15)}, {all[k], level(30)}},
                                    Between::Smooth);
            if (!three) continue;
            // The section between is on its sides.
            for (const Vec2& p : placesOn(all[j], 50)) {
                double off = 1e300;
                for (const topo::Face& face : three->faces()) {
                    if (face.topoId.tag().find("/cap_") != std::string::npos) continue;
                    const auto uv = face.exactSurface->invert({p.x, p.y, 15});
                    const Vec3 on = face.exactSurface->evaluate(uv.x, uv.y);
                    off = std::min(off, on.distanceTo({p.x, p.y, 15}));
                }
                EXPECT_LE(off, 1e-7) << p.x << ", " << p.y;
            }
            hz::boolean_cases::expectSound(asResult(std::move(three)), 1);
        }
    }
}

// Weights of a circle's quarters turn back where they meet. Through three alike that does not show;
// beside anything else it would be a crease between the sections, where no section has one.
TEST(FreeProfiles, ACreaseThatNoSectionHasIsRefused) {
    SolidPtr three =
        lofted({{drawnRound(5), level(0)}, {drawnRound(8), level(10)}, {drawnRound(5), level(20)}},
               Between::Smooth);
    // The radius goes as a parabola does.
    const double volume = 20 * byGauss([](double t) {
                              const double r = 5 + 12 * t * (1 - t);
                              return kPi * r * r;
                          });
    expectSolid(std::move(three), volume, 3);

    std::string why;
    const std::vector<LoftSection> unlike = {
        {drawnRound(5), level(0)}, {closedSpline(kBean), level(10)}, {drawnRound(5), level(20)}};
    EXPECT_FALSE(hz::model::exact::loft(unlike, Between::Smooth, "l", &why));
    EXPECT_EQ(why,
              "its curves change too much from one section to the next to go through smoothly; it "
              "can be made straight between its sections");
    SolidPtr straight = lofted(unlike);
    ASSERT_TRUE(straight);
    hz::boolean_cases::expectSound(asResult(std::move(straight)), 1);
}

// A place of a closed spline that rounding has moved over its start is the start: what goes round
// from there goes round once, and not twice for the nothing that is left before the end.
TEST(FreeProfiles, RoundFromBesideItsStartIsOnce) {
    for (const std::vector<Vec2>& points : {kBean, std::vector<Vec2>{{0, 0}, {5, 9}, {9, -2}}}) {
        const DraftSpline drawn(points, true);
        const auto whole = drawn.curve();
        const double start = whole->tMin(), once = whole->tMax() - start;
        const auto lengthOf = [](const hz::geo::NurbsCurve& curve) {
            constexpr int kParts = 1 << 12;
            const double by = (curve.tMax() - curve.tMin()) / kParts;
            double length = 0.0;
            for (int i = 0; i < kParts; ++i) {
                length += curve.evaluate(curve.tMin() + by * i)
                              .distanceTo(curve.evaluate(curve.tMin() + by * (i + 1)));
            }
            return length;
        };
        const double length = lengthOf(*whole);
        for (const double off :
             {1e-17, 1e-16, 1e-14, 1e-13, 9e-13, 1e-12, 1.1e-12, 3e-12, 5e-12, 1e-10, 1e-6, 0.3}) {
            for (const double from : {start + off * once, start + (1.0 - off) * once}) {
                SCOPED_TRACE(std::to_string(off * 1e12) + "e-12 off, from " + std::to_string(from));
                const auto round = hz::model::exact::roundOf(*whole, from, from + once);
                EXPECT_NEAR(round.tMax() - round.tMin(), once, 1e-11 * once);
                EXPECT_NEAR(lengthOf(round), length, 1e-5 * length);
                for (const double f : {0.0, 0.2, 0.5, 0.9, 1.0}) {
                    double at = from + f * once;
                    if (at > start + once) at -= once;
                    EXPECT_NEAR(round.evaluate(round.tMin() + f * (round.tMax() - round.tMin()))
                                    .distanceTo(whole->evaluate(at)),
                                0.0, 1e-9)
                        << f;
                }
            }
        }
    }
}

TEST(FreeProfiles, ALoftBetweenClosedSplinesIsMadeWhereverTheyStart) {
    // From one to the next they start where they go with one another, which rounding may put on
    // either side of where a spline does.
    for (const double radius : {4.0, 4.5, 5.0, 5.5, 6.0, 7.0}) {
        for (const double lean : {0.0, 0.4, 2.0}) {
            SCOPED_TRACE(std::to_string(radius) + ", turned by " + std::to_string(lean));
            std::vector<Vec2> bean;
            for (const Vec2& p : kBean) {
                bean.emplace_back(p.x * std::cos(lean) - p.y * std::sin(lean),
                                  p.x * std::sin(lean) + p.y * std::cos(lean));
            }
            SolidPtr three = lofted({{drawnRound(radius), level(0)},
                                     {closedSpline(bean), level(10)},
                                     {drawnRound(radius), level(20)}});
            ASSERT_TRUE(three);
            hz::boolean_cases::expectSound(asResult(std::move(three)), 1);
        }
    }
}

// ---- What comes after

namespace {

double lengthOf(const Entities& profile) {
    const std::vector<Vec2> places = placesOn(profile, 1 << 16);
    double length = 0.0;
    for (std::size_t i = 0; i < places.size(); ++i) {
        length += places[i].distanceTo(places[(i + 1) % places.size()]);
    }
    return length;
}

}  // namespace

TEST(FreeProfiles, AWallsThicknessIsOneAllRound) {
    for (const Entities& profile : {ellipse({3, 4}, 12, 7, 0.4), closedSpline(kBean)}) {
        const SolidPtr solid = extruded(profile, 10);
        ASSERT_TRUE(solid);
        const double area = measure(*solid).volume / 10, wall = 0.5;
        auto shelled =
            hz::model::exact::shell(*solid, wall, {topo::TopologyID::fromTag("x/cap_top")}, "wall");
        ASSERT_EQ(shelled.outcome, BooleanOutcome::Made) << shelled.reason;
        // Inside, the outline is as much shorter as a circle's is.
        const double inside = area - wall * lengthOf(profile) + kPi * wall * wall;
        const double volume = 10 * area - 9.5 * inside;
        EXPECT_NEAR(measure(*shelled.bodies.front()).volume, volume, 1e-7 * volume);
        hz::boolean_cases::expectSound(asResult(std::move(shelled.bodies.front())), 1);
    }
}

TEST(FreeProfiles, ARimIsRoundedAllRound) {
    for (const Entities& profile : {ellipse({3, 4}, 12, 7, 0.4), closedSpline(kBean)}) {
        const SolidPtr solid = extruded(profile, 10);
        ASSERT_TRUE(solid);
        const double radius = 0.8;
        topo::TopologyID rim;
        for (const topo::Edge& edge : solid->edges()) {
            if (edge.topoId.tag().find("cap_top") != std::string::npos) rim = edge.topoId;
        }
        auto made = hz::model::exact::fillet(*solid, {{rim, radius}}, "round");
        ASSERT_EQ(made.outcome, BooleanOutcome::Made) << made.reason;
        // What goes is a corner less a quarter disc, whose middle goes round a little inside.
        const double corner = radius * radius * (1 - kPi / 4);
        const double in = radius * (10 - 3 * kPi) / (3 * (4 - kPi));
        const double less = corner * (lengthOf(profile) - 2 * kPi * in);
        const double whole = measure(*solid).volume;
        EXPECT_NEAR(measure(*made.bodies.front()).volume, whole - less, 1e-7 * whole);
        hz::boolean_cases::expectSound(asResult(std::move(made.bodies.front())), 1);
    }
}

TEST(FreeProfiles, OnesCutOneAnother) {
    std::map<std::string, int> refused;
    const SolidPtr bean = extruded(closedSpline(kBean), 10);
    const SolidPtr oval = hz::boolean_cases::renamed(
        extruded(ellipse({9, 0}, 6, 4, 0.7), 20, SketchPlane({0, 0, -5}, {0, 0, 1}, {1, 0, 0})),
        "other");
    const SolidPtr across = hz::boolean_cases::renamed(
        extruded(ellipse({0, 5}, 6, 2, 0.2), 60, SketchPlane({0, 30, 0}, {0, -1, 0}, {1, 0, 0})),
        "other");
    ASSERT_TRUE(bean && oval && across);
    EXPECT_EQ(hz::boolean_cases::expectAddsUp(*bean, *oval, refused), 3);
    EXPECT_EQ(hz::boolean_cases::expectAddsUp(*bean, *across, refused), 3);
    for (const auto& [why, count] : refused) ADD_FAILURE() << why << ": " << count;
}
