// Profiles with holes and separate regions (Phase 131): the loops a sketch's
// curves make, nested by the even-odd rule, and extruded and revolved with
// their holes cut.

#include <gtest/gtest.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <limits>
#include <memory>
#include <random>
#include <string>
#include <utility>
#include <vector>

#include "../PortableRandom.h"
#include "horizon/drafting/BlockDefinition.h"
#include "horizon/drafting/DraftArc.h"
#include "horizon/drafting/DraftBlockRef.h"
#include "horizon/drafting/DraftCircle.h"
#include "horizon/drafting/DraftEllipse.h"
#include "horizon/drafting/DraftLine.h"
#include "horizon/drafting/DraftLinearDimension.h"
#include "horizon/drafting/DraftPolyline.h"
#include "horizon/drafting/DraftRectangle.h"
#include "horizon/drafting/DraftSpline.h"
#include "horizon/drafting/DraftText.h"
#include "horizon/drafting/SketchPlane.h"
#include "horizon/math/Constants.h"
#include "horizon/modeling/Extrude.h"
#include "horizon/modeling/MassProperties.h"
#include "horizon/modeling/ProfileValidator.h"
#include "horizon/modeling/Revolve.h"
#include "horizon/topology/Solid.h"

using hz::draft::DraftCircle;
using hz::draft::DraftEntity;
using hz::draft::DraftLine;
using hz::draft::DraftRectangle;
using hz::draft::SketchPlane;
using hz::math::kPi;
using hz::math::Vec2;
using hz::math::Vec3;
using hz::model::ProfileValidator;
using Profile = std::vector<std::shared_ptr<DraftEntity>>;

namespace {

std::shared_ptr<DraftEntity> rect(double x0, double y0, double x1, double y1) {
    return std::make_shared<DraftRectangle>(Vec2(x0, y0), Vec2(x1, y1));
}

std::shared_ptr<DraftEntity> circle(double x, double y, double r) {
    return std::make_shared<DraftCircle>(Vec2(x, y), r);
}

/// The area of a circle as the kernel facets it: a regular polygon of @p n
/// sides inscribed in it.
double facetedCircleArea(double r, int n) {
    return 0.5 * n * r * r * std::sin(2.0 * kPi / n);
}

double volumeOf(const hz::topo::Solid& solid) {
    return hz::model::MassPropertiesCalculator::compute(solid).volume;
}

}  // namespace

TEST(ProfileRegionsTest, LoopsInsideLoopsAreHolesAndIslands) {
    // A plate with a slot and two holes; an island inside the slot.
    const Profile plate = {rect(0, 0, 100, 60), circle(20, 30, 5), rect(40, 10, 90, 50),
                           circle(10, 50, 3), rect(55, 20, 75, 40)};
    const auto found = ProfileValidator::regions(plate);
    ASSERT_TRUE(found.ok()) << found.errorMessage;
    ASSERT_EQ(found.regions.size(), 2u) << "the plate, and the island in its slot";
    EXPECT_EQ(found.regions[0].holes.size(), 3u) << "two holes and the slot";
    EXPECT_TRUE(found.regions[1].holes.empty());
    EXPECT_FALSE(found.isSingleLoop());

    const auto single = ProfileValidator::regions({rect(0, 0, 1, 1)});
    EXPECT_TRUE(single.isSingleLoop());
}

TEST(ProfileRegionsTest, SeparateLoopsAreSeparateRegions) {
    const auto found = ProfileValidator::regions({rect(0, 0, 1, 1), circle(5, 5, 1)});
    ASSERT_TRUE(found.ok()) << found.errorMessage;
    EXPECT_EQ(found.regions.size(), 2u);
}

// Notes on a sketch are not its shape: they used to make any profile fail.
TEST(ProfileRegionsTest, NotesOnTheSketchArePassedOver) {
    const Profile noted = {rect(0, 0, 10, 10),
                           std::make_shared<hz::draft::DraftText>(Vec2(2, 2), "PLATE", 1.0),
                           std::make_shared<hz::draft::DraftLinearDimension>(
                               Vec2(0, 0), Vec2(10, 0), Vec2(5, -3),
                               hz::draft::DraftLinearDimension::Orientation::Horizontal)};
    const auto found = ProfileValidator::regions(noted);
    ASSERT_TRUE(found.ok()) << found.errorMessage;
    EXPECT_TRUE(found.isSingleLoop());
}

TEST(ProfileRegionsTest, WhatBoundsNoRegionIsRefusedWithWhere) {
    const auto crossing = ProfileValidator::regions({rect(0, 0, 10, 10), rect(5, 5, 15, 15)});
    EXPECT_FALSE(crossing.ok());
    EXPECT_NE(crossing.errorMessage.find("two loops of the profile meet at"), std::string::npos)
        << crossing.errorMessage;

    const auto open = ProfileValidator::regions(
        {rect(0, 0, 10, 10), std::make_shared<DraftLine>(Vec2(20, 0), Vec2(30, 0))});
    EXPECT_FALSE(open.ok());
    EXPECT_NE(open.errorMessage.find("(20, 0)"), std::string::npos) << open.errorMessage;

    auto block = std::make_shared<hz::draft::BlockDefinition>();
    block->name = "B";
    const auto ref = ProfileValidator::regions(
        {rect(0, 0, 1, 1), std::make_shared<hz::draft::DraftBlockRef>(block, Vec2(5, 5))});
    EXPECT_FALSE(ref.ok());
    EXPECT_NE(ref.errorMessage.find("block reference"), std::string::npos) << ref.errorMessage;

    EXPECT_FALSE(ProfileValidator::regions({}).ok());
    EXPECT_FALSE(
        ProfileValidator::regions({std::make_shared<hz::draft::DraftText>(Vec2(0, 0), "x", 1.0)})
            .ok())
        << "notes alone are no profile";
}

// A plate with two holes, extruded: the plate's volume less the holes', a
// closed solid of genus two, the hole walls named after their circles.
TEST(ProfileRegionsTest, APlateWithHolesExtrudes) {
    auto hole = circle(20, 30, 5);
    const Profile plate = {rect(0, 0, 100, 60), hole, circle(70, 30, 8)};
    std::string why;
    const auto solid =
        hz::model::Extrude::execute(plate, SketchPlane(), Vec3(0, 0, 1), 10.0, "extrude_1", 32, 0.0,
                                    &why, hz::model::NamingScheme::FromGeometry);
    ASSERT_NE(solid, nullptr) << why;
    EXPECT_TRUE(solid->checkManifold());
    EXPECT_TRUE(solid->checkEulerFormula());
    const double expected =
        (100.0 * 60.0 - facetedCircleArea(5, 32) - facetedCircleArea(8, 32)) * 10.0;
    EXPECT_NEAR(volumeOf(*solid), expected, expected * 1e-9);

    const std::string wall = "side:e" + std::to_string(hole->id());
    bool named = false;
    for (const auto& face : solid->faces()) {
        if (face.topoId.tag().find(wall) != std::string::npos) named = true;
    }
    EXPECT_TRUE(named) << "the hole's wall is named after its circle, so it can be picked again";

    // Downwards too, and with a negative distance.
    const auto down = hz::model::Extrude::execute(plate, SketchPlane(), Vec3(0, 0, 1), -10.0,
                                                  "extrude_1", 32, 0.0, &why);
    ASSERT_NE(down, nullptr) << why;
    EXPECT_NEAR(volumeOf(*down), expected, expected * 1e-9);
}

TEST(ProfileRegionsTest, SeparateRegionsExtrudeTogether) {
    std::string why;
    const auto solid =
        hz::model::Extrude::execute({rect(0, 0, 10, 10), rect(20, 0, 25, 4)}, SketchPlane(),
                                    Vec3(0, 0, 1), 2.0, "e", 32, 0.0, &why);
    ASSERT_NE(solid, nullptr) << why;
    EXPECT_NEAR(volumeOf(*solid), (100.0 + 20.0) * 2.0, 1e-9);
}

// A ring's cross-section with a window in it, revolved a quarter turn, and a
// whole turn: the window becomes a cut through the part, or a closed cavity.
TEST(ProfileRegionsTest, AProfileWithAHoleRevolves) {
    // In the XZ plane (x across, the sketch's y along world z), about z.
    const SketchPlane xz(Vec3(0, 0, 0), Vec3(0, -1, 0), Vec3(1, 0, 0));
    const Profile section = {rect(10, 0, 20, 10), rect(13, 3, 17, 7)};
    const double area = 100.0 - 16.0;  // both centroids at radius 15
    for (const double angle : {kPi / 2, 2.0 * kPi}) {
        SCOPED_TRACE(angle);
        std::string why;
        const auto solid = hz::model::Revolve::execute(section, xz, Vec3(0, 0, 0), Vec3(0, 0, 1),
                                                       angle, "revolve_1", 128, 0.0, &why);
        ASSERT_NE(solid, nullptr) << why;
        EXPECT_TRUE(solid->checkManifold());
        const double pappus = angle * 15.0 * area;
        EXPECT_NEAR(volumeOf(*solid), pappus, pappus * 0.002);
    }
}

// Ruling 22: a profile at a point that is not a number (as a fuzzed file can give) is refused,
// saying so, before anything is chained or indexed: a line's end, an arc's centre, a circle's
// radius. Extruded, exactly or as master did, it is refused alike.
TEST(ProfileRegionsTest, AProfileAtAPointThatIsNotANumberIsRefused) {
    const double nan = std::numeric_limits<double>::quiet_NaN();
    const double inf = std::numeric_limits<double>::infinity();
    const std::vector<std::pair<const char*, Profile>> cases = {
        {"a line's end",
         {std::make_shared<DraftLine>(Vec2(0, 0), Vec2(10, 0)),
          std::make_shared<DraftLine>(Vec2(10, 0), Vec2(nan, 10)),
          std::make_shared<DraftLine>(Vec2(nan, 10), Vec2(0, 0))}},
        {"a polyline's corner",
         {std::make_shared<hz::draft::DraftPolyline>(std::vector<Vec2>{{0, 0}, {10, 0}, {inf, 10}},
                                                     true)}},
        {"an arc's centre",
         {std::make_shared<hz::draft::DraftArc>(Vec2(nan, 0), 5.0, 0.0, kPi),
          std::make_shared<DraftLine>(Vec2(-5, 0), Vec2(5, 0))}},
        {"a circle's radius", {circle(0, 0, nan)}},
        {"a hole's centre", {rect(0, 0, 100, 60), circle(nan, 30, 5)}},
    };
    for (const auto& [what, profile] : cases) {
        SCOPED_TRACE(what);
        const auto found = ProfileValidator::regions(profile);
        EXPECT_FALSE(found.ok());
        EXPECT_NE(found.errorMessage.find("not a finite number"), std::string::npos)
            << found.errorMessage;
        const auto single = ProfileValidator::validate(profile);
        EXPECT_FALSE(single.isClosed);
        EXPECT_NE(single.errorMessage.find("not a finite number"), std::string::npos)
            << single.errorMessage;
        for (const auto naming :
             {hz::model::NamingScheme::Stable, hz::model::NamingScheme::FromGeometry}) {
            std::string why;
            EXPECT_EQ(hz::model::Extrude::execute(profile, SketchPlane(), Vec3(0, 0, 1), 2.0, "x",
                                                  32, 0.0, &why, naming),
                      nullptr);
            EXPECT_NE(why.find("not a finite number"), std::string::npos) << why;
        }
        std::string why;
        EXPECT_EQ(hz::model::Extrude::exact(profile, SketchPlane(), Vec3(0, 0, 1), 2.0, "x", &why),
                  nullptr);
        EXPECT_NE(why.find("not a finite number"), std::string::npos) << why;
    }
}

// ---- Told by the curves, not by a polygon along each

namespace {

/// A loop drawn round a circle, by its circle, by arcs, as an ellipse or as a spline.
enum class Round { Circle, Arcs, Ellipse, Spline };

/// The circle of @p radius about @p middle, whatever begins at the angle @p from.
Profile roundOf(Round as, Vec2 middle, double radius, double from) {
    const auto at = [&](double angle, double reach) {
        return middle + Vec2(std::cos(from + angle), std::sin(from + angle)) * reach;
    };
    switch (as) {
        case Round::Circle:
            return {circle(middle.x, middle.y, radius)};
        case Round::Arcs:
            return {std::make_shared<hz::draft::DraftArc>(middle, radius, from, from + 2.0),
                    std::make_shared<hz::draft::DraftArc>(middle, radius, from + 2.0, from)};
        case Round::Ellipse:
            return {std::make_shared<hz::draft::DraftEllipse>(middle, radius, radius, from)};
        case Round::Spline:
            break;
    }
    const double w = std::sqrt(0.5), out = radius / w;
    std::vector<Vec2> points;
    std::vector<double> weights;
    for (int k = 0; k <= 8; ++k) {
        points.push_back(at(k * kPi / 4, k % 2 == 0 ? radius : out));
        weights.push_back(k % 2 == 0 ? 1.0 : w);
    }
    points.back() = points.front();
    return {
        hz::draft::DraftSpline::onKnots(points, weights, 2, {0, 0, 0, 1, 1, 2, 2, 3, 3, 4, 4, 4})};
}

Profile both(Profile one, const Profile& other) {
    one.insert(one.end(), other.begin(), other.end());
    return one;
}

constexpr std::array<Round, 4> kRounds = {Round::Circle, Round::Arcs, Round::Ellipse,
                                          Round::Spline};

}  // namespace

// A hole over the edge of its plate by less than a chord of it would show was cut all the same,
// into a face whose two loops cross. One as near to the edge, but inside it, is a hole.
TEST(ProfileRegionsTest, AHoleOverTheEdgeByLittleIsFoundAndOneBesideItIsAHole) {
    std::mt19937 rng(20261229);
    hz::test::Uniform any(0.0, 2.0 * kPi), radii(1.0, 40.0);
    for (const Round as : kRounds) {
        for (const double over : {-1e-2, -1e-3, -1e-4, -1e-5, 1e-5, 1e-4, 1e-3, 1e-2}) {
            for (int k = 0; k < 20; ++k) {
                SCOPED_TRACE(testing::Message() << static_cast<int>(as) << ", over by " << over);
                const double radius = radii(rng);
                const Profile hole = roundOf(as, Vec2(50.0 - radius + over, 1.0), radius, any(rng));
                const auto found = ProfileValidator::regions(both({rect(-50, -50, 50, 50)}, hole));
                if (over > 0.0) {
                    EXPECT_FALSE(found.ok());
                    EXPECT_NE(found.errorMessage.find("two loops of the profile meet at (50, "),
                              std::string::npos)
                        << found.errorMessage;
                    continue;
                }
                ASSERT_TRUE(found.ok()) << found.errorMessage;
                ASSERT_EQ(found.regions.size(), 1u);
                EXPECT_EQ(found.regions.front().holes.size(), 1u);
            }
        }
    }
}

// Thinner than a chord of either stands off it, a ring is a ring.
TEST(ProfileRegionsTest, AThinRingIsARing) {
    std::mt19937 rng(20261229);
    hz::test::Uniform any(0.0, 2.0 * kPi);
    for (const Round outer : kRounds) {
        for (const Round inner : kRounds) {
            for (const double wall : {1e-1, 1e-3, 1e-5}) {
                SCOPED_TRACE(testing::Message() << static_cast<int>(outer) << " round "
                                                << static_cast<int>(inner) << ", " << wall);
                const Profile hole = roundOf(inner, {3, 4}, 10.0 - wall, any(rng));
                const Profile rim = roundOf(outer, {3, 4}, 10.0, any(rng));
                for (const Profile& ring : {both(rim, hole), both(hole, rim)}) {
                    const auto found = ProfileValidator::regions(ring);
                    ASSERT_TRUE(found.ok()) << found.errorMessage;
                    ASSERT_EQ(found.regions.size(), 1u);
                    ASSERT_EQ(found.regions.front().holes.size(), 1u);
                }
            }
        }
    }
}

// Between an arc and a chord of it there is room for a hole. It was taken for a part of its own,
// beside the plate.
TEST(ProfileRegionsTest, AHoleBetweenAnArcAndItsChordIsAHole) {
    for (const Round as : kRounds) {
        SCOPED_TRACE(static_cast<int>(as));
        const Profile rim = roundOf(as, {0, 0}, 100.0, 0.0);
        for (int k = 0; k < 64; ++k) {
            const double angle = (k + 0.5) * kPi / 32;
            for (const double from : {99.95, 100.05}) {
                const Profile disc =
                    both(rim, {circle(from * std::cos(angle), from * std::sin(angle), 0.01)});
                const auto found = ProfileValidator::regions(disc);
                ASSERT_TRUE(found.ok()) << found.errorMessage;
                ASSERT_EQ(found.regions.size(), from < 100.0 ? 1u : 2u);
            }
        }
    }
}

TEST(ProfileRegionsTest, LoopsInLoopsOfEveryKindAreHolesAndIslands) {
    Profile target;
    for (std::size_t i = 0; i < 12; ++i) {
        target = both(target, roundOf(kRounds.at(i % 4), {0, 0}, 5.0 + 3.0 * static_cast<double>(i),
                                      static_cast<double>(i)));
    }
    // Twice, beside one another, in no order.
    Profile more = target;
    for (const auto& entity : target) {
        auto moved = entity->clone();
        moved->translate({100, 0});
        more.push_back(std::move(moved));
    }
    std::shuffle(more.begin(), more.end(), std::mt19937(5));
    const auto found = ProfileValidator::regions(more);
    ASSERT_TRUE(found.ok()) << found.errorMessage;
    ASSERT_EQ(found.regions.size(), 12u);
    for (const auto& region : found.regions) {
        ASSERT_EQ(region.holes.size(), 1u);
        // The hole is the ring's own, not a wider one's.
        const auto sizeOf = [](const hz::model::ProfileValidationResult& loop) {
            hz::math::BoundingBox box;
            for (const auto& edge : loop.orderedEdges) box.expand(edge->boundingBox());
            return 0.5 * (box.max().x - box.min().x);
        };
        EXPECT_NEAR(sizeOf(region.outer) - sizeOf(region.holes.front()), 3.0, 0.5);
    }
}

// A side that runs into the arc beside it a second time, before the arc's first chord is out.
TEST(ProfileRegionsTest, ASideThatCrossesTheArcBesideItIsFound) {
    for (const double by : {0.3, 0.1, 0.03, 0.01}) {
        SCOPED_TRACE(by);
        // The arc leaves (10, 0) upwards; the side comes to there from the left of it, across it.
        const Vec2 corner(10, 0), across(10 * std::cos(by), 10 * std::sin(by));
        const Vec2 beyond = corner + (across - corner) * 3.0;
        const Vec2 foot(0, 10);
        const auto arc = std::make_shared<hz::draft::DraftArc>(Vec2(0, 0), 10.0, 0.0, kPi / 2);
        const Profile crossed = {arc, std::make_shared<DraftLine>(foot, Vec2(20, 30)),
                                 std::make_shared<DraftLine>(Vec2(20, 30), beyond),
                                 std::make_shared<DraftLine>(beyond, corner)};
        const auto found = ProfileValidator::regions(crossed);
        EXPECT_FALSE(found.ok());
        EXPECT_NE(found.errorMessage.find("the profile crosses itself at ("), std::string::npos)
            << found.errorMessage;
        EXPECT_FALSE(ProfileValidator::validate(crossed).isClosed);
        // From its other side, it does not.
        const Vec2 clear = corner + Vec2(1.0, by) * 3.0;
        const Profile sound = {arc, std::make_shared<DraftLine>(foot, Vec2(20, 30)),
                               std::make_shared<DraftLine>(Vec2(20, 30), clear),
                               std::make_shared<DraftLine>(clear, corner)};
        const auto one = ProfileValidator::regions(sound);
        EXPECT_TRUE(one.ok()) << one.errorMessage;
    }
}
