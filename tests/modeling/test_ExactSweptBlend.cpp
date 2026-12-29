// Fillets and chamfers of lofts and sweeps: the rims of all of the catalogue's, looked at place by
// place by what a ball that rolls, or a cut, leaves; edges by themselves; and where the course of a
// mitre is found one place after another.

#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <functional>
#include <memory>
#include <ostream>
#include <random>
#include <string>
#include <utility>
#include <vector>

#include "ExactBlendOracle.h"
#include "ExactBlendResults.h"
#include "ExactBooleanResults.h"
#include "ExactSweptParts.h"
#include "exactblend/Mitre.h"
#include "horizon/geometry/Frame.h"
#include "horizon/geometry/surfaces/AnalyticSurfaces.h"
#include "horizon/math/ModelTolerance.h"
#include "horizon/math/Vec3.h"
#include "horizon/modeling/ExactBlend.h"
#include "horizon/topology/Solid.h"
#include "horizon/topology/TopologyID.h"

namespace {

using namespace hz::swept_cases;
namespace geo = hz::geo;
namespace topo = hz::topo;
using hz::blend_cases::Asked;
using hz::blend_cases::expectOne;
using hz::blend_cases::expectRefused;
using hz::math::Vec3;
using hz::model::exact::BlendResult;
using hz::model::exact::Traced;
using SolidPtr = std::unique_ptr<topo::Solid>;

const std::string kDuct = "a duct through four rounded rectangles";

/// The part of the catalogue with @p name, @p size times as large.
SolidPtr named(const std::string& name, double size = 1.0) {
    const std::vector<SweptPart> parts = allParts(size);
    const auto part = std::find_if(parts.begin(), parts.end(),
                                   [&](const SweptPart& one) { return one.name == name; });
    if (part == parts.end()) {
        ADD_FAILURE() << "no part is named " << name;
        return nullptr;
    }
    std::string why;
    SolidPtr made = part->made(why);
    EXPECT_NE(made, nullptr) << name << ": " << why;
    return made;
}

/// The edges of @p part that @p isAsked says, blended by @p by.
Asked blendOf(const topo::Solid& part, bool isRound, double by,
              const std::function<bool(const topo::Edge&)>& isAsked) {
    Asked asked;
    asked.round = isRound;
    asked.onLeft = asked.onRight = by;
    for (const topo::Edge& edge : part.edges()) {
        if (isAsked(edge)) asked.edges.push_back({edge.topoId, by});
    }
    return asked;
}

/// Whether @p edge is a sharp one of a flat end.
bool isRim(const topo::Edge& edge) {
    const auto isEnd = [](const topo::HalfEdge* h) {
        return h->face->topoId.tag().find("cap_") != std::string::npos;
    };
    return !hz::model::exact::isSmooth(edge) &&
           (isEnd(edge.halfEdge) || isEnd(edge.halfEdge->twin));
}

/// Blends @p part as it is @p asked, and looks at @p looks places about each edge.
void expectBlended(const topo::Solid& part, const Asked& asked, int looks) {
    BlendResult result = asked.of(part);
    ASSERT_EQ(result.outcome, hz::model::exact::BooleanOutcome::Made) << result.reason;
    std::mt19937 rng(1);
    EXPECT_EQ(hz::blend_cases::wrongWith(part, asked, result, rng, looks), "");
    expectOne(std::move(result));
}

/// How much is left of the part of the catalogue with @p name, @p size times as large, when its
/// rims are blended by @p by times that: as much as if it was not so large.
double leftOf(const std::string& name, double size, bool isRound, double by) {
    const SolidPtr part = named(name, size);
    if (part == nullptr) return 0.0;
    const SolidPtr made = expectOne(blendOf(*part, isRound, by * size, isRim).of(*part));
    return made == nullptr ? 0.0 : hz::boolean_cases::measure(*made).volume / (size * size * size);
}

// ---- The catalogue

class ExactSweptRim : public ::testing::TestWithParam<std::size_t> {};

TEST_P(ExactSweptRim, IsBlendedAllRound) {
    const std::vector<SweptPart> parts = allParts(1.0);
    const SweptPart& one = parts.at(GetParam());
    // The duct's corners are too narrow for so wide a flat.
    const bool isRound = GetParam() % 2 == 0 || one.name == kDuct;
    SCOPED_TRACE(one.name + (isRound ? ", rounded" : ", bevelled"));
    std::string why;
    const SolidPtr part = one.made(why);
    ASSERT_NE(part, nullptr) << why;
    const Asked asked = blendOf(*part, isRound, 0.2, isRim);
    if (asked.edges.empty()) return;  // it goes all the way round
    if (one.name != "two bars side by side") {
        expectBlended(*part, asked, 4);
        return;
    }
    const BlendResult result = asked.of(*part);
    ASSERT_EQ(result.outcome, hz::model::exact::BooleanOutcome::Made) << result.reason;
    std::mt19937 rng(1);
    EXPECT_EQ(hz::blend_cases::wrongWith(*part, asked, result, rng, 4), "");
}

INSTANTIATE_TEST_SUITE_P(Catalogue, ExactSweptRim,
                         ::testing::Range(std::size_t{0}, allParts(1.0).size()));

/// Those whose sides are fits, or lie along one another at a corner.
const std::vector<std::string> kTwisted = {
    "square to one turned a little", "a triangle to a square", "square to a circle",
    "three squares, the middle one turned, smooth", "a slot to a rectangle"};

class ExactSweptTwist : public ::testing::TestWithParam<std::size_t> {};

/// A hundred times as large, or as small.
TEST_P(ExactSweptTwist, IsBlendedTheSameAtEverySize) {
    const std::string& name = kTwisted.at(GetParam());
    const double size = GetParam() % 2 == 0 ? 0.01 : 100.0;
    SCOPED_TRACE(name + ", size " + std::to_string(size));
    const double left = leftOf(name, 1.0, true, 0.1);
    EXPECT_NEAR(leftOf(name, size, true, 0.1), left, 1e-7 * left);
}

TEST_P(ExactSweptTwist, IsBlendedAThousandTimesSmallerThanThePart) {
    const std::string& name = kTwisted.at(GetParam());
    SCOPED_TRACE(name);
    const SolidPtr part = named(name);
    ASSERT_NE(part, nullptr);
    expectBlended(*part, blendOf(*part, true, 0.02, isRim), 2);
    expectOne(blendOf(*part, false, 0.02, isRim).of(*part));
}

/// What looks at them sees a ball that is off by a ten-thousandth, on sides that are fits too.
TEST_P(ExactSweptTwist, IsSeenToBeOff) {
    const std::string& name = kTwisted.at(GetParam());
    SCOPED_TRACE(name);
    const SolidPtr part = named(name);
    ASSERT_NE(part, nullptr);
    const BlendResult result = blendOf(*part, true, 0.2, isRim).of(*part);
    ASSERT_EQ(result.outcome, hz::model::exact::BooleanOutcome::Made) << result.reason;
    std::mt19937 rng(1);
    const Asked other = blendOf(*part, true, 0.2001, isRim);
    EXPECT_NE(hz::blend_cases::wrongWith(*part, other, result, rng, 8), "");
}

INSTANTIATE_TEST_SUITE_P(Catalogue, ExactSweptTwist,
                         ::testing::Range(std::size_t{0}, kTwisted.size()));

/// Where a flat is as wide as the round corner of a duct lets it be.
TEST(ExactSweptBlend, SaysWhatWouldFit) {
    const SolidPtr part = named(kDuct);
    ASSERT_NE(part, nullptr);
    const std::string why = expectRefused(blendOf(*part, false, 0.2, isRim).of(*part));
    const double fits = hz::blend_cases::fittingOf(why);
    EXPECT_GT(fits, 0.19) << why;
    EXPECT_LT(fits, 0.2) << why;
    expectOne(blendOf(*part, false, fits, isRim).of(*part));
}

/// The blend of one edge ends at what is next to it.
TEST(ExactSweptBlend, OfOneEdgeAlone) {
    struct Alone {
        const char* part;
        const char* edge;
    };
    for (const Alone& one :
         {Alone{"square to one turned a little", "b/edge:lofted:e1|lofted:e4"},
          Alone{"square to one turned a little", "b/edge:cap_top|lofted:e2"},
          Alone{"square to a circle to a square", "b/edge:cap_bottom|lofted:e1/level:0"},
          Alone{"a slot to a rectangle", "b/edge:cap_top|lofted:e2"},
          Alone{"square to a circle", "b/edge:cap_bottom|lofted:e1"}}) {
        const SolidPtr part = named(one.part);
        ASSERT_NE(part, nullptr);
        for (const bool isRound : {true, false}) {
            SCOPED_TRACE(std::string(one.part) + ", " + one.edge +
                         (isRound ? ", rounded" : ", bevelled"));
            const Asked asked = blendOf(*part, isRound, 0.2, [&](const topo::Edge& edge) {
                return edge.topoId.tag() == one.edge;
            });
            ASSERT_EQ(asked.edges.size(), 1U);
            expectBlended(*part, asked, 8);
        }
    }
}

/// A crease that comes to nothing on the way has no blend of one size, and says where.
TEST(ExactSweptBlend, IsRefusedAlongACreaseThatComesToNothing) {
    const SolidPtr part = named("square to a circle");
    ASSERT_NE(part, nullptr);
    const Asked asked = blendOf(*part, true, 0.2, [](const topo::Edge& edge) {
        return edge.topoId.tag() == "b/edge:lofted:e2|lofted:e3";
    });
    ASSERT_EQ(asked.edges.size(), 1U);
    const std::string why = expectRefused(asked.of(*part));
    EXPECT_NE(why.find("meet smoothly at a place of it"), std::string::npos) << why;
}

// ---- The course of a mitre

/// Two rods of 1 whose axes cross at the origin, the second turned by @p turn about z. They cross
/// in the plane between them, from the top of both to their sides.
struct Rods {
    explicit Rods(double turn)
        : one(geo::Frame::fromAxis({0, 0, 0}, {1, 0, 0}), 1.0),
          other(geo::Frame::fromAxis({0, 0, 0}, {std::cos(turn), std::sin(turn), 0}), 1.0),
          out(Vec3(std::sin(0.5 * turn), -std::cos(0.5 * turn), 0) / std::cos(0.5 * turn)),
          along(Vec3(std::cos(0.5 * turn), std::sin(0.5 * turn), 0)) {}

    geo::Cylinder one, other;
    Vec3 out;    ///< from the axes to where they cross at the side
    Vec3 along;  ///< the way both go: what is off the course goes there
};

TEST(ExactMitre, IsWhereTheTwoCross) {
    const hz::math::ModelTolerance tolerance = hz::math::ModelTolerance::forExtent(10.0);
    for (const double turn : {1e-1, 1e-2, 1e-3, 1e-4}) {
        SCOPED_TRACE(turn);
        const Rods rods(turn);
        const auto course = hz::model::exact::mitreBetween(rods.one, rods.other, Vec3(0, 0, 1),
                                                           rods.out, Traced::AtAll, tolerance);
        ASSERT_TRUE(course.has_value());
        EXPECT_LE(course->curve->evaluate(course->from).distanceTo(Vec3(0, 0, 1)), 1e-9);
        EXPECT_LE(course->curve->evaluate(course->to).distanceTo(rods.out), 1e-9);
        for (int i = 0; i <= 50; ++i) {
            const double t = course->from + (course->to - course->from) * i / 50.0;
            const Vec3 p = course->curve->evaluate(t);
            for (const geo::Cylinder* rod : {&rods.one, &rods.other}) {
                const auto uv = rod->invert(p);
                EXPECT_LE(rod->evaluate(uv.x, uv.y).distanceTo(p), tolerance.linear);
            }
            // As near to where they cross as is told by how they part there.
            const double parts = turn * std::max(0.05, std::abs(p.dot(rods.out)));
            EXPECT_LE(std::abs(p.dot(rods.along)), 2.0 * tolerance.linear / parts) << i;
        }
    }
}

TEST(ExactMitre, IsLeftToASearchWhereTheTwoPartWell) {
    const hz::math::ModelTolerance tolerance = hz::math::ModelTolerance::forExtent(10.0);
    const auto isThere = [&](double turn) {
        const Rods rods(turn);
        return hz::model::exact::mitreBetween(rods.one, rods.other, Vec3(0, 0, 1), rods.out,
                                              Traced::NearlyOne, tolerance)
            .has_value();
    };
    EXPECT_TRUE(isThere(1e-3));
    EXPECT_TRUE(isThere(1e-2));
    EXPECT_FALSE(isThere(1e-1));
}

TEST(ExactMitre, IsNoneWhereTheTwoDoNotCross) {
    const hz::math::ModelTolerance tolerance = hz::math::ModelTolerance::forExtent(10.0);
    const geo::Cylinder one(geo::Frame::fromAxis({0, 0, 0}, {1, 0, 0}), 1.0);
    const geo::Cylinder smaller(geo::Frame::fromAxis({0, 0, 0}, {1, 0, 0}), 0.99);
    EXPECT_FALSE(hz::model::exact::mitreBetween(one, smaller, Vec3(0, 0, 1), Vec3(0, -1, 0),
                                                Traced::AtAll, tolerance)
                     .has_value());
    EXPECT_FALSE(hz::model::exact::mitreBetween(one, one, Vec3(0, 0, 1), Vec3(0, 0, 1),
                                                Traced::AtAll, tolerance)
                     .has_value());
}

}  // namespace
