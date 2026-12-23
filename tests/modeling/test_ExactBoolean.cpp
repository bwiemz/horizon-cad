// The exact Boolean of two solids that cross (stage 5, Task 5): what is kept, joined up into
// bodies, against closed forms.

#include <gtest/gtest.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <map>
#include <memory>
#include <numeric>
#include <random>
#include <set>
#include <string>
#include <utility>
#include <vector>

#include "ExactBooleanCases.h"
#include "exactboolean/Classify.h"
#include "exactboolean/Imprint.h"
#include "exactboolean/Operand.h"
#include "exactboolean/Probe.h"
#include "exactboolean/Section.h"
#include "exactboolean/Split.h"
#include "horizon/geometry/Frame.h"
#include "horizon/geometry/surfaces/AnalyticSurfaces.h"
#include "horizon/math/BoundingBox.h"
#include "horizon/math/Vec3.h"
#include "horizon/modeling/BooleanOp.h"
#include "horizon/modeling/ExactBoolean.h"
#include "horizon/modeling/ExactPrimitives.h"
#include "horizon/modeling/MassProperties.h"
#include "horizon/modeling/Naming.h"
#include "horizon/modeling/Revolve.h"
#include "horizon/topology/ExactTolerance.h"
#include "horizon/topology/ExactValidator.h"
#include "horizon/topology/HalfEdge.h"
#include "horizon/topology/Solid.h"

namespace {

namespace exact = hz::model::exact;
using namespace hz::boolean_cases;
using exact::BooleanOutcome;
using exact::BooleanResult;
using hz::math::Vec3;
using hz::model::BooleanType;

constexpr BooleanType kUnion = BooleanType::Union;
constexpr BooleanType kCut = BooleanType::Subtract;
constexpr BooleanType kCommon = BooleanType::Intersect;

/// Volume and area, and the relative error the integration estimates of itself.
struct Measure {
    double volume = 0.0;
    double area = 0.0;
    double error = 0.0;
};

Measure measure(const hz::topo::Solid& solid) {
    const auto found = hz::model::MassPropertiesCalculator::computeIdeal(solid);
    EXPECT_TRUE(found.properties.valid) << found.properties.problem;
    return {found.properties.volume, found.properties.surfaceArea, found.estimatedError};
}

Measure measure(const BooleanResult& result) {
    Measure sum;
    for (const auto& body : result.bodies) {
        const Measure one = measure(*body);
        sum.volume += one.volume;
        sum.area += one.area;
        sum.error = std::max(sum.error, one.error);
    }
    return sum;
}

/// The names of a result's faces, and of its edges.
struct Names {
    std::multiset<std::string> faces, edges;
};

Names namesOf(const BooleanResult& result) {
    Names names;
    for (const auto& body : result.bodies) {
        for (const auto& face : body->faces()) names.faces.insert(face.topoId.tag());
        for (const auto& edge : body->edges()) names.edges.insert(edge.topoId.tag());
    }
    return names;
}

/// Expects @p result to be @p count sound bodies: exact all over, nothing dead in them, each name
/// once.
void expectSound(const BooleanResult& result, std::size_t count) {
    ASSERT_EQ(result.outcome, BooleanOutcome::Made) << result.reason;
    EXPECT_EQ(result.reason, "");
    EXPECT_EQ(result.bodies.size(), count);
    for (const auto& body : result.bodies) {
        EXPECT_TRUE(body->isValid()) << body->validationReport();
        EXPECT_TRUE(body->checkEulerFormula());
        for (const auto& issue : hz::topo::validateExact(*body, hz::topo::exactTolerance(*body))) {
            ADD_FAILURE() << issue.detail;
        }
        for (const auto& face : body->faces()) EXPECT_TRUE(face.alive);
        const double linear = hz::topo::exactTolerance(*body).linear;
        for (const auto& edge : body->edges()) {
            EXPECT_TRUE(edge.alive);
            // One within the resolution has none of its own.
            EXPECT_TRUE(edge.tolerance == 0.0 || edge.tolerance > linear) << edge.tolerance;
        }
        for (const auto& vertex : body->vertices()) {
            EXPECT_TRUE(vertex.alive);
            EXPECT_TRUE(vertex.tolerance == 0.0 || vertex.tolerance > linear) << vertex.tolerance;
        }
    }
    const Names names = namesOf(result);
    for (const auto* all : {&names.faces, &names.edges}) {
        EXPECT_EQ(all->count(""), 0U);
        for (const std::string& name : *all) EXPECT_EQ(all->count(name), 1U) << name;
    }
}

/// Expects @p result to be @p count sound bodies of @p volume and @p area in all.
void expectBodies(const BooleanResult& result, std::size_t count, double volume, double area,
                  double within = 1e-9) {
    expectSound(result, count);
    if (result.outcome != BooleanOutcome::Made) return;
    const Measure found = measure(result);
    EXPECT_NEAR(found.volume, volume, within * volume);
    EXPECT_NEAR(found.area, area, within * area);
}

/// The part of a volume or an area that fitted edges may cost: they and their courses stand off
/// by up to the model's tolerance, a ten-millionth of its size. (Task 9 of the stage's plan
/// integrates along the true curve.)
constexpr double kFitted = 1e-7;

std::vector<std::string> sorted(const std::multiset<std::string>& names) {
    return {names.begin(), names.end()};
}

/// @p solid with its edges named as a feature names them.
SolidPtr named(SolidPtr solid) {
    hz::model::nameEdgesLogically(*solid);
    return solid;
}

/// @p solid with its names those of the feature @p to.
SolidPtr renamed(SolidPtr solid, const std::string& to) {
    hz::model::scopeToFeature(*solid, to);
    return named(std::move(solid));
}

int genusOf(const BooleanResult& result) {
    int genus = 0;
    for (const auto& body : result.bodies) genus += body->genus();
    return genus;
}

TEST(ExactBoolean, APlateLessAPin) {
    const SolidPtr plate = renamed(block({0, 0, 0}, {20, 20, 10}), "plate");
    const SolidPtr tool = renamed(pin({10, 10, -5}, 4, 20), "pin");
    const BooleanResult cut = exact::combine(*plate, *tool, kCut);
    expectBodies(cut, 1, 3497.345175425633, 1750.79644737231);
    const Names names = namesOf(cut);
    EXPECT_EQ(sorted(names.faces),
              (std::vector<std::string>{"pin/side", "plate/back", "plate/bottom", "plate/front",
                                        "plate/left", "plate/right", "plate/top"}));
    // The plate's own twelve, the hole's two rims and its seam.
    EXPECT_EQ(names.edges.size(), 15U);
    for (const auto& edge : plate->edges()) EXPECT_EQ(names.edges.count(edge.topoId.tag()), 1U);
    for (const char* name :
         {"edge:pin/side|plate/bottom", "edge:pin/side|plate/top", "pin/side/seam:0"}) {
        EXPECT_EQ(names.edges.count(name), 1U) << name;
    }
    ASSERT_EQ(cut.bodies.size(), 1U);
    EXPECT_EQ(cut.bodies[0]->genus(), 1);
    EXPECT_EQ(cut.bodies[0]->vertexCount(), 10U);
    for (const auto& face : cut.bodies[0]->faces()) {
        EXPECT_EQ(face.reversed, face.topoId.tag() == "pin/side") << face.topoId.tag();
        EXPECT_EQ(
            face.innerLoops.size(),
            face.topoId.tag() == "plate/top" || face.topoId.tag() == "plate/bottom" ? 1U : 0U);
    }

    const double pi = kPi;
    const BooleanResult joined = exact::combine(*plate, *tool, kUnion);
    expectBodies(joined, 1, 4000 + pi * 16 * 10, 1600 + 2 * pi * 4 * 10);
    EXPECT_EQ(sorted(namesOf(joined).faces),
              (std::vector<std::string>{"pin/bottom", "pin/side/piece:0", "pin/side/piece:1",
                                        "pin/top", "plate/back", "plate/bottom", "plate/front",
                                        "plate/left", "plate/right", "plate/top"}));
    EXPECT_EQ(genusOf(joined), 0);

    const BooleanResult common = exact::combine(*plate, *tool, kCommon);
    expectBodies(common, 1, pi * 16 * 10, 2 * pi * 16 + 2 * pi * 4 * 10);
    EXPECT_EQ(sorted(namesOf(common).faces),
              (std::vector<std::string>{"pin/side", "plate/bottom", "plate/top"}));
}

TEST(ExactBoolean, ABlindHole) {
    const SolidPtr plate = renamed(block({0, 0, 0}, {20, 20, 10}), "plate");
    const SolidPtr tool = renamed(pin({10, 10, 4}, 4, 20), "pin");
    const BooleanResult cut = exact::combine(*plate, *tool, kCut);
    expectBodies(cut, 1, 4000 - kPi * 16 * 6, 1600 + 2 * kPi * 4 * 6);
    EXPECT_EQ(genusOf(cut), 0);
    // The rim at the bottom is the tool's own edge.
    const Names names = namesOf(cut);
    EXPECT_EQ(names.edges.count("pin/edge:bottom|side"), 1U);
    EXPECT_EQ(names.edges.count("edge:pin/side|plate/top"), 1U);
    EXPECT_EQ(names.edges.size(), 15U);
}

TEST(ExactBoolean, TwoCubesCornerToCorner) {
    const SolidPtr one = renamed(block({0, 0, 0}, {10, 10, 10}), "one");
    const SolidPtr two = renamed(block({5, 5, 5}, {15, 15, 15}), "two");
    const BooleanResult joined = exact::combine(*one, *two, kUnion);
    expectBodies(joined, 1, 1875, 1050);
    EXPECT_EQ(namesOf(joined).faces.size(), 12U);
    const BooleanResult cut = exact::combine(*one, *two, kCut);
    expectBodies(cut, 1, 875, 600);
    EXPECT_EQ(
        sorted(namesOf(cut).faces),
        (std::vector<std::string>{"one/back", "one/bottom", "one/front", "one/left", "one/right",
                                  "one/top", "two/bottom", "two/front", "two/left"}));
    const BooleanResult common = exact::combine(*one, *two, kCommon);
    expectBodies(common, 1, 125, 150);
    EXPECT_EQ(sorted(namesOf(common).faces),
              (std::vector<std::string>{"one/back", "one/right", "one/top", "two/bottom",
                                        "two/front", "two/left"}));
    // An edge cut short keeps its name.
    EXPECT_EQ(namesOf(common).edges.count("one/edge:right|top"), 1U);
    EXPECT_EQ(namesOf(cut).edges.count("one/edge:right|top"), 1U);
    EXPECT_EQ(namesOf(cut).edges.count("edge:one/top|two/left"), 1U);
}

TEST(ExactBoolean, TwoBalls) {
    // Along the first one's poles, across them, and any way.
    for (const Vec3& way : {Vec3(0, 0, 1), Vec3(1, 0, 0), Vec3(0.48, -0.6, 0.64)}) {
        SCOPED_TRACE(way.x);
        const SolidPtr one = renamed(exact::makeSphere(frameAt({}), 10), "one");
        const SolidPtr two = renamed(exact::makeSphere(frameAt(way * 10.0), 10), "two");
        expectBodies(exact::combine(*one, *two, kCommon), 1, 1308.996938995747, 200 * kPi);
        expectBodies(exact::combine(*one, *two, kUnion), 1, 7068.583470577035, 600 * kPi);
        expectBodies(exact::combine(*one, *two, kCut), 1, 4000 * kPi / 3 - 1308.996938995747,
                     400 * kPi);
    }
}

TEST(ExactBoolean, EqualRodsCrossing) {
    const SolidPtr one = renamed(rod({-15, 0, 0}, {15, 0, 0}, 5, {0, 0, 1}), "one");
    const SolidPtr two = renamed(rod({0, -15, 0}, {0, 15, 0}, 5, {0.6, 0, 0.8}), "two");
    const double whole = kPi * 25 * 30;
    const double skin = 2 * kPi * 25 + 2 * kPi * 5 * 30;
    const BooleanResult common = exact::combine(*one, *two, kCommon);
    expectBodies(common, 1, 2000.0 / 3.0, 400, kFitted);
    EXPECT_EQ(namesOf(common).faces.size(), 4U);
    EXPECT_EQ(namesOf(common).edges.size(), 4U);
    expectBodies(exact::combine(*one, *two, kUnion), 1, 2 * whole - 2000.0 / 3.0, 2 * skin - 400,
                 kFitted);
    // The two ends touch at two points, and are two bodies.
    expectBodies(exact::combine(*one, *two, kCut), 2, whole - 2000.0 / 3.0, skin, kFitted);
}

TEST(ExactBoolean, UnequalRodsCrossing) {
    const SolidPtr thick = renamed(rod({0, 0, -15}, {0, 0, 15}, 5, {0, 1, 0}), "thick");
    const SolidPtr thin = renamed(rod({-15, 0, 0}, {15, 0, 0}, 3, {0, 0, 1}), "thin");
    const double common = 269.370327528061;
    const double big = kPi * 25 * 30;
    const double small = kPi * 9 * 30;
    const auto expectVolume = [](const BooleanResult& result, std::size_t bodies, double volume) {
        expectSound(result, bodies);
        const Measure found = measure(result);
        EXPECT_LT(found.error, 1e-6);
        EXPECT_NEAR(found.volume, volume, (kFitted + 2 * found.error) * volume);
    };
    expectVolume(exact::combine(*thick, *thin, kCommon), 1, common);
    expectVolume(exact::combine(*thick, *thin, kUnion), 1, big + small - common);
    const BooleanResult bored = exact::combine(*thick, *thin, kCut);
    expectVolume(bored, 1, big - common);
    EXPECT_EQ(genusOf(bored), 1);
    EXPECT_EQ(namesOf(bored).faces.size(), 4U);
    expectVolume(exact::combine(*thin, *thick, kCut), 2, small - common);
}

TEST(ExactBoolean, ABallDrilledOffItsAxis) {
    // The ball's poles across the bore, clear of it.
    const SolidPtr ball =
        renamed(exact::makeSphere(hz::geo::Frame::fromAxis({}, {0, 1, 0}, {0, 0, 1}), 10), "ball");
    const SolidPtr bore = renamed(rod({5, 0, -15}, {5, 0, 15}, 5, {0, 1, 0}), "bore");
    const double removed = 1205.506213504307;
    const BooleanResult common = exact::combine(*ball, *bore, kCommon);
    expectSound(common, 1);
    const Measure inside = measure(common);
    EXPECT_LT(inside.error, 1e-5);
    EXPECT_NEAR(inside.volume, removed, (kFitted + 2 * inside.error) * removed);
    const BooleanResult cut = exact::combine(*ball, *bore, kCut);
    expectSound(cut, 1);
    const Measure left = measure(cut);
    EXPECT_NEAR(left.volume, 4000 * kPi / 3 - removed, (kFitted + 2 * left.error) * 4000);
}

TEST(ExactBoolean, ARingCutInHalf) {
    // At its equator, where its own seam runs.
    const SolidPtr ring = renamed(exact::makeTorus(frameAt({}), 10, 3), "ring");
    const SolidPtr half = renamed(block({-20, -20, -10}, {20, 20, 0}), "half");
    const double volume = kPi * kPi * 10 * 9;
    const double area = 2 * kPi * kPi * 10 * 3 + kPi * (169 - 49);
    const BooleanResult cut = exact::combine(*ring, *half, kCut);
    expectBodies(cut, 1, volume, area);
    EXPECT_NEAR(volume, 888.264396098042, 1e-9);
    EXPECT_EQ(sorted(namesOf(cut).faces), (std::vector<std::string>{"half/top", "ring/patch"}));
    EXPECT_EQ(genusOf(cut), 1);
    expectBodies(exact::combine(*ring, *half, kCommon), 1, volume, area);
    expectBodies(exact::combine(*ring, *half, kUnion), 1, 16000 + volume,
                 2 * 1600 + 4 * 400 + 2 * kPi * kPi * 10 * 3 - kPi * (169 - 49));
}

TEST(ExactBoolean, ARingDrilledThroughItsTube) {
    // A face with holes and nothing round them, closed both ways.
    const SolidPtr ring = renamed(exact::makeTorus(frameAt({}), 10, 3), "ring");
    const SolidPtr bore = renamed(pin({8, 6, -5}, 1, 10), "bore");
    const double whole = 2 * kPi * kPi * 10 * 9;
    const BooleanResult cut = exact::combine(*ring, *bore, kCut);
    const BooleanResult common = exact::combine(*ring, *bore, kCommon);
    expectSound(cut, 1);
    expectSound(common, 1);
    EXPECT_EQ(genusOf(cut), 2);
    const Measure left = measure(cut);
    const Measure taken = measure(common);
    EXPECT_NEAR(left.volume + taken.volume, whole,
                (kFitted + 2 * std::max(left.error, taken.error)) * whole);
    EXPECT_EQ(sorted(namesOf(cut).faces), (std::vector<std::string>{"bore/side", "ring/patch"}));
}

TEST(ExactBoolean, ACavityAndAnIsland) {
    const SolidPtr box = renamed(block({0, 0, 0}, {20, 20, 20}), "box");
    const SolidPtr ball = renamed(exact::makeSphere(frameAt({10, 10, 10}), 8), "ball");
    const double hollow = 4.0 / 3.0 * kPi * 512;
    const BooleanResult cut = exact::combine(*box, *ball, kCut);
    expectBodies(cut, 1, 8000 - hollow, 2400 + 4 * kPi * 64);
    ASSERT_EQ(cut.bodies.size(), 1U);
    EXPECT_EQ(cut.bodies[0]->shellCount(), 2U);

    const SolidPtr small = renamed(exact::makeSphere(frameAt({11, 10, 10}), 3), "small");
    const BooleanResult joined = exact::combine(*cut.bodies[0], *small, kUnion);
    expectBodies(joined, 2, 8000 - hollow + 36 * kPi, 2400 + 4 * kPi * 64 + 36 * kPi);
    ASSERT_EQ(joined.bodies.size(), 2U);
    EXPECT_EQ(joined.bodies[0]->shellCount(), 2U);
    EXPECT_EQ(joined.bodies[1]->shellCount(), 1U);
    EXPECT_EQ(joined.bodies[1]->faces().front().topoId.tag(), "small/band");

    // A cavity in the island is the island's.
    const SolidPtr seed = renamed(exact::makeSphere(frameAt({11, 10, 10}), 1), "seed");
    const BooleanResult islandHollowed = exact::combine(*joined.bodies[1], *seed, kCut);
    expectBodies(islandHollowed, 1, 36 * kPi - 4.0 / 3.0 * kPi, 40 * kPi);
}

/// @p a and @p b as one solid of two bodies.
SolidPtr together(SolidPtr a, SolidPtr b) {
    std::vector<SolidPtr> both;
    both.push_back(std::move(a));
    both.push_back(std::move(b));
    return exact::gather(both);
}

TEST(ExactBoolean, OperandsOfSeveralBodies) {
    const SolidPtr pins = together(renamed(pin({5, 5, -5}, 2, 20), "left"),
                                   renamed(pin({15, 5, -5}, 2, 20), "right"));
    ASSERT_NE(pins, nullptr);
    EXPECT_EQ(pins->shellCount(), 2U);
    const SolidPtr plate = renamed(block({0, 0, 0}, {20, 10, 10}), "plate");
    const BooleanResult cut = exact::combine(*plate, *pins, kCut);
    expectBodies(cut, 1, 2000 - 80 * kPi, 1000 - 16 * kPi + 80 * kPi);
    EXPECT_EQ(genusOf(cut), 2);
    // A cavity goes to the body it is in, not to the first.
    const SolidPtr boxes = together(renamed(block({0, 0, 0}, {10, 10, 10}), "near"),
                                    renamed(block({20, 0, 0}, {30, 10, 10}), "far"));
    const SolidPtr ball = renamed(exact::makeSphere(frameAt({25, 5, 5}), 3), "ball");
    const BooleanResult hollowed = exact::combine(*boxes, *ball, kCut);
    expectBodies(hollowed, 2, 2000 - 36 * kPi, 1200 + 36 * kPi);
    ASSERT_EQ(hollowed.bodies.size(), 2U);
    EXPECT_EQ(hollowed.bodies[0]->shellCount(), 1U);
    EXPECT_EQ(hollowed.bodies[1]->shellCount(), 2U);
}

TEST(ExactBoolean, OneInsideTheOther) {
    const SolidPtr big = renamed(block({0, 0, 0}, {20, 20, 20}), "big");
    const SolidPtr small = renamed(pin({10, 10, 5}, 4, 10), "small");
    const double little = 160 * kPi;
    const double skin = 2 * kPi * 16 + 80 * kPi;
    expectBodies(exact::combine(*big, *small, kUnion), 1, 8000, 2400);
    expectBodies(exact::combine(*big, *small, kCut), 1, 8000 - little, 2400 + skin);
    expectBodies(exact::combine(*big, *small, kCommon), 1, little, skin);
    const BooleanResult none = exact::combine(*small, *big, kCut);
    EXPECT_EQ(none.outcome, BooleanOutcome::Empty);
    EXPECT_EQ(none.reason, "the cut removes the whole body");
    EXPECT_TRUE(none.bodies.empty());
    expectBodies(exact::combine(*small, *big, kUnion), 1, 8000, 2400);
}

TEST(ExactBoolean, Apart) {
    const SolidPtr one = renamed(block({0, 0, 0}, {10, 10, 10}), "one");
    // Boxes apart, and boxes that overlap though the solids do not.
    for (const Vec3& at : {Vec3(30, 0, 0), Vec3(13, 13, 5)}) {
        const SolidPtr two = renamed(exact::makeSphere(frameAt(at), 4), "two");
        const double ball = 256.0 / 3.0 * kPi;
        expectBodies(exact::combine(*one, *two, kUnion), 2, 1000 + ball, 600 + 64 * kPi);
        const BooleanResult cut = exact::combine(*one, *two, kCut);
        expectBodies(cut, 1, 1000, 600);
        const Names names = namesOf(cut);
        for (const auto& edge : one->edges()) EXPECT_EQ(names.edges.count(edge.topoId.tag()), 1U);
        const BooleanResult none = exact::combine(*one, *two, kCommon);
        EXPECT_EQ(none.outcome, BooleanOutcome::Empty);
        EXPECT_EQ(none.reason, "the bodies do not overlap");
    }
}

TEST(ExactBoolean, ACutThatSplitsABody) {
    const SolidPtr bar = renamed(block({0, 0, 0}, {30, 10, 10}), "bar");
    const SolidPtr saw = renamed(block({12, -5, -5}, {15, 15, 15}), "saw");
    const BooleanResult cut = exact::combine(*bar, *saw, kCut);
    expectBodies(cut, 2, 2700, 1480);
    ASSERT_EQ(cut.bodies.size(), 2U);
    const auto facesOf = [&](std::size_t body) {
        std::multiset<std::string> names;
        for (const auto& face : cut.bodies[body]->faces()) names.insert(face.topoId.tag());
        return sorted(names);
    };
    const Names names = namesOf(cut);
    for (const char* face : {"bar/top", "bar/bottom", "bar/front", "bar/back"}) {
        EXPECT_EQ(names.faces.count(std::string(face) + "/piece:0"), 1U) << face;
        EXPECT_EQ(names.faces.count(std::string(face) + "/piece:1"), 1U) << face;
    }
    for (const char* face : {"bar/left", "bar/right", "saw/left", "saw/right"}) {
        EXPECT_EQ(names.faces.count(face), 1U) << face;
    }
    EXPECT_EQ(facesOf(0).size(), 6U);
    EXPECT_EQ(facesOf(1).size(), 6U);
    // The edge along the top is in two, numbered from its start.
    const auto startOf = [](const hz::topo::Solid& solid, const std::string& name) {
        for (const auto& edge : solid.edges()) {
            if (edge.topoId.tag() == name) return edge.exactCurve->evaluate(edge.curveStart).x;
        }
        ADD_FAILURE() << name;
        return -1.0;
    };
    const SolidPtr both = exact::gather(cut.bodies);
    const std::string top = "bar/edge:front|top";
    const double begins = startOf(*bar, top);
    EXPECT_NEAR(startOf(*both, top + "/piece:0"), begins, 1e-12);
    EXPECT_NEAR(startOf(*both, top + "/piece:1"), begins < 15 ? 15 : 12, 1e-12);
}

TEST(ExactBoolean, PiecesKeepTheirNumbers) {
    // The pieces a groove leaves of a plate's top, by the side of it each lies on.
    const auto pieces = [](double size, bool holed) {
        SolidPtr plate = renamed(block({0, 0, 0}, {size, size, 10}), "plate");
        if (holed) {
            BooleanResult drilled =
                exact::combine(*plate, *renamed(pin({4, 4, -5}, 2, 20), "hole"), kCut);
            EXPECT_EQ(drilled.bodies.size(), 1U) << drilled.reason;
            plate = std::move(drilled.bodies.at(0));
        }
        const SolidPtr groove = renamed(block({9, -5, 6}, {12, size + 5, 15}), "groove");
        const BooleanResult cut = exact::combine(*plate, *groove, kCut);
        expectSound(cut, 1);
        std::map<std::string, bool> left;
        for (const auto& face : cut.bodies.at(0)->faces()) {
            const std::string& name = face.topoId.tag();
            if (name.rfind("plate/top", 0) == 0) {
                left[name] = face.outerLoop->halfEdge->origin->point.x < 10;
            }
        }
        std::map<std::string, bool> edges;
        for (const auto& edge : cut.bodies.at(0)->edges()) {
            const std::string& name = edge.topoId.tag();
            if (name.rfind("plate/edge:front|top", 0) == 0) {
                edges[name] = edge.halfEdge->origin->point.x < 10;
            }
        }
        left.insert(edges.begin(), edges.end());
        return left;
    };
    const auto first = pieces(20, false);
    ASSERT_EQ(first.size(), 4U);
    EXPECT_EQ(first.count("plate/top/piece:0"), 1U);
    EXPECT_EQ(first.count("plate/top/piece:1"), 1U);
    EXPECT_NE(first.at("plate/top/piece:0"), first.at("plate/top/piece:1"));
    EXPECT_NE(first.at("plate/edge:front|top/piece:0"), first.at("plate/edge:front|top/piece:1"));
    EXPECT_EQ(pieces(20, true), first);
    EXPECT_EQ(pieces(22, false), first);
}

TEST(ExactBoolean, ToolsOfOneNameAreTakenInTurn) {
    // A second hole by the same tool: the first one's edges keep their names, and its wall is the
    // first piece, though the second lies before it on the plate.
    SolidPtr plate = renamed(block({0, 0, 0}, {20, 10, 10}), "plate");
    for (const double x : {15.0, 5.0}) {
        BooleanResult cut = exact::combine(*plate, *renamed(pin({x, 5, -5}, 2, 20), "pin"), kCut);
        ASSERT_EQ(cut.bodies.size(), 1U) << cut.reason;
        plate = std::move(cut.bodies[0]);
    }
    std::map<std::string, bool> isFirst;
    for (const auto& face : plate->faces()) {
        const std::string& name = face.topoId.tag();
        if (name.rfind("pin/side", 0) == 0) {
            isFirst[name] = face.outerLoop->halfEdge->origin->point.x > 10;
        }
    }
    for (const auto& edge : plate->edges()) {
        const std::string& name = edge.topoId.tag();
        if (name.rfind("edge:pin/side", 0) == 0) {
            isFirst[name] = edge.halfEdge->origin->point.x > 10;
        }
    }
    EXPECT_EQ(isFirst, (std::map<std::string, bool>{{"pin/side/piece:0", true},
                                                    {"pin/side/piece:1", false},
                                                    {"edge:pin/side|plate/bottom", true},
                                                    {"edge:pin/side|plate/top", true},
                                                    {"edge:pin/side/piece:1|plate/bottom", false},
                                                    {"edge:pin/side/piece:1|plate/top", false}}));
}

/// Splits @p edge, a circle all the way round, in two, as other systems write a rim: @p one and
/// @p two.
void halve(hz::topo::Solid& solid, hz::topo::Edge& edge, const std::string& one,
           const std::string& two) {
    using hz::topo::HalfEdge;
    HalfEdge* out = edge.halfEdge;
    HalfEdge* back = out->twin;
    const double middle = 0.5 * (edge.curveStart + edge.curveEnd);
    hz::topo::Vertex* across = solid.allocVertex();
    across->point = edge.exactCurve->evaluate(middle);
    hz::topo::Edge* rest = solid.allocEdge();
    rest->exactCurve = edge.exactCurve;
    rest->curveStart = middle;
    rest->curveEnd = edge.curveEnd;
    edge.curveEnd = middle;
    edge.curve = nullptr;
    edge.topoId = hz::topo::TopologyID::fromTag(one);
    rest->topoId = hz::topo::TopologyID::fromTag(two);
    std::array<HalfEdge*, 2> later{};
    for (HalfEdge* h : {out, back}) {
        HalfEdge* on = solid.allocHalfEdge();
        later[h == out ? 0 : 1] = on;
        on->origin = across;
        on->face = h->face;
        on->pcurve = h->pcurve;
        on->pcurveEnd = h->pcurveEnd;
        on->pcurveStart = h->pcurveEnd = 0.5 * (h->pcurveStart + h->pcurveEnd);
        on->next = h->next;
        on->next->prev = on;
        on->prev = h;
        h->next = on;
    }
    // Each starts where the other ends.
    const auto pair = [](HalfEdge* h, HalfEdge* t, hz::topo::Edge* of) {
        h->twin = t;
        t->twin = h;
        h->edge = t->edge = of;
        of->halfEdge = h;
    };
    pair(out, later[1], &edge);
    pair(later[0], back, rest);
    across->halfEdge = later[0];
}

TEST(ExactBoolean, ARimInTwoEdgesStaysTwo) {
    const SolidPtr post = renamed(pin({0, 0, 0}, 4, 10), "post");
    for (auto& edge : post->edges()) {
        if (edge.topoId.tag() != "post/edge:side|top") continue;
        halve(*post, edge, "rim:one", "rim:two");
        break;
    }
    ASSERT_EQ(post->edgeCount(), 4U);
    for (const auto& issue : hz::topo::validateExact(*post, hz::topo::exactTolerance(*post))) {
        ADD_FAILURE() << issue.detail;
    }
    // Cut below it, and into one of the two.
    const BooleanResult below =
        exact::combine(*post, *renamed(block({-1, -9, -1}, {1, 9, 3}), "slot"), kCut);
    expectSound(below, 1);
    EXPECT_EQ(namesOf(below).edges.count("rim:one"), 1U);
    EXPECT_EQ(namesOf(below).edges.count("rim:two"), 1U);
    const BooleanResult notch =
        exact::combine(*post, *renamed(block({-1, 2, 8}, {1, 9, 12}), "notch"), kCut);
    expectSound(notch, 1);
    const Names names = namesOf(notch);
    EXPECT_EQ(names.edges.count("rim:one") + names.edges.count("rim:two"), 1U);
    const bool first = names.edges.count("rim:one") == 0;
    for (const char* piece : {"/piece:0", "/piece:1"}) {
        EXPECT_EQ(names.edges.count((first ? "rim:one" : "rim:two") + std::string(piece)), 1U);
    }
}

TEST(ExactBoolean, EdgesWithoutNamesAreGivenThem) {
    const auto cut = [](bool whole) {
        SolidPtr plate = block({0, 0, 0}, {20, 20, 10});
        SolidPtr rod = pin({30, 10, 0}, 4, 20);
        SolidPtr drill = pin({10, 10, -5}, 4, 20);
        for (const auto& [solid, name] :
             {std::make_pair(&plate, "plate"), std::make_pair(&rod, "rod"),
              std::make_pair(&drill, "drill")}) {
            hz::model::scopeToFeature(**solid, name);
            for (auto& edge : (*solid)->edges()) edge.topoId = {};
            if (whole) hz::model::nameEdgesLogically(**solid);
        }
        return namesOf(exact::combine(*together(std::move(plate), std::move(rod)), *drill, kCut));
    };
    const Names bare = cut(false);
    EXPECT_EQ(bare.edges.count("rod/side/seam:0"), 1U);
    EXPECT_EQ(bare.edges.count("drill/side/seam:0"), 1U);
    EXPECT_EQ(bare.edges.count(""), 0U);
    EXPECT_EQ(bare.edges.size(), cut(true).edges.size());
}

TEST(ExactBoolean, NoSeamShowsWhereNoneIsNeeded) {
    // A hole across a rod's seam: the seam goes elsewhere, and the hole's rim is one edge.
    const SolidPtr thick = renamed(rod({0, 0, -15}, {0, 0, 15}, 5, {1, 0, 0}), "thick");
    const SolidPtr drill = renamed(rod({2, 0, 3}, {12, 0, 3}, 2, {0, 1, 0}), "drill");
    const BooleanResult cut = exact::combine(*thick, *drill, kCut);
    expectSound(cut, 1);
    const Names names = namesOf(cut);
    // Two rims and a seam of the rod's, the bore's two rims and its seam.
    EXPECT_EQ(names.edges.size(), 6U);
    EXPECT_EQ(names.edges.count("edge:drill/side|thick/side"), 1U);
}

TEST(ExactBoolean, HolesBesideAPole) {
    // Each a twentieth of the ball's radius from its pole.
    const SolidPtr ball = renamed(exact::makeSphere(frameAt({}), 10), "ball");
    const SolidPtr drill = renamed(pin({1.5, 0, -20}, 1, 40), "drill");
    const BooleanResult cut = exact::combine(*ball, *drill, kCut);
    expectSound(cut, 1);
    EXPECT_EQ(genusOf(cut), 1);
    const BooleanResult plug = exact::combine(*ball, *drill, kCommon);
    expectSound(plug, 1);
    EXPECT_NEAR(measure(cut).volume + measure(plug).volume, 4000 * kPi / 3, kFitted * 4000);
}

TEST(ExactBoolean, HolesAllRound) {
    // Three rows of holes, each row between the last one's: no straight line from end to end of
    // the tube is clear of them, nor any from pole to pole of the ball, nor round the ring.
    const auto pierced = [](SolidPtr body, double radius, const std::vector<double>& rows,
                            const auto& aim, int each = 6, double shift = 0.5) {
        std::vector<SolidPtr> drills;
        for (std::size_t row = 0; row < rows.size(); ++row) {
            for (int k = 0; k < each; ++k) {
                const double on = std::fmod(shift * static_cast<double>(row), 1.0);
                const double turn = 2 * kPi / each * (k + on) + 0.1;
                const auto [from, to] = aim(turn, rows[row]);
                drills.push_back(renamed(rod(from, to, radius, {0, 0, 1}),
                                         "d" + std::to_string(row) + std::to_string(k)));
            }
        }
        const double whole = measure(*body).volume;
        const SolidPtr all = exact::gather(drills);
        const BooleanResult cut = exact::combine(*body, *all, kCut);
        expectSound(cut, 1);
        const BooleanResult plugs = exact::combine(*body, *all, kCommon);
        expectSound(plugs, drills.size());
        EXPECT_NEAR(measure(cut).volume + measure(plugs).volume, whole, 4 * kFitted * whole);
        return genusOf(cut);
    };
    const auto across = [](double turn, double z) {
        const Vec3 out(std::cos(turn), std::sin(turn), 0);
        return std::make_pair(out * 7.0 + Vec3(0, 0, z), out * 14.0 + Vec3(0, 0, z));
    };
    // Blind holes, which leave no way through.
    EXPECT_EQ(pierced(renamed(pin({0, 0, 0}, 10, 40), "tube"), 2.8, {10, 20, 30}, across), 0);
    const auto outward = [](double turn, double z) {
        const Vec3 out = Vec3(std::cos(turn), std::sin(turn), z).normalized();
        return std::make_pair(out * 7.0, out * 14.0);
    };
    EXPECT_EQ(
        pierced(renamed(exact::makeSphere(frameAt({}), 10), "ball"), 2.6, {-0.4, 0.4}, outward), 0);
    const auto intoTube = [](double turn, double round) {
        const Vec3 out(std::cos(turn), std::sin(turn), 0);
        const Vec3 way = out * std::cos(round) + Vec3(0, 0, 1) * std::sin(round);
        return std::make_pair(out * 10.0 + way * 2.0, out * 10.0 + way * 6.0);
    };
    EXPECT_EQ(pierced(renamed(exact::makeTorus(frameAt({}), 10, 4), "ring"), 1.9,
                      {0.2, 1.7, 3.3, 4.8}, intoTube),
              1);
    // Nor either way round this one.
    const double fifth = 2 * kPi / 5;
    EXPECT_EQ(pierced(renamed(exact::makeTorus(frameAt({}), 10, 4), "ring"), 2.6,
                      {0.2, 0.2 + fifth, 0.2 + 2 * fifth, 0.2 + 3 * fifth, 0.2 + 4 * fifth},
                      intoTube, 4, 0.4),
              1);
}

TEST(ExactBoolean, BodiesThatTouchShareNothing) {
    // Along an edge, at a corner, and a pin on a plate's edge.
    const SolidPtr one = renamed(block({0, 0, 0}, {10, 10, 10}), "one");
    for (const Vec3& at : {Vec3(10, 10, 0), Vec3(10, 10, 10), Vec3(10, 10, 4)}) {
        const SolidPtr two = renamed(block(at, at + Vec3(10, 10, 10)), "two");
        expectBodies(exact::combine(*one, *two, kUnion), 2, 2000, 1200);
        expectBodies(exact::combine(*one, *two, kCut), 1, 1000, 600);
        EXPECT_EQ(exact::combine(*one, *two, kCommon).outcome, BooleanOutcome::Empty);
    }
    // A rod lying on the plate touches it along a line, and divides nothing.
    const SolidPtr lying = renamed(rod({2, 5, 13}, {8, 5, 13}, 3, {0, 0, -1}), "lying");
    const BooleanResult both = exact::combine(*one, *lying, kUnion);
    expectBodies(both, 2, 1000 + 54 * kPi, 600 + 18 * kPi + 36 * kPi);
    EXPECT_EQ(namesOf(both).faces.size(), 9U);
}

TEST(ExactBoolean, ABallAtRestInTheMiddle) {
    // It touches the plate's top, and the pin's end, just where each is asked where it lies.
    const SolidPtr ball = renamed(exact::makeSphere(frameAt({10, 10, 13}), 3), "ball");
    const SolidPtr plate = renamed(block({0, 0, 0}, {20, 20, 10}), "plate");
    const SolidPtr post = renamed(pin({10, 10, 0}, 4, 10), "post");
    const SolidPtr cup = renamed(exact::makeSphere(frameAt({10, 10, 5}), 5), "cup");
    for (const SolidPtr* under : {&plate, &post, &cup}) {
        const Measure whole = measure(**under);
        const std::size_t faces = (*under)->faceCount();
        const BooleanResult both = exact::combine(**under, *ball, kUnion);
        expectBodies(both, 2, whole.volume + 36 * kPi, whole.area + 36 * kPi);
        EXPECT_EQ(namesOf(both).faces.size(), faces + 1);
        expectBodies(exact::combine(**under, *ball, kCut), 1, whole.volume, whole.area);
        EXPECT_EQ(exact::combine(**under, *ball, kCommon).outcome, BooleanOutcome::Empty);
    }
}

TEST(ExactBoolean, ABallThatTouchesWhereItIsAskedFor) {
    // The one face of a ball, touched at the very point it would be told by: another says it.
    const SolidPtr ball = renamed(exact::makeSphere(frameAt({}), 5), "ball");
    const Sectioned apart(renamed(exact::makeSphere(frameAt({}), 5), "ball"),
                          renamed(block({50, 50, 50}, {51, 51, 51}), "far"));
    const exact::Split parts =
        exact::split(apart.first, exact::kFirst, apart.imprint, apart.sections, apart.tolerance);
    const Vec3 inside = parts.faces.at(0).regions.at(0).inside;
    const SolidPtr other = renamed(exact::makeSphere(frameAt(inside * (8.0 / 5.0)), 3), "other");
    const double volume = 4 * kPi / 3 * 125;
    expectBodies(exact::combine(*ball, *other, kUnion), 2, volume + 36 * kPi, 136 * kPi);
    expectBodies(exact::combine(*ball, *other, kCut), 1, volume, 100 * kPi);
    EXPECT_EQ(exact::combine(*ball, *other, kCommon).outcome, BooleanOutcome::Empty);
}

TEST(ExactBoolean, AKnifeEdgeStandingOnAFace) {
    // A ring whose bottom comes to an edge, all round a hole in the plate it stands on: the edge
    // is a closed line on the plate's top, and divides nothing.
    for (const double middle : {5.0, 10.0, 15.0}) {
        SCOPED_TRACE(middle);
        const SolidPtr whole = renamed(block({0, 0, 0}, {20, 20, 10}), "plate");
        const SolidPtr bore = renamed(pin({middle, middle, -5}, 1, 20), "bore");
        BooleanResult drilled = exact::combine(*whole, *bore, kCut);
        expectBodies(drilled, 1, 4000 - 10 * kPi, 1600 - 2 * kPi + 20 * kPi);
        const Names before = namesOf(drilled);
        const SolidPtr plate = std::move(drilled.bodies.at(0));
        Profile triangle;
        addLoop(triangle, {{4, 0}, {4.5, 5}, {3.5, 5}});
        const Vec3 foot(middle, middle, 10);
        std::string why;
        const SolidPtr ring =
            hz::model::Revolve::exact(triangle, hz::draft::SketchPlane(foot, {0, -1, 0}, {1, 0, 0}),
                                      foot, {0, 0, 1}, 2 * kPi, "ring", &why);
        ASSERT_NE(ring, nullptr) << why;
        const Measure one = measure(*plate);
        const Measure two = measure(*ring);
        EXPECT_NEAR(two.volume, 20 * kPi, 1e-9);
        const BooleanResult both = exact::combine(*plate, *ring, kUnion);
        expectBodies(both, 2, one.volume + two.volume, one.area + two.area);
        const BooleanResult cut = exact::combine(*plate, *ring, kCut);
        expectBodies(cut, 1, one.volume, one.area);
        EXPECT_EQ(namesOf(cut).faces, before.faces);
        EXPECT_EQ(namesOf(cut).edges, before.edges);
        for (const BooleanResult* result : {&both, &cut}) {
            for (const auto& face : result->bodies.at(0)->faces()) {
                if (face.topoId.tag() != "plate/top") continue;
                ASSERT_EQ(face.innerLoops.size(), 1U);
                const auto* h = face.innerLoops[0]->halfEdge;
                EXPECT_EQ(h->next, h) << "the hole's rim";
                EXPECT_EQ(h->edge->topoId.tag(), "edge:bore/side|plate/top");
            }
        }
    }
}

TEST(ExactBoolean, FourFacesAtOneEdge) {
    // What is left of a box less two that meet in its middle touches itself along a line.
    const SolidPtr box = renamed(block({0, 0, 0}, {20, 20, 10}), "box");
    const SolidPtr one = renamed(block({-5, -5, -5}, {10, 10, 15}), "one");
    const SolidPtr two = renamed(block({10, 10, -5}, {25, 25, 15}), "two");
    BooleanResult half = exact::combine(*box, *one, kCut);
    expectBodies(half, 1, 3000, 2 * 300 + 800);
    const BooleanResult quarters = exact::combine(*half.bodies.at(0), *two, kCut);
    expectBodies(quarters, 2, 2000, 2 * (200 + 400));
    // And round the same line, joined at the back, one body.
    const SolidPtr plate = renamed(block({-5, -5, -3}, {25, 25, 3}), "plate");
    const BooleanResult joined = exact::combine(*plate, *exact::gather(quarters.bodies), kUnion);
    expectBodies(joined, 1, 5400 + 1400, 2 * 900 + 4 * 30 * 6 + 2 * 4 * 10 * 7);
}

TEST(ExactBoolean, RandomPairsAddUp) {
    // V(A) + V(B) = V(A or B) + V(A and B), and V(A) = V(A less B) + V(A and B).
    std::map<std::string, int> refused;
    int made = 0;
    std::vector<unsigned> seeds(150);
    std::iota(seeds.begin(), seeds.end(), 0U);
    // From a longer sweep: strips that go round a rod or a ring more than once (384, 463), and
    // rings no line round which misses the other solid (380, 519, 574), and courses that miss their
    // vertices by a little more than the resolution (1157, 1199).
    seeds.insert(seeds.end(), {380U, 384U, 463U, 519U, 574U, 1157U, 1199U});
    for (const unsigned seed : seeds) {
        SCOPED_TRACE(seed);
        std::mt19937 rng(seed);
        const SolidPtr a = renamed(randomPrimitive(rng, static_cast<unsigned>(rng()), 10, 4), "a");
        const SolidPtr b = renamed(randomPrimitive(rng, static_cast<unsigned>(rng()), 10, 4), "b");
        const Measure one = measure(*a);
        const Measure two = measure(*b);
        std::map<BooleanType, Measure> of;
        bool whole = true;
        for (const BooleanType type : {kUnion, kCut, kCommon}) {
            const BooleanResult result = exact::combine(*a, *b, type);
            if (result.outcome == BooleanOutcome::Refused) {
                ++refused[result.reason];
                whole = false;
                continue;
            }
            if (result.outcome == BooleanOutcome::Made) {
                expectSound(result, result.bodies.size());
                of[type] = measure(result);
                ++made;
            } else {
                EXPECT_EQ(result.outcome, BooleanOutcome::Empty);
                of[type] = {};
            }
        }
        if (!whole) continue;
        const double error =
            kFitted + 4 * std::max({of[kUnion].error, of[kCut].error, of[kCommon].error});
        const double size = one.volume + two.volume;
        EXPECT_NEAR(of[kUnion].volume + of[kCommon].volume, size, error * size);
        EXPECT_NEAR(of[kCut].volume + of[kCommon].volume, one.volume, error * size);
        const double skin = one.area + two.area;
        EXPECT_NEAR(of[kUnion].area + of[kCommon].area, skin, error * skin);
    }
    EXPECT_GT(made, 250);
    for (const auto& [why, times] : refused) ADD_FAILURE() << times << " refused: " << why;
}

TEST(ExactBoolean, TheLastDigitDecidesNothing) {
    // Pairs on a grid: the same bodies, edge for edge and name for name, or the same refusal,
    // whatever the last digit of where they stand.
    for (const auto& [round, seed] :
         {std::make_pair(0, 11U), std::make_pair(1, 7U), std::make_pair(1, 81U),
          std::make_pair(2, 13U), std::make_pair(2, 21U), std::make_pair(2, 42U),
          std::make_pair(2, 74U), std::make_pair(2, 124U), std::make_pair(2, 134U)}) {
        std::mt19937 nudges(seed);
        std::array<std::string, 3> first;
        for (int k = 0; k < 12; ++k) {
            SCOPED_TRACE("round " + std::to_string(round) + ", seed " + std::to_string(seed) +
                         ", nudge " + std::to_string(k));
            std::mt19937 rng(seed);
            hz::geo::Frame f = randomFrame(rng, 5.0);
            if (k > 0) f = nudged(f, nudges);
            const SolidPtr a = renamed(round == 2 ? gridRound(rng, f) : gridSolid(rng, f), "a");
            const SolidPtr b = renamed(round > 0 ? gridRound(rng, f) : gridSolid(rng, f), "b");
            for (const BooleanType type : {kUnion, kCut, kCommon}) {
                const BooleanResult result = exact::combine(*a, *b, type);
                std::string got = result.reason.substr(0, result.reason.find("near ("));
                const Names names = namesOf(result);
                for (const std::string& name : names.faces) got += name + "\n";
                for (const std::string& name : names.edges) got += name + "\n";
                std::string& same = first[static_cast<std::size_t>(type)];
                if (k == 0) same = got;
                ASSERT_EQ(got, same);
            }
        }
    }
}

TEST(ExactBoolean, WhatCannotBeDoneIsSaid) {
    const SolidPtr box = renamed(block({0, 0, 0}, {10, 10, 10}), "box");
    const SolidPtr broken = renamed(block({5, 5, 5}, {15, 15, 15}), "broken");
    broken->faces().front().exactSurface = nullptr;
    const auto refused = [](const BooleanResult& result, const std::string& says) {
        EXPECT_EQ(result.outcome, BooleanOutcome::Refused);
        EXPECT_TRUE(result.bodies.empty());
        EXPECT_NE(result.reason.find(says), std::string::npos) << result.reason;
    };
    for (const BooleanType type : {kUnion, kCut, kCommon}) {
        refused(exact::combine(*box, *broken, type), "broken/bottom");
        refused(exact::combine(*broken, *box, type), "broken/bottom");
        refused(exact::combine(*box, hz::topo::Solid(), type), "no faces");
    }
    // A torus whose tube reaches its axis, as an import can hold.
    const SolidPtr apple = renamed(exact::makeTorus(frameAt({5, 5, 5}), 3, 1), "apple");
    apple->faces().front().exactSurface =
        std::make_shared<hz::geo::Torus>(frameAt({5, 5, 5}), 2.0, 3.0);
    refused(exact::combine(*box, *apple, kCut), "apple/patch");
}

TEST(ExactBoolean, WhereTheTwoWaysDisagree) {
    // Where the regions lie is told by a line from inside each, and by how the faces stand round
    // their sections. An operand whose box is elsewhere makes the line say "outside".
    Sectioned pair(renamed(block({0, 0, 0}, {10, 10, 10}), "one"),
                   renamed(block({5, 5, 5}, {15, 15, 15}), "two"));
    const auto one =
        exact::split(pair.first, exact::kFirst, pair.imprint, pair.sections, pair.tolerance);
    const auto two =
        exact::split(pair.second, exact::kSecond, pair.imprint, pair.sections, pair.tolerance);
    const auto right = exact::classify(pair.first, pair.second, pair.imprint, pair.sections, one,
                                       two, pair.tolerance);
    EXPECT_EQ(right.problem, "");
    pair.second.bounds = hz::math::BoundingBox({100, 100, 100}, {101, 101, 101});
    const auto wrong = exact::classify(pair.first, pair.second, pair.imprint, pair.sections, one,
                                       two, pair.tolerance);
    EXPECT_NE(wrong.problem.find("one/"), std::string::npos) << wrong.problem;
    EXPECT_NE(wrong.problem.find("two/"), std::string::npos) << wrong.problem;
}

}  // namespace
