// The exact Boolean of two solids whose faces lie on one another (stage 5, Task 6): what they
// share is kept once or not at all, and faces that are flush are one.

#include <gtest/gtest.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <functional>
#include <map>
#include <memory>
#include <random>
#include <string>
#include <utility>
#include <vector>

#include "ExactBooleanCases.h"
#include "ExactBooleanResults.h"
#include "exactboolean/Flush.h"
#include "exactboolean/Operand.h"
#include "horizon/geometry/Frame.h"
#include "horizon/geometry/Pcurve.h"
#include "horizon/geometry/curves/AnalyticCurves.h"
#include "horizon/geometry/surfaces/AnalyticSurfaces.h"
#include "horizon/geometry/surfaces/NurbsSurface.h"
#include "horizon/math/Mat4.h"
#include "horizon/math/ModelTolerance.h"
#include "horizon/math/Vec3.h"
#include "horizon/modeling/BooleanOp.h"
#include "horizon/modeling/ChamferOp.h"
#include "horizon/modeling/ExactBoolean.h"
#include "horizon/modeling/ExactPrimitives.h"
#include "horizon/modeling/FacetResolution.h"
#include "horizon/modeling/Faceting.h"
#include "horizon/modeling/FilletOp.h"
#include "horizon/modeling/Naming.h"
#include "horizon/modeling/Pattern.h"
#include "horizon/topology/ExactTolerance.h"
#include "horizon/topology/ExactValidator.h"
#include "horizon/topology/HalfEdge.h"
#include "horizon/topology/Solid.h"

namespace {

namespace exact = hz::model::exact;
using namespace hz::boolean_cases;
using hz::geo::Frame;
using hz::math::Vec3;
using hz::model::BooleanType;
namespace topo = hz::topo;

constexpr BooleanType kUnion = BooleanType::Union;
constexpr BooleanType kCut = BooleanType::Subtract;
constexpr BooleanType kCommon = BooleanType::Intersect;

const double pi = kPi;

/// How many faces, edges and vertices a result has in all.
std::array<std::size_t, 3> countsOf(const BooleanResult& result) {
    std::array<std::size_t, 3> counts{};
    for (const auto& body : result.bodies) {
        counts[0] += body->faces().size();
        counts[1] += body->edges().size();
        counts[2] += body->vertices().size();
    }
    return counts;
}

using Counts = std::array<std::size_t, 3>;

TEST(ExactBooleanCoincident, BoxesFlushSideBySide) {
    const SolidPtr a = renamed(block({0, 0, 0}, {20, 20, 10}), "a");
    for (const double by : {20.0, 10.0}) {
        const SolidPtr b = renamed(block({by, 0, 0}, {by + 20, 20, 10}), "b");
        const double x = by + 20;
        const BooleanResult joined = exact::combine(*a, *b, kUnion);
        expectBodies(joined, 1, x * 20 * 10, 2 * (x * 20 + x * 10 + 20 * 10));
        EXPECT_EQ(countsOf(joined), (Counts{6, 12, 8})) << by;
        ASSERT_EQ(joined.bodies.size(), 1U);
        EXPECT_EQ(sorted(namesOf(joined).faces),
                  (std::vector<std::string>{"a/back", "a/bottom", "a/front", "a/left", "a/top",
                                            "b/right"}));
        // What was b's is found by b's name.
        for (const char* side : {"top", "bottom", "front", "back"}) {
            const auto* mine = hz::model::findFace(*joined.bodies[0], std::string("a/") + side);
            const auto* others = hz::model::findFace(*joined.bodies[0], std::string("b/") + side);
            ASSERT_NE(mine, nullptr) << side;
            EXPECT_EQ(mine, others) << side;
            ASSERT_EQ(mine->alsoNamed.size(), 1U) << side;
            EXPECT_EQ(mine->alsoNamed[0].tag(), std::string("b/") + side);
        }
        EXPECT_EQ(hz::model::findFace(*joined.bodies[0], "b/left"), nullptr);
        EXPECT_EQ(hz::model::findFace(*joined.bodies[0], "a/right"), nullptr);
    }
}

TEST(ExactBooleanCoincident, ABossOnAPlate) {
    const SolidPtr plate = renamed(block({0, 0, 0}, {20, 20, 10}), "plate");
    const SolidPtr boss = renamed(pin({10, 10, 10}, 4, 6), "boss");
    const BooleanResult joined = exact::combine(*plate, *boss, kUnion);
    expectBodies(joined, 1, 4000 + pi * 16 * 6, 1600 + 2 * pi * 4 * 6);
    EXPECT_EQ(sorted(namesOf(joined).faces),
              (std::vector<std::string>{"boss/side", "boss/top", "plate/back", "plate/bottom",
                                        "plate/front", "plate/left", "plate/right", "plate/top"}));
    ASSERT_EQ(joined.bodies.size(), 1U);
    const auto* top = hz::model::findFace(*joined.bodies[0], "plate/top");
    ASSERT_NE(top, nullptr);
    EXPECT_EQ(top->innerLoops.size(), 1U);
    // The other way about the disc is still gone, and the plate's top a part of the boss's face.
    const BooleanResult other = exact::combine(*boss, *plate, kUnion);
    expectBodies(other, 1, 4000 + pi * 16 * 6, 1600 + 2 * pi * 4 * 6);
    // Nothing of a body that only stands on another is cut from it, or shared with it.
    const BooleanResult cut = exact::combine(*plate, *boss, kCut);
    expectBodies(cut, 1, 4000, 1600);
    EXPECT_EQ(countsOf(cut), (Counts{6, 12, 8}));
    EXPECT_EQ(namesOf(cut).faces, namesOf(*plate).faces);
    EXPECT_EQ(namesOf(cut).edges, namesOf(*plate).edges);
    EXPECT_EQ(exact::combine(*plate, *boss, kCommon).outcome, BooleanOutcome::Empty);
}

TEST(ExactBooleanCoincident, CylindersEndToEnd) {
    const SolidPtr a = renamed(pin({0, 0, 0}, 5, 10), "a");
    for (const double by : {6.0, 10.0}) {
        for (const Vec3 seam : {Vec3(1, 0, 0), Vec3(0.6, 0.8, 0), Vec3(-1, 0, 0)}) {
            const SolidPtr b = renamed(pin({0, 0, by}, 5, 10, seam), "b");
            const double h = by + 10;
            const BooleanResult joined = exact::combine(*a, *b, kUnion);
            expectBodies(joined, 1, pi * 25 * h, 2 * pi * 25 + 2 * pi * 5 * h);
            EXPECT_EQ(countsOf(joined), (Counts{3, 3, 2})) << by << " " << seam.x;
            EXPECT_EQ(sorted(namesOf(joined).faces),
                      (std::vector<std::string>{"a/bottom", "a/side", "b/top"}));
            const BooleanResult cut = exact::combine(*a, *b, kCut);
            expectBodies(cut, 1, pi * 25 * by, 2 * pi * 25 + 2 * pi * 5 * by);
            EXPECT_EQ(countsOf(cut), (Counts{3, 3, 2})) << by << " " << seam.x;
            const BooleanResult common = exact::combine(*a, *b, kCommon);
            if (by == 10.0) {
                EXPECT_EQ(common.outcome, BooleanOutcome::Empty) << common.reason;
            } else {
                expectBodies(common, 1, pi * 25 * 4, 2 * pi * 25 + 2 * pi * 5 * 4);
                EXPECT_EQ(countsOf(common), (Counts{3, 3, 2}));
            }
        }
    }
}

TEST(ExactBooleanCoincident, APinInItsOwnHole) {
    const SolidPtr plate = renamed(block({0, 0, 0}, {20, 20, 10}), "plate");
    const SolidPtr tool = renamed(pin({10, 10, 0}, 4, 10), "tool");
    const BooleanResult drilled = exact::combine(*plate, *tool, kCut);
    expectBodies(drilled, 1, 4000 - pi * 160, 1600 - 2 * pi * 16 + 2 * pi * 4 * 10);
    ASSERT_EQ(drilled.bodies.size(), 1U);
    for (const Vec3 seam : {Vec3(1, 0, 0), Vec3(0, 1, 0), Vec3(-0.6, 0.8, 0)}) {
        const SolidPtr plug = renamed(pin({10, 10, 0}, 4, 10, seam), "plug");
        const BooleanResult filled = exact::combine(*drilled.bodies[0], *plug, kUnion);
        expectBodies(filled, 1, 4000, 1600);
        EXPECT_EQ(countsOf(filled), (Counts{6, 12, 8}));
        EXPECT_EQ(namesOf(filled).faces.count("plate/top"), 1U);
        EXPECT_EQ(exact::combine(*plug, *drilled.bodies[0], kCommon).outcome,
                  BooleanOutcome::Empty);
        const BooleanResult cut = exact::combine(*plug, *drilled.bodies[0], kCut);
        expectBodies(cut, 1, pi * 160, 2 * pi * 16 + 2 * pi * 40);
        EXPECT_EQ(countsOf(cut), (Counts{3, 3, 2}));
    }
}

/// The solids that identical and nested ones are tried with, their seam toward @p seam.
std::vector<std::pair<std::string, SolidPtr>> primitives(const Vec3& foot, const Vec3& seam) {
    const Frame f = Frame::fromAxis(foot, {0, 0, 1}, seam);
    std::vector<std::pair<std::string, SolidPtr>> all;
    all.emplace_back("cylinder", exact::makeCylinder(f, 4, 6));
    all.emplace_back("cone", exact::makeCone(f, 4, 0, 6));
    all.emplace_back("frustum", exact::makeCone(f, 4, 2, 6));
    all.emplace_back("sphere", exact::makeSphere(f, 4));
    all.emplace_back("torus", exact::makeTorus(f, 4, 1.5));
    return all;
}

TEST(ExactBooleanCoincident, IdenticalSolids) {
    const auto check = [](const topo::Solid& a, const topo::Solid& b, const std::string& what) {
        SCOPED_TRACE(what);
        const Measure own = measure(a);
        const Counts counts{a.faces().size(), a.edges().size(), a.vertices().size()};
        for (const BooleanType type : {kUnion, kCommon}) {
            const BooleanResult result = exact::combine(a, b, type);
            expectBodies(result, 1, own.volume, own.area);
            EXPECT_EQ(countsOf(result), counts);
            EXPECT_EQ(namesOf(result).faces, namesOf(a).faces);
            EXPECT_EQ(namesOf(result).edges, namesOf(a).edges);
            ASSERT_EQ(result.bodies.size(), 1U);
            for (const auto& face : b.faces()) {
                EXPECT_NE(hz::model::findFace(*result.bodies[0], face.topoId.tag()), nullptr)
                    << face.topoId.tag();
            }
        }
        EXPECT_EQ(exact::combine(a, b, kCut).outcome, BooleanOutcome::Empty);
    };
    const SolidPtr box = renamed(block({1, 2, 3}, {5, 9, 6}), "a");
    check(*box, *renamed(block({1, 2, 3}, {5, 9, 6}), "b"), "box");
    for (const Vec3 seam : {Vec3(1, 0, 0), Vec3(0, 1, 0), Vec3(-0.6, 0.8, 0), Vec3(-1, 0, 0)}) {
        auto first = primitives({1, 2, 3}, {1, 0, 0});
        auto second = primitives({1, 2, 3}, seam);
        for (std::size_t k = 0; k < first.size(); ++k) {
            const SolidPtr a = renamed(std::move(first[k].second), "a");
            const SolidPtr b = renamed(std::move(second[k].second), "b");
            check(*a, *b, first[k].first);
        }
        const SolidPtr plate = renamed(block({0, 0, 0}, {20, 20, 10}), "a");
        const BooleanResult one =
            exact::combine(*plate, *renamed(pin({10, 8, -1}, 4, 12), "h"), kCut);
        const BooleanResult two =
            exact::combine(*renamed(block({0, 0, 0}, {20, 20, 10}), "b"),
                           *renamed(pin({10, 8, -1}, 4, 12, seam), "k"), kCut);
        ASSERT_EQ(one.bodies.size(), 1U);
        ASSERT_EQ(two.bodies.size(), 1U);
        check(*one.bodies[0], *two.bodies[0], "drilled plate");
    }
    // Balls whose poles stand apart, so that neither's seam divides the other.
    const auto ball = [](const Vec3& axis, const Vec3& seam, const std::string& name) {
        return renamed(exact::makeSphere(Frame::fromAxis({1, 2, 3}, axis, seam), 4), name);
    };
    check(*ball({0, 0, 1}, {1, 0, 0}, "a"), *ball({1, 0, 0}, {0, 1, 0}, "b"), "ball on its side");
    check(*ball({0, 0, 1}, {1, 0, 0}, "a"),
          *ball(Vec3(1, 2, 2).normalized(), Vec3(2, -1, 0).normalized(), "b"), "ball at a slant");
}

TEST(ExactBooleanCoincident, FlushFacesOfOneSolidStayTwo) {
    // The front of a is two faces with a corner between them on the straight: what is done away
    // from it, and what is done to one of them, leaves them two.
    const SolidPtr a =
        renamed(prism({{0, 0}, {10, 0}, {20, 0}, {20, 20}, {0, 20}}, 0, 10, "a"), "a");
    ASSERT_EQ(a->faces().size(), 7U);
    const BooleanResult drilled = exact::combine(*a, *renamed(pin({5, 10, -1}, 2, 12), "b"), kCut);
    expectBodies(drilled, 1, 4000 - pi * 40, 1600 - 2 * pi * 4 + 2 * pi * 2 * 10);
    EXPECT_EQ(countsOf(drilled), (Counts{8, 18, 12}));
    const BooleanResult slotted =
        exact::combine(*a, *renamed(block({2, 0, 4}, {8, 5, 6}), "b"), kCut);
    expectBodies(slotted, 1, 3940, 1600 + 2 * 30 + 2 * 10);
    EXPECT_EQ(countsOf(slotted), (Counts{12, 27, 18}));
    // A face of the other that is flush with both and lies across the corner makes them one.
    const BooleanResult joined =
        exact::combine(*a, *renamed(block({5, 0, 10}, {15, 20, 15}), "b"), kUnion);
    expectBodies(joined, 1, 5000, 1600 + 2 * 50 + 2 * 100);
    EXPECT_EQ(countsOf(joined), (Counts{10, 24, 16}));
}

TEST(ExactBooleanCoincident, AHoleThatTouchesASideHasAVertexThere) {
    // The hole's rim and the plate's edge meet at a point and stay two loops, each with a vertex
    // at it. Without those nothing would tell that the body touches itself.
    const BooleanResult cut = exact::combine(*renamed(block({0, 0, 0}, {20, 20, 10}), "a"),
                                             *renamed(pin({4, 10, -1}, 4, 12), "b"), kCut);
    expectBodies(cut, 1, 4000 - pi * 160, 1600 - 2 * pi * 16 + 2 * pi * 40);
    EXPECT_EQ(countsOf(cut), (Counts{7, 17, 12}));
    for (const double z : {0.0, 10.0}) {
        const auto& vertices = cut.bodies[0]->vertices();
        EXPECT_EQ(std::count_if(vertices.begin(), vertices.end(),
                                [&](const topo::Vertex& v) {
                                    return (v.point - Vec3(0, 10, z)).length() < 1e-6;
                                }),
                  2)
            << z;
    }
}

TEST(ExactBooleanCoincident, WhatIsFlushWithASideThatAHoleTouches) {
    // The line along which the hole touches the side is an edge of the hole's wall alone, and
    // divides what the other solid has there.
    struct Case {
        const char* what;
        SolidPtr tool;     ///< the hole's
        double section;    ///< its area across, in the plate
        double round;      ///< and the length of its wall round
        double deep = 12;  ///< from the plate's top
    };
    std::array<Case, 4> cases{{
        {"round", pin({37.5, 2.5, -1}, 2.5, 14), pi * 6.25, 5 * pi},
        {"round, its seam elsewhere", pin({37.5, 2.5, -1}, 2.5, 14, {0.6, 0.8, 0}), pi * 6.25,
         5 * pi},
        {"round, half as deep", pin({37.5, 2.5, 6}, 2.5, 14), pi * 6.25, 5 * pi, 6},
        {"a corner", prism({{37.5, 0}, {40, 5}, {35, 5}}, -1, 14), 12.5, 5 + 2 * std::sqrt(31.25)},
    }};
    const double whole = 60 * 20 * 12;
    const double skin = 2 * (60 * 20 + 60 * 12 + 20 * 12);
    for (Case& c : cases) {
        SCOPED_TRACE(c.what);
        BooleanResult cut = exact::combine(*renamed(block({0, 0, 0}, {60, 20, 12}), "a"),
                                           *renamed(std::move(c.tool), "hole"), kCut);
        ASSERT_EQ(cut.bodies.size(), 1U) << cut.reason;
        const topo::Solid& plate = *cut.bodies[0];
        const double hole = c.section * c.deep;
        const double ends = (c.deep < 12 ? 0 : 2) * c.section;
        const double wall = c.round * c.deep - ends;  // what the hole adds to the skin
        expectBodies(cut, 1, whole - hole, skin + wall);

        // The plate without the hole, and larger than it.
        for (const Vec3& more : {Vec3(0, 0, 0), Vec3(5, 0, 3)}) {
            SCOPED_TRACE(more.x);
            const SolidPtr full = renamed(block({-more.x, 0, -more.z}, {60, 20, 12}), "b");
            const double x = 60 + more.x;
            const double z = 12 + more.z;
            for (const bool swap : {false, true}) {
                const topo::Solid& one = swap ? *full : plate;
                const topo::Solid& two = swap ? plate : *full;
                expectBodies(exact::combine(one, two, kUnion), 1, x * 20 * z,
                             2 * (x * 20 + x * z + 20 * z));
                expectBodies(exact::combine(one, two, kCommon), 1, whole - hole, skin + wall);
            }
        }
        // One on the other side of the face: the two are joined on either side of the line.
        for (const double far : {60.0, 37.5, 20.0}) {
            SCOPED_TRACE(far);
            const SolidPtr below = renamed(block({0, -9, 0}, {far, 0, 12}), "b");
            expectBodies(exact::combine(plate, *below, kUnion), 1, whole - hole + far * 9 * 12,
                         skin + wall + 2 * (9 * far + 9 * 12));
            EXPECT_EQ(exact::combine(plate, *below, kCommon).outcome, BooleanOutcome::Empty);
            expectBodies(exact::combine(plate, *below, kCut), 1, whole - hole, skin + wall);
        }
        const SolidPtr low = renamed(block({30, -9, 4}, {50, 0, 9}), "b");
        expectBodies(exact::combine(plate, *low, kUnion), 1, whole - hole + 20 * 9 * 5,
                     skin + wall + 2 * (9 * 20 + 9 * 5));
        // Its own mirror image, as a part mirrored about its middle is joined to itself.
        const SolidPtr other =
            renamed(hz::model::Pattern::transformed(
                        plate, hz::math::Mat4::reflection(Vec3(30, 0, 0), Vec3(1, 0, 0))),
                    "c");
        expectBodies(exact::combine(plate, *other, kUnion), 1, whole, skin);
        expectBodies(exact::combine(plate, *other, kCommon), 1, whole - 2 * hole, skin + 2 * wall);
    }
}

// However little of the line it reaches: beside an edge of 0.05 the hole's wall and the side are
// no farther apart than can be told, and only as far out as the wall bends are they.
TEST(ExactBooleanCoincident, WhatIsFlushWithAShortPartOfTheLineAHoleTouches) {
    const BooleanResult cut = exact::combine(*renamed(block({0, 0, 0}, {60, 20, 12}), "a"),
                                             *renamed(pin({20, 5, -1}, 5, 14), "hole"), kCut);
    ASSERT_EQ(cut.bodies.size(), 1U) << cut.reason;
    const topo::Solid& plate = *cut.bodies[0];
    const double volume = 60 * 20 * 12 - pi * 25 * 12;
    const double skin = 2 * (60 * 20 + 60 * 12 + 20 * 12) - 2 * pi * 25 + 2 * pi * 5 * 12;
    for (const double reach : {1.0, 0.05, 0.01, 0.001}) {
        SCOPED_TRACE(reach);
        const SolidPtr below = renamed(block({10, -9, -5}, {30, 0, reach}), "b");
        const double low = 20 * 9 * (5 + reach);
        const double round = 2 * (20 * 9 + (20 + 9) * (5 + reach));
        expectBodies(exact::combine(plate, *below, kUnion), 1, volume + low,
                     skin + round - 2 * 20 * reach);
        expectBodies(exact::combine(plate, *below, kCut), 1, volume, skin);
        expectBodies(exact::combine(*below, plate, kCut), 1, low, round);
        EXPECT_EQ(exact::combine(plate, *below, kCommon).outcome, BooleanOutcome::Empty);
    }
}

TEST(ExactBooleanCoincident, WhatIsFlushWithARodThatItsBoreTouches) {
    BooleanResult bored = exact::combine(*renamed(pin({0, 0, 0}, 10, 20), "rod"),
                                         *renamed(pin({6, 0, -1}, 4, 22), "bore"), kCut);
    ASSERT_EQ(bored.bodies.size(), 1U) << bored.reason;
    const double all = 20 * pi * 84;
    const double skin = 2 * pi * 84 + 20 * 2 * pi * 14;
    expectBodies(bored, 1, all, skin);
    for (const Vec3& seam : {Vec3(1, 0, 0), Vec3(0, 1, 0), Vec3(-0.6, 0.8, 0)}) {
        const SolidPtr longer = renamed(pin({0, 0, -5}, 10, 30, seam), "b");
        expectBodies(exact::combine(*bored.bodies[0], *longer, kUnion), 1, 3000 * pi, 800 * pi);
        expectBodies(exact::combine(*bored.bodies[0], *longer, kCommon), 1, all, skin);
        const SolidPtr shorter = renamed(pin({0, 0, 5}, 10, 10, seam), "b");
        expectBodies(exact::combine(*shorter, *bored.bodies[0], kUnion), 1, all + 160 * pi,
                     600 * pi + 2 * (2 * pi * 4 * 5));
    }
}

TEST(ExactBooleanCoincident, ASeamKeepsClearOfHolesThatNearlyTouch) {
    // A rod pierced all round, so that its seam must run through two of its holes, whichever line
    // it takes: not between the two that a hair parts, though that is the line it had.
    SolidPtr body = renamed(pin({0, 0, 0}, 5, 40), "rod");
    std::vector<SolidPtr> tools;
    for (const double z : {20.0, 30.0}) {
        tools.push_back(block({-6, 0.5, z}, {6, 6, z + 5}));
        tools.push_back(block({-6, -6, z}, {6, -0.5, z + 5}));
    }
    for (const Vec3 from :
         {Vec3(-6, 0, 10), Vec3(-6, 0, 16), Vec3(6, 0, 10), Vec3(6, 0, 14 + 1e-5)}) {
        tools.push_back(rod({0, 0, from.z}, from, 2, {0, 0, 1}));
    }
    for (std::size_t k = 0; k < tools.size(); ++k) {
        SCOPED_TRACE(k);
        BooleanResult cut =
            exact::combine(*body, *renamed(std::move(tools[k]), "t" + std::to_string(k)), kCut);
        expectSound(cut, 1);
        ASSERT_EQ(cut.bodies.size(), 1U);
        body = std::move(cut.bodies[0]);
    }
    int pieces = 0;
    for (const auto& edge : body->edges()) {
        if (edge.topoId.tag().rfind("rod/side/seam:0", 0) != 0) continue;
        ++pieces;
        EXPECT_GT((edge.halfEdge->origin->point - edge.halfEdge->twin->origin->point).length(), 1.0)
            << edge.topoId.tag();
    }
    EXPECT_EQ(pieces, 3);
}

TEST(ExactBooleanCoincident, ConesSpheresAndRings) {
    const SolidPtr plate = renamed(block({-10, -10, -10}, {10, 10, 10}), "plate");
    const Measure whole = measure(*plate);
    auto tools = primitives({1, 0, 0.5}, {1, 0, 0});
    for (auto& tool : tools) tool.second = renamed(std::move(tool.second), "tool");
    for (const Vec3 seam : {Vec3(1, 0, 0), Vec3(0, 1, 0), Vec3(-0.6, 0.8, 0)}) {
        auto plugs = primitives({1, 0, 0.5}, seam);
        for (auto& plug : plugs) plug.second = renamed(std::move(plug.second), "plug");
        for (std::size_t k = 0; k < tools.size(); ++k) {
            SCOPED_TRACE(tools[k].first);
            const topo::Solid& plug = *plugs[k].second;
            const Measure own = measure(plug);
            // Hollowed by one, and filled with the other.
            const BooleanResult hollow = exact::combine(*plate, *tools[k].second, kCut);
            expectBodies(hollow, 1, whole.volume - own.volume, whole.area + own.area);
            ASSERT_EQ(hollow.bodies.size(), 1U);
            const BooleanResult filled = exact::combine(*hollow.bodies[0], plug, kUnion);
            expectBodies(filled, 1, whole.volume, whole.area);
            EXPECT_EQ(countsOf(filled), (Counts{6, 12, 8}));
            EXPECT_EQ(exact::combine(*hollow.bodies[0], plug, kCommon).outcome,
                      BooleanOutcome::Empty);
            const BooleanResult cut = exact::combine(plug, *hollow.bodies[0], kCut);
            expectBodies(cut, 1, own.volume, own.area);
            EXPECT_EQ(countsOf(cut),
                      (Counts{plug.faces().size(), plug.edges().size(), plug.vertices().size()}));
            // In halves, and put together again: what parts them does not come near a pole.
            for (const Vec3 side : {Vec3(0, 0, 1), Vec3(0, 0, -1)}) {
                const double z = 1.5;
                const SolidPtr half = renamed(side.z > 0 ? block({-10, -10, z}, {10, 10, 20})
                                                         : block({-10, -10, -20}, {10, 10, z}),
                                              "half");
                const BooleanResult one = exact::combine(*tools[k].second, *half, kCommon);
                const BooleanResult two = exact::combine(plug, *half, kCut);
                expectSound(one, 1);
                expectSound(two, 1);
                if (one.bodies.size() != 1 || two.bodies.size() != 1) continue;
                const BooleanResult both = exact::combine(*one.bodies[0], *two.bodies[0], kUnion);
                expectBodies(both, 1, own.volume, own.area);
                EXPECT_EQ(countsOf(both), (Counts{plug.faces().size(), plug.edges().size(),
                                                  plug.vertices().size()}));
            }
        }
    }
    // Two frustums of one cone, one on the other.
    const SolidPtr lower = renamed(exact::makeCone(frameAt({0, 0, 0}), 4, 2, 4), "a");
    const SolidPtr upper =
        renamed(exact::makeCone(Frame::fromAxis({0, 0, 4}, {0, 0, 1}, {0, 1, 0}), 2, 1, 2), "b");
    const BooleanResult joined = exact::combine(*lower, *upper, kUnion);
    const double slant = std::sqrt(9.0 + 36.0);
    expectBodies(joined, 1, pi * 6 * (16 + 4 + 1) / 3, pi * (16 + 1) + pi * 5 * slant);
    EXPECT_EQ(countsOf(joined), (Counts{3, 3, 2}));
    // The other way up, its axis against the first one's.
    const SolidPtr turned =
        renamed(exact::makeCone(Frame::fromAxis({0, 0, 6}, {0, 0, -1}, {0, 1, 0}), 1, 2, 2), "b");
    const BooleanResult again = exact::combine(*lower, *turned, kUnion);
    expectBodies(again, 1, pi * 6 * (16 + 4 + 1) / 3, pi * (16 + 1) + pi * 5 * slant);
    EXPECT_EQ(countsOf(again), (Counts{3, 3, 2}));
}

TEST(ExactBooleanCoincident, OppositeSensesCancel) {
    const SolidPtr a = renamed(block({0, 0, 0}, {10, 10, 10}), "a");
    // The whole of a's face, a part of it, and more than it.
    struct Case {
        Vec3 lo, hi;
        double area;
        std::size_t faces;
    };
    for (const Case& c : {Case{{10, 0, 0}, {15, 10, 10}, 2 * 100 + 4 * 150, 6},
                          Case{{10, 2, 2}, {15, 8, 8}, 600 + 4 * 6 * 5, 11},
                          Case{{10, -5, -5}, {15, 15, 15}, 600 + 800 + 400 - 200, 11},
                          Case{{10, 5, 0}, {15, 15, 10}, 600 + 400 - 100, 10}}) {
        const SolidPtr b = renamed(block(c.lo, c.hi), "b");
        const Vec3 d = c.hi - c.lo;
        const BooleanResult joined = exact::combine(*a, *b, kUnion);
        expectBodies(joined, 1, 1000 + d.x * d.y * d.z, c.area);
        EXPECT_EQ(countsOf(joined)[0], c.faces);
        EXPECT_EQ(exact::combine(*a, *b, kCommon).outcome, BooleanOutcome::Empty);
        EXPECT_EQ(exact::combine(*b, *a, kCommon).outcome, BooleanOutcome::Empty);
        const BooleanResult cut = exact::combine(*a, *b, kCut);
        expectBodies(cut, 1, 1000, 600);
        EXPECT_EQ(countsOf(cut), (Counts{6, 12, 8}));
        EXPECT_EQ(namesOf(cut).edges, namesOf(*a).edges);
    }
}

/// Two solids a distance apart from flush, and what they then have in common.
struct NearlyFlush {
    const char* what;
    std::function<std::pair<SolidPtr, SolidPtr>(const Frame&, double)> made;
    std::function<double(double)> common;
};

/// A box and a pin in @p f, from @p foot in its axes.
SolidPtr boxIn(const Frame& f, const Vec3& foot, const Vec3& size) {
    Frame placed = f;
    placed.origin = f.origin + f.x * foot.x + f.y * foot.y + f.z * foot.z;
    return exact::makeBox(placed, size.x, size.y, size.z);
}
SolidPtr pinIn(const Frame& f, const Vec3& foot, double radius, double height) {
    Frame placed = f;
    placed.origin = f.origin + f.x * foot.x + f.y * foot.y + f.z * foot.z;
    return exact::makeCylinder(placed, radius, height);
}
SolidPtr boredIn(const Frame& f) {
    BooleanResult bored = exact::combine(*renamed(boxIn(f, {0, 0, 0}, {20, 20, 10}), "a"),
                                         *renamed(pinIn(f, {10, 10, -1}, 4, 12), "bore"), kCut);
    EXPECT_EQ(bored.bodies.size(), 1U) << bored.reason;
    return bored.bodies.empty() ? nullptr : std::move(bored.bodies[0]);
}

std::vector<NearlyFlush> nearlyFlush() {
    const Vec3 size(20, 20, 10);
    const auto box = [=](const Frame& f, const Vec3& foot, const Vec3& to, const char* name) {
        return renamed(boxIn(f, foot, to), name);
    };
    const auto rod = [](const Frame& f, const Vec3& foot, double r, double h, const char* name) {
        return renamed(pinIn(f, foot, r, h), name);
    };
    const auto under = [](double d) { return std::max(0.0, -d); };
    return {
        {"boxes side by side, apart",
         [=](const Frame& f, double d) {
             return std::make_pair(box(f, {}, size, "a"), box(f, {20 + d, 0, 0}, size, "b"));
         },
         [=](double d) { return under(d) * 200; }},
        {"boxes overlapping, one moved across",
         [=](const Frame& f, double d) {
             return std::make_pair(box(f, {}, size, "a"), box(f, {10, d, 0}, size, "b"));
         },
         [](double d) { return 100 * (20 - std::abs(d)); }},
        {"one box moved three ways",
         [=](const Frame& f, double d) {
             return std::make_pair(box(f, {}, size, "a"), box(f, {d, d, d}, size, "b"));
         },
         [](double d) {
             const double e = std::abs(d);
             return (20 - e) * (20 - e) * (10 - e);
         }},
        {"a pin fatter than its bore",
         [=](const Frame& f, double d) {
             return std::make_pair(boredIn(f), rod(f, {10, 10, 0}, 4 + d, 10, "b"));
         },
         [](double d) { return d > 0 ? pi * d * (8 + d) * 10 : 0.0; }},
        {"a pin proud of its bore",
         [=](const Frame& f, double d) {
             return std::make_pair(boredIn(f), rod(f, {10, 10, d}, 4, 10, "b"));
         },
         [](double) { return 0.0; }},
        {"cylinders end to end, apart",
         [=](const Frame& f, double d) {
             return std::make_pair(rod(f, {}, 5, 10, "a"), rod(f, {0, 0, 10 + d}, 5, 10, "b"));
         },
         [=](double d) { return under(d) * pi * 25; }},
        {"cylinders overlapping, one fatter",
         [=](const Frame& f, double d) {
             return std::make_pair(rod(f, {}, 5, 10, "a"), rod(f, {0, 0, 6}, 5 + d, 10, "b"));
         },
         [](double d) { return pi * std::pow(5 + std::min(d, 0.0), 2) * 4; }},
        {"a boss lifted off its plate",
         [=](const Frame& f, double d) {
             return std::make_pair(box(f, {}, size, "a"), rod(f, {10, 10, 10 + d}, 4, 6, "b"));
         },
         [=](double d) { return under(d) * pi * 16; }},
        {"a pin whose top is nearly the plate's",
         [=](const Frame& f, double d) {
             return std::make_pair(box(f, {}, size, "a"), rod(f, {10, 10, 2}, 4, 8 + d, "b"));
         },
         [](double d) { return pi * 16 * (8 + std::min(d, 0.0)); }},
    };
}

/// The two solids of pair @p seed on a grid, @p round of them cones, balls and rings, the grid
/// along the axes or turned.
std::pair<SolidPtr, SolidPtr> gridPair(int round, unsigned seed, bool turned) {
    std::mt19937 rng(seed);
    const Frame f = turned ? randomFrame(rng, 0.0) : Frame{};
    SolidPtr a = renamed(round == 2 ? gridRound(rng, f) : gridSolid(rng, f), "a");
    return {std::move(a), renamed(round > 0 ? gridRound(rng, f) : gridSolid(rng, f), "b")};
}

TEST(ExactBooleanCoincident, PairsOnAGridAddUp) {
    // Boxes and pins of whole sizes at whole places: two in three share some of a face or an edge.
    std::map<std::string, int> refused;
    int made = 0;
    for (const bool turned : {false, true}) {
        for (unsigned seed = 0; seed < 150; ++seed) {
            SCOPED_TRACE(std::to_string(seed) + (turned ? ", turned" : ""));
            const auto [a, b] = gridPair(0, seed, turned);
            made += expectAddsUp(*a, *b, refused, true);
        }
    }
    EXPECT_GT(made, 600);
    // Pairs that once were refused, or came out wrong: loops that touch themselves, or one another
    // where a seam would run; corners of no width; an edge that is a loop by itself on one side.
    const std::vector<std::pair<int, std::vector<unsigned>>> longer = {
        {0, {225, 311, 375, 385, 477, 538, 616, 654, 723}},
        {1, {267, 377, 434, 578, 1081}},
        {2, {8, 33, 51, 71, 79, 119, 139, 191, 288, 542, 717, 799}}};
    for (const auto& [round, seeds] : longer) {
        for (const unsigned seed : seeds) {
            SCOPED_TRACE("round " + std::to_string(round) + ", " + std::to_string(seed));
            const auto [a, b] = gridPair(round, seed, false);
            expectAddsUp(*a, *b, refused, true);
        }
    }
    // The last two had a seam that cut across a rim between two of the places it is sampled at.
    const std::vector<std::pair<int, unsigned>> turnedOnes = {{1, 1056}, {2, 89}, {2, 1497}};
    for (const auto& [round, seed] : turnedOnes) {
        SCOPED_TRACE("turned, round " + std::to_string(round) + ", " + std::to_string(seed));
        const auto [a, b] = gridPair(round, seed, true);
        expectAddsUp(*a, *b, refused, true);
    }
    // A rim with a vertex where it turns back is not cut beside it: the seam is laid clear of
    // there, and no edge is short.
    const auto [ring, rod] = gridPair(1, 933, true);
    const BooleanResult clear = exact::combine(*ring, *rod, kCut);
    EXPECT_EQ(countsOf(clear), (Counts{4, 6, 4}));
    ASSERT_EQ(clear.bodies.size(), 1U);
    for (const auto& edge : clear.bodies[0]->edges()) {
        const Vec3 middle = edge.exactCurve->evaluate(0.5 * (edge.curveStart + edge.curveEnd));
        EXPECT_GT((middle - edge.halfEdge->origin->point).length(), 0.5) << edge.topoId.tag();
    }
    for (const auto& [why, times] : refused) ADD_FAILURE() << times << " refused: " << why;
}

TEST(ExactBooleanCoincident, OffByAFewTolerances) {
    std::mt19937 rng(20261223);
    int refused = 0;
    for (int turn = 0; turn < 3; ++turn) {
        const Frame f = turn == 0 ? Frame{} : randomFrame(rng, 5);
        for (const NearlyFlush& pair : nearlyFlush()) {
            const auto [p, q] = pair.made(f, 0.0);
            ASSERT_NE(p, nullptr);
            const double tolerance = toleranceOf(*p, *q).linear;
            std::array<Counts, 3> flush{};
            for (const double by : {0.0, 0.5, -0.5, 2.0, -2.0, 1000.0, -1000.0}) {
                SCOPED_TRACE(std::string(pair.what) + " by " + std::to_string(by) +
                             " tolerances, frame " + std::to_string(turn));
                const double d = by * tolerance;
                const auto [a, b] = pair.made(f, d);
                ASSERT_NE(a, nullptr);
                const double volumeA = measure(*a).volume;
                const double volumeB = measure(*b).volume;
                const double common = pair.common(d);
                // Within the tolerance they are flush, and what is between them no volume of the
                // result's; past it that counts, to the last digit.
                const double within =
                    std::abs(by) < 1.0 ? 1000.0 * std::abs(d) + 1e-9 * volumeA : 1e-9 * volumeA;
                for (const BooleanType type : {kUnion, kCut, kCommon}) {
                    const auto k = static_cast<std::size_t>(type);
                    const BooleanResult result = exact::combine(*a, *b, type);
                    if (result.outcome == BooleanOutcome::Refused) {
                        // Only where it cannot be told, and then with a reason.
                        EXPECT_EQ(std::abs(by), 2.0) << result.reason;
                        EXPECT_NE(result.reason, "");
                        ++refused;
                        continue;
                    }
                    const double expected = type == kUnion ? volumeA + volumeB - common
                                            : type == kCut ? volumeA - common
                                                           : common;
                    if (result.outcome == BooleanOutcome::Empty) {
                        EXPECT_NEAR(expected, 0.0, within);
                    } else {
                        expectSound(result, result.bodies.size());
                        EXPECT_NEAR(measure(result).volume, expected, within);
                    }
                    if (by == 0.0) flush[k] = countsOf(result);
                    if (std::abs(by) < 1.0) {
                        EXPECT_EQ(countsOf(result), flush[k]);
                    }
                }
            }
        }
    }
    // Most are told apart, two tolerances off or not.
    EXPECT_LE(refused, 90);
}

TEST(ExactBooleanCoincident, AStripUnderTwoTolerances) {
    // The lower box runs into the tall one by a strip that is no face: the step has one edge at its
    // foot, however wide the strip.
    const SolidPtr tall = renamed(block({0, 0, 0}, {20, 20, 10}), "tall");
    const SolidPtr low = renamed(block({20, 0, 0}, {40, 20, 5}), "low");
    const double tolerance = toleranceOf(*tall, *low).linear;
    for (const double by : {0.0, 0.5, 1.5, 3.0, 100.0}) {
        SCOPED_TRACE(by);
        const SolidPtr b = renamed(block({20 - by * tolerance, 0, 0}, {40, 20, 5}), "low");
        const BooleanResult joined = exact::combine(*tall, *b, kUnion);
        expectBodies(joined, 1, 6000, 2 * 300 + 2 * 800 + 400, 1e-7);
        EXPECT_EQ(countsOf(joined), (Counts{8, 18, 12}));
        double shortest = 100.0;
        for (const auto& body : joined.bodies) {
            for (const auto& edge : body->edges()) {
                shortest = std::min(
                    shortest,
                    (edge.halfEdge->origin->point - edge.halfEdge->twin->origin->point).length());
            }
        }
        EXPECT_NEAR(shortest, 5.0, 1e-4);
    }
    // What two boxes of one height have in common is then all under them: no body so thin is made.
    for (const double by : {1.5, 3.0}) {
        SCOPED_TRACE(by);
        const SolidPtr b = renamed(block({20 - by * tolerance, 0, 0}, {40, 20, 10}), "low");
        const BooleanResult common = exact::combine(*tall, *b, kCommon);
        EXPECT_EQ(common.outcome, BooleanOutcome::Refused);
        EXPECT_NE(common.reason.find("thinner than can be told"), std::string::npos)
            << common.reason;
        expectBodies(exact::combine(*tall, *b, kCut), 1, 4000, 1600, 1e-6);
        expectBodies(exact::combine(*tall, *b, kUnion), 1, 8000, 2 * 800 + 2 * 400 + 2 * 200, 1e-6);
    }
}

TEST(ExactBooleanCoincident, FacesThatPartAlongACurveAreRefused) {
    // A box whose top is flat for x up to 5 and swells past it, though not at its edges, under one
    // that lies on it: what the two share is bounded by a line that is no edge of either.
    const SolidPtr swollen = renamed(block({0, 0, 0}, {10, 10, 10}), "a");
    std::vector<std::vector<Vec3>> points;
    for (const double x : {0.0, 2.5, 6.25, 8.75, 10.0}) {
        points.push_back({{x, 0, 10}, {x, 5, x == 8.75 ? 11.0 : 10.0}, {x, 10, 10}});
    }
    const auto top = std::make_shared<hz::geo::NurbsSurface>(
        points, std::vector<std::vector<double>>(5, std::vector<double>(3, 1.0)),
        std::vector<double>{0, 0, 0, 5, 7.5, 10, 10, 10}, std::vector<double>{0, 0, 0, 10, 10, 10},
        2, 2);
    for (auto& face : swollen->faces()) {
        if (face.topoId.tag() != "a/top") continue;
        face.exactSurface = top;
        topo::HalfEdge* h = face.outerLoop->halfEdge;
        for (int i = 0; i < 4; ++i, h = h->next) {
            const topo::Edge& edge = *h->edge;
            const auto course =
                hz::geo::pcurveOn(*top, *edge.exactCurve, edge.curveStart, edge.curveEnd, 1e-9);
            ASSERT_EQ(course.problem, "");
            const bool with = edge.halfEdge == h;
            h->pcurve = course.curve;
            h->pcurveStart = with ? course.start : course.end;
            h->pcurveEnd = with ? course.end : course.start;
        }
    }
    ASSERT_TRUE(topo::validateExact(*swollen, topo::exactTolerance(*swollen)).empty());
    const SolidPtr lying = renamed(block({0, 0, 10}, {10, 10, 20}), "b");
    for (const BooleanType type : {kUnion, kCut, kCommon}) {
        for (const bool swapped : {false, true}) {
            const BooleanResult result = swapped ? exact::combine(*lying, *swollen, type)
                                                 : exact::combine(*swollen, *lying, type);
            EXPECT_EQ(result.outcome, BooleanOutcome::Refused);
            EXPECT_TRUE(result.bodies.empty());
            for (const char* says : {"face a/top", "face b/bottom", "coincide over part"}) {
                EXPECT_NE(result.reason.find(says), std::string::npos) << result.reason;
            }
        }
    }
}

TEST(ExactBooleanCoincident, ASlotRefilledIsGone) {
    // A block slotted and drilled, and each filled again, is the block: no edge is left of either.
    const SolidPtr block20 = renamed(block({0, 0, 0}, {20, 20, 10}), "block");
    const SolidPtr key = renamed(block({5, 0, 6}, {15, 20, 10}), "key");
    const SolidPtr corner = renamed(block({12, 12, 0}, {20, 20, 10}), "corner");
    const SolidPtr rod = renamed(pin({10, 10, 0}, 3, 10), "rod");
    for (const auto* tool : {&key, &corner, &rod}) {
        const BooleanResult cut = exact::combine(*block20, **tool, kCut);
        ASSERT_EQ(cut.bodies.size(), 1U) << cut.reason;
        const BooleanResult filled = exact::combine(*cut.bodies[0], **tool, kUnion);
        expectBodies(filled, 1, 4000, 1600);
        EXPECT_EQ(countsOf(filled), (Counts{6, 12, 8}));
        EXPECT_EQ(sorted(namesOf(filled).faces), sorted(namesOf(*block20).faces));
        EXPECT_EQ(sorted(namesOf(filled).edges), sorted(namesOf(*block20).edges));
    }
    // Two slots, one of them filled: the pieces beside the other keep their names, and the one that
    // is whole again is found by either of its two.
    const SolidPtr left = renamed(block({4, 0, 6}, {6, 20, 10}), "left");
    const SolidPtr right = renamed(block({14, 0, 6}, {16, 20, 10}), "right");
    const BooleanResult one = exact::combine(*block20, *left, kCut);
    ASSERT_EQ(one.bodies.size(), 1U);
    const BooleanResult two = exact::combine(*one.bodies[0], *right, kCut);
    ASSERT_EQ(two.bodies.size(), 1U);
    const auto tops = [](const topo::Solid& solid) {
        std::vector<std::string> names;
        for (const auto& face : solid.faces()) {
            if (face.topoId.tag().rfind("block/top", 0) == 0) names.push_back(face.topoId.tag());
        }
        std::sort(names.begin(), names.end());
        return names;
    };
    const auto parts = tops(*two.bodies[0]);
    ASSERT_EQ(parts.size(), 3U);
    const BooleanResult half = exact::combine(*two.bodies[0], *left, kUnion);
    ASSERT_EQ(half.bodies.size(), 1U);
    expectSound(half, 1);
    const auto remaining = tops(*half.bodies[0]);
    EXPECT_EQ(remaining.size(), 2U);
    EXPECT_EQ(std::count(remaining.begin(), remaining.end(), "block/top"), 0)
        << "it is not whole yet";
    for (const std::string& part : parts) {
        EXPECT_NE(hz::model::findFace(*half.bodies[0], part), nullptr) << part;
    }
    const BooleanResult both = exact::combine(*half.bodies[0], *right, kUnion);
    expectBodies(both, 1, 4000, 1600);
    EXPECT_EQ(sorted(namesOf(both).faces), sorted(namesOf(*block20).faces));
    EXPECT_EQ(sorted(namesOf(both).edges), sorted(namesOf(*block20).edges));
    for (const std::string& part : parts) {
        EXPECT_NE(hz::model::findFace(*both.bodies[0], part), nullptr) << part;
    }
}

TEST(ExactBooleanFlush, AFaceLiesOnItsSurfaceHoweverWritten) {
    const SolidPtr box = block({0, 0, 0}, {20, 20, 10});
    const SolidPtr rod = pin({0, 0, 0}, 5, 10);
    const SolidPtr ball = exact::makeSphere(frameAt({1, 2, 3}), 4);
    const SolidPtr ring = exact::makeTorus(frameAt({1, 2, 3}), 4, 1);
    const SolidPtr cone = exact::makeCone(frameAt({0, 0, 0}), 4, 2, 4);
    const auto domain = [](const topo::Solid& solid, const std::string& name) {
        const auto tolerance = hz::math::ModelTolerance::forExtent(topo::exactExtent({&solid}));
        const auto* face = hz::model::findFace(solid, name);
        EXPECT_NE(face, nullptr) << name;
        std::string problem;
        auto out = exact::layOut(*face, tolerance, problem);
        EXPECT_EQ(problem, "");
        return out;
    };
    const double reach = 1e-6;
    const auto top = domain(*box, "box/top");
    const auto turned = [](const Vec3& origin, const Vec3& z, const Vec3& x) {
        return Frame::fromAxis(origin, z, x);
    };
    // Another origin, turned, the other way up, and off by less and by more than the reach.
    EXPECT_TRUE(
        exact::liesOn(top, hz::geo::Plane(turned({9, -7, 10}, {0, 0, 1}, {1, 2, 0})), reach));
    EXPECT_TRUE(
        exact::liesOn(top, hz::geo::Plane(turned({9, -7, 10}, {0, 0, -1}, {1, 2, 0})), reach));
    EXPECT_TRUE(exact::liesOn(
        top, hz::geo::Plane(turned({0, 0, 10 + 0.9 * reach}, {0, 0, 1}, {1, 0, 0})), reach));
    EXPECT_FALSE(exact::liesOn(
        top, hz::geo::Plane(turned({0, 0, 10 + 1.1 * reach}, {0, 0, 1}, {1, 0, 0})), reach));
    // One tilted about a side: its far side is off, its middle is not.
    EXPECT_FALSE(exact::liesOn(
        top, hz::geo::Plane(turned({0, 0, 10}, {1.5 * reach / 20, 0, 1}, {0, 1, 0})), reach));
    // One tilted about its middle by so little that only the corners are off.
    const Vec3 slant = Vec3(1.05 * reach / 20, 1.05 * reach / 20, 1);
    EXPECT_FALSE(exact::liesOn(
        top, hz::geo::Plane(turned({10, 10, 10}, slant.normalized(), {0, 1, 0})), reach));
    // One that meets it all round and swells between.
    std::vector<std::vector<Vec3>> points;
    for (const double x : {0.0, 10.0, 20.0}) {
        points.push_back({{x, 0, 10}, {x, 10, x == 10.0 ? 10.1 : 10.0}, {x, 20, 10}});
    }
    EXPECT_FALSE(exact::liesOn(
        top,
        hz::geo::NurbsSurface(points,
                              std::vector<std::vector<double>>(3, std::vector<double>(3, 1.0)),
                              {0, 0, 0, 20, 20, 20}, {0, 0, 0, 20, 20, 20}, 2, 2),
        reach));
    const auto side = domain(*rod, "cylinder/side");
    EXPECT_TRUE(exact::liesOn(side, hz::geo::Cylinder(turned({0, 0, 77}, {0, 0, -1}, {1, 3, 0}), 5),
                              reach));
    EXPECT_FALSE(exact::liesOn(
        side, hz::geo::Cylinder(turned({0, 0, 0}, {0, 0, 1}, {1, 0, 0}), 5 + 2 * reach), reach));
    // As a B-spline, and as another kind of surface that comes as near as one likes.
    const auto spline =
        hz::geo::Cylinder(turned({0, 0, 0}, {0, 0, 1}, {1, 0, 0}), 5).toNurbs(0, 2 * pi, -1, 11);
    ASSERT_NE(spline, nullptr);
    EXPECT_TRUE(exact::liesOn(side, *spline, reach));
    EXPECT_FALSE(exact::liesOn(
        side, hz::geo::Cone(turned({0, 0, 0}, {0, 0, 1}, {1, 0, 0}), 5, 1e-9), reach));
    EXPECT_TRUE(exact::liesOn(domain(*ball, "sphere/band"),
                              hz::geo::Sphere(turned({1, 2, 3}, {1, 1, 0}, {0, 0, 1}), 4), reach));
    EXPECT_TRUE(exact::liesOn(domain(*ring, "torus/patch"),
                              hz::geo::Torus(turned({1, 2, 3}, {0, 0, -1}, {0, 1, 0}), 4, 1),
                              reach));
    EXPECT_FALSE(exact::liesOn(domain(*ring, "torus/patch"),
                               hz::geo::Torus(turned({1, 2, 3}, {0, 1, 0}, {1, 0, 0}), 4, 1),
                               reach));
    // A cone from another height on its axis, and turned over.
    const double half = std::atan(0.5);
    const auto slope = domain(*cone, "cone/side");
    EXPECT_TRUE(exact::liesOn(
        slope, hz::geo::Cone(turned({0, 0, 2}, {0, 0, 1}, {0, 1, 0}), 3, -half), reach));
    EXPECT_TRUE(exact::liesOn(
        slope, hz::geo::Cone(turned({0, 0, 2}, {0, 0, -1}, {0, 1, 0}), 3, half), reach));
    EXPECT_FALSE(exact::liesOn(
        slope, hz::geo::Cone(turned({0, 0, 2}, {0, 0, 1}, {0, 1, 0}), 3, half), reach));
}

TEST(ExactBooleanFlush, AnEdgeGoesOnAlongItsCurve) {
    const double reach = 1e-6;
    const auto line = [](const Vec3& from, const Vec3& way) {
        return std::make_shared<hz::geo::LineCurve>(from, way);
    };
    // Two lines written apart, one of them backwards.
    const exact::Run one{line({0, 0, 0}, {1, 0, 0}), 2, 5, 0};
    auto run = exact::goesOn(one, {line({20, 0, 0}, {-1, 0, 0}), 15, 11, 0}, reach);
    ASSERT_TRUE(run.has_value());
    EXPECT_EQ(run->curve, one.curve);
    EXPECT_NEAR(run->from, 2, 1e-12);
    EXPECT_NEAR(run->to, 9, 1e-12);
    EXPECT_LE(run->tolerance, 1e-12);
    // One that turns back, one that bends off, and one that strays by less than the reach.
    EXPECT_FALSE(exact::goesOn(one, {one.curve, 5, 3, 0}, reach).has_value());
    EXPECT_FALSE(exact::goesOn(one, {line({5, 0, 0}, {0.8, 0.6, 0}), 0, 4, 0}, reach).has_value());
    run = exact::goesOn(one, {line({5, 0, 0}, Vec3(1, 1e-7, 0).normalized()), 0, 4, 0}, reach);
    ASSERT_TRUE(run.has_value());
    EXPECT_NEAR(run->tolerance, 4e-7, 1e-9);
    // Arcs of one circle, its other half turned over; together they are once round and no more.
    const auto circle = [](const Vec3& z, const Vec3& x) {
        return std::make_shared<hz::geo::CircleCurve>(Frame::fromAxis({1, 1, 1}, z, x), 3);
    };
    const exact::Run arc{circle({0, 0, 1}, {1, 0, 0}), 0, pi, 0};
    run = exact::goesOn(arc, {circle({0, 0, -1}, {-1, 0, 0}), 0, -pi, 0}, reach);
    ASSERT_TRUE(run.has_value());
    EXPECT_EQ(run->to - run->from, arc.curve->range().max - arc.curve->range().min);
    EXPECT_FALSE(
        exact::goesOn(arc, {circle({0, 0, 1}, {-1, 0, 0}), 0, 1.5 * pi, 0}, reach).has_value());
}

TEST(ExactBooleanNaming, AFaceIsFoundByEveryNameItHad) {
    const SolidPtr a = renamed(block({0, 0, 0}, {20, 20, 10}), "a");
    const SolidPtr b = renamed(block({20, 0, 0}, {40, 20, 10}), "b");
    const SolidPtr c = renamed(block({40, 0, 0}, {60, 20, 10}), "c");
    const BooleanResult two = exact::combine(*a, *b, kUnion);
    ASSERT_EQ(two.bodies.size(), 1U);
    const BooleanResult three = exact::combine(*two.bodies[0], *c, kUnion);
    ASSERT_EQ(three.bodies.size(), 1U);
    const topo::Solid& bar = *three.bodies[0];
    const auto* top = hz::model::findFace(bar, "a/top");
    ASSERT_NE(top, nullptr);
    EXPECT_EQ(hz::model::findFace(bar, "b/top"), top);
    EXPECT_EQ(hz::model::findFace(bar, "c/top"), top);
    // A piece of a face that is whole again is the face.
    EXPECT_EQ(hz::model::findFace(bar, "a/top/piece:1"), top);
    EXPECT_EQ(hz::model::findFace(bar, "c/top/piece:0"), top);
    EXPECT_EQ(hz::model::findFace(bar, "b/right"), nullptr);
    EXPECT_EQ(hz::model::findFace(bar, ""), nullptr);
    // So is the edge between two of them, by the names of either's.
    const auto between = [](const std::string& one, const std::string& two) {
        return hz::model::edgeNameBetween(one, two);
    };
    const auto edge = hz::model::findEdges(bar, between("a/front", "a/top"));
    ASSERT_EQ(edge.size(), 1U);
    EXPECT_EQ(hz::model::findEdges(bar, between("b/front", "b/top")), edge);
    EXPECT_EQ(hz::model::findEdges(bar, between("c/front", "c/top") + "/piece:2"), edge);
    EXPECT_EQ(hz::model::findEdges(bar, between("a/front", "c/top")), edge);
    EXPECT_TRUE(hz::model::findEdges(bar, between("b/right", "b/top")).empty());
    EXPECT_EQ(hz::model::findEdges(bar, between("c/right", "c/top")).size(), 1U);
    EXPECT_TRUE(hz::model::findEdges(bar, "").empty());
}

/// Every name each face of @p solid answers to besides its own, sorted, with that one before it.
std::vector<std::string> otherNames(const topo::Solid& solid) {
    std::vector<std::string> out;
    for (const auto& face : solid.faces()) {
        for (const auto& name : face.alsoNamed) out.push_back(face.topoId.tag() + "=" + name.tag());
    }
    std::sort(out.begin(), out.end());
    return out;
}

TEST(ExactBooleanNaming, ACopyKeepsEveryNameOfAFace) {
    const BooleanResult joined =
        exact::combine(*renamed(block({0, 0, 0}, {20, 20, 10}), "a"),
                       *renamed(block({20, 0, 0}, {40, 20, 10}), "b"), kUnion);
    ASSERT_EQ(joined.bodies.size(), 1U);
    const topo::Solid& bar = *joined.bodies[0];
    const std::vector<std::string> names{"a/back=b/back", "a/bottom=b/bottom", "a/front=b/front",
                                         "a/top=b/top"};
    EXPECT_EQ(otherNames(bar), names);

    // Moved, and patterned: an instance's faces answer to its own.
    std::string problem;
    const auto moved =
        hz::model::Pattern::transformed(bar, hz::math::Mat4::translation({5, 6, 7}), &problem);
    ASSERT_NE(moved, nullptr) << problem;
    EXPECT_EQ(otherNames(*moved), names);
    const auto row = hz::model::Pattern::linear(bar, {0, 1, 0}, 50, 2);
    ASSERT_NE(row, nullptr);
    const auto* top = hz::model::findFace(*row, "b/top/pattern:1");
    ASSERT_NE(top, nullptr);
    EXPECT_EQ(top->topoId.tag(), "a/top/pattern:1");

    // Cut into facets, and then with an edge blunted or rounded.
    const auto flat = hz::model::facetExact(bar, hz::model::FacetResolution{32, 0.0});
    ASSERT_NE(flat.solid, nullptr) << flat.error;
    EXPECT_EQ(otherNames(*flat.solid), names);
    const auto edges =
        hz::model::findEdges(*flat.solid, hz::model::edgeNameBetween("b/right", "b/top"));
    ASSERT_EQ(edges.size(), 1U);
    const auto blunt =
        hz::model::ChamferOp::executeEqual(*flat.solid, {edges[0]->topoId}, 1.0, "blunt");
    ASSERT_NE(blunt.solid, nullptr) << blunt.errorMessage;
    EXPECT_EQ(otherNames(*blunt.solid), names);
    const auto round = hz::model::FilletOp::execute(*flat.solid, {edges[0]->topoId}, 1.0, "round");
    ASSERT_NE(round.solid, nullptr) << round.errorMessage;
    EXPECT_EQ(otherNames(*round.solid), names);

    // A curved face's facets are each other name's facets too.
    const BooleanResult rod = exact::combine(*renamed(pin({0, 0, 0}, 5, 10), "a"),
                                             *renamed(pin({0, 0, 10}, 5, 10), "b"), kUnion);
    ASSERT_EQ(rod.bodies.size(), 1U);
    const auto facets = hz::model::facetExact(*rod.bodies[0], hz::model::FacetResolution{32, 0.0});
    ASSERT_NE(facets.solid, nullptr) << facets.error;
    EXPECT_EQ(otherNames(*facets.solid).size(), 32U);
    for (const char* facet : {"/side/facet:0", "/side/facet:31"}) {
        const auto* found = hz::model::findFace(*facets.solid, std::string("b") + facet);
        ASSERT_NE(found, nullptr) << facet;
        EXPECT_EQ(found->topoId.tag(), std::string("a") + facet);
    }

    // Scoped to one feature, the two are one name.
    hz::model::scopeToFeature(*moved, "extrude_1");
    EXPECT_NE(hz::model::findFace(*moved, "extrude_1/back"), nullptr);
    EXPECT_TRUE(otherNames(*moved).empty());
}

}  // namespace
