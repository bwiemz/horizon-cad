// Exact chamfers (stage 6): random parts of every size against the section that is taken off or
// added, ends on slanted planes and round walls, chamfers that meet at corners against what is left
// of the part between their planes, and what is refused with what it says.

#include <gtest/gtest.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <memory>
#include <optional>
#include <set>
#include <string>
#include <utility>
#include <vector>

#include "ExactBlendCases.h"
#include "ExactBlendRandom.h"
#include "ExactBlendResults.h"
#include "ExactBooleanResults.h"
#include "exactblend/Chain.h"
#include "exactblend/Strike.h"
#include "horizon/modeling/ExactBlend.h"
#include "horizon/modeling/ExactBoolean.h"
#include "horizon/topology/ExactTolerance.h"

namespace {

namespace exact = hz::model::exact;
using namespace hz::blend_cases;
using hz::boolean_cases::measure;
using hz::topo::TopologyID;

SolidPtr box() {
    return upright("box", rectangle({0, 0}, {20, 20}), 0, 10);
}

/// Which way @p face faces, a flat one.
Vec3 facing(const hz::topo::Face& face) {
    return face.exactSurface->normal(0, 0) * (face.reversed ? -1.0 : 1.0);
}

// ---- Of every size, turned every way

class ExactChamferOf : public ::testing::TestWithParam<Kind> {};

/// Random parts of 0.1 to 10,000 with both lines as far from the edge, or each as far as it likes:
/// the lines are on the faces, that far from the edge, and what is taken off or added is the
/// section between the faces and the flat.
TEST_P(ExactChamferOf, IsTheSectionAllAlong) {
    Random random(12);
    for (int i = 0; i < 30; ++i) {
        SCOPED_TRACE(i);
        const Sample one = GetParam().make(random);
        const auto size = [&] { return one.size * std::pow(10.0, random.between(-3, -0.2)); };
        const double left = size();
        exact::Sizes away = {left, i % 2 == 0 ? left : size()};
        const hz::topo::Edge& edge = edgeAt(*one.part, one.on);
        BlendResult result = exact::chamfer(*one.part, {edge.topoId}, away[0], away[1], "bevel");
        if (result.outcome != BooleanOutcome::Made) {
            const std::string reason = expectRefused(result);
            const double most = fittingOf(reason);
            ASSERT_GT(most, 0.0) << reason;
            EXPECT_LT(most, away[0]);
            const std::size_t second = reason.rfind(" and ");
            away = {most, away[0] == away[1] ? most : std::stod(reason.substr(second + 5))};
            result = exact::chamfer(*one.part, {edge.topoId}, away[0], away[1], "bevel");
        }
        const SolidPtr after = expectOne(std::move(result));
        ASSERT_NE(after, nullptr);
        EXPECT_EQ(after->faceCount(), one.part->faceCount() + 1);

        const auto band = exact::strike(*edge.halfEdge, away, hz::topo::exactTolerance(*one.part));
        ASSERT_EQ(band.problem, "");
        std::array<Vec3, 2> line;
        for (const std::size_t k : {0u, 1u}) {
            const exact::Line& along = band.touches[k];
            line[k] = along.curve ? along.curve->evaluate(along.from) : along.point;
            const auto& surface =
                *(k == 0 ? edge.halfEdge : edge.halfEdge->twin)->face->exactSurface;
            const Vec2 uv = surface.invert(line[k]);
            EXPECT_LT((surface.evaluate(uv.x, uv.y) - line[k]).length(), 1e-11 * one.size);
            EXPECT_NEAR((one.flat(line[k]) - one.flat(one.on)).length(), away[k], 1e-10 * one.size);
        }
        const double sliver = sliverAt(one, std::nullopt, line);
        const double before = measure(*one.part).volume;
        EXPECT_NEAR(measure(*after).volume, before + (band.convex ? -sliver : sliver),
                    1e-10 * before);
    }
}

INSTANTIATE_TEST_SUITE_P(Random, ExactChamferOf, ::testing::ValuesIn(kinds()),
                         [](const auto& given) { return std::string(given.param.name); });

/// The first distance is on the left face of the edge's own half-edge, and the second on its right.
TEST(ExactChamfer, TheFirstDistanceIsOnTheLeft) {
    const SolidPtr part = box();
    const Vec3 on(20, 10, 10);
    const bool topOnLeft = facing(*edgeAt(*part, on).halfEdge->face).z > 0.5;
    const SolidPtr after = expectOne(bevelled(*part, {on}, 1, 3));
    ASSERT_NE(after, nullptr);
    EXPECT_NEAR(measure(*after).volume, 4000 - 20 * 1.5, 1e-9);
    // The line on the top is 1 from the edge or 3, as the top is on its left or its right.
    const Vec3 onTop(topOnLeft ? 19 : 17, 10, 10);
    EXPECT_NO_THROW(edgeAt(*after, onTop));
}

/// Down to the axis of a rod: a point; and level round it, where a groove's sides are alike: a
/// ring.
TEST(ExactChamfer, OfARimToItsAxisAndLevel) {
    const SolidPtr rod = upright("rod", circle({0, 0}, 5), 0, 10);
    const SolidPtr point = expectOne(bevelled(*rod, {{0, 5, 10}}, 5, 5));
    ASSERT_NE(point, nullptr);
    EXPECT_EQ(point->faceCount(), 3u);
    EXPECT_NEAR(measure(*point).volume, 25 * kPi * (5 + 5.0 / 3), 1e-9);

    const std::vector<Vec2> grooved = {{0, 0},  {20, 0}, {20, 10}, {14, 10},
                                       {11, 6}, {8, 10}, {0, 10}};
    const SolidPtr ring = hz::blend_cases::turned("ring", grooved);
    const SolidPtr level = expectOne(bevelled(*ring, {{0, 11, 6}}, 2.5, 2.5));
    ASSERT_NE(level, nullptr);
    // A triangle 3 wide and 2 high, its middle as far out as its tip.
    EXPECT_NEAR(measure(*level).volume - measure(*ring).volume, 2 * kPi * 11 * 3, 1e-9);

    // The same cut across, so that the ring ends on flat faces.
    const SolidPtr part =
        one(ring, upright("half", rectangle({-30, 1}, {30, 30}), -5, 30), BooleanType::Intersect);
    const Vec3 edge(0, 11, 6);
    const SolidPtr half = expectOne(bevelled(*part, {edge}, 2.5, 2.5));
    ASSERT_NE(half, nullptr);
    // At a distance r from the axis it goes round where r sin a > 1: pi - 2 asin(1 / r).
    const auto ringAt = [](double x) {
        return 2 * (1 - std::abs(x) / 1.5) * (11 + x) * (kPi - 2 * std::asin(1 / (11 + x)));
    };
    const double added = integral(ringAt, -1.5, 0) + integral(ringAt, 0, 1.5);
    EXPECT_NEAR(measure(*half).volume - measure(*part).volume, added, 1e-9);
}

// ---- Where an edge ends

TEST(ExactChamfer, EndsOnSlantedPlanesAndRoundWalls) {
    Random random(6);
    std::array<int, 5> made{};
    for (int i = 0; i < 60; ++i) {
        SCOPED_TRACE(i);
        const IntoAWall one = intoAWall(random, i % 5);
        const double left = std::pow(10.0, random.between(-1.5, 0.3));
        const double right = i % 2 == 0 ? left : std::pow(10.0, random.between(-1.5, 0.3));
        if (one.part == nullptr) continue;
        BlendResult result = exact::chamfer(*one.part, {one.edge}, left, right, "bevel");
        if (result.outcome != BooleanOutcome::Made) {
            expectRefused(result);
            continue;
        }
        const SolidPtr after = expectOne(std::move(result));
        ASSERT_NE(after, nullptr);
        const auto& edges = one.part->edges();
        const auto edge = std::find_if(edges.begin(), edges.end(),
                                       [&](const auto& each) { return each.topoId == one.edge; });
        const bool topOnLeft = std::abs(facing(*edge->halfEdge->face).z) > 0.5;
        const double top = topOnLeft ? left : right;
        const double side = topOnLeft ? right : left;
        const auto taken = upToTheWall(polygon({{20 - top, 10}, {20, 10 - side}, {20, 10}}), one);
        if (!taken) continue;
        const double before = measure(*one.part).volume;
        EXPECT_NEAR(before - measure(*after).volume, *taken, 1e-9 * before);
        ++made[static_cast<std::size_t>(i % 5)];
    }
    for (const int count : made) EXPECT_GE(count, 7);
}

/// A hole's rims, above and below, at once.
TEST(ExactChamfer, OfAHoleFromBothSides) {
    const SolidPtr part =
        one(box(), upright("hole", circle({10, 10}, 4), -5, 20), BooleanType::Subtract);
    const SolidPtr after = expectOne(bevelled(*part, {{10, 14, 10}, {10, 14, 0}}, 1, 1));
    ASSERT_NE(after, nullptr);
    EXPECT_EQ(after->faceCount(), 9u);
    const Sliver sliver = sliverOf(Blend::Chamfer, 1);
    EXPECT_NEAR(measure(*part).volume - measure(*after).volume,
                2 * 2 * kPi * (4 * sliver.area + sliver.moment), 1e-9);
}

/// A plate 40 by 30 by 10 with a hole down through it for each of @p holes.
SolidPtr plateWith(const std::vector<hz::blend_cases::Profile>& holes) {
    SolidPtr plate = upright("plate", rectangle({0, 0}, {40, 30}), 0, 10);
    for (std::size_t k = 0; k < holes.size(); ++k) {
        plate = one(plate, upright("hole" + std::to_string(k), holes[k], -5, 20),
                    BooleanType::Subtract);
    }
    return plate;
}

/// Expects @p part with the edges @p on bevelled @p by all round to hold @p more than it did, and
/// each face to have the holes it had: @p holes in the top and as many in the bottom.
void expectBevelled(const SolidPtr& part, std::initializer_list<Vec3> on, double by, double more,
                    std::size_t holes) {
    const SolidPtr after = expectOne(bevelled(*part, on, by, by));
    ASSERT_NE(after, nullptr);
    EXPECT_EQ(after->faceCount(), part->faceCount() + on.size());
    EXPECT_NEAR(measure(*after).volume - measure(*part).volume, more, 1e-9);
    std::size_t found = 0;
    for (const auto& face : after->faces()) found += face.innerLoops.size();
    EXPECT_EQ(found, 2 * holes);
}

/// Every hole of a face whose edges are bevelled stays: under one edge, an upright one, all round
/// the top. And a hole's own corners, which are filled.
TEST(ExactChamfer, OfAPlateWithHoles) {
    const Vec3 front(20, 0, 10);
    const SolidPtr three =
        plateWith({circle({10, 15}, 3), circle({20, 15}, 4), rectangle({28, 12}, {34, 18})});
    ASSERT_NE(three, nullptr);
    expectBevelled(three, {front}, 1.5, -1.125 * 40, 3);
    expectBevelled(three, {{0, 0, 5}}, 2, -2.0 * 10, 3);
    // The triangle along each side, less a pyramid of a third at each corner, which two count.
    expectBevelled(three, {front, {40, 15, 10}, {20, 30, 10}, {0, 15, 10}}, 1,
                   -0.5 * 140 + 4.0 / 3.0, 3);
    const SolidPtr square = plateWith({rectangle({15, 10}, {25, 20})});
    ASSERT_NE(square, nullptr);
    expectBevelled(square, {{15, 10, 5}}, 2, 2.0 * 10, 1);
    expectBevelled(square, {{15, 10, 5}, {25, 10, 5}, {25, 20, 5}, {15, 20, 5}}, 2, 4 * 2.0 * 10,
                   1);
}

/// Up to a hole beside its edge, and no farther: what would run into it is refused, with what fits.
TEST(ExactChamfer, ThatWouldRunIntoAHoleIsRefused) {
    const SolidPtr plate = plateWith({rectangle({10, 3}, {30, 15})});
    ASSERT_NE(plate, nullptr);
    const Vec3 front(20, 0, 10);
    expectBevelled(plate, {front}, 2.9, -0.5 * 2.9 * 2.9 * 40, 1);
    for (const double by : {3.0, 4.0}) {
        const std::string why = expectRefused(bevelled(*plate, {front}, by, by));
        EXPECT_NE(why.find(by > 3.0 ? "it would run over the edge of plate/cap_top; "
                                    : " would run into something else of the part; "),
                  std::string::npos)
            << why;
        EXPECT_NE(why.find("; 2.976 would fit"), std::string::npos) << why;
    }
}

// ---- At corners

/// All twelve edges of a cube.
TEST(ExactChamfer, OfAllACubesEdges) {
    const SolidPtr cube = upright("cube", rectangle({0, 0}, {10, 10}), 0, 10);
    std::vector<TopologyID> edges;
    for (const auto& edge : cube->edges()) edges.push_back(edge.topoId);
    ASSERT_EQ(edges.size(), 12u);
    const SolidPtr after = expectOne(exact::chamfer(*cube, edges, 2, 2, "bevel"));
    ASSERT_NE(after, nullptr);
    EXPECT_EQ(after->faceCount(), 18u);
    EXPECT_EQ(after->edgeCount(), 48u);
    EXPECT_EQ(after->vertexCount(), 32u);
    EXPECT_NEAR(measure(*after).volume,
                1000 - 12 * 10 * 2.0 + 8 * sharedAtCorner(Blend::Chamfer, 2), 1e-9);
}

/// What is behind it: what is no farther along @c out than @c on.
struct HalfSpace {
    Vec3 on, out;
};

/// The volume behind them all, which they bound: of each a large square, clipped by the others.
double volumeBehind(const std::vector<HalfSpace>& all) {
    double volume = 0.0;
    for (std::size_t f = 0; f < all.size(); ++f) {
        const hz::geo::Frame flat = hz::geo::Frame::fromAxis(all[f].on, all[f].out);
        std::vector<Vec3> side;
        for (const auto& [x, y] : {Vec2(-1, -1), Vec2(1, -1), Vec2(1, 1), Vec2(-1, 1)}) {
            side.push_back(flat.origin + (flat.x * x + flat.y * y) * 100);
        }
        for (std::size_t g = 0; g < all.size(); ++g) {
            if (g == f) continue;
            const auto over = [&](const Vec3& p) { return (p - all[g].on).dot(all[g].out); };
            std::vector<Vec3> kept;
            for (std::size_t k = 0; k < side.size(); ++k) {
                const Vec3& a = side[k];
                const Vec3& b = side[(k + 1) % side.size()];
                if (over(a) <= 0) kept.push_back(a);
                if ((over(a) <= 0) != (over(b) <= 0)) {
                    kept.push_back(a + (b - a) * (over(a) / (over(a) - over(b))));
                }
            }
            side = std::move(kept);
        }
        for (std::size_t k = 2; k < side.size(); ++k) {
            volume += side[0].dot(side[k - 1].cross(side[k])) / 6;
        }
    }
    return volume;
}

/// Random prisms with some of their edges bevelled at once, by one distance or two: what is left is
/// what is behind the planes of the faces and of all the bevels; and it is the same, names and all,
/// in whatever order they are chosen.
TEST(ExactChamfer, RunsOnAtACornerUntilTheOthersCutIt) {
    Random random(4);
    int made = 0;
    for (int i = 0; i < 40; ++i) {
        SCOPED_TRACE(i);
        const int sides = 3 + i % 4;
        std::vector<Vec2> corners;
        for (int k = 0; k < sides; ++k) {
            const double angle = 2 * kPi * (k + random.between(-0.15, 0.15)) / sides;
            corners.emplace_back(8 * std::cos(angle), 8 * std::sin(angle));  // round a circle
        }
        const Vec3 up =
            i % 2 == 0 ? Vec3::UnitZ
                       : Vec3{random.between(-0.4, 0.4), random.between(-0.4, 0.4), 1}.normalized();
        std::string why;
        const SolidPtr part =
            madeOr(hz::model::exact::extrude(polygon(corners), {Vec3(), Vec3::UnitZ, Vec3::UnitX},
                                             up, 9, "prism", &why),
                   "prism", why);
        const double left = random.between(0.2, 1.0);
        const double right = i % 3 == 0 ? random.between(0.2, 1.0) : left;
        std::vector<TopologyID> chosen;
        std::vector<HalfSpace> planes;
        for (const auto& face : part->faces()) {
            planes.push_back({face.exactSurface->evaluate(0, 0), facing(face)});
        }
        for (const auto& edge : part->edges()) {
            if (!random.oneIn(1 + i % 3)) continue;
            chosen.push_back(edge.topoId);
            const auto& half = *edge.halfEdge;
            const Vec3 from = half.origin->point;
            const Vec3 way = (half.twin->origin->point - from).normalized();
            const Vec3 a = from + facing(*half.face).cross(way) * left;
            const Vec3 b = from - facing(*half.twin->face).cross(way) * right;
            const Vec3 out = (b - a).cross(way).normalized();
            planes.push_back({a, out.dot(from - a) < 0 ? out * -1.0 : out});
        }
        if (chosen.empty()) continue;
        BlendResult result = exact::chamfer(*part, chosen, left, right, "bevel");
        if (result.outcome != BooleanOutcome::Made) {
            expectRefused(result);
            continue;
        }
        const SolidPtr after = expectOne(std::move(result));
        ASSERT_NE(after, nullptr);
        EXPECT_NEAR(measure(*after).volume, volumeBehind(planes), 1e-10);
        EXPECT_EQ(after->faceCount(), part->faceCount() + chosen.size());
        ++made;

        std::reverse(chosen.begin(), chosen.end());
        std::rotate(chosen.begin(), chosen.begin() + static_cast<long>(chosen.size() / 3),
                    chosen.end());
        const SolidPtr again = expectOne(exact::chamfer(*part, chosen, left, right, "bevel"));
        ASSERT_NE(again, nullptr);
        EXPECT_EQ(measure(*again).volume, measure(*after).volume);
        const auto names = [](const hz::topo::Solid& solid) {
            const auto all = hz::boolean_cases::namesOf(solid);
            return std::make_pair(all.faces, all.edges);
        };
        EXPECT_EQ(names(*again), names(*after));
    }
    EXPECT_GE(made, 34);
}

// ---- What is refused

TEST(ExactChamfer, SaysWhatItCanBeAtMost) {
    const SolidPtr part = box();
    const Vec3 edge(20, 10, 10);
    EXPECT_EQ(fittingOf(expectRefused(bevelled(*part, {edge}, 12, 12))), 10.0);
    const SolidPtr after = expectOne(bevelled(*part, {edge}, 10, 10));
    ASSERT_NE(after, nullptr);
    EXPECT_NEAR(measure(*after).volume, 4000 - 20 * 50, 1e-9);
    // Twice as far on the side, 10 high, as on the top; whichever of them is on the left.
    const bool topOnLeft = facing(*edgeAt(*part, edge).halfEdge->face).z > 0.5;
    const std::string why =
        expectRefused(bevelled(*part, {edge}, topOnLeft ? 8 : 16, topOnLeft ? 16 : 8));
    const std::string says = topOnLeft ? "5 and 10 would fit" : "10 and 5 would fit";
    EXPECT_NE(why.find(says), std::string::npos) << why;
}

/// Two that the part goes round are cut where they meet, also where one of them runs on at its
/// other end into two more; corners of both kinds of edge are refused by name.
TEST(ExactChamfer, AtACornerThatThePartGoesRound) {
    // An L, 20 high: its inner edge is up, at (8, 5).
    const SolidPtr ell = upright("ell", polygon(hz::blend_cases::detail::ell()), 0, 20);
    const Sliver s = sliverOf(Blend::Chamfer, 1);
    const double before = measure(*ell).volume;
    const SolidPtr two = expectOne(bevelled(*ell, {{14, 5, 20}, {8, 12, 20}}, 1, 1));
    ASSERT_NE(two, nullptr);
    EXPECT_NEAR(before - measure(*two).volume, 27 * s.area + 2 * s.moment, 1e-10);
    const SolidPtr four =
        expectOne(bevelled(*ell, {{14, 5, 20}, {8, 12, 20}, {20, 2.5, 20}, {20, 5, 10}}, 1, 1));
    ASSERT_NE(four, nullptr);
    EXPECT_NEAR(before - measure(*four).volume,
                52 * s.area + 2 * s.moment - sharedAtCorner(Blend::Chamfer, 1), 1e-10);
    const std::string why = expectRefused(bevelled(*ell, {{14, 5, 20}, {8, 5, 10}}, 1, 1));
    EXPECT_NE(why.find("one of them sticks out"), std::string::npos) << why;
}

}  // namespace
