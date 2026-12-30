// Exact fillets and chamfers of edges that meet at a corner (stage 6, V3 to V7).

#include <gtest/gtest.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <optional>
#include <random>
#include <set>
#include <string>
#include <tuple>
#include <utility>
#include <vector>

#include "../FaceMeshes.h"
#include "ExactBlendCases.h"
#include "ExactBlendOracle.h"
#include "ExactBlendRandom.h"
#include "ExactBlendResults.h"
#include "ExactBooleanCases.h"
#include "ExactBooleanResults.h"
#include "ExactShellCases.h"
#include "horizon/drafting/DraftArc.h"
#include "horizon/drafting/DraftLine.h"
#include "horizon/geometry/surfaces/AnalyticSurfaces.h"
#include "horizon/math/Vec3.h"
#include "horizon/modeling/ExactBlend.h"
#include "horizon/modeling/ExactExtrude.h"
#include "horizon/modeling/ExactPrimitives.h"
#include "horizon/topology/ExactTolerance.h"
#include "horizon/topology/HalfEdge.h"
#include "horizon/topology/Solid.h"

namespace {

using namespace hz::blend_cases;
using hz::boolean_cases::block;
using hz::boolean_cases::measure;
using hz::boolean_cases::renamed;
using hz::model::exact::BlendEdge;
using hz::topo::TopologyID;

/// Whether the face on the left of @p edge is level at @p on.
bool levelOnLeft(const hz::topo::Edge& edge, const Vec3& on) {
    const hz::topo::Face& left = *edge.halfEdge->face;
    const Vec2 uv = left.exactSurface->invert(on);
    return std::abs(left.exactSurface->normal(uv.x, uv.y).z) > 0.5;
}

/// @p part with @p edges blended. A chamfer has one distance for all left faces and one for all
/// right ones.
BlendResult blended(const hz::topo::Solid& part, const std::vector<Rim::Edge>& edges, Blend blend) {
    if (blend == Blend::Fillet) {
        std::vector<BlendEdge> chosen;
        chosen.reserve(edges.size());
        for (const Rim::Edge& edge : edges) {
            chosen.push_back({edgeAt(part, edge.on).topoId, edge.level});
        }
        return hz::model::exact::fillet(part, chosen, "round");
    }
    std::vector<TopologyID> chosen;
    chosen.reserve(edges.size());
    for (const Rim::Edge& edge : edges) chosen.push_back(edgeAt(part, edge.on).topoId);
    const auto [level, wall] = std::pair(edges.front().level, edges.front().wall);
    const bool left = levelOnLeft(edgeAt(part, edges.front().on), edges.front().on);
    return hz::model::exact::chamfer(part, chosen, left ? level : wall, left ? wall : level,
                                     "bevel");
}

/// The names of @p solid's faces and of its edges.
auto namesOf(const hz::topo::Solid& solid) {
    const auto all = hz::boolean_cases::namesOf(solid);
    return std::make_pair(all.faces, all.edges);
}

// ---- Whole rims of random outlines

using Kind = std::tuple<int, Blend>;
class ExactBlendRimOf : public ::testing::TestWithParam<Kind> {};
/// What is a fillet only: three chamfers at a corner run on (test_ExactChamfer.cpp).
class ExactBlendRimAndUprights : public ::testing::TestWithParam<int> {};

/// Expects @p rim's part with @p chosen of its edges blended to be as its formula says; null where
/// it is refused for being too thin to tell somewhere.
SolidPtr expectAsSaid(const Rim& rim, const std::vector<Rim::Edge>& chosen, Blend blend) {
    BlendResult result = blended(*rim.of.part, chosen, blend);
    if (result.reason.find("so nearly of one size") != std::string::npos) return nullptr;
    SolidPtr after = expectOne(std::move(result));
    if (after == nullptr) return nullptr;
    const double before = measure(*rim.of.part).volume;
    EXPECT_NEAR(before - measure(*after).volume, rim.volume, 1e-10 * before);
    EXPECT_EQ(after->faceCount(), rim.of.part->faceCount() + rim.faces);
    return after;
}

/// Every edge round a level face, where the outline has sharp corners and the part goes round some
/// of them, each chain of edges with a size of its own: the blends are cut where they meet. And in
/// any order of the edges the part is the same to the last name.
TEST_P(ExactBlendRimOf, IsCutWhereTheBlendsMeet) {
    const auto [kind, blend] = GetParam();
    Random random(7);
    int made = 0, sharp = 0, round = 0;
    for (int i = 0; i < 16; ++i) {
        SCOPED_TRACE(i);
        Rim rim = rimOf(random, kind, blend, false);
        const SolidPtr after = expectAsSaid(rim, rim.edges, blend);
        if (after == nullptr) continue;
        ++made;
        sharp += rim.sharp;
        round += rim.round;
        if (i % 4 != 0) continue;
        std::reverse(rim.edges.begin(), rim.edges.end());
        std::rotate(rim.edges.begin(), rim.edges.begin() + 1, rim.edges.end());
        const SolidPtr again = expectAsSaid(rim, rim.edges, blend);
        ASSERT_NE(again, nullptr);
        EXPECT_EQ(namesOf(*again), namesOf(*after));
        EXPECT_EQ(measure(*again).volume, measure(*after).volume);
    }
    EXPECT_GE(made, 14);
    const bool within = kind == 0 || kind == 3;
    EXPECT_GE(within ? sharp : round, 24);
    EXPECT_GE(within ? round : sharp, 3);
}

/// With some of the upright edges at those corners rounded too. Where the three are of a kind the
/// ball fits into the corner; where the part goes round it the upright one is rounded first, and
/// the rim goes on round that.
TEST_P(ExactBlendRimAndUprights, AreAllRounded) {
    const int kind = GetParam();
    const Blend blend = Blend::Fillet;
    Random random(5);
    int balls = 0, turns = 0;
    for (int i = 0; i < 16; ++i) {
        SCOPED_TRACE(i);
        const Rim rim = rimOf(random, kind, blend, true);
        std::vector<Rim::Edge> chosen = rim.edges;
        chosen.insert(chosen.end(), rim.uprights.begin(), rim.uprights.end());
        const SolidPtr after = expectAsSaid(rim, chosen, blend);
        ASSERT_NE(after, nullptr);
        balls += rim.balls;
        turns += rim.turns;
        if (i % 4 != 0) continue;
        std::reverse(chosen.begin(), chosen.end());
        const SolidPtr again = expectAsSaid(rim, chosen, blend);
        ASSERT_NE(again, nullptr);
        EXPECT_EQ(namesOf(*again), namesOf(*after));
        EXPECT_EQ(measure(*again).volume, measure(*after).volume);
    }
    const bool within = kind == 0 || kind == 3;
    EXPECT_GE(within ? balls : turns, 12);
    EXPECT_GE(within ? turns : balls, 2);
}

std::string kindOf(int kind) {
    const std::vector<std::string> kinds = {"APost", "APocketsRim", "AFoot", "APocketsFloor"};
    return kinds.at(static_cast<std::size_t>(kind));
}
std::string nameOf(const ::testing::TestParamInfo<Kind>& given) {
    const auto [kind, blend] = given.param;
    return kindOf(kind) + (blend == Blend::Fillet ? "Rounded" : "Bevelled");
}

INSTANTIATE_TEST_SUITE_P(Random, ExactBlendRimOf,
                         ::testing::Combine(::testing::Values(0, 1, 2, 3),
                                            ::testing::Values(Blend::Fillet, Blend::Chamfer)),
                         nameOf);
INSTANTIATE_TEST_SUITE_P(Random, ExactBlendRimAndUprights, ::testing::Values(0, 1, 2, 3),
                         [](const auto& given) { return kindOf(given.param); });

// ---- Where round edges meet at a corner

/// What two discs of radii @p a and @p b with their centres @p apart share: a lens. The second is
/// all on one side of a line that far from the first's centre where @p b is 0.
double lens(double a, double b, double apart) {
    const auto segment = [](double r, double x) {  // of a disc of r, beyond x from its centre
        return r * r * std::acos(x / r) - x * std::sqrt(r * r - x * x);
    };
    if (b == 0) return segment(a, apart);
    const double x = (apart * apart + a * a - b * b) / (2 * apart);
    return segment(a, x) + segment(b, apart - x);
}

/// Posts and pockets with an outline of two arcs, or of an arc and a line: two rings' surfaces, or
/// a ring's and a rod's, are cut where they meet, each of a size of its own.
TEST(ExactBlendCorner, OfRoundEdges) {
    int rounded = 0, bevelled = 0;
    for (const bool line : {false, true}) {
        // About (0, 0) and (0, 9), 8 and 5 round; or the first cut off by y = 3.
        const double a = 8;
        const double b = line ? 0 : 5;
        const double apart = line ? 3 : 9;
        const double y = line ? 3 : (apart * apart + a * a - b * b) / (2 * apart);
        const double x = std::sqrt(a * a - y * y);
        RandomOutline outline;
        RandomOutline::Piece piece;
        const double from = std::atan2(y, x);
        piece.entity = std::make_shared<hz::draft::DraftArc>(Vec2(0, 0), a, from, kPi - from);
        piece.middle = {0, a};
        outline.pieces.push_back(piece);
        if (line) {
            piece.entity = std::make_shared<hz::draft::DraftLine>(Vec2(-x, y), Vec2(x, y));
            piece.middle = {0, y};
        } else {
            const double to = std::atan2(apart - y, x);
            piece.entity =
                std::make_shared<hz::draft::DraftArc>(Vec2(0, apart), b, kPi + to, 2 * kPi - to);
            piece.middle = {0, apart - b};
        }
        outline.pieces.push_back(piece);
        for (int kind = 0; kind < 4; ++kind) {
            const Outlined of = standing(outline, kind);
            const double before = measure(*of.part).volume;
            const Vec3 one(outline.pieces[0].middle.x, outline.pieces[0].middle.y, of.z);
            const Vec3 other(outline.pieces[1].middle.x, outline.pieces[1].middle.y, of.z);
            for (const auto& [blend, first, second] :
                 {std::tuple(Blend::Fillet, 0.8, 0.8), std::tuple(Blend::Fillet, 0.8, 0.5),
                  std::tuple(Blend::Fillet, 0.4, 0.9), std::tuple(Blend::Chamfer, 0.8, 0.8),
                  std::tuple(Blend::Chamfer, 0.7, 0.5)}) {
                SCOPED_TRACE(::testing::Message()
                             << line << " " << of.name << " " << first << " " << second);
                std::vector<Rim::Edge> edges = {{one, first, second}, {other, first, second}};
                std::array<Beside, 2> size = {Beside{blend, first, first},
                                              Beside{blend, second, second}};
                if (blend == Blend::Fillet) {
                    edges[1].level = second;
                } else {
                    // One distance on all left faces, another on all right ones.
                    const bool same = levelOnLeft(edgeAt(*of.part, one), one) ==
                                      levelOnLeft(edgeAt(*of.part, other), other);
                    size[0] = {blend, first, second};
                    size[1] = same ? size[0] : Beside{blend, second, first};
                }
                // In the level face at each depth: how much less the outline is, or more.
                const double way = of.within ? -1 : 1;
                const auto changed = [&](double depth) {
                    const auto over = [&](const Beside& each) {
                        return depth < each.wall ? way * each.at(depth) : 0.0;
                    };
                    const double wide = line ? lens(a + over(size[0]), 0, apart - over(size[1]))
                                             : lens(a + over(size[0]), b + over(size[1]), apart);
                    return way * (wide - lens(a, b, apart));
                };
                const auto by = [&](double u) { return changed(u * u) * 2 * u; };
                const double less = std::sqrt(std::min(size[0].wall, size[1].wall));
                const double more = std::sqrt(std::max(size[0].wall, size[1].wall));
                const double volume = integral(by, 0, less) + integral(by, less, more);

                const SolidPtr after = expectOne(blended(*of.part, edges, blend));
                ASSERT_NE(after, nullptr);
                ++(blend == Blend::Fillet ? rounded : bevelled);
                EXPECT_NEAR((of.convex ? 1 : -1) * (before - measure(*after).volume), volume,
                            1e-9 * before);
                EXPECT_EQ(after->faceCount(), of.part->faceCount() + 2);
            }
        }
    }
    EXPECT_EQ(rounded, 24);
    EXPECT_EQ(bevelled, 16);
}

// ---- Every edge of a random body with flat faces

/// The box from -10 to 10, @p in smaller on every side, and what is over each plane of @p cuts
/// taken off, as much lower: by the way out of each and how far from the middle it is.
SolidPtr body(const std::vector<std::pair<Vec3, double>>& cuts, double in) {
    SolidPtr made =
        upright("box", rectangle({in - 10, in - 10}, {10 - in, 10 - in}), in - 10, 20 - 2 * in);
    for (std::size_t i = 0; i < cuts.size(); ++i) {
        const auto& [out, far] = cuts[i];
        const Vec3 x = out.cross(std::abs(out.z) < 0.7 ? Vec3::UnitZ : Vec3::UnitX).normalized();
        std::string why;
        const std::string name = "cut" + std::to_string(i);
        made =
            one(made,
                madeOr(hz::model::exact::extrude(rectangle({-40, -40}, {40, 40}),
                                                 {out * (far - in), out, x}, out, 40, name, &why),
                       name, why),
                BooleanType::Subtract);
    }
    return made;
}

/// Rolled over inside by a ball all round, a body with flat faces is what the ball sweeps whose
/// centre goes over the body as much smaller: by Steiner's formula that body's volume, its surface
/// times the radius, half the sum of its edges by the angles they turn times the radius's square,
/// and a ball.
TEST(ExactBlendCorner, EveryEdgeOfABodyWithFlatFaces) {
    Random random(5);
    int made = 0;
    std::size_t corners = 0;
    for (int i = 0; i < 10; ++i) {
        SCOPED_TRACE(i);
        std::vector<std::pair<Vec3, double>> cuts;
        for (int k = 0; k < 2 + i % 4; ++k) cuts.push_back({random.way(), random.between(5, 9)});
        const SolidPtr part = body(cuts, 0);
        std::vector<BlendEdge> all;
        double radius = 2.0;
        for (const auto& edge : part->edges()) {
            if (edge.alive) all.push_back({edge.topoId, radius});
        }
        const auto roll = [&] {
            for (BlendEdge& each : all) each.radius = radius;
            return hz::model::exact::fillet(*part, all, "round");
        };
        BlendResult result = roll();
        if (result.outcome != BooleanOutcome::Made) {
            const double most = fittingOf(expectRefused(result));
            ASSERT_GT(most, 0.0) << result.reason;
            EXPECT_LT(most, radius);
            radius = 0.98 * most;
            result = roll();
        }
        const SolidPtr after = expectOne(std::move(result));
        ASSERT_NE(after, nullptr);
        ++made;
        corners += part->vertexCount();
        EXPECT_EQ(after->faceCount(), part->faceCount() + part->edgeCount() + part->vertexCount());

        const SolidPtr less = body(cuts, radius);
        ASSERT_EQ(less->edgeCount(), part->edgeCount());
        const auto inner = measure(*less);
        double turned = 0.0;
        for (const auto& edge : less->edges()) {
            if (!edge.alive) continue;
            const Vec3 at = edge.exactCurve->evaluate(0.5 * (edge.curveStart + edge.curveEnd));
            const auto out = [&](const hz::topo::Face& face) {
                const Vec2 uv = face.exactSurface->invert(at);
                return face.exactSurface->normal(uv.x, uv.y) * (face.reversed ? -1.0 : 1.0);
            };
            const Vec3 one = out(*edge.halfEdge->face);
            const Vec3 other = out(*edge.halfEdge->twin->face);
            turned += std::abs(edge.curveEnd - edge.curveStart) *
                      std::atan2(one.cross(other).length(), one.dot(other));
        }
        const double volume = inner.volume + inner.area * radius + turned / 2 * radius * radius +
                              4 * kPi / 3 * radius * radius * radius;
        EXPECT_NEAR(measure(*after).volume, volume, 1e-10 * volume);
    }
    EXPECT_EQ(made, 10);
    EXPECT_GE(corners, 100u);
}

// ---- The names

/// A box's twelve edges leave 26 faces and 48 edges. The balls' pieces are numbered by where the
/// corners are, whatever order the edges come in, and the bands named after their edges.
TEST(ExactBlendCorner, TheBallsPiecesAreNumberedByWhereTheyAre) {
    const BlendCase box = hz::blend_cases::named("BoxAllTwelveFillet");
    const SolidPtr part = box.part();
    std::vector<TopologyID> edges = box.edges(*part);
    std::set<std::string> names;
    for (const auto& face : part->faces()) names.insert(face.topoId.tag());
    for (const TopologyID& edge : edges) names.insert("round/fillet/" + edge.tag());
    for (int k = 0; k < 8; ++k) names.insert("round/blend/corner:" + std::to_string(k));
    std::optional<std::pair<std::multiset<std::string>, std::multiset<std::string>>> first;
    for (int turn = 0; turn < 4; ++turn) {
        SCOPED_TRACE(turn);
        std::vector<BlendEdge> chosen;
        for (const TopologyID& edge : edges) chosen.push_back({edge, 2.0});
        const SolidPtr after = expectOne(hz::model::exact::fillet(*part, chosen, "round"));
        ASSERT_NE(after, nullptr);
        EXPECT_EQ(after->edgeCount(), 48u);
        std::set<std::string> found;
        for (const auto& face : after->faces()) {
            const std::string name = face.topoId.tag();
            found.insert(name);
            const std::size_t at = name.find("corner:");
            if (at == std::string::npos) continue;
            // Along x, then y, then z.
            const int k = std::stoi(name.substr(at + 7));
            const auto& ball = static_cast<const hz::geo::Sphere&>(*face.exactSurface);
            const Vec3 centre(k / 4 == 0 ? 2 : 18, k / 2 % 2 == 0 ? 2 : 18, k % 2 == 0 ? 2 : 8);
            EXPECT_LT(ball.frame().origin.distanceTo(centre), 1e-12) << name;
        }
        EXPECT_EQ(found, names);
        const auto is = namesOf(*after);
        if (!first) first = is;
        EXPECT_EQ(is, *first);
        std::reverse(edges.begin(), edges.end());
        std::rotate(edges.begin(), edges.begin() + 5, edges.end());
    }
}

/// A ball is drawn only where it is the part's: an eighth of it at a box's corner.
TEST(ExactBlendCorner, ABallIsDrawnWhereItIsThePartsOnly) {
    const SolidPtr part = hz::blend_cases::named("BoxAllTwelveFillet").part();
    const SolidPtr after =
        expectOne(rounded(*part, {{{10, 0, 10}, 2}, {{0, 10, 10}, 2}, {{0, 0, 5}, 2}}));
    ASSERT_NE(after, nullptr);
    const auto drawn = hz::test::meshed(*after);
    ASSERT_EQ(drawn.problem, "");
    const double eighth = 4.0 * kPi * 4.0 / 8.0;
    double area = 0.0;
    for (const auto& face : after->faces()) {
        const std::string name = face.topoId.tag();
        if (name.find("corner:") != std::string::npos) area += drawn.area(name);
    }
    EXPECT_NEAR(area, eighth, 0.01 * eighth);
    const double whole = measure(*after).area;
    EXPECT_NEAR(drawn.area(), whole, 0.001 * whole);
}

/// Two of nearly one size at a corner. The larger takes a strip of the smaller one's side beside
/// the edge between the two, the wider the more they differ. One narrower than the part's
/// resolution is none; one a little wider is there, though the most of it is as near the edge as
/// that, and at a sharp corner near the other side too. On macOS, where the random rims were others
/// until this, the Boolean refused one.
TEST(ExactBlendCorner, OfNearlyOneSize) {
    for (const double degrees : {30.0, 45.0, 60.0, 90.0, 135.0}) {
        const double angle = degrees * kPi / 180;
        const Vec2 along(20 * std::cos(angle), 20 * std::sin(angle));
        const SolidPtr part =
            hz::boolean_cases::prism({{0, 0}, {20, 0}, Vec2(20, 0) + along, along}, 0, 10, "part");
        ASSERT_NE(part, nullptr);
        const double resolution = hz::topo::exactTolerance(*part).linear;
        const double before = measure(*part).volume;
        for (const double radius : {0.1, 0.5, 2.0}) {
            for (const double width :
                 {1e-9, 1e-3, 0.5, 0.95, 1.02, 1.1, 1.2, 1.3, 1.6, 2.0, 5.0, 100.0}) {
                SCOPED_TRACE(std::to_string(degrees) + " degrees, " + std::to_string(radius) +
                             ", a strip of " + std::to_string(width));
                const double more =
                    std::sqrt(2 * radius * width * resolution * std::sin(angle)) + radius;
                BlendResult result =
                    rounded(*part, {{{10, 0, 10}, radius}, {{along.x / 2, along.y / 2, 10}, more}});
                const SolidPtr after = expectOne(std::move(result));
                ASSERT_NE(after, nullptr);
                const hz::blend_cases::Beside one{Blend::Fillet, radius, radius};
                const hz::blend_cases::Beside two{Blend::Fillet, more, more};
                const double off = 20 * (one.area() + two.area()) - one.with(two) / std::sin(angle);
                // Two that differ by less than the resolution meet in one place, as if of one size.
                const double merged = more - radius < resolution ? 20 * (more - radius) : 0.0;
                EXPECT_NEAR(before - measure(*after).volume, off, 1e-10 * before + merged);
            }
        }
    }
}

/// A block's top, 6 by 6, whose wall by y = 3 is on a rod of @p rod along x and bends away as it
/// goes down 4: a pocket in a larger one, or the plug that fills it.
SolidPtr bent(double rod, bool isPocket) {
    SolidPtr within =
        one(hz::boolean_cases::rod({-20, 3 - rod, 0}, {20, 3 - rod, 0}, rod, {0, 1, 0}),
            block({-3, -3, -4}, {3, 4, isPocket ? 1.0 : 0.0}), BooleanType::Intersect);
    if (!isPocket) return within;
    return one(block({-5, -5, -6}, {5, 5, 0}), renamed(std::move(within), "pocket"),
               BooleanType::Subtract);
}

/// The volume of what is in that pocket, or of that plug, its rim blended by @p size: at each depth
/// it is a rectangle.
double withinBent(double rod, bool isPocket, Blend blend, double size) {
    const double out = isPocket ? 1.0 : -1.0;
    const auto wall = [&](double z) { return 3 - rod + std::sqrt(rod * rod - z * z); };
    const auto round = [&](double z) {
        return std::sqrt(std::max(0.0, size * size - (size - z) * (size - z)));
    };
    const auto flat = [&](double z) {
        if (z >= size) return 3.0;
        return 3 + out * (blend == Blend::Fillet ? size - round(z) : size - z);
    };
    // Where it ends on the round wall: at the ball's touch, or as far from the edge as its size.
    const double ball = rod + out * size;
    const double end = blend == Blend::Fillet ? size * rod / ball
                                              : size * std::sqrt(1 - size * size / (4 * rod * rod));
    const auto far = [&](double z) {
        if (z >= end) return wall(z);
        if (blend == Blend::Fillet) {
            return 3 - rod + std::sqrt(ball * ball - size * size) - out * round(z);
        }
        return 3 + out * size + (wall(end) - 3 - out * size) * z / end;
    };
    const auto across = [&](double z) { return 2 * flat(z) * (flat(z) + far(z)); };
    double volume = 0.0;
    double from = 0.0;
    for (const double to : {std::min(size, end), std::max(size, end), 4.0}) {
        // As even where a round starts as elsewhere.
        const auto at = [&](double u) {
            return across(from + (to - from) * 0.5 * (1 - std::cos(u))) * std::sin(u);
        };
        volume += hz::blend_cases::shells::integral(at, 0, kPi) * 0.5 * (to - from);
        from = to;
    }
    return volume;
}

/// Down the edge between them the blend on a wall that bends away comes nearly as far as the one on
/// a flat wall: what is between the two there may be thinner than can be told, or just not.
TEST(ExactBlendCorner, ARimWithAWallThatBendsAway) {
    const std::vector<std::pair<double, std::vector<double>>> sizes = {
        {5, {0.02, 0.16274, 0.5}},
        {30, {0.05, 0.1, 0.2, 0.3, 0.35, 0.4329, 0.485, 0.5, 0.54, 0.6}},
        {100, {0.1, 0.5, 0.75, 0.86, 0.9, 1.0013, 1.15}},
        {1000, {0.2, 1}}};
    for (const auto& [rod, all] : sizes) {
        for (const bool isPocket : {false, true}) {
            const SolidPtr part = bent(rod, isPocket);
            ASSERT_NE(part, nullptr);
            for (const Blend blend : {Blend::Fillet, Blend::Chamfer}) {
                for (const double size : all) {
                    SCOPED_TRACE(std::to_string(rod) + (isPocket ? ", pocket" : ", plug") +
                                 (blend == Blend::Fillet ? ", rounded by " : ", bevelled by ") +
                                 std::to_string(size));
                    const std::array<Vec3, 4> rim = {
                        {{0, 3, 0}, {0, -3, 0}, {3, 0, 0}, {-3, 0, 0}}};
                    const SolidPtr after = expectOne(
                        blend == Blend::Fillet
                            ? rounded(
                                  *part,
                                  {{rim[0], size}, {rim[1], size}, {rim[2], size}, {rim[3], size}})
                            : bevelled(*part, {rim[0], rim[1], rim[2], rim[3]}, size, size));
                    ASSERT_NE(after, nullptr);
                    const double within = withinBent(rod, isPocket, blend, size);
                    EXPECT_NEAR(measure(*after).volume, isPocket ? 600 - within : within, 1e-7);
                }
            }
        }
    }
}

/// A flat wall that goes on into a hollow one of 27 smoothly, both cut at a slant: the ball on the
/// hollow one touches the flat one where they join, and nowhere else.
TEST(ExactBlendCorner, ARimThatGoesOnFromAFlatWallToAHollowOne) {
    const auto less = [](const SolidPtr& from, SolidPtr what, const char* name) {
        return one(from, renamed(std::move(what), name), BooleanType::Subtract);
    };
    SolidPtr hollow = less(hz::boolean_cases::rod({0, 30, -3}, {0, 30, 3}, 27, {1, 0, 0}),
                           block({-40, -10, -4}, {0, 70, 4}), "half");
    const SolidPtr whole =
        less(less(block({-3, -3, -1.8421}, {10, 8, 1.8421}), std::move(hollow), "hollow"),
             block({-4, 3, -4}, {0, 20, 4}), "flat");
    const double lean = 0.4;
    hz::geo::Frame slant;
    slant.z = Vec3(-std::cos(lean), 0, std::sin(lean));
    slant.y = Vec3(0, 1, 0);
    slant.x = slant.y.cross(slant.z);
    slant.origin = slant.x * -20.0 + slant.y * -20.0;
    const SolidPtr part = less(whole, hz::model::exact::makeBox(slant, 40, 40, 20), "slant");
    ASSERT_NE(part, nullptr);
    double before = measure(*part).volume;
    for (const double radius : {0.08, 0.2, 0.25, 0.28, 0.3, 0.32, 0.33, 0.35, 0.5}) {
        SCOPED_TRACE(radius);
        Asked asked;
        for (const hz::topo::Edge& edge : part->edges()) {
            for (const hz::topo::Face* face : {edge.halfEdge->face, edge.halfEdge->twin->face}) {
                if (face->topoId.tag().rfind("slant/", 0) != 0) continue;
                asked.edges.push_back({edge.topoId, radius});
            }
        }
        BlendResult result = asked.of(*part);
        std::mt19937 rng(1);
        if (result.outcome == BooleanOutcome::Made) {
            EXPECT_EQ(wrongWith(*part, asked, result, rng, 10), "");
        }
        const SolidPtr after = expectOne(std::move(result));
        ASSERT_NE(after, nullptr);
        const double volume = measure(*after).volume;
        EXPECT_LT(volume, before);
        before = volume;
    }
}

// ---- What is refused

/// What is outside of the catalogue is refused by name, with what is at the corner.
TEST(ExactBlendCorner, WhatNoOneBallFitsIntoIsRefused) {
    const SolidPtr part = hz::blend_cases::named("BoxEdgeFillet").part();
    const Vec3 x(10, 20, 10);
    const Vec3 y(20, 10, 10);
    const Vec3 z(20, 20, 5);
    const std::string radii = expectRefused(rounded(*part, {{x, 2}, {y, 2}, {z, 1}}));
    EXPECT_NE(radii.find("the radii are not all the same"), std::string::npos) << radii;
    // Three of the four that meet at a pyramid's tip.
    const SolidPtr tip = hz::blend_cases::named("PyramidTipFillet").part();
    const std::string three =
        expectRefused(rounded(*tip, {{{5, 5, 6}, 1}, {{15, 5, 6}, 1}, {{15, 15, 6}, 1}}));
    EXPECT_NE(three.find("is not blended"), std::string::npos) << three;
    EXPECT_NE(three.find(edgeAt(*tip, {5, 15, 6}).topoId.tag()), std::string::npos) << three;
}

/// Of the inner edge of an L and one that it meets round the corner, without the third: the ball
/// would have to go over from the one into the other.
TEST(ExactBlendCorner, AnInnerEdgeAndOneThatSticksOutAreRefused) {
    const SolidPtr part = hz::blend_cases::named("EllCornerFillet").part();
    const std::string why = expectRefused(rounded(*part, {{{8, 10, 5}, 1}, {{14, 20, 5}, 1}}));
    EXPECT_NE(why.find("one of them sticks out and one does not"), std::string::npos) << why;
}

}  // namespace
