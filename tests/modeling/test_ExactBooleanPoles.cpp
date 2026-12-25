// Exact Booleans over the points where a surface's parameters run together (stage 5, Task 7): a
// ball's poles, a cone's apex, and where a spindle's tube comes to its axis.

#include <gtest/gtest.h>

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
#include "PoleSolids.h"
#include "exactboolean/Poles.h"
#include "horizon/geometry/surfaces/AnalyticSurfaces.h"
#include "horizon/math/Vec2.h"
#include "horizon/math/Vec3.h"
#include "horizon/modeling/ExactBoolean.h"
#include "horizon/modeling/ExactPrimitives.h"
#include "horizon/modeling/TrimmedFaceMesher.h"

namespace {

using namespace hz::boolean_cases;  // NOLINT(google-build-using-namespace)
namespace exact = hz::model::exact;
namespace geo = hz::geo;
namespace topo = hz::topo;
using hz::math::Vec3;
using hz::model::BooleanType;

constexpr BooleanType kUnion = BooleanType::Union;
constexpr BooleanType kCut = BooleanType::Subtract;
constexpr BooleanType kCommon = BooleanType::Intersect;

SolidPtr ball(double radius = 10.0) {
    return exact::makeSphere(geo::Frame{}, radius);
}

/// A cone of radius 5, its apex 10 up.
SolidPtr cone() {
    return exact::makeCone(geo::Frame{}, 5.0, 0.0, 10.0);
}

constexpr double kBall = 4000.0 * kPi / 3.0;
constexpr double kCone = 250.0 * kPi / 3.0;

/// Everything within 40 past the plane @p along @p normal from the origin.
SolidPtr beyond(const Vec3& normal, double along) {
    const Vec3 n = normal.normalized();
    geo::Frame f =
        geo::Frame::fromAxis(n * along, n, std::fabs(n.x) < 0.9 ? Vec3{1, 0, 0} : Vec3{0, 1, 0});
    f.origin = f.origin - f.x * 20.0 - f.y * 20.0;
    return exact::makeBox(f, 40.0, 40.0, 40.0);
}

/// A bore of @p radius through the origin along @p axis, 40 long.
SolidPtr boreAlong(const Vec3& axis, double radius) {
    const Vec3 n = axis.normalized();
    return rod(n * -20.0, n * 20.0, radius, std::fabs(n.x) < 0.9 ? Vec3{1, 0, 0} : Vec3{0, 1, 0});
}

/// How near @p solid's edges come to a pole of a ball they are on, in radians, but for those that
/// run round it at one height or are its seam.
double nearestPole(const topo::Solid& solid) {
    double nearest = kPi;
    for (const topo::Edge& edge : solid.edges()) {
        const topo::HalfEdge& one = *edge.halfEdge;
        if (one.face == one.twin->face) continue;
        for (const topo::HalfEdge* h : {&one, static_cast<const topo::HalfEdge*>(one.twin)}) {
            const auto* on = dynamic_cast<const geo::Sphere*>(h->face->exactSurface.get());
            if (on == nullptr) continue;
            if (exact::isParallel(*h->pcurve, h->pcurveStart, h->pcurveEnd)) continue;
            for (const Vec3& p :
                 exact::pointsAlong(*edge.exactCurve, edge.curveStart, edge.curveEnd)) {
                const double height = std::fabs((p - on->frame().origin).dot(on->frame().z));
                nearest = std::min(nearest, std::acos(std::min(1.0, height / on->radius())));
            }
        }
    }
    return nearest;
}

using Point = std::array<double, 3>;

/// Expects @p solid meshed closed at each of @p parts of its size, and the mesh's volume within
/// what that allows of the solid's own.
void expectMeshedClosed(const topo::Solid& solid, const std::vector<double>& parts) {
    const Measure exactly = measure(solid);
    const double extent = topo::exactExtent(solid);
    for (const double part : parts) {
        SCOPED_TRACE("to " + std::to_string(part) + " of its size");
        hz::model::MeshOptions options;
        options.chordTolerance = part * extent;
        double volume = 0.0;
        std::map<std::pair<Point, Point>, int> sides;  // of the triangles, each way
        for (const auto& mesh : hz::model::TrimmedFaceMesher::meshSolid(solid, options)) {
            ASSERT_EQ(mesh.problem, "");
            for (const auto& t : mesh.triangles) {
                const Vec3& a = mesh.points[t[0]];
                const Vec3& b = mesh.points[t[1]];
                const Vec3& c = mesh.points[t[2]];
                volume += a.dot(b.cross(c)) / 6.0;
                for (const auto& [p, q] : {std::pair{a, b}, std::pair{b, c}, std::pair{c, a}}) {
                    ++sides[{{p.x, p.y, p.z}, {q.x, q.y, q.z}}];
                }
            }
        }
        int open = 0;
        for (const auto& [side, times] : sides) {
            const auto back = sides.find({side.second, side.first});
            if (back == sides.end() || back->second != times) ++open;
        }
        EXPECT_EQ(open, 0);
        EXPECT_NEAR(volume, exactly.volume, 1.01 * exactly.area * options.chordTolerance);
    }
}

/// How many triangles @p solid is meshed with at @p part of its size.
std::size_t trianglesOf(const topo::Solid& solid, double part) {
    hz::model::MeshOptions options;
    options.chordTolerance = part * topo::exactExtent(solid);
    std::size_t count = 0;
    for (const auto& mesh : hz::model::TrimmedFaceMesher::meshSolid(solid, options)) {
        count += mesh.triangles.size();
    }
    return count;
}

/// expectAddsUp, and none refused.
void expectAllAddUp(const topo::Solid& a, const topo::Solid& b, bool flush = false) {
    std::map<std::string, int> refused;
    expectAddsUp(a, b, refused, flush);
    for (const auto& [why, times] : refused) ADD_FAILURE() << times << " refused: " << why;
}

/// The three Booleans of @p a and @p b, each meshed at three tolerances (the finest for the cut
/// alone).
void expectAllMeshed(const topo::Solid& a, const topo::Solid& b) {
    for (const BooleanType type : {kUnion, kCut, kCommon}) {
        SCOPED_TRACE("operation " + std::to_string(static_cast<int>(type)));
        std::vector<double> parts = {1e-2, 1e-3};
        if (type == kCut) parts.push_back(1e-4);
        const BooleanResult result = exact::combine(a, b, type);
        EXPECT_NE(result.outcome, BooleanOutcome::Refused) << result.reason;
        for (const auto& body : result.bodies) expectMeshedClosed(*body, parts);
    }
}

struct Way {
    const char* name;
    Vec3 direction;
};

/// What a flat 6 from a ball's middle faces: along its poles, square to its seam and opposite it,
/// and leaning so that its rim passes a pole at a distance, or goes through it.
std::vector<Way> flatWays() {
    const double lean = kPi / 6.0;
    return {{"up", {0, 0, 1}},
            {"down", {0, 0, -1}},
            {"the seam's way", {1, 0, 0}},
            {"square to the seam", {0, 1, 0}},
            {"against the seam", {-1, 0, 0}},
            {"at 30 degrees", {std::sin(lean), 0, std::cos(lean)}},
            {"at 30 degrees, square", {0, std::sin(lean), std::cos(lean)}},
            {"through a pole", {0.8, 0, 0.6}},
            {"through a pole, square", {0, 0.8, 0.6}},
            {"through a pole, against", {-0.8, 0, 0.6}},
            {"through a pole, slanted", {0.48, 0.64, 0.6}}};
}

TEST(ExactBooleanPoles, ABallCutFlat) {
    constexpr double kCap = 16.0 * kPi * 26.0 / 3.0;  // 4 high
    constexpr double kFlat = 64.0 * kPi;
    constexpr double kCapSkin = 80.0 * kPi;
    constexpr double kSkin = 400.0 * kPi;
    ASSERT_NEAR(kBall - kCap, 3753.156023488606, 1e-9);
    const SolidPtr whole = named(ball());
    for (const Way& way : flatWays()) {
        SCOPED_TRACE(way.name);
        const SolidPtr knife = renamed(beyond(way.direction, 6.0), "k");
        // Square to the axis the rim is a line in (u, v); else its course is a fit.
        const bool level = std::fabs(way.direction.z) == 1.0;
        const auto within = [&](double volume) { return level ? 1e-9 : kFitted * kBall / volume; };
        const BooleanResult cut = exact::combine(*whole, *knife, kCut);
        expectBodies(cut, 1, kBall - kCap, kSkin - kCapSkin + kFlat, within(kBall - kCap));
        const BooleanResult cap = exact::combine(*whole, *knife, kCommon);
        expectBodies(cap, 1, kCap, kCapSkin + kFlat, within(kCap));
        for (const BooleanResult* result : {&cut, &cap}) {
            ASSERT_EQ(result->bodies.size(), 1U);
            EXPECT_EQ(result->bodies[0]->faceCount(), 2U);
            EXPECT_GT(nearestPole(*result->bodies[0]), 0.1);
        }
        expectAllAddUp(*whole, *knife);
    }
}

TEST(ExactBooleanPoles, ABallDrilled) {
    const double left = kPi * 4096.0 / 6.0;  // what a hole 16 long leaves of any ball
    ASSERT_NEAR(left, 2144.660584850632, 1e-9);
    const double skin = 4.0 * kPi * 10.0 * 8.0 + 2.0 * kPi * 6.0 * 16.0;
    const SolidPtr whole = named(ball());
    for (const Way& way :
         {Way{"along the poles", {0, 0, 1}}, Way{"along x", {1, 0, 0}}, Way{"along y", {0, 1, 0}},
          Way{"at 45 degrees", {1, 0, 1}}, Way{"at 45 degrees to both", {1, 1, std::sqrt(2.0)}}}) {
        SCOPED_TRACE(way.name);
        const SolidPtr drill = renamed(boreAlong(way.direction, 6.0), "d");
        const BooleanResult ring = exact::combine(*whole, *drill, kCut);
        expectBodies(ring, 1, left, skin);
        ASSERT_EQ(ring.bodies.size(), 1U);
        EXPECT_EQ(ring.bodies[0]->faceCount(), 2U);
        EXPECT_EQ(ring.bodies[0]->genus(), 1);
        EXPECT_GT(nearestPole(*ring.bodies[0]), 0.1);
        expectAllAddUp(*whole, *drill);
    }
    // A rim that goes round the pole at one height turns no faster there than anywhere: a ball is
    // left as it lies.
    const BooleanResult pierced =
        exact::combine(*whole, *renamed(boreAlong({0, 0, 1}, 0.3), "d"), kCut);
    expectSound(pierced, 1);
    ASSERT_EQ(pierced.bodies.size(), 1U);
    for (const topo::Face& face : pierced.bodies[0]->faces()) {
        const auto* on = dynamic_cast<const geo::Sphere*>(face.exactSurface.get());
        if (on == nullptr) continue;
        EXPECT_EQ((on->frame().z - Vec3{0, 0, 1}).length(), 0.0);
    }
}

TEST(ExactBooleanPoles, ARimThroughAPole) {
    // The same bore through the same ball, its poles there and elsewhere: which way they stand is
    // nothing a result may tell of.
    const SolidPtr whole = named(ball());
    const SolidPtr turned = named(
        exact::makeSphere(geo::Frame::fromAxis({0, 0, 0}, {0.36, 0.48, 0.8}, {0, 1, 0}), 10.0));
    const double linear = toleranceOf(*whole, *pin({3, 0, -20}, 3.0, 40.0)).linear;
    for (const double past : {0.0, -0.5, 0.5, -2.0, 2.0, -1000.0, 1000.0}) {
        for (const double turn : {0.0, 1.0}) {
            SCOPED_TRACE(std::to_string(past) + " tolerances past, at " + std::to_string(turn));
            const double off = 3.0 + past * linear;
            const Vec3 foot{off * std::cos(turn), off * std::sin(turn), -20.0};
            for (const Vec3& seam : {Vec3{0.3, 0.5, 0.0}, Vec3{-foot.x, -foot.y, 0.0}}) {
                const SolidPtr drill = renamed(pin(foot, 3.0, 40.0, seam), "d");
                expectAllAddUp(*whole, *drill);
                const BooleanResult here = exact::combine(*whole, *drill, kCut);
                const BooleanResult there = exact::combine(*turned, *drill, kCut);
                expectSound(here, 1);
                expectSound(there, 1);
                ASSERT_EQ(here.bodies.size(), 1U);
                EXPECT_EQ(here.bodies[0]->faceCount(), 2U);
                EXPECT_GT(nearestPole(*here.bodies[0]), 0.1);
                EXPECT_NEAR(measure(here).volume, measure(there).volume, 2.0 * kFitted * kBall);
                EXPECT_EQ(namesOf(here).faces, namesOf(there).faces);
            }
        }
    }
}

TEST(ExactBooleanPoles, AConesTip) {
    const SolidPtr whole = named(cone());
    {
        SCOPED_TRACE("cut off");
        const SolidPtr knife = renamed(block({-9, -9, 7}, {9, 9, 20}), "k");
        constexpr double kTip = kCone * 0.027;
        const double slant = std::sqrt(125.0);
        const double side = 5.0 * kPi * slant;
        const BooleanResult rest = exact::combine(*whole, *knife, kCut);
        expectBodies(rest, 1, kCone - kTip, side * 0.91 + kPi * (25.0 + 2.25));
        EXPECT_EQ(rest.bodies.at(0)->faceCount(), 3U);
        const BooleanResult tip = exact::combine(*whole, *knife, kCommon);
        expectBodies(tip, 1, kTip, side * 0.09 + kPi * 2.25);
        EXPECT_EQ(tip.bodies.at(0)->faceCount(), 2U);
        expectAllAddUp(*whole, *knife);
    }
    {
        SCOPED_TRACE("cut off on a slant");
        for (const Vec3& way : {Vec3{0.3, 0, 1}, Vec3{0, 0.3, 1}}) {
            expectAllAddUp(*whole, *renamed(beyond(way, 7.0), "k"));
        }
    }
    {
        SCOPED_TRACE("drilled along its axis");
        constexpr double kGone = 24.0 * kPi + 16.0 * kPi / 3.0;
        for (const Vec3& seam : {Vec3{1, 0, 0}, Vec3{0.3, 1, 0}}) {
            const SolidPtr drill = renamed(pin({0, 0, -3}, 2.0, 20.0, seam), "d");
            const BooleanResult ring = exact::combine(*whole, *drill, kCut);
            expectSound(ring, 1);
            EXPECT_NEAR(measure(ring).volume, kCone - kGone, 1e-9 * kCone);
            EXPECT_EQ(ring.bodies.at(0)->faceCount(), 3U);
            expectAllAddUp(*whole, *drill);
        }
    }
    {
        SCOPED_TRACE("drilled across it");
        for (const double height : {5.0, 8.5, 9.0, 9.5}) {
            SCOPED_TRACE(height);
            for (const Vec3& way : {Vec3{1, 0, 0}, Vec3{0, 1, 0}}) {
                const Vec3 middle{0, 0, height};
                const SolidPtr drill =
                    renamed(rod(middle - way * 20.0, middle + way * 20.0, 1.0, {0, 0, 1}), "d");
                expectAllAddUp(*whole, *drill);
            }
        }
    }
    {
        SCOPED_TRACE("cut in two through its tip");
        for (const double turn : {0.0, 0.7, kPi / 2, 2.0, kPi, 4.0}) {
            SCOPED_TRACE(turn);
            const SolidPtr knife = renamed(beyond({std::cos(turn), std::sin(turn), 0}, 0.0), "k");
            const double half = kPi * 2.5 * std::sqrt(125.0) + 12.5 * kPi + 50.0;
            for (const BooleanType type : {kCut, kCommon}) {
                const BooleanResult result = exact::combine(*whole, *knife, type);
                expectBodies(result, 1, kCone / 2, half);
                EXPECT_EQ(result.bodies.at(0)->faceCount(), 3U);
                EXPECT_EQ(result.bodies.at(0)->vertexCount(), 3U) << "its tip and the base's two";
            }
            // On a slant, too.
            const Vec3 leaning{std::cos(turn) * std::cos(0.3), std::sin(turn) * std::cos(0.3),
                               std::sin(0.3)};
            expectAllAddUp(*whole, *renamed(beyond(leaning, 10.0 * leaning.z), "k"));
        }
    }
}

/// Bores through a cone whose rim passes through its tip.
std::vector<SolidPtr> boresTouchingTheTip() {
    std::vector<SolidPtr> bores;
    for (const double turn : {0.0, 0.7, kPi / 2, kPi, 4.0}) {
        const Vec3 out{std::cos(turn), std::sin(turn), 0.0};
        const Vec3 down{0.0, 0.0, -20.0};
        bores.push_back(renamed(pin(out * 3.0 + down, 3.0, 40.0, {0.3, 0.5, 0}), "d"));
        bores.push_back(renamed(pin(out * 3.0 + down, 3.0, 40.0, out * -1.0), "d"));
        bores.push_back(renamed(pin(out * 0.5 + down, 0.5, 40.0, {0.3, 0.5, 0}), "d"));
    }
    return bores;
}

TEST(ExactBooleanPoles, AHoleThatTouchesAConesTip) {
    // The hole's rim is a loop of the cone's side through its apex, where the side's own loop
    // comes to as well: one loop, and the body has a vertex of its own on each side of the hole.
    const SolidPtr whole = named(cone());
    for (const SolidPtr& bore : boresTouchingTheTip()) expectAllAddUp(*whole, *bore);

    // A cone and a ring along the lines of a grid: the body touches itself at the cone's tip.
    std::mt19937 rng(670);
    const SolidPtr a = renamed(gridRound(rng), "a");
    const SolidPtr b = renamed(gridRound(rng), "b");
    expectAllAddUp(*a, *b, true);
}

TEST(ExactBooleanPoles, ACornerAtAConesTip) {
    // Two notches with their corners on the cone's axis: its side is cut to the apex twice, and
    // what is left comes to a point there twice, each with a vertex of its own.
    const SolidPtr whole = named(cone());
    const std::vector<hz::math::Vec2> right = {{0, 0}, {9, -4}, {9, 4}};
    const std::vector<hz::math::Vec2> left = {{0, 0}, {-9, 4}, {-9, -4}};
    const SolidPtr one = renamed(prism(right, 6.0, 20.0), "r");
    const SolidPtr two = renamed(prism(left, 6.0, 20.0), "l");
    expectAllAddUp(*whole, *one);
    const BooleanResult notched = exact::combine(*whole, *one, kCut);
    ASSERT_EQ(notched.bodies.size(), 1U) << notched.reason;
    const BooleanResult twice = exact::combine(*notched.bodies[0], *two, kCut);
    expectSound(twice, 1);
    ASSERT_EQ(twice.bodies.size(), 1U);
    const double wedge = 2.0 * std::atan2(4.0, 9.0) / (2.0 * kPi) * kCone * 0.064;
    EXPECT_NEAR(measure(twice).volume, kCone - 2.0 * wedge, 1e-9 * kCone);
    int tips = 0;
    for (const topo::Vertex& v : twice.bodies[0]->vertices()) {
        if ((v.point - Vec3{0, 0, 10}).length() < 1e-9) ++tips;
    }
    EXPECT_EQ(tips, 2);
}

TEST(ExactBooleanPoles, ANotchAtAConesTipInTwoGoes) {
    // Its lower half cut after its upper half: each of its edges up the cone's side is one again,
    // whichever way round the cone the notches are.
    const double wedge = std::atan2(4.0, 9.0) / kPi * kCone * 0.064;
    for (const int notches : {1, 2, 3}) {
        for (const double turn : {0.0, 1.0, 2.0, 3.0, 4.5, 6.0}) {
            SCOPED_TRACE(std::to_string(notches) + " notches, from " + std::to_string(turn));
            SolidPtr part = named(cone());
            for (int k = 0; k < notches; ++k) {
                const double way = turn + 2.0 * k;
                const auto at = [&](double x, double y) {
                    return hz::math::Vec2{x * std::cos(way) - y * std::sin(way),
                                          x * std::sin(way) + y * std::cos(way)};
                };
                const std::vector<hz::math::Vec2> corner = {at(0, 0), at(9, -4), at(9, 4)};
                for (const auto& [from, height] : {std::pair{8.0, 20.0}, std::pair{6.0, 2.0}}) {
                    const SolidPtr knife =
                        renamed(prism(corner, from, height),
                                "k" + std::to_string(k) + (from > 7.0 ? "u" : "l"));
                    BooleanResult cut = exact::combine(*part, *knife, kCut);
                    expectSound(cut, 1);
                    ASSERT_EQ(cut.bodies.size(), 1U) << cut.reason;
                    part = std::move(cut.bodies[0]);
                }
            }
            EXPECT_NEAR(measure(*part).volume, kCone - notches * wedge, 1e-9 * kCone);
            EXPECT_EQ(part->faceCount(), 2U + 3U * static_cast<unsigned>(notches));
        }
    }
}

TEST(ExactBooleanPoles, BesideAConesTip) {
    // A plane or a bore a hair past the apex, where the edge whips round it. A cone keeps its
    // axis: nothing can be turned away.
    const SolidPtr whole = named(cone());
    const double linear = toleranceOf(*whole, *block({0, -9, -9}, {20, 9, 20})).linear;
    const BooleanResult wellPast =
        exact::combine(*whole, *renamed(block({0.5, -9, -9}, {20, 9, 20}), "k"), kCut);
    ASSERT_EQ(wellPast.bodies.size(), 1U) << wellPast.reason;
    const std::size_t usual = trianglesOf(*wellPast.bodies[0], 1e-3);
    int made = 0;
    for (const double past : {0.5, 1.0, 2.0, 10.0, 100.0, 1000.0}) {
        for (const double side : {-past, past}) {
            SCOPED_TRACE(std::to_string(side) + " tolerances past");
            const double off = side * linear;
            for (const SolidPtr& knife : {renamed(block({off, -9, -9}, {20, 9, 20}), "k"),
                                          renamed(block({-9, off, -9}, {20, 9, 20}), "k")}) {
                double volume = 0.0;
                int parts = 0;
                for (const BooleanType type : {kCut, kCommon}) {
                    const BooleanResult result = exact::combine(*whole, *knife, type);
                    // Within a few tolerances one may be refused, by name: none is wrong.
                    if (result.outcome == BooleanOutcome::Refused) {
                        EXPECT_LT(past, 5.0) << result.reason;
                        EXPECT_NE(result.reason, "");
                        continue;
                    }
                    expectSound(result, 1);
                    ASSERT_EQ(result.bodies.size(), 1U);
                    volume += measure(result).volume;
                    ++parts;
                    // Nearer than two tolerances the turn round the tip is not to be told from
                    // the tip, and the mesher may say so.
                    if (past < 2.0) continue;
                    expectMeshedClosed(*result.bodies[0], {1e-2, 1e-3});
                    // The edge is made of short steps at the tip alone.
                    EXPECT_LE(trianglesOf(*result.bodies[0], 1e-3), 2 * usual);
                }
                if (parts == 2) {
                    EXPECT_NEAR(volume, kCone, kFitted * kCone);
                }
                made += parts;
            }
        }
    }
    EXPECT_GE(made, 44) << "of 48";
}

TEST(ExactBooleanPoles, ASpindlesPole) {
    // A ring whose tube is fatter than it is wide comes to two points on its axis, which are
    // poles like a ball's, and cannot be moved; so does the part of the tube within it, a lemon.
    // As a torus, and as a B-spline.
    std::vector<std::pair<std::string, SolidPtr>> wholes;
    wholes.emplace_back("an apple", named(exact::makeTorus(geo::Frame{}, 3.0, 4.0)));
    wholes.emplace_back("an apple's spline", named(hz::pole_solids::splineApple(3.0, 4.0)));
    wholes.emplace_back("a lemon", named(hz::pole_solids::lemon(3.0, 7.0, false)));
    wholes.emplace_back("a lemon's spline", named(hz::pole_solids::lemon(3.0, 7.0)));
    wholes.emplace_back("a flat lemon", named(hz::pole_solids::lemon(3.0, 5.0, false)));
    std::vector<SolidPtr> tools;
    tools.push_back(beyond({0, 0, 1}, 1.0));
    tools.push_back(beyond({1, 0, 0}, 0.0));
    tools.push_back(beyond({0, 1, 0}, 0.0));
    tools.push_back(beyond({0.3, 0.1, 1}, 0.5));
    tools.push_back(pin({0, 0, -20}, 1.0, 40.0));
    tools.push_back(pin({1, 0, -20}, 1.0, 40.0, {0.2, 0.4, 0}));
    for (std::size_t i = 0; i < tools.size(); ++i) {
        const SolidPtr tool = renamed(std::move(tools[i]), "t");
        for (const auto& [name, whole] : wholes) {
            SCOPED_TRACE(name + ", tool " + std::to_string(i));
            expectAllAddUp(*whole, *tool);
        }
    }
}

TEST(ExactBooleanPoles, AnEdgeSmoothlyThroughAPole) {
    // An apple that is all but a ball, and a ball whose skin goes through its pole: where the two
    // meet goes on there without a corner, but not in the apple's (u, v).
    for (const double wide : {1e-4, 1e-3, 2e-3, 0.1}) {
        const SolidPtr apple = named(exact::makeTorus(geo::Frame{}, wide, 1.0));
        const Vec3 pole(0, 0, std::sqrt((1.0 - wide) * (1.0 + wide)));
        for (const double turn : {0.0, 0.5, 0.25 * kPi, 0.5 * kPi, 2.0, 1.5 * kPi}) {
            SCOPED_TRACE(testing::Message() << wide << ' ' << turn);
            geo::Frame f;
            f.origin = pole + Vec3(0.6 * std::cos(turn), 0.6 * std::sin(turn), -0.8) * 0.7;
            expectAllAddUp(*apple, *renamed(exact::makeSphere(f, 0.7), "t"));
        }
    }
}

TEST(ExactBooleanPoles, ARingThatTouchesItself) {
    // A ring as wide as its tube, whose hole is one point: it has a corner there on each side of
    // it, and its one edge goes from the one to the other, which are in one place.
    const SolidPtr ring = named(exact::makeTorus(geo::Frame{}, 4.0, 4.0));
    std::vector<SolidPtr> tools;
    for (const double at : {-2.0, -1.0, 0.0, 1.0, 3.5}) tools.push_back(beyond({0, 0, 1}, at));
    tools.push_back(beyond({1, 0, 0}, 1.0));
    tools.push_back(beyond({0.3, 0.1, 1}, 1.5));
    tools.push_back(pin({4, 0, -20}, 1.0, 40.0, {0.2, 0.4, 0}));
    for (std::size_t i = 0; i < tools.size(); ++i) {
        SCOPED_TRACE("tool " + std::to_string(i));
        expectAllAddUp(*ring, *renamed(std::move(tools[i]), "t"));
    }
}

TEST(ExactBooleanPoles, EachIsMeshedClosed) {
    const SolidPtr sphere = named(ball());
    for (const Way& way : flatWays()) {
        SCOPED_TRACE(std::string("a ball's flat, ") + way.name);
        expectAllMeshed(*sphere, *renamed(beyond(way.direction, 6.0), "k"));
    }
    const double linear = toleranceOf(*sphere, *pin({3, 0, -20}, 3.0, 40.0)).linear;
    for (const double past : {0.0, -0.5, 2.0, -1000.0}) {
        SCOPED_TRACE("a bore " + std::to_string(past) + " tolerances past a ball's pole");
        const double off = 3.0 + past * linear;
        expectAllMeshed(*sphere, *renamed(pin({off, 0, -20}, 3.0, 40.0, {0.3, 0.5, 0}), "d"));
    }
    for (const Vec3& way : {Vec3{0, 0, 1}, Vec3{1, 0, 0}, Vec3{1, 1, 1}}) {
        expectAllMeshed(*sphere, *renamed(boreAlong(way, 6.0), "d"));
    }
    const SolidPtr tip = named(cone());
    expectAllMeshed(*tip, *renamed(block({-9, -9, 7}, {9, 9, 20}), "k"));
    expectAllMeshed(*tip, *renamed(pin({0, 0, -3}, 2.0, 20.0), "d"));
    expectAllMeshed(*tip, *renamed(rod({-20, 0, 9}, {20, 0, 9}, 1.0, {0, 0, 1}), "d"));
    for (const double turn : {0.0, 0.7, 2.0}) {
        SCOPED_TRACE("a cone cut in two through its tip, " + std::to_string(turn));
        expectAllMeshed(*tip, *renamed(beyond({std::cos(turn), std::sin(turn), 0}, 0.0), "k"));
        expectAllMeshed(
            *tip,
            *renamed(beyond({std::cos(turn), std::sin(turn), 0.3}, 3.0 / std::sqrt(1.09)), "k"));
    }
    for (const SolidPtr& bore : boresTouchingTheTip()) {
        SCOPED_TRACE("a bore through a cone's tip");
        expectAllMeshed(*tip, *bore);
    }
}

}  // namespace
