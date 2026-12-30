// What the exact Boolean makes, as it is drawn: faces with holes, faces whose outline runs at a
// slant, across a seam or round a pole. Each is drawn closed, every triangle's corner on its face
// and every edge's points on its curve, as near the solid as it is asked to be.

#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <map>
#include <random>
#include <string>
#include <utility>
#include <vector>

#include "../DrawnMesh.h"
#include "ExactBooleanResults.h"
#include "horizon/geometry/MeshData.h"
#include "horizon/geometry/curves/Curve3.h"
#include "horizon/geometry/surfaces/Surface.h"
#include "horizon/math/Constants.h"
#include "horizon/math/Vec3.h"
#include "horizon/modeling/ExactBoolean.h"
#include "horizon/modeling/ExactPrimitives.h"
#include "horizon/modeling/SolidTessellator.h"
#include "horizon/modeling/TrimmedFaceMesher.h"
#include "horizon/topology/ExactTolerance.h"
#include "horizon/topology/Solid.h"

namespace {

namespace model = hz::model;
namespace topo = hz::topo;
using namespace hz::boolean_cases;
using hz::math::Vec3;
using model::BooleanType;

/// The one body of @p a and @p b by @p type.
SolidPtr made(const SolidPtr& a, const SolidPtr& b, BooleanType type) {
    BooleanResult result = model::exact::combine(*a, *b, type);
    EXPECT_EQ(result.outcome, BooleanOutcome::Made) << result.reason;
    EXPECT_EQ(result.bodies.size(), 1U);
    return result.bodies.size() == 1 ? std::move(result.bodies[0]) : nullptr;
}

/// @p perTurn chords to the turn of any arc, or a few more, and nothing farther from its face than
/// they are from an arc of the radius @p widest: as a part's drawing asks for a count.
model::MeshFineness chords(int perTurn, double widest) {
    const double off = widest * (1.0 - std::cos(hz::math::kPi / perTurn));
    return {2.01 * off, std::min(4.0 * hz::math::kPi / perTurn, hz::math::kPi)};
}

/// @p solid, whose widest round face is of the radius @p widest, drawn with @p perTurn chords.
hz::geo::MeshData drawn(const topo::Solid& solid, int perTurn, double widest) {
    std::string problem;
    auto mesh = model::SolidTessellator::tessellate(
        solid, 0.01, &problem, nullptr,
        [perTurn, widest](const topo::Face&) { return chords(perTurn, widest); });
    EXPECT_EQ(problem, "");
    return mesh;
}

/// Expects @p mesh to be @p exact drawn: closed, a triangle or more of every face, each corner on
/// its face's surface; each edge that is shown on its curve.
void expectDrawn(const hz::geo::MeshData& mesh, const topo::Solid& exact) {
    EXPECT_TRUE(hz::drawn::isClosed(mesh));
    const double within = 1e-6 * topo::exactExtent({&exact});  // a mesh is in single precision
    std::map<std::string, const topo::Face*> faces;
    for (const auto& face : exact.faces()) faces[face.topoId.tag()] = &face;
    std::map<std::string, int> triangles;
    ASSERT_EQ(mesh.triangleFaces.size(), hz::drawn::triangles(mesh));
    for (std::size_t t = 0; t < mesh.triangleFaces.size(); ++t) {
        const std::string& name = mesh.faceTags[mesh.triangleFaces[t]];
        ASSERT_EQ(faces.count(name), 1U) << name;
        ++triangles[name];
        const hz::geo::Surface& surface = *faces[name]->exactSurface;
        for (std::size_t k = 0; k < 3; ++k) {
            const Vec3 corner = hz::drawn::cornerAt(mesh, mesh.indices[3 * t + k]);
            const auto uv = surface.invert(corner);
            EXPECT_LT((surface.evaluate(uv.x, uv.y) - corner).length(), within) << name;
        }
    }
    EXPECT_EQ(triangles.size(), faces.size());
    std::map<std::string, const topo::Edge*> edges;
    for (const auto& edge : exact.edges()) edges[edge.topoId.tag()] = &edge;
    for (const auto& edge : mesh.edges) {
        ASSERT_EQ(edges.count(edge.tag), 1U) << edge.tag;
        const hz::geo::Curve3& curve = *edges[edge.tag]->exactCurve;
        for (std::size_t k = 0; k + 2 < edge.points.size(); k += 3) {
            const Vec3 at(edge.points[k], edge.points[k + 1], edge.points[k + 2]);
            EXPECT_LT((curve.evaluate(curve.closestParameter(at)) - at).length(), within)
                << edge.tag;
        }
    }
}

/// Expects @p exact, whose widest round face is of the radius @p widest, to be drawn soundly at 16,
/// 32, 64 and 128 chords a turn, its volume off by less each time, and by at least thirty times
/// less in all (64 in the limit).
void expectConverges(const topo::Solid& exact, double widest) {
    const double volume = measure(exact).volume;
    std::vector<double> off;
    for (const int perTurn : {16, 32, 64, 128}) {
        SCOPED_TRACE(perTurn);
        const auto mesh = drawn(exact, perTurn, widest);
        expectDrawn(mesh, exact);
        off.push_back(std::abs(hz::drawn::volume(mesh) - volume) / volume);
        EXPECT_LT(off.back(), 40.0 / (perTurn * perTurn));
        if (off.size() > 1) {
            EXPECT_LT(off.back(), off[off.size() - 2]);
        }
    }
    EXPECT_LT(off.back(), off.front() / 30.0);
}

}  // namespace

// A rod with a hole drilled across it, its side one face with two holes; and one drilled through
// the side's seam, which the side is given elsewhere.
TEST(DrawnBooleans, ADrilledRod) {
    const SolidPtr shaft = renamed(rod({0, 0, 0}, {0, 0, 20}, 5, {1, 0, 0}), "rod");
    for (const Vec3 way : {Vec3(0, 1, 0), Vec3(1, 0, 0), Vec3(0.3, 1, 0.2)}) {
        SCOPED_TRACE(way.x);
        const Vec3 at(0, 0, 10);
        const SolidPtr drill = renamed(rod(at - way * 8.0, at + way * 8.0, 2, {0, 0, 1}), "drill");
        const SolidPtr drilled = made(shaft, drill, BooleanType::Subtract);
        ASSERT_NE(drilled, nullptr);
        expectConverges(*drilled, 5);
    }
}

// A rod cut off at a slant: its side ends in an ellipse, no rectangle of its (u, v).
TEST(DrawnBooleans, ASlantedCut) {
    const SolidPtr shaft = renamed(rod({0, 0, 0}, {0, 0, 20}, 5, {1, 0, 0}), "rod");
    for (const Vec3 seam : {Vec3(1, 0, 0), Vec3(0, 1, 0), Vec3(-1, 0.4, 0)}) {
        hz::geo::Frame frame = hz::geo::Frame::fromAxis({0, 0, 14}, {0.6, 0.0, 0.8}, seam);
        frame.origin = frame.origin - frame.x * 15.0 - frame.y * 15.0;
        const SolidPtr knife = renamed(model::exact::makeBox(frame, 30, 30, 30), "knife");
        const SolidPtr cut = made(shaft, knife, BooleanType::Subtract);
        ASSERT_NE(cut, nullptr);
        expectConverges(*cut, 5);
    }
}

// A ball with a bore through its middle, one past its middle, and one through its poles.
TEST(DrawnBooleans, ABallWithABore) {
    const SolidPtr ball = renamed(model::exact::makeSphere(frameAt({0, 0, 0}), 6), "ball");
    const SolidPtr across = renamed(rod({-9, 0, 0}, {9, 0, 0}, 2, {0, 0, 1}), "bore");
    const SolidPtr aside = renamed(rod({-9, 2.5, 1}, {9, 2.5, 1}, 2, {0, 0, 1}), "bore");
    const SolidPtr down = renamed(rod({0, 0, -9}, {0, 0, 9}, 2, {1, 0, 0}), "bore");
    const SolidPtr leaning = renamed(rod({0.5, 0, -9}, {-0.5, 0.3, 9}, 2, {1, 0, 0}), "bore");
    for (const SolidPtr* bore : {&across, &aside, &down, &leaning}) {
        SCOPED_TRACE(bore - &across);
        const SolidPtr bored = made(ball, *bore, BooleanType::Subtract);
        ASSERT_NE(bored, nullptr);
        expectConverges(*bored, 6);
    }
}

// A ring bored through its tube, from above and from the side.
TEST(DrawnBooleans, ARingWithABore) {
    const SolidPtr ring = renamed(model::exact::makeTorus(frameAt({0, 0, 0}), 10, 3), "ring");
    const SolidPtr above = renamed(rod({0, 10, -5}, {0, 10, 5}, 1.2, {1, 0, 0}), "bore");
    const SolidPtr seam = renamed(rod({10, 0, -5}, {10, 0, 5}, 1.2, {1, 0, 0}), "bore");
    const SolidPtr side = renamed(rod({0, 5, 0}, {0, 15, 0}, 1.2, {1, 0, 0}), "bore");
    for (const SolidPtr* bore : {&above, &seam, &side}) {
        const SolidPtr bored = made(ring, *bore, BooleanType::Subtract);
        ASSERT_NE(bored, nullptr);
        expectConverges(*bored, 13);
    }
}

// A cone whose tip is cut off, square and at a slant, and one bored beside its tip, which keeps it.
TEST(DrawnBooleans, AConeWithoutItsTip) {
    const SolidPtr cone = renamed(model::exact::makeCone(frameAt({0, 0, 0}), 6, 0, 10), "cone");
    const SolidPtr square = renamed(block({-10, -10, 7}, {10, 10, 20}), "knife");
    hz::geo::Frame frame = hz::geo::Frame::fromAxis({0, 0, 7}, {0.4, 0.1, 1.0}, {1, 0, 0});
    frame.origin = frame.origin - frame.x * 15.0 - frame.y * 15.0;
    const SolidPtr slanted = renamed(model::exact::makeBox(frame, 30, 30, 30), "knife");
    const SolidPtr beside = renamed(rod({3, 0, -1}, {3, 0, 11}, 1, {1, 0, 0}), "bore");
    for (const SolidPtr* tool : {&square, &slanted, &beside}) {
        const SolidPtr cut = made(cone, *tool, BooleanType::Subtract);
        ASSERT_NE(cut, nullptr);
        expectConverges(*cut, 6);
    }
}

// Each face is as fine as is asked of it, whatever is asked of the others, and an edge as the finer
// of its two faces.
TEST(DrawnBooleans, EachFaceAtItsOwnFineness) {
    const SolidPtr shaft = renamed(rod({0, 0, 0}, {0, 0, 20}, 5, {1, 0, 0}), "rod");
    const SolidPtr peg = renamed(rod({0, 0, 10}, {12, 0, 10}, 2, {0, 0, 1}), "pin");
    const SolidPtr both = made(shaft, peg, BooleanType::Union);
    ASSERT_NE(both, nullptr);
    const auto fine = model::SolidTessellator::tessellate(
        *both, 0.01, nullptr, nullptr, [](const topo::Face& face) {
            return chords(face.topoId.tag().rfind("pin/", 0) == 0 ? 64 : 16, 5);
        });
    expectDrawn(fine, *both);
    // No fewer than asked, and not twice as many.
    const auto near = [](const hz::geo::MeshData& mesh, const std::string& edge,
                         std::size_t count) {
        const std::size_t chords = hz::drawn::chordsOf(mesh, edge);
        EXPECT_GE(chords, count) << edge;
        EXPECT_LT(chords, 2 * count) << edge;
    };
    near(fine, "rod/edge:bottom|side", 16);
    near(fine, "rod/edge:side|top", 16);
    near(fine, "pin/edge:side|top", 64);
    EXPECT_GE(hz::drawn::chordsOf(fine, "edge:pin/side|rod/side"), 64U);
    const auto coarse = drawn(*both, 16, 5);
    near(coarse, "pin/edge:side|top", 16);
    EXPECT_LT(hz::drawn::triangles(coarse), hz::drawn::triangles(fine) / 2);
}

// Shapes of the exact Boolean's own random tests that were once hard to cut into triangles: curves
// that touch a face's seam, another edge or themselves without crossing, edges that leave a corner
// the same way, a corner a hair from a seam's end, a curve that runs round a pole.
TEST(DrawnBooleans, EdgesThatTouchAreDrawnAbreast) {
    struct Case {
        const char* what;
        bool onGrid;
        unsigned seed;
        int perTurn;
        std::size_t most;  ///< triangles of any body
    };
    const std::vector<Case> cases = {
        {"a curve grazes a seam", true, 356, 16, 1500},
        {"a corner by a seam's end", true, 2783, 64, 11000},
        {"a curve touches itself on a seam", true, 4283, 8, 400},
        {"the same, of higher order", true, 11209, 16, 2000},
        {"two edges leave a corner alike", true, 4656, 32, 750},
        {"edges run together to a corner", true, 7196, 8, 700},
        {"the same, finer", true, 5973, 32, 750},
        {"the same, coarser", true, 10488, 16, 200},
        {"the same, between close corners", true, 1767, 64, 1100},
        {"a sliver as flat as the tolerance", true, 9134, 12, 200},
        {"the same, on a tilted pair", false, 7274, 8, 250},
        {"a curve's (u, v) has a tiny gap", false, 7543, 8, 120},
        {"a corner on another chord", false, 11548, 24, 400},
    };
    for (const Case& c : cases) {
        SCOPED_TRACE(c.what);
        std::mt19937 rng(c.seed);
        const ShapePair pair = c.onGrid ? pairOnGrid(rng) : randomPair(rng);
        const SolidPtr a = renamed(pair.a.made(), "a");
        const SolidPtr b = renamed(pair.b.made(), "b");
        for (const BooleanType type :
             {BooleanType::Union, BooleanType::Subtract, BooleanType::Intersect}) {
            const BooleanResult result = model::exact::combine(*a, *b, type);
            for (const auto& body : result.bodies) {
                const auto mesh = drawn(*body, c.perTurn, 0.5 * topo::exactExtent({body.get()}));
                expectDrawn(mesh, *body);
                EXPECT_LT(hz::drawn::triangles(mesh), c.most);
                const double exact = measure(*body).volume;
                EXPECT_NEAR(hz::drawn::volume(mesh), exact, 0.4 * exact);
            }
        }
    }
}

// A hole at a slant that comes out through one side of a block, its rim one edge that ends where it
// starts. Its place in the side's (u, v) does not keep step with its place in space, and a point by
// its end was taken for one by its start, a turn away: such an outline crossed itself however
// finely it was drawn.
TEST(DrawnBooleans, ASlantedHolesRimEndsWhereItStarts) {
    struct Hole {
        Vec3 at, along, seam;
        double radius;
    };
    const SolidPtr block = renamed(hz::boolean_cases::block({0, 0, 0}, {10, 10, 10}), "block");
    for (const Hole& hole : {Hole{{6, 1, 4}, {-3, -2, 3}, {-1, -2, 2}, 2.0},
                             Hole{{9, 9, 3}, {-1, 1, 3}, {0, -2, 0}, 1.0},
                             Hole{{1, 8, 2}, {-1, -1, 1}, {-2, -1, 2}, 2.0},
                             Hole{{5, 1, 5}, {3, -2, 3}, {-1, 2, 0}, 1.5}}) {
        const SolidPtr drill = renamed(
            rod(hole.at - hole.along * 20.0, hole.at + hole.along * 20.0, hole.radius, hole.seam),
            "drill");
        const SolidPtr bored = made(block, drill, BooleanType::Subtract);
        ASSERT_NE(bored, nullptr);
        for (const int perTurn : {8, 16, 32}) {
            SCOPED_TRACE(perTurn);
            const auto mesh = drawn(*bored, perTurn, hole.radius);
            expectDrawn(mesh, *bored);
            EXPECT_LT(hz::drawn::triangles(mesh), 1000U);
        }
    }
}

// A pocket at a round rim, a hair from it or touching it: at 32 chords to the turn those of the
// disc's side run nearer the middle than the pocket's wall.
TEST(DrawnBooleans, APocketAtARimIsDrawnClosed) {
    const SolidPtr disc = renamed(rod({0, 0, 0}, {0, 0, 10}, 100.0, {1, 0, 0}), "disc");
    for (const double wall : {0.3, 0.01, 0.0}) {
        SCOPED_TRACE(wall);
        const double out = 95.0 - wall;
        const Vec3 at(out * 0.6, out * 0.8, 0);
        const SolidPtr bored = made(
            disc, renamed(rod(at + Vec3(0, 0, 5), at + Vec3(0, 0, 11), 5.0, {1, 0, 0}), "bore"),
            BooleanType::Subtract);
        ASSERT_NE(bored, nullptr);
        const auto mesh = drawn(*bored, 32, 100);
        expectDrawn(mesh, *bored);
        const double volume = measure(*bored).volume;
        EXPECT_NEAR(hz::drawn::volume(mesh), volume, 0.007 * volume);
        EXPECT_LT(hz::drawn::triangles(mesh), 2000U);
    }
}
