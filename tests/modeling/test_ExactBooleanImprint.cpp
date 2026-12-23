// The exact Boolean's second step (stage 5, Task 2): each place where one solid's corners and
// edges meet the other is one shared vertex, and every edge through it is cut there.

#include <gtest/gtest.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <random>
#include <string>
#include <utility>
#include <vector>

#include "ExactBooleanCases.h"
#include "exactboolean/Imprint.h"
#include "exactboolean/Operand.h"
#include "exactboolean/Places.h"
#include "exactboolean/Probe.h"
#include "horizon/geometry/curves/Curve2D.h"
#include "horizon/geometry/surfaces/Surface.h"
#include "horizon/math/ModelTolerance.h"
#include "horizon/math/Vec2.h"
#include "horizon/math/Vec3.h"
#include "horizon/topology/Solid.h"

namespace {

namespace exact = hz::model::exact;
using namespace hz::boolean_cases;
using hz::math::ModelTolerance;
using hz::math::Vec2;
using hz::math::Vec3;

/// Two solids imprinted on one another.
struct Imprinted {
    SolidPtr a, b;
    ModelTolerance tolerance;
    exact::Operand first, second;
    exact::Imprint imprint;

    Imprinted(SolidPtr one, SolidPtr two)
        : a(std::move(one)), b(std::move(two)), tolerance(toleranceOf(*a, *b)) {
        first = exact::prepare(*a, tolerance);
        second = exact::prepare(*b, tolerance);
        EXPECT_EQ(first.problem, "");
        EXPECT_EQ(second.problem, "");
        imprint = exact::imprint(first, second, tolerance);
    }
    const exact::Operand& solid(int s) const { return s == exact::kFirst ? first : second; }

    /// The shared vertices that are no corner of either solid.
    std::vector<int> made() const {
        std::vector<int> found;
        for (int v = 0; v < static_cast<int>(imprint.vertices.size()); ++v) {
            bool corner = false;
            for (const int s : {exact::kFirst, exact::kSecond}) {
                const auto& own = imprint.vertexOf[static_cast<std::size_t>(s)];
                corner = corner || std::find(own.begin(), own.end(), v) != own.end();
            }
            if (!corner) found.push_back(v);
        }
        return found;
    }
    /// How many shared vertices lie within @p within of @p p.
    int at(const Vec3& p, double within) const {
        return static_cast<int>(std::count_if(
            imprint.vertices.begin(), imprint.vertices.end(),
            [&](const exact::SharedVertex& v) { return (v.point - p).length() <= within; }));
    }
    /// How many of solid @p s's edges are in @p pieces pieces.
    int cutInto(int s, std::size_t pieces) const {
        const auto& of = imprint.piecesOf[static_cast<std::size_t>(s)];
        return static_cast<int>(
            std::count_if(of.begin(), of.end(), [&](const auto& p) { return p.size() == pieces; }));
    }
    /// How many pieces both solids have.
    int shared() const {
        return static_cast<int>(
            std::count_if(imprint.pieces.begin(), imprint.pieces.end(),
                          [](const auto& p) { return !p.of[0].empty() && !p.of[1].empty(); }));
    }
};

/// What holds of every imprint: each edge is covered by its pieces from end to end, each piece
/// ends at its vertices, and each vertex is as near as it says to every edge and face it is on.
void expectSound(const Imprinted& got) {
    const exact::Imprint& im = got.imprint;
    ASSERT_EQ(im.problem, "");
    const auto reach = [&](double a, double b = 0.0) {
        return exact::reachOf(got.tolerance, a, b) * (1.0 + 1e-9);
    };
    for (const int s : {exact::kFirst, exact::kSecond}) {
        const auto side = static_cast<std::size_t>(s);
        const exact::Operand& solid = got.solid(s);
        ASSERT_EQ(im.piecesOf[side].size(), solid.edges.size());
        for (std::size_t e = 0; e < solid.edges.size(); ++e) {
            const exact::EdgeDomain& edge = solid.edges[e];
            const std::vector<int>& pieces = im.piecesOf[side][e];
            ASSERT_FALSE(pieces.empty());
            double covered = 0.0;
            for (const int p : pieces) {
                const exact::EdgePiece& piece = im.pieces[static_cast<std::size_t>(p)];
                EXPECT_LT(piece.t0, piece.t1);
                const Vec3 start = piece.curve->evaluate(piece.t0);
                const Vec3 end = piece.curve->evaluate(piece.t1);
                const exact::SharedVertex& v = im.vertices[static_cast<std::size_t>(piece.start)];
                const exact::SharedVertex& w = im.vertices[static_cast<std::size_t>(piece.end)];
                EXPECT_LE((start - v.point).length(), reach(v.tolerance, piece.tolerance));
                EXPECT_LE((end - w.point).length(), reach(w.tolerance, piece.tolerance));
                // Its middle is on this edge, whichever edge's curve it has.
                const Vec3 middle = piece.curve->evaluate(0.5 * (piece.t0 + piece.t1));
                EXPECT_LE(
                    exact::nearestOn(*edge.edge->exactCurve, edge.lo, edge.hi, middle).distance,
                    reach(piece.tolerance));
                double length = 0.0;
                for (int i = 0; i < 64; ++i) {
                    const auto along = [&](int k) {
                        return piece.curve->evaluate(piece.t0 + (piece.t1 - piece.t0) * k / 64.0);
                    };
                    length += (along(i + 1) - along(i)).length();
                }
                covered += length;
            }
            double whole = 0.0;
            for (int i = 0; i < 4096; ++i) {
                const auto along = [&](int k) {
                    return edge.edge->exactCurve->evaluate(edge.lo +
                                                           (edge.hi - edge.lo) * k / 4096.0);
                };
                whole += (along(i + 1) - along(i)).length();
            }
            EXPECT_NEAR(covered, whole, 2e-3 * whole);
        }
        for (std::size_t f = 0; f < solid.faces.size(); ++f) {
            const hz::geo::Surface& surface = *solid.faces[f].face->exactSurface;
            for (const auto* list : {&im.onEdgesOf[side][f], &im.insideOf[side][f]}) {
                for (const int v : *list) {
                    const exact::SharedVertex& vertex = im.vertices[static_cast<std::size_t>(v)];
                    const Vec2 uv = surface.invert(vertex.point);
                    EXPECT_LE((surface.evaluate(uv.x, uv.y) - vertex.point).length(),
                              reach(vertex.tolerance));
                }
            }
        }
    }
    // No two vertices in one place.
    for (std::size_t i = 0; i < im.vertices.size(); ++i) {
        for (std::size_t j = i + 1; j < im.vertices.size(); ++j) {
            EXPECT_GT((im.vertices[i].point - im.vertices[j].point).length(),
                      got.tolerance.linear * 0.5)
                << i << " and " << j;
        }
    }
    for (const exact::EdgePiece& piece : im.pieces) {
        for (const exact::LyingOn& on : piece.lyingOn) {
            const hz::geo::Surface& surface =
                *got.solid(on.solid).faces[on.face].face->exactSurface;
            for (const double part : {0.0, 0.3, 1.0}) {
                const Vec2 uv = on.course.curve->evaluate(on.course.start +
                                                          part * (on.course.end - on.course.start));
                EXPECT_LE(
                    exact::nearestOn(*piece.curve, piece.t0, piece.t1, surface.evaluate(uv.x, uv.y))
                        .distance,
                    reach(piece.tolerance));
            }
        }
    }
}

/// That no meeting was missed: a piece does not change sides of the other solid along its way, and
/// is on its skin just where it says so.
void expectComplete(const Imprinted& got) {
    const exact::Imprint& im = got.imprint;
    for (std::size_t k = 0; k < im.pieces.size(); ++k) {
        const exact::EdgePiece& piece = im.pieces[k];
        for (const int s : {exact::kFirst, exact::kSecond}) {
            if (piece.of[static_cast<std::size_t>(s)].empty()) continue;
            const bool on =
                !piece.of[static_cast<std::size_t>(1 - s)].empty() || !piece.lyingOn.empty();
            exact::Where side = exact::Where::On;
            for (const double part : {0.07, 0.31, 0.5, 0.74, 0.93}) {
                const Vec3 p = piece.curve->evaluate(piece.t0 + part * (piece.t1 - piece.t0));
                const exact::Probed probed =
                    exact::pointInSolid(got.solid(1 - s), p, got.tolerance);
                ASSERT_EQ(probed.problem, "");
                if (on) {
                    EXPECT_EQ(probed.where, exact::Where::On) << "piece " << k << " at " << part;
                    continue;
                }
                // Touching the skin in passing is no change of side.
                if (probed.where == exact::Where::On) continue;
                if (side == exact::Where::On) side = probed.where;
                EXPECT_EQ(probed.where, side) << "piece " << k << " of solid " << s << " at "
                                              << part << ": " << p.x << " " << p.y << " " << p.z;
            }
            if (!on) {
                EXPECT_NE(side, exact::Where::On) << "piece " << k << " never leaves the skin";
            }
        }
    }
}

}  // namespace

TEST(ExactBooleanImprint, TwoBoxesCornerThroughCorner) {
    const Imprinted got(block({0, 0, 0}, {10, 10, 10}), block({5, 5, 5}, {15, 15, 15}));
    expectSound(got);
    ASSERT_EQ(got.made().size(), 6u);
    for (const Vec3& p : {Vec3(10, 5, 5), Vec3(5, 10, 5), Vec3(5, 5, 10), Vec3(5, 10, 10),
                          Vec3(10, 5, 10), Vec3(10, 10, 5)}) {
        EXPECT_EQ(got.at(p, 1e-12 * 26.0), 1) << p.x << " " << p.y << " " << p.z;
    }
    for (const int s : {exact::kFirst, exact::kSecond}) {
        EXPECT_EQ(got.cutInto(s, 1), 9);
        EXPECT_EQ(got.cutInto(s, 2), 3);
        // Each new place is on one edge of one box and inside one face of the other.
        std::size_t inside = 0;
        for (const auto& f : got.imprint.insideOf[static_cast<std::size_t>(s)]) inside += f.size();
        EXPECT_EQ(inside, 3u);
    }
    EXPECT_EQ(got.shared(), 0);
    EXPECT_EQ(got.imprint.pieces.size(), 30u);
}

// Several pairs of entities find each of these places; it is made once.
TEST(ExactBooleanImprint, APlaceIsOneVertex) {
    {
        SCOPED_TRACE("an edge of the second through a corner of the first");
        // The second's upright edge at x = y = 10 is the first's; its bottom edges pass by. Turned
        // so that only its upright edge touches the first's top corner.
        const Imprinted got(block({0, 0, 0}, {10, 10, 10}),
                            prism({{10, 10}, {17, 13}, {13, 17}}, 5.0, 10.0));
        expectSound(got);
        EXPECT_EQ(got.at({10, 10, 10}, 1e-9), 1);
        EXPECT_EQ(got.at({10, 10, 5}, 1e-9), 1);
        EXPECT_TRUE(got.made().empty());
        EXPECT_EQ(got.shared(), 1) << "from the second's foot to the first's top";
    }
    {
        SCOPED_TRACE("an edge of the second through an edge of the first");
        // A blade whose upright edge at (10, 5) runs through the first's top edge.
        const Imprinted got(block({0, 0, 0}, {10, 10, 10}),
                            prism({{10, 5}, {16, 3}, {16, 7}}, 5.0, 10.0));
        expectSound(got);
        EXPECT_EQ(got.at({10, 5, 10}, 1e-9), 1);
        EXPECT_EQ(got.made().size(), 1u);
        // Below there the blade's edge runs along the first's side.
        int along = 0;
        for (const auto& piece : got.imprint.pieces)
            along += static_cast<int>(piece.lyingOn.size());
        EXPECT_EQ(along, 1);
    }
    {
        SCOPED_TRACE("a corner of the second on a face of the first");
        const Vec3 tip(4, 6, 10);
        const hz::geo::Frame f = hz::geo::Frame::fromAxis(tip, {0.2, 0.3, 0.9}, {1, 0, 0});
        const Imprinted got(block({0, 0, 0}, {10, 10, 10}), exact::makeBox(f, 3, 4, 5));
        expectSound(got);
        EXPECT_EQ(got.at(tip, 1e-9), 1);
        std::size_t inside = 0;
        for (const auto& on : got.imprint.insideOf[exact::kFirst]) {
            inside += static_cast<std::size_t>(
                std::count(on.begin(), on.end(), got.imprint.vertexOf[exact::kSecond][0]));
        }
        EXPECT_EQ(inside, 1u);
    }
    {
        SCOPED_TRACE("a corner of each in one place, the boxes turned from one another");
        const hz::geo::Frame f = hz::geo::Frame::fromAxis({10, 10, 10}, {0.3, 0.2, 0.9}, {1, 0, 0});
        const Imprinted got(block({0, 0, 0}, {10, 10, 10}), exact::makeBox(f, 3, 4, 5));
        expectSound(got);
        EXPECT_EQ(got.at({10, 10, 10}, 1e-9), 1);
        EXPECT_EQ(got.imprint.vertices.size() - got.made().size(), 15u);
    }
}

// A blade's two edges are less than a tolerance apart where a block cuts it, twenty tolerances
// from its tip: that is one place, and the tip another.
TEST(ExactBooleanImprint, TwoEdgesInOnePlaceMakeOneVertex) {
    const double cut = 20.0 * ModelTolerance::forExtent(std::sqrt(3.0) * 10.0).linear;
    for (const double foot : {10.0, 5.0}) {
        SCOPED_TRACE(foot == 10.0 ? "across the block's edge" : "through the block's face");
        const Imprinted got(prism({{0, 0}, {10, -0.05}, {10, 0.05}}, 0.0, 10.0),
                            block({cut, -1, foot}, {5, 1, 12}));
        ASSERT_EQ(got.imprint.problem, "");
        const double near = got.tolerance.linear;
        EXPECT_EQ(got.at({cut, 0, 10}, near), 1);
        EXPECT_EQ(got.at({0, 0, 10}, near), 1);
        expectSound(got);
    }
}

// A corner that is only known to a thousandth meets what is within a thousandth of it.
TEST(ExactBooleanImprint, ACornersOwnToleranceCounts) {
    const double off = 5e-4;
    // A cube standing on its corner @p tip, all of it in the direction @p away from there.
    const auto standing = [](const Vec3& tip, const Vec3& away, double tolerance) {
        const Vec3 d = away.normalized();
        const Vec3 p = d.cross({0, 1, 0}).normalized();
        const Vec3 q = d.cross(p);
        const auto side = [&](double turn) {
            return d * std::sqrt(1.0 / 3.0) +
                   (p * std::cos(turn) + q * std::sin(turn)) * std::sqrt(2.0 / 3.0);
        };
        SolidPtr box = exact::makeBox(
            hz::geo::Frame::fromAxis(tip, side(0.3), side(0.3 + 2.0 * kPi / 3.0)), 1, 1, 1);
        for (hz::topo::Vertex& v : box->vertices()) {
            if ((v.point - tip).length() < 1e-9) v.tolerance = tolerance;
        }
        return box;
    };
    for (const double tolerance : {0.0, 1e-3}) {
        const bool meets = tolerance > off;
        SCOPED_TRACE(meets ? "within it" : "with none of its own");
        const auto corner = [](const Imprinted& got) {
            const auto& own = got.imprint.vertexOf[exact::kSecond];
            for (const int v : own) {
                if (got.imprint.vertices[static_cast<std::size_t>(v)].tolerance >= 1e-3) return v;
            }
            return -1;
        };
        const Imprinted edge(block({0, 0, 0}, {10, 10, 10}),
                             standing({10 + 0.8 * off, 4, 10 + 0.6 * off}, {1, 0, 1}, tolerance));
        ASSERT_EQ(edge.imprint.problem, "");
        EXPECT_EQ(edge.cutInto(exact::kFirst, 2), meets ? 1 : 0);
        EXPECT_TRUE(edge.made().empty());

        const Imprinted face(block({0, 0, 0}, {10, 10, 10}),
                             standing({5, 4, 10 + off}, {0, 0, 1}, tolerance));
        ASSERT_EQ(face.imprint.problem, "");
        EXPECT_TRUE(face.made().empty());
        std::vector<int> inside;
        for (const auto& f : face.imprint.insideOf[exact::kFirst]) {
            inside.insert(inside.end(), f.begin(), f.end());
        }
        EXPECT_EQ(inside, meets ? std::vector<int>{corner(face)} : std::vector<int>{});
    }
}

TEST(ExactBooleanImprint, EdgesThatCoincide) {
    {
        SCOPED_TRACE("half an edge");
        const Imprinted got(block({0, 0, 0}, {10, 10, 10}), block({10, 10, 5}, {20, 20, 15}));
        expectSound(got);
        EXPECT_EQ(got.shared(), 1);
        EXPECT_EQ(got.cutInto(exact::kFirst, 2), 1);
        EXPECT_EQ(got.cutInto(exact::kSecond, 2), 1);
        EXPECT_TRUE(got.made().empty());
    }
    {
        SCOPED_TRACE("a whole edge");
        const Imprinted got(block({0, 0, 0}, {10, 10, 10}), block({10, 10, 0}, {20, 20, 10}));
        expectSound(got);
        EXPECT_EQ(got.shared(), 1);
        EXPECT_EQ(got.imprint.pieces.size(), 23u);
        EXPECT_EQ(got.imprint.vertices.size(), 14u);
    }
    {
        SCOPED_TRACE("a whole face, flush: four edges and four corners");
        const Imprinted got(block({0, 0, 0}, {10, 10, 10}), block({10, 0, 0}, {20, 10, 10}));
        expectSound(got);
        EXPECT_EQ(got.shared(), 4);
        EXPECT_EQ(got.imprint.pieces.size(), 20u);
        EXPECT_EQ(got.imprint.vertices.size(), 12u);
    }
    {
        SCOPED_TRACE("an edge and a corner");
        const Imprinted got(block({0, 0, 0}, {10, 10, 10}), block({10, 10, 3}, {20, 20, 10}));
        expectSound(got);
        EXPECT_EQ(got.shared(), 1);
        EXPECT_EQ(got.cutInto(exact::kFirst, 2), 1);
        EXPECT_EQ(got.cutInto(exact::kSecond, 1), 12);
        EXPECT_EQ(got.imprint.vertices.size(), 15u);
    }
    {
        SCOPED_TRACE("two rims, their seams a quarter turn apart");
        const Imprinted got(pin({0, 0, 0}, 5, 10), pin({0, 0, 10}, 5, 10, {0, 1, 0}));
        expectSound(got);
        EXPECT_EQ(got.shared(), 2);
        EXPECT_EQ(got.imprint.vertices.size(), 4u);
        EXPECT_EQ(got.cutInto(exact::kFirst, 2), 1);
        EXPECT_EQ(got.cutInto(exact::kSecond, 2), 1);
    }
    {
        SCOPED_TRACE("two rims, their seams together");
        const Imprinted got(pin({0, 0, 0}, 5, 10), pin({0, 0, 10}, 5, 10));
        expectSound(got);
        EXPECT_EQ(got.shared(), 1);
        EXPECT_EQ(got.imprint.vertices.size(), 3u);
        EXPECT_EQ(got.imprint.pieces.size(), 5u);
    }
}

TEST(ExactBooleanImprint, AnEdgeLyingOnAFace) {
    const Imprinted got(block({0, 0, 0}, {20, 20, 10}), block({5, 5, 10}, {15, 15, 20}));
    expectSound(got);
    EXPECT_TRUE(got.made().empty());
    EXPECT_EQ(got.shared(), 0);
    int along = 0;
    for (const auto& piece : got.imprint.pieces) {
        for (const auto& on : piece.lyingOn) {
            ++along;
            EXPECT_EQ(on.solid, exact::kFirst);
            EXPECT_EQ(exact::nameOf(*got.first.faces[on.face].face), "box/top");
            EXPECT_LT(on.course.deviation, 1e-12);
            EXPECT_EQ(on.course.problem, "");
        }
    }
    EXPECT_EQ(along, 4);
    std::size_t inside = 0;
    for (const auto& f : got.imprint.insideOf[exact::kFirst]) inside += f.size();
    EXPECT_EQ(inside, 4u);
}

TEST(ExactBooleanImprint, CirclesAndSeams) {
    {
        SCOPED_TRACE("a pin through a plate: only its seam meets the plate's faces");
        const Imprinted got(block({0, 0, 0}, {20, 20, 10}), pin({10, 10, -5}, 4, 20));
        expectSound(got);
        EXPECT_EQ(got.made().size(), 2u);
        EXPECT_EQ(got.at({14, 10, 0}, 1e-12), 1);
        EXPECT_EQ(got.at({14, 10, 10}, 1e-12), 1);
        EXPECT_EQ(got.cutInto(exact::kFirst, 1), 12);
        EXPECT_EQ(got.cutInto(exact::kSecond, 1), 2) << "its rims";
        EXPECT_EQ(got.cutInto(exact::kSecond, 3), 1) << "its seam";
    }
    {
        SCOPED_TRACE("a rod whose rim runs through a crossing rod");
        // The second's far rim is the circle x = 4.5, y^2 + z^2 = 9: it crosses the first's side,
        // x^2 + y^2 = 25, at y^2 = 25 - 20.25.
        const Imprinted got(pin({0, 0, -10}, 5, 20), rod({-20, 0, 0}, {4.5, 0, 0}, 3, {0, 0, 1}));
        expectSound(got);
        const double y = std::sqrt(25.0 - 20.25);
        const double z = std::sqrt(9.0 - y * y);
        for (const double up : {z, -z}) {
            for (const double side : {y, -y}) {
                EXPECT_EQ(got.at({4.5, side, up}, 1e-11), 1) << side << " " << up;
            }
        }
        // The first's seam, at (5, 0), is past the rim; the second's, at (x, 0, 3), goes in.
        EXPECT_EQ(got.at({-5, 0, 3}, 1e-11), 1);
        EXPECT_EQ(got.made().size(), 5u);
    }
    {
        SCOPED_TRACE("a ball resting on a plate: it touches at its pole");
        const Imprinted got(block({0, 0, 0}, {20, 20, 10}),
                            exact::makeSphere(frameAt({10, 10, 14}), 4));
        expectSound(got);
        EXPECT_TRUE(got.made().empty());
        EXPECT_EQ(got.at({10, 10, 10}, 1e-12), 1);
    }
}

TEST(ExactBooleanImprint, TolerancesHold) {
    std::mt19937 rng(20261223);
    int met = 0;
    for (int i = 0; i < 500; ++i) {
        const auto ka = static_cast<unsigned>(rng() % 7);
        const auto kb = static_cast<unsigned>(rng() % 7);
        SCOPED_TRACE("pair " + std::to_string(i) + ": " + primitiveName(ka) + " and " +
                     primitiveName(kb));
        SolidPtr a = randomPrimitive(rng, ka, 10.0, 2.0);
        SolidPtr b = randomPrimitive(rng, kb, 10.0, 4.0);
        ASSERT_NE(a, nullptr);
        ASSERT_NE(b, nullptr);
        const Imprinted got(std::move(a), std::move(b));
        expectSound(got);
        expectComplete(got);
        met += got.made().empty() ? 0 : 1;
        if (HasFailure()) break;
    }
    EXPECT_GT(met, 300);
}

// Solids on a grid meet corner on corner, edge along edge and face on face, in every mixture.
TEST(ExactBooleanImprint, SolidsOnAGrid) {
    std::mt19937 rng(20261224);
    int shared = 0;
    int lying = 0;
    int failed = 0;
    for (int i = 0; i < 1500 && failed < 5; ++i) {
        SCOPED_TRACE("pair " + std::to_string(i));
        SolidPtr a = gridSolid(rng);
        SolidPtr b = gridSolid(rng);
        const Imprinted got(std::move(a), std::move(b));
        expectSound(got);
        if (got.imprint.problem.empty()) expectComplete(got);
        shared += got.shared() > 0 ? 1 : 0;
        lying += std::any_of(got.imprint.pieces.begin(), got.imprint.pieces.end(),
                             [](const auto& p) { return !p.lyingOn.empty(); })
                     ? 1
                     : 0;
        failed += HasFailure() ? 1 : 0;
    }
    EXPECT_GT(shared, 100);
    EXPECT_GT(lying, 300);
}

// The same standing askew, a third of a hundredth of a millimetre to forty metres in size, and one
// of the two moved by up to seven tenths of the tolerance: they meet as they would without that.
TEST(ExactBooleanImprint, SolidsNearlyOnAGrid) {
    std::mt19937 rng(20261225);
    for (const double unit : {1e-3, 1.0, 1e4}) {
        for (int i = 0; i < 250; ++i) {
            SCOPED_TRACE("unit " + std::to_string(unit) + ", pair " + std::to_string(i));
            const hz::geo::Frame f = randomFrame(rng, 3.0 * unit);
            const Vec3 way = randomDirection(rng);
            const double part = uniform(rng, 0.0, 0.7);
            SolidPtr a = gridSolid(rng, f, unit);
            const std::mt19937 before = rng;
            const double linear = toleranceOf(*a, *gridSolid(rng, f, unit)).linear;
            rng = before;
            const Imprinted got(std::move(a), gridSolid(rng, f, unit, way * (part * linear)));
            expectSound(got);
            if (got.imprint.problem.empty()) expectComplete(got);
            if (HasFailure()) return;
        }
    }
}

// What a vertex grew to reach is within its reach however rounding falls when it is measured
// again: a hair farther or nearer is the same place.
TEST(ExactBooleanImprint, AVertexReachesWhatItGrewForWhateverTheRounding) {
    const SolidPtr a = exact::makeBox(hz::geo::Frame{}, 2, 2, 2);
    const SolidPtr b = exact::makeBox(hz::geo::Frame{}, 1, 1, 1);
    const ModelTolerance tolerance = toleranceOf(*a, *b);
    const exact::Operand first = exact::prepare(*a, tolerance);
    const exact::Operand second = exact::prepare(*b, tolerance);
    std::mt19937 rng(20261223);
    for (int i = 0; i < 200; ++i) {
        std::vector<exact::SharedVertex> vertices;
        exact::Places places(vertices, first, second, tolerance);
        const Vec3 at(uniform(rng, -1, 1), uniform(rng, -1, 1), uniform(rng, -1, 1));
        const Vec3 off(uniform(rng, -1, 1), uniform(rng, -1, 1), uniform(rng, -1, 1));
        const Vec3 beside = at + off * (3.0 * tolerance.linear / off.length());
        const int v = places.add(at, 0.0);
        places.grow(v, (beside - at).length());
        EXPECT_EQ(places.near(beside + off * 1e-15, 0.0), v);
        EXPECT_EQ(places.near(beside, 0.0), v);
        // And no more than that.
        EXPECT_EQ(places.near(beside + off * (0.1 * tolerance.linear / off.length()), 0.0), -1);
    }
}

// A wedge's ridge eight tenths of a tolerance off a face, and as far inside the face's border:
// within the tolerance of the face and of where the border runs on it, and not of the border's own
// edge.
TEST(ExactBooleanImprint, AnEdgeTooCloseToABorderIsRefused) {
    const auto wedge = [](double off) {
        const Vec2 ridge(10 - off, 10 + off);
        return prism({ridge, ridge + Vec2(6, 6), ridge + Vec2(-6, 6)}, 2, 6);
    };
    const double linear = toleranceOf(*block({0, 0, 0}, {10, 10, 10}), *wedge(0.0)).linear;
    const Imprinted got(block({0, 0, 0}, {10, 10, 10}), wedge(0.8 * linear));
    EXPECT_NE(got.imprint.problem.find("too close to the border of face box/back"),
              std::string::npos)
        << got.imprint.problem;
    // Within the tolerance of the border's edge it is on that.
    const Imprinted on(block({0, 0, 0}, {10, 10, 10}), wedge(0.6 * linear));
    expectSound(on);
    EXPECT_EQ(on.shared(), 1);
}

// Edges half a tolerance apart are one piece, that says so.
TEST(ExactBooleanImprint, ASharedPieceSaysHowFarItsEdgesAreApart) {
    const double off = 0.5 * ModelTolerance::forExtent(std::sqrt(600.0)).linear;
    const Imprinted got(block({0, 0, 0}, {10, 10, 10}), block({10 + off, 0, 0}, {20, 10, 10}));
    expectSound(got);
    EXPECT_EQ(got.shared(), 4);
    for (const exact::EdgePiece& piece : got.imprint.pieces) {
        const bool both = !piece.of[0].empty() && !piece.of[1].empty();
        EXPECT_NEAR(piece.tolerance, both ? off : 0.0, 1e-3 * off);
    }
}

// Corners each nine tenths of a tolerance from the next, two hundred of them: no one place, and no
// two.
TEST(ExactBooleanImprint, ACrowdOfCornersIsRefused) {
    std::vector<Vec2> corners = {{0, 0}, {100, 0}, {100, 100}, {0, 100}};
    const double step = 0.9 * ModelTolerance::forExtent(std::sqrt(3.0) * 100.0).linear;
    for (int i = 200; i > 0; --i) corners.push_back({0.0, 50.0 + i * step});
    SolidPtr crowded = prism(corners, 0.0, 100.0);
    ASSERT_NE(crowded, nullptr);
    const Imprinted got(std::move(crowded), block({-10, 40, 40}, {10, 60, 60}));
    EXPECT_NE(got.imprint.problem.find("in one place"), std::string::npos) << got.imprint.problem;
}

// The same solids in the same order give the same imprint, number for number.
TEST(ExactBooleanImprint, TheSameEveryTime) {
    std::mt19937 rng(4);
    const auto make = [](std::mt19937 from) {
        return Imprinted(randomPrimitive(from, 1, 10.0, 2.0), randomPrimitive(from, 3, 10.0, 2.0));
    };
    for (int i = 0; i < 20; ++i, rng.discard(50)) {
        const Imprinted one = make(rng);
        const Imprinted two = make(rng);
        ASSERT_EQ(one.imprint.vertices.size(), two.imprint.vertices.size());
        for (std::size_t v = 0; v < one.imprint.vertices.size(); ++v) {
            const Vec3 p = one.imprint.vertices[v].point;
            const Vec3 q = two.imprint.vertices[v].point;
            EXPECT_TRUE(p.x == q.x && p.y == q.y && p.z == q.z);
        }
        ASSERT_EQ(one.imprint.pieces.size(), two.imprint.pieces.size());
        for (std::size_t k = 0; k < one.imprint.pieces.size(); ++k) {
            EXPECT_EQ(one.imprint.pieces[k].start, two.imprint.pieces[k].start);
            EXPECT_EQ(one.imprint.pieces[k].end, two.imprint.pieces[k].end);
        }
    }
}
