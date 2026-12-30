// Welding is the first thing the sewer does to the positions it is handed, and it used to depend on
// the order those positions arrived in: the same solid could sew to different vertex counts, and a
// solid's face could then say it had more vertices than the solid did.
//
// The test sews one real solid twice, once as listed and once in reverse, and asks for the same
// solid both times. That is the property that matters: not that any particular count is right, but
// that the count does not depend on something outside the solid.
#include <gtest/gtest.h>

#include <algorithm>
#include <string>
#include <vector>

#include "../InFacets.h"
#include "../Solids.h"
#include "horizon/modeling/ExactBoolean.h"
#include "horizon/modeling/SolidSewer.h"
#include "horizon/topology/GeometryValidator.h"
#include "horizon/topology/HalfEdge.h"
#include "horizon/topology/Solid.h"

using namespace hz::math;
using namespace hz::model;
using namespace hz::topo;

namespace {

std::vector<Vec3> loopPoints(const Wire* wire) {
    std::vector<Vec3> points;
    if (wire == nullptr || wire->halfEdge == nullptr) {
        return points;
    }
    const HalfEdge* const start = wire->halfEdge;
    const HalfEdge* cur = start;
    do {
        points.push_back(cur->origin->point);
        cur = cur->next;
    } while (cur != nullptr && cur != start);
    return points;
}

std::vector<SolidSewer::InputFace> asSewerInput(const Solid& solid, bool reverse) {
    std::vector<SolidSewer::InputFace> input;
    for (const auto& face : solid.faces()) {
        SolidSewer::InputFace in;
        in.topoId = face.topoId;
        in.surface = face.surface;
        in.analyticSurface = face.analyticSurface;
        in.points = loopPoints(face.outerLoop);
        for (const Wire* hole : face.innerLoops) {
            in.holes.push_back(loopPoints(hole));
        }
        input.push_back(std::move(in));
    }
    if (reverse) {
        std::reverse(input.begin(), input.end());
    }
    return input;
}

}  // namespace

// A box with a cylinder cut through it, off its middle, in facets as a file may have it: the bore's
// facets of every fineness, from three round a turn, meet the caps' corners.
TEST(SolidSewerTest, SewingTheSameSolidGivesTheSameResultWhicheverWayRoundItComes) {
    for (const int segments : {7, 11, 13, 17, 19, 23, 29}) {
        for (const double radius : {3.3, 5.0, 6.1, 7.5}) {
            SCOPED_TRACE("segments " + std::to_string(segments) + ", radius " +
                         std::to_string(radius));
            const auto box = hz::test::makeBox(20.0, 20.0, 20.0);
            const auto cylinder =
                hz::test::moved(*hz::test::makeCylinder(radius, 40.0), Vec3(10.0, 9.0, -10.0));
            const auto exact = hz::test::combined(*box, *cylinder, BooleanType::Subtract);
            ASSERT_NE(exact, nullptr);
            const auto cut = hz::test::inFacets(*exact, segments);
            ASSERT_NE(cut, nullptr);

            const auto forward = SolidSewer::sew(asSewerInput(*cut, false));
            const auto reversed = SolidSewer::sew(asSewerInput(*cut, true));
            ASSERT_NE(forward, nullptr);
            ASSERT_NE(reversed, nullptr);

            EXPECT_EQ(forward->vertexCount(), reversed->vertexCount())
                << "the vertex count depends on the order the faces arrived in";
            EXPECT_EQ(forward->edgeCount(), reversed->edgeCount());
            EXPECT_EQ(forward->faceCount(), reversed->faceCount());
            EXPECT_EQ(forward->vertexCount(), cut->vertexCount())
                << "and on a solid that already sewed the way it came";
        }
    }
}

// Three points each within the weld tolerance of the next, and the outer two
// further apart than it. Which of them is one vertex used to depend entirely
// on which arrived first: the first pair welded and the third stood alone, or
// the first stood alone and the other two welded. They are all within the
// tolerance of something, so they are one vertex whichever order they come
// in.
TEST(SolidSewerTest, ThreeNearCoincidentPointsAreOneVertexWhicheverOrderTheyComeIn) {
    const double tol = SolidSewer::kDefaultWeldTol;
    const Vec3 first(0.0, 0.0, 0.0);
    const Vec3 second(tol * 0.9, 0.0, 0.0);
    const Vec3 third(tol * 1.8, 0.0, 0.0);

    const auto sewn = [&](const std::vector<Vec3>& corners) {
        SolidSewer::InputFace face;
        for (const Vec3& c : corners) {
            face.points.insert(face.points.end(),
                               {c, c + Vec3(10.0, 0.0, 0.0), c + Vec3(0.0, 10.0, 0.0)});
        }
        const auto solid = SolidSewer::sew({face});
        EXPECT_NE(solid, nullptr);
        return solid ? solid->vertexCount() : 0u;
    };

    const size_t forward = sewn({first, second, third});
    const size_t reversed = sewn({third, second, first});
    const size_t middleFirst = sewn({second, third, first});

    EXPECT_EQ(forward, reversed);
    EXPECT_EQ(forward, middleFirst);
}

// A sliver: a face whose third corner lies on the edge between its other two. That corner is put on
// the edge, and the face then runs out along it and back, and bounds nothing; it was sewn as a face
// with no area, and the solid was refused for it.
TEST(SolidSewerTest, ASliverThatRunsOutAndBackIsLeftOut) {
    const std::vector<Vec3> p = {{0, 0, 0}, {4, 0, 0}, {4, 3, 0}, {0, 3, 0},    {0, 0, 2},
                                 {4, 0, 2}, {4, 3, 2}, {0, 3, 2}, {1.5, 0, 2.0}};
    const std::vector<std::pair<std::string, std::vector<int>>> faces = {
        {"bottom", {0, 3, 2, 1}}, {"top", {4, 5, 6, 7}},  {"front", {0, 1, 5, 8, 4}},
        {"right", {1, 2, 6, 5}},  {"back", {2, 3, 7, 6}}, {"left", {3, 0, 4, 7}},
        {"sliver", {4, 8, 5}},
    };
    std::vector<SolidSewer::InputFace> input;
    for (const auto& [name, corners] : faces) {
        SolidSewer::InputFace in;
        in.topoId = TopologyID::make("box", name);
        for (const int k : corners) in.points.push_back(p[static_cast<size_t>(k)]);
        input.push_back(std::move(in));
    }
    const auto solid = SolidSewer::sew(input);
    ASSERT_NE(solid, nullptr);
    EXPECT_TRUE(solid->isValid()) << solid->validationReport();
    EXPECT_TRUE(GeometryValidator::isGeometricallyValid(*solid))
        << GeometryValidator::report(*solid);
    EXPECT_EQ(solid->faceCount(), 6u);
    EXPECT_EQ(solid->edgeCount(), 13u);
    EXPECT_EQ(solid->vertexCount(), 9u);
}

// A STEP file with one absurd coordinate brought the welder positions its grid could not count.
// They are welded as any others: the corners stay apart, and each is one vertex.
TEST(SolidSewerTest, ABoxPastTheReachOfTheWeldersGridKeepsItsCorners) {
    const auto box = hz::test::makeBox(1.0, 2.0, 3.0);
    ASSERT_NE(box, nullptr);
    for (const double scale : {1.0, 1e13, 1e30, 1e129}) {
        SCOPED_TRACE(scale);
        auto input = asSewerInput(*box, false);
        for (auto& face : input) {
            face.surface = nullptr;
            face.analyticSurface = nullptr;
            for (Vec3& p : face.points) p = p * scale;
        }
        const auto sewn = SolidSewer::sew(input);
        ASSERT_NE(sewn, nullptr);
        EXPECT_EQ(sewn->vertexCount(), 8u);
        EXPECT_EQ(sewn->faceCount(), 6u);
    }
}

// Bodies touching face to face, sewn together (as faceting a STEP file of
// touching bodies sews them): the face of the one lying back to back on the
// other's is met at no turn about their edges, and on faces not quite flat
// (a curved face's facets) a hair either side of none. Taken first, it sewed
// the two bodies into one shell; it is taken last, and they are two. Each
// box's contact face is the same quad, its far corner a thousandth off the
// plane, its loop started at each corner in turn, in either order.
TEST(SolidSewerTest, BodiesTouchingFaceToFaceAreSewnApart) {
    using InputFace = SolidSewer::InputFace;
    const auto turned = [](const std::vector<Vec3>& loop, int start) {
        std::vector<Vec3> out;
        for (size_t i = 0; i < loop.size(); ++i) {
            out.push_back(loop[(i + static_cast<size_t>(start)) % loop.size()]);
        }
        return out;
    };
    // A box's faces, outward wound, from its corners (bottom 0-3, top 4-7).
    const auto box = [&turned](const std::vector<Vec3>& c, int bottomStart, int topStart) {
        std::vector<InputFace> faces(6);
        faces[0].points = turned({c[0], c[3], c[2], c[1]}, bottomStart);
        faces[1].points = turned({c[4], c[5], c[6], c[7]}, topStart);
        faces[2].points = {c[0], c[1], c[5], c[4]};
        faces[3].points = {c[1], c[2], c[6], c[5]};
        faces[4].points = {c[2], c[3], c[7], c[6]};
        faces[5].points = {c[3], c[0], c[4], c[7]};
        return faces;
    };
    for (const double off : {1e-3, -1e-3}) {
        const Vec3 corner(1, 1, 1 + off);  // shared by both contact faces
        const std::vector<Vec3> lower = {{0, 0, 0}, {1, 0, 0}, {1, 1, 0}, {0, 1, 0},
                                         {0, 0, 1}, {1, 0, 1}, corner,    {0, 1, 1}};
        const std::vector<Vec3> upper = {{0, 0, 1}, {1, 0, 1}, corner,    {0, 1, 1},
                                         {0, 0, 2}, {1, 0, 2}, {1, 1, 2}, {0, 1, 2}};
        for (int start = 0; start < 16; ++start) {
            for (const bool lowerFirst : {true, false}) {
                const auto a = box(lower, 0, start % 4);
                const auto b = box(upper, start / 4, 0);
                std::vector<InputFace> faces = lowerFirst ? a : b;
                const auto& rest = lowerFirst ? b : a;
                faces.insert(faces.end(), rest.begin(), rest.end());
                const auto sewn = SolidSewer::sew(faces);
                ASSERT_NE(sewn, nullptr);
                const std::string what = "off " + std::to_string(off) + ", starts " +
                                         std::to_string(start) +
                                         (lowerFirst ? ", lower first" : ", upper first");
                ASSERT_EQ(sewn->shellCount(), 2u) << what;
                for (const auto& shell : sewn->shells()) EXPECT_EQ(shell.faces.size(), 6u) << what;
                EXPECT_TRUE(sewn->isValid()) << what << "\n" << sewn->validationReport();
            }
        }
    }
}
