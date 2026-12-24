#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <map>
#include <memory>
#include <set>
#include <string>
#include <utility>
#include <vector>

#include "horizon/geometry/curves/NurbsCurve.h"
#include "horizon/geometry/surfaces/NurbsSurface.h"
#include "horizon/topology/EulerOps.h"
#include "horizon/topology/GeometryValidator.h"
#include "horizon/topology/Queries.h"
#include "horizon/topology/Solid.h"

using namespace hz::topo;
using hz::math::Vec3;
using GV = GeometryValidator;

namespace {

/// Minimal half-edge assembler for the tests.
///
/// Deliberately dumb — it wires exactly the structure it is handed, with no
/// welding, no repair, and no validation.  That is the point: every defect
/// the validator is supposed to catch has to be constructible here, which a
/// self-healing builder (SolidSewer) would silently fix out from under the
/// test.
class Assembler {
public:
    /// @param points  Vertex positions, indexed by the face lists.
    /// @param faces   Per-face vertex index loops, outward wound.
    static std::unique_ptr<Solid> build(const std::vector<Vec3>& points,
                                        const std::vector<std::vector<int>>& faces) {
        auto solid = std::make_unique<Solid>();

        std::vector<Vertex*> verts;
        verts.reserve(points.size());
        for (const auto& p : points) {
            Vertex* v = solid->allocVertex();
            v->point = p;
            verts.push_back(v);
        }

        Shell* shell = solid->allocShell();
        shell->solid = solid.get();

        // Directed half-edge lookup, so the second use of an undirected edge
        // finds its twin.
        std::map<std::pair<int, int>, HalfEdge*> directed;

        for (const auto& loop : faces) {
            Face* face = solid->allocFace();
            face->shell = shell;
            shell->faces.push_back(face);
            Wire* wire = solid->allocWire();
            face->outerLoop = wire;

            const int n = static_cast<int>(loop.size());
            std::vector<HalfEdge*> hes(static_cast<size_t>(n));
            for (int i = 0; i < n; ++i) {
                HalfEdge* he = solid->allocHalfEdge();
                he->origin = verts[static_cast<size_t>(loop[static_cast<size_t>(i)])];
                he->face = face;
                hes[static_cast<size_t>(i)] = he;
                if (he->origin->halfEdge == nullptr) {
                    he->origin->halfEdge = he;
                }
            }
            for (int i = 0; i < n; ++i) {
                hes[static_cast<size_t>(i)]->next = hes[static_cast<size_t>((i + 1) % n)];
                hes[static_cast<size_t>((i + 1) % n)]->prev = hes[static_cast<size_t>(i)];
            }
            wire->halfEdge = hes[0];

            for (int i = 0; i < n; ++i) {
                const int a = loop[static_cast<size_t>(i)];
                const int b = loop[static_cast<size_t>((i + 1) % n)];
                HalfEdge* he = hes[static_cast<size_t>(i)];
                auto twinIt = directed.find({b, a});
                if (twinIt != directed.end()) {
                    HalfEdge* twin = twinIt->second;
                    he->twin = twin;
                    twin->twin = he;
                    he->edge = twin->edge;
                } else {
                    Edge* edge = solid->allocEdge();
                    edge->halfEdge = he;
                    he->edge = edge;
                }
                directed[{a, b}] = he;
            }
        }

        // Bind linear curves so the edge-curve advisory has something to check.
        for (auto& e : const_cast<std::deque<Edge>&>(solid->edges())) {
            if (e.halfEdge == nullptr || e.halfEdge->twin == nullptr) {
                continue;
            }
            const Vec3 a = e.halfEdge->origin->point;
            const Vec3 b = e.halfEdge->twin->origin->point;
            e.curve = std::make_shared<hz::geo::NurbsCurve>(
                std::vector<Vec3>{a, b}, std::vector<double>{1.0, 1.0},
                std::vector<double>{0.0, 0.0, 1.0, 1.0}, 1);
        }
        return solid;
    }
};

/// Unit cube, outward wound, as an index soup.
std::unique_ptr<Solid> makeCube() {
    const std::vector<Vec3> pts = {{0, 0, 0}, {1, 0, 0}, {1, 1, 0}, {0, 1, 0},
                                   {0, 0, 1}, {1, 0, 1}, {1, 1, 1}, {0, 1, 1}};
    const std::vector<std::vector<int>> faces = {
        {0, 3, 2, 1},  // bottom (-Z)
        {4, 5, 6, 7},  // top (+Z)
        {0, 1, 5, 4},  // front (-Y)
        {1, 2, 6, 5},  // right (+X)
        {2, 3, 7, 6},  // back (+Y)
        {3, 0, 4, 7},  // left (-X)
    };
    return Assembler::build(pts, faces);
}

}  // namespace

// ---------------------------------------------------------------------------
// A face split and joined again by the Euler operators.
// ---------------------------------------------------------------------------

// A face split by an edge across it and joined again by killing that edge
// (MEF, then KEF) leaves the solid it was: as many vertices, edges and faces,
// closed, and sound to every geometric check. The edge and face the kill took
// stay in the solid's storage, which pointers into it need, and count for
// nothing.
TEST(GeometryValidatorTest, AFaceSplitAndJoinedAgainIsTheSolidItWas) {
    auto cube = makeCube();
    Face* top = &const_cast<std::deque<Face>&>(cube->faces())[1];
    HalfEdge* from = nullptr;  // at (0, 0, 1)
    HalfEdge* to = nullptr;    // at (1, 1, 1)
    HalfEdge* he = top->outerLoop->halfEdge;
    do {
        if ((he->origin->point - Vec3(0, 0, 1)).length() < 1e-12) from = he;
        if ((he->origin->point - Vec3(1, 1, 1)).length() < 1e-12) to = he;
        he = he->next;
    } while (he != top->outerLoop->halfEdge);
    ASSERT_NE(from, nullptr);
    ASSERT_NE(to, nullptr);

    const auto split = euler::makeEdgeFace(*cube, from, to);
    ASSERT_EQ(cube->faceCount(), 7u);
    euler::killEdgeFace(*cube, split.edge);

    EXPECT_EQ(cube->vertexCount(), 8u);
    EXPECT_EQ(cube->edgeCount(), 12u);
    EXPECT_EQ(cube->faceCount(), 6u);
    EXPECT_TRUE(cube->checkManifold()) << cube->validationReport();
    EXPECT_TRUE(cube->checkEulerFormula()) << cube->validationReport();
    const GV::Issues issues = GV::check(*cube);
    EXPECT_TRUE(issues.ok()) << GV::report(*cube);
    EXPECT_EQ(issues.degenerateFaces, 0) << "the face the kill took is no face";
    // Each vertex still leads into the solid: by a living half-edge out of it.
    for (const Vertex& v : cube->vertices()) {
        if (!v.alive) continue;
        ASSERT_NE(v.halfEdge, nullptr);
        EXPECT_TRUE(v.halfEdge->alive) << "a vertex at a half-edge the kill took";
        EXPECT_EQ(v.halfEdge->origin, &v);
    }
}

// ---------------------------------------------------------------------------
// A well-formed solid passes every check.
// ---------------------------------------------------------------------------

TEST(GeometryValidatorTest, WellFormedCubePassesEverything) {
    auto cube = makeCube();
    ASSERT_NE(cube, nullptr);
    ASSERT_TRUE(cube->checkManifold()) << cube->validationReport();

    const auto issues = GV::check(*cube);
    EXPECT_TRUE(issues.ok()) << GV::report(*cube);
    EXPECT_EQ(issues.vertexChainErrors, 0);
    EXPECT_EQ(issues.twinCoincidenceErrors, 0);
    EXPECT_EQ(issues.degenerateEdges, 0);
    EXPECT_EQ(issues.degenerateFaces, 0);
    EXPECT_EQ(issues.nonPlanarLoops, 0);
    EXPECT_EQ(issues.selfIntersectingLoops, 0);
    EXPECT_TRUE(GV::selfCrossingFaces(*cube).empty());
    EXPECT_EQ(issues.openShells, 0);
    EXPECT_EQ(issues.edgeCurveMismatches, 0);
    EXPECT_EQ(issues.coincidentVertices, 0);
    EXPECT_TRUE(GV::isGeometricallyValid(*cube));
}

TEST(GeometryValidatorTest, ReportIsCleanForAValidSolid) {
    auto cube = makeCube();
    EXPECT_EQ(GV::report(*cube), "Geometry checks OK\n");
}

// ---------------------------------------------------------------------------
// The defects the structural validators are blind to.
// ---------------------------------------------------------------------------

TEST(GeometryValidatorTest, NonPlanarLoopIsCaughtWhileStructuralChecksPass) {
    // Lift one top corner off the top face's plane.  Every structural
    // invariant still holds — this is exactly the class of defect that the
    // Euler/manifold checks cannot see.
    auto cube = makeCube();
    for (auto& v : const_cast<std::deque<Vertex>&>(cube->vertices())) {
        if (v.point.x > 0.5 && v.point.y > 0.5 && v.point.z > 0.5) {
            v.point.z = 2.0;
        }
    }

    EXPECT_TRUE(cube->checkManifold());
    EXPECT_TRUE(cube->checkEulerFormula());
    EXPECT_TRUE(cube->isValid()) << "structural validation must still pass";

    const auto issues = GV::check(*cube);
    EXPECT_FALSE(issues.ok());
    EXPECT_GT(issues.nonPlanarLoops, 0);
    EXPECT_NE(GV::report(*cube).find("Non-planar loops"), std::string::npos);
}

TEST(GeometryValidatorTest, SelfIntersectingLoopIsCaught) {
    // A crossed ("bowtie") quad and its reverse: a closed, manifold, planar
    // lamina whose boundary crosses itself.  The lobes are given different
    // areas so the loop does not also read as degenerate — this test is about
    // the crossing alone.
    const std::vector<Vec3> pts = {{0, 0, 0}, {3, 0, 0}, {0, 1, 0}, {1, 1, 0}};
    const std::vector<std::vector<int>> faces = {
        {0, 1, 2, 3},
        {3, 2, 1, 0},
    };
    auto solid = Assembler::build(pts, faces);
    ASSERT_TRUE(solid->checkManifold()) << solid->validationReport();

    const auto issues = GV::check(*solid);
    EXPECT_EQ(issues.degenerateFaces, 0) << GV::report(*solid);
    EXPECT_EQ(issues.selfIntersectingLoops, 2) << GV::report(*solid);
    EXPECT_EQ(GV::selfCrossingFaces(*solid).size(), 2U);
    EXPECT_FALSE(issues.ok());
    EXPECT_NE(GV::report(*solid).find("Self-intersecting loops"), std::string::npos);
}

// A closed box is closed wherever it is: here turned, 10 mm across and a
// million millimetres out. Its faces' area vectors were taken from the
// coordinates as they were, each term about 4e12; the shell summed to zero
// only while each edge's two terms were exact negatives, which a fused
// multiply-add (Apple silicon) does not keep, and it read as open.
TEST(GeometryValidatorTest, ABoxFarFromTheOriginIsClosed) {
    const Vec3 axis = Vec3(1, 2, 3).normalized();
    const double angle = 0.7;
    const Vec3 out(1e6, -2e6, 1.5e6);
    std::vector<Vec3> pts = {{0, 0, 0}, {1, 0, 0}, {1, 1, 0}, {0, 1, 0},
                             {0, 0, 1}, {1, 0, 1}, {1, 1, 1}, {0, 1, 1}};
    for (Vec3& p : pts) {
        const Vec3 v = p * 10.0;
        // Rodrigues: v turned by angle about axis.
        const Vec3 turned = v * std::cos(angle) + axis.cross(v) * std::sin(angle) +
                            axis * (axis.dot(v) * (1.0 - std::cos(angle)));
        p = turned + out;
    }
    const std::vector<std::vector<int>> faces = {{0, 3, 2, 1}, {4, 5, 6, 7}, {0, 1, 5, 4},
                                                 {1, 2, 6, 5}, {2, 3, 7, 6}, {3, 0, 4, 7}};
    auto box = Assembler::build(pts, faces);
    ASSERT_NE(box, nullptr);
    const auto issues = GV::check(*box);
    EXPECT_EQ(issues.openShells, 0) << GV::report(*box);
    EXPECT_TRUE(issues.ok()) << GV::report(*box);
}

// A crossing a thousandth the size of the one above is still caught: the
// crossing test measures a point's distance from a line, so it holds at any
// size (it compared a length squared with a length, and a small part's
// segments all read as collinear).
TEST(GeometryValidatorTest, ASmallCrossingIsCaught) {
    const std::vector<Vec3> pts = {{0, 0, 0}, {3e-3, 0, 0}, {0, 1e-3, 0}, {1e-3, 1e-3, 0}};
    const std::vector<std::vector<int>> faces = {{0, 1, 2, 3}, {3, 2, 1, 0}};
    auto solid = Assembler::build(pts, faces);
    ASSERT_NE(solid, nullptr);
    EXPECT_EQ(GV::check(*solid).selfIntersectingLoops, 2) << GV::report(*solid);
}

TEST(GeometryValidatorTest, DegenerateEdgeAndFaceAreCaught) {
    // Collapse the whole top face onto one point: four zero-length edges and
    // a zero-area face, with the structure left intact.
    auto cube = makeCube();
    for (auto& v : const_cast<std::deque<Vertex>&>(cube->vertices())) {
        if (v.point.z > 0.5) {
            v.point = Vec3(0.5, 0.5, 1.0);
        }
    }

    EXPECT_TRUE(cube->checkManifold());
    const auto issues = GV::check(*cube);
    EXPECT_EQ(issues.degenerateEdges, 4);
    EXPECT_GT(issues.degenerateFaces, 0);
    EXPECT_GT(issues.coincidentVertices, 0);
    EXPECT_FALSE(issues.ok());
}

TEST(GeometryValidatorTest, MispairedTwinsAreCaughtWhileStructuralChecksPass) {
    // Cross-pair the twins of two unrelated edges, keeping every structural
    // invariant intact: twins stay reciprocal, loops stay closed, prev/next
    // stay consistent, and each Edge still owns exactly two half-edges.
    // Only the *geometry* gives it away — the two half-edges of an edge no
    // longer span the same segment.  This is the shape of the defect greedy
    // twin pairing can produce at a non-manifold edge.
    auto cube = makeCube();
    auto& faces = const_cast<std::deque<Face>&>(cube->faces());
    HalfEdge* a = faces[0].outerLoop->halfEdge;
    HalfEdge* b = faces[1].outerLoop->halfEdge;
    HalfEdge* ta = a->twin;
    HalfEdge* tb = b->twin;
    ASSERT_NE(ta, nullptr);
    ASSERT_NE(tb, nullptr);

    Edge* edgeA = a->edge;
    Edge* edgeB = b->edge;
    a->twin = b;
    b->twin = a;
    ta->twin = tb;
    tb->twin = ta;
    a->edge = edgeA;
    b->edge = edgeA;
    edgeA->halfEdge = a;
    ta->edge = edgeB;
    tb->edge = edgeB;
    edgeB->halfEdge = ta;

    EXPECT_TRUE(cube->checkManifold()) << cube->validationReport();
    EXPECT_TRUE(cube->checkEulerFormula());
    EXPECT_TRUE(cube->isValid()) << "structural validation must still pass";

    const auto issues = GV::check(*cube);
    EXPECT_FALSE(issues.ok()) << GV::report(*cube);
    EXPECT_GT(issues.vertexChainErrors, 0);
    EXPECT_GT(issues.twinCoincidenceErrors, 0);
    EXPECT_NE(GV::report(*cube).find("Vertex chain errors"), std::string::npos);
}

TEST(GeometryValidatorTest, OpenShellIsCaught) {
    // Cube with the top face removed: still a coherent set of faces, but the
    // area vectors no longer cancel.
    const std::vector<Vec3> pts = {{0, 0, 0}, {1, 0, 0}, {1, 1, 0}, {0, 1, 0},
                                   {0, 0, 1}, {1, 0, 1}, {1, 1, 1}, {0, 1, 1}};
    const std::vector<std::vector<int>> faces = {
        {0, 3, 2, 1}, {0, 1, 5, 4}, {1, 2, 6, 5}, {2, 3, 7, 6}, {3, 0, 4, 7},
    };
    auto solid = Assembler::build(pts, faces);

    const auto issues = GV::check(*solid);
    EXPECT_EQ(issues.openShells, 1) << GV::report(*solid);
    EXPECT_FALSE(issues.ok());
}

TEST(GeometryValidatorTest, InconsistentFaceOrientationIsCaught) {
    // Reverse one face's winding: the skin is closed but no longer coherently
    // oriented, so the area vectors sum to twice that face.
    const std::vector<Vec3> pts = {{0, 0, 0}, {1, 0, 0}, {1, 1, 0}, {0, 1, 0},
                                   {0, 0, 1}, {1, 0, 1}, {1, 1, 1}, {0, 1, 1}};
    const std::vector<std::vector<int>> faces = {
        {0, 3, 2, 1}, {7, 6, 5, 4},  // top reversed (inward)
        {0, 1, 5, 4}, {1, 2, 6, 5}, {2, 3, 7, 6}, {3, 0, 4, 7},
    };
    auto solid = Assembler::build(pts, faces);

    const auto issues = GV::check(*solid);
    EXPECT_EQ(issues.openShells, 1) << GV::report(*solid);
}

// ---------------------------------------------------------------------------
// Advisories: legal but usually unintended.
// ---------------------------------------------------------------------------

TEST(GeometryValidatorTest, EdgeCurveMismatchIsAdvisoryOnly) {
    auto cube = makeCube();
    // Repoint one edge's curve at geometry that is not its own.
    for (auto& e : const_cast<std::deque<Edge>&>(cube->edges())) {
        e.curve = std::make_shared<hz::geo::NurbsCurve>(
            std::vector<Vec3>{Vec3(9, 9, 9), Vec3(9, 9, 10)}, std::vector<double>{1.0, 1.0},
            std::vector<double>{0.0, 0.0, 1.0, 1.0}, 1);
        break;
    }

    const auto issues = GV::check(*cube);
    EXPECT_EQ(issues.edgeCurveMismatches, 1);
    EXPECT_TRUE(issues.ok()) << "advisories must not fail the gate";
    EXPECT_NE(GV::report(*cube).find("with advisories"), std::string::npos);
}

// ---------------------------------------------------------------------------
// Building blocks.
// ---------------------------------------------------------------------------

TEST(GeometryValidatorTest, LoopAreaVectorPointsOutwardWithMagnitudeArea) {
    auto cube = makeCube();
    for (const auto& f : cube->faces()) {
        const Vec3 a = GV::loopAreaVector(f);
        EXPECT_NEAR(a.length(), 1.0, 1e-12);
    }
    // The bottom face is the first one built and faces -Z.
    const Vec3 bottom = GV::loopAreaVector(cube->faces().front());
    EXPECT_NEAR(bottom.z, -1.0, 1e-12);
}

TEST(GeometryValidatorTest, FacePlaneUsesTheLoopWhenNoSurfaceIsBound) {
    auto cube = makeCube();
    Vec3 origin;
    Vec3 normal;
    ASSERT_TRUE(GV::facePlane(cube->faces().front(), origin, normal));
    EXPECT_NEAR(normal.z, -1.0, 1e-12);
}

TEST(GeometryValidatorTest, FacePlaneRejectsACurvedCarrier) {
    auto cube = makeCube();
    Face& f = const_cast<std::deque<Face>&>(cube->faces()).front();
    f.surface = std::make_shared<hz::geo::NurbsSurface>(
        hz::geo::NurbsSurface::makeCylinder(Vec3(0, 0, 0), Vec3(0, 0, 1), 1.0, 1.0));
    Vec3 origin;
    Vec3 normal;
    EXPECT_FALSE(GV::facePlane(f, origin, normal));

    // A curved carrier means planarity is not asserted, not that it fails.
    const auto issues = GV::check(*cube);
    EXPECT_EQ(issues.nonPlanarLoops, 0);
}

TEST(GeometryValidatorTest, FacePlaneAcceptsAPlanarCarrier) {
    auto cube = makeCube();
    Face& f = const_cast<std::deque<Face>&>(cube->faces()).front();
    f.surface = std::make_shared<hz::geo::NurbsSurface>(
        hz::geo::NurbsSurface::makePlane(Vec3(0, 0, 0), Vec3(1, 0, 0), Vec3(0, 1, 0), 1.0, 1.0));
    Vec3 origin;
    Vec3 normal;
    ASSERT_TRUE(GV::facePlane(f, origin, normal));
    EXPECT_NEAR(std::abs(normal.z), 1.0, 1e-9);
    EXPECT_TRUE(GV::check(*cube).ok());
}

TEST(GeometryValidatorTest, LoopOffItsPlanarCarrierIsCaught) {
    // The loop is perfectly planar in itself, but sits off the plane its face
    // claims to lie on — the carrier and the boundary disagree.
    auto cube = makeCube();
    Face& f = const_cast<std::deque<Face>&>(cube->faces()).front();
    f.surface = std::make_shared<hz::geo::NurbsSurface>(
        hz::geo::NurbsSurface::makePlane(Vec3(0, 0, 0.25), Vec3(1, 0, 0), Vec3(0, 1, 0), 1.0, 1.0));

    const auto issues = GV::check(*cube);
    EXPECT_EQ(issues.nonPlanarLoops, 1) << GV::report(*cube);
}

TEST(GeometryValidatorTest, EmptySolidIsVacuouslyValid) {
    Solid empty;
    EXPECT_TRUE(GV::check(empty).ok());
}

// ---------------------------------------------------------------------------
// facePlane on bilinear carriers (Phase 105): decided from the control net
// ---------------------------------------------------------------------------

namespace {

Face faceOn(const Vec3& p00, const Vec3& p10, const Vec3& p01, const Vec3& p11) {
    Face face;
    face.surface = std::make_shared<hz::geo::NurbsSurface>(
        std::vector<std::vector<Vec3>>{{p00, p01}, {p10, p11}},
        std::vector<std::vector<double>>{{1, 1}, {1, 1}}, std::vector<double>{0, 0, 1, 1},
        std::vector<double>{0, 0, 1, 1}, 1, 1);
    return face;
}

}  // namespace

TEST(GeometryValidatorTest, AFlatBilinearFaceFarFromTheOriginIsFlat) {
    // Decided from the control net. (Sampling the normal at nine points called
    // about one in nine faces of a 10,000-box pattern curved, and so never
    // checked them for flatness.)
    const Vec3 o(12345.678, 9876.5, 20000.25);
    const Face face = faceOn(o, o + Vec3(1, 0, 0), o + Vec3(0, 1, 0), o + Vec3(1, 1, 0));
    Vec3 origin, normal;
    ASSERT_TRUE(GV::facePlane(face, origin, normal));
    EXPECT_NEAR(std::abs(normal.z), 1.0, 1e-12);
    EXPECT_NEAR(origin.x, o.x + 0.5, 1e-9);
}

TEST(GeometryValidatorTest, ATwistedBilinearFaceIsCurved) {
    const Face face =
        faceOn(Vec3(0, 0, 0), Vec3(1, 0, 0), Vec3(0, 1, 0), Vec3(1, 1, 0.25));  // one corner lifted
    Vec3 origin, normal;
    EXPECT_FALSE(GV::facePlane(face, origin, normal));
}

// ---------------------------------------------------------------------------
// Faces of one skin crossing each other.
// ---------------------------------------------------------------------------

namespace {

/// The unit cube as twelve triangles, outward wound: every face flat and
/// every loop simple however its corners are moved, so moving one shows
/// what the crossing check alone sees.
std::unique_ptr<Solid> makeTriangulatedCube(const std::vector<Vec3>& pts) {
    const std::vector<std::vector<int>> faces = {
        {0, 3, 2}, {0, 2, 1},  // bottom (-Z)
        {4, 5, 6}, {4, 6, 7},  // top (+Z)
        {0, 1, 5}, {0, 5, 4},  // front (-Y)
        {1, 2, 6}, {1, 6, 5},  // right (+X)
        {2, 3, 7}, {2, 7, 6},  // back (+Y)
        {3, 0, 4}, {3, 4, 7},  // left (-X)
    };
    return Assembler::build(pts, faces);
}

std::vector<Vec3> cubeCorners() {
    return {{0, 0, 0}, {1, 0, 0}, {1, 1, 0}, {0, 1, 0}, {0, 0, 1}, {1, 0, 1}, {1, 1, 1}, {0, 1, 1}};
}

}  // namespace

TEST(GeometryValidatorTest, ATriangulatedCubeHasNoCrossings) {
    auto cube = makeTriangulatedCube(cubeCorners());
    ASSERT_TRUE(cube->checkManifold()) << cube->validationReport();
    const auto issues = GV::check(*cube);
    EXPECT_EQ(issues.crossingFaces, 0) << GV::report(*cube);
    EXPECT_TRUE(issues.ok()) << GV::report(*cube);
}

// One corner pushed down through the bottom: every face is still a flat
// triangle, the skin still closed and every loop simple, so no other check
// sees it; but the edges from that corner go through the bottom.
TEST(GeometryValidatorTest, ACornerPushedThroughTheOppositeFaceIsCaught) {
    auto pts = cubeCorners();
    pts[6] = Vec3(0.5, 0.5, -0.5);
    auto solid = makeTriangulatedCube(pts);
    ASSERT_TRUE(solid->checkManifold()) << solid->validationReport();
    ASSERT_TRUE(solid->checkEulerFormula());

    const auto issues = GV::check(*solid);
    EXPECT_EQ(issues.nonPlanarLoops, 0);
    EXPECT_EQ(issues.selfIntersectingLoops, 0);
    EXPECT_EQ(issues.openShells, 0);
    EXPECT_EQ(issues.degenerateFaces, 0);
    EXPECT_GT(issues.crossingFaces, 0) << GV::report(*solid);
    EXPECT_FALSE(issues.ok());
    EXPECT_FALSE(GV::isGeometricallyValid(*solid));
    EXPECT_NE(GV::report(*solid).find("Crossing faces"), std::string::npos);

    // Which they are: the two of the bottom, and those that come down to the corner through it.
    const auto crossing = GV::crossingFaces(*solid);
    std::set<const Face*> expected;
    for (const auto& face : solid->faces()) {
        bool bottom = true;
        bool corner = false;
        bool above = false;
        const HalfEdge* he = face.outerLoop->halfEdge;
        do {
            bottom = bottom && he->origin->point.z == 0.0;
            corner = corner || he->origin->point.z < 0.0;
            above = above || he->origin->point.z > 0.0;
            he = he->next;
        } while (he != face.outerLoop->halfEdge);
        if (bottom || (corner && above)) expected.insert(&face);
    }
    EXPECT_EQ(std::set<const Face*>(crossing.begin(), crossing.end()), expected);
    EXPECT_EQ(crossing.size(), expected.size()) << "each once";
    EXPECT_TRUE(GV::crossingFaces(*makeTriangulatedCube(cubeCorners())).empty());
}

// The same, far out and turned, and a thousandth the size: the check's
// tolerance follows the faces, as the planarity check's does.
TEST(GeometryValidatorTest, CrossingsAreFoundAtAnySizeAndPlace) {
    const Vec3 out(1e6, -2e6, 1.5e6);
    for (const double size : {1e-3, 1.0, 1e3}) {
        auto good = cubeCorners();
        for (Vec3& p : good) p = p * size + out;
        auto valid = makeTriangulatedCube(good);
        EXPECT_EQ(GV::check(*valid).crossingFaces, 0) << "size " << size << "\n"
                                                      << GV::report(*valid);

        auto bad = good;
        bad[6] = Vec3(0.5, 0.5, -0.5) * size + out;
        auto crossed = makeTriangulatedCube(bad);
        EXPECT_GT(GV::check(*crossed).crossingFaces, 0) << "size " << size;
    }
}

// A corner pushed only onto the bottom, not through it, touches it: no edge
// passes through the face, so it is not counted as a crossing.
TEST(GeometryValidatorTest, ACornerTouchingAFaceIsNotACrossing) {
    auto pts = cubeCorners();
    pts[6] = Vec3(0.5, 0.5, 0.0);
    auto solid = makeTriangulatedCube(pts);
    EXPECT_EQ(GV::check(*solid).crossingFaces, 0) << GV::report(*solid);
}

// A bar lying on a block along its own lowest edge, which crosses two of the
// block's edges inside both: they touch there, and nothing passes through.
// Read as crossings, they refused a groove cut to where a rod's side begins.
TEST(GeometryValidatorTest, AnEdgeLyingAcrossAnotherIsNotACrossing) {
    const auto barAt = [](double z) {
        auto pts = cubeCorners();
        for (const double x : {-1.0, 2.0}) {
            pts.emplace_back(x, 0.5, z);
            pts.emplace_back(x, 0.75, z + 0.5);
            pts.emplace_back(x, 0.25, z + 0.5);
        }
        return Assembler::build(pts, {{0, 3, 2, 1},
                                      {4, 5, 6, 7},
                                      {0, 1, 5, 4},
                                      {1, 2, 6, 5},
                                      {2, 3, 7, 6},
                                      {3, 0, 4, 7},
                                      {8, 10, 9},
                                      {11, 12, 13},
                                      {8, 9, 12, 11},
                                      {9, 10, 13, 12},
                                      {10, 8, 11, 13}});
    };
    const auto resting = barAt(1.0);
    EXPECT_EQ(GV::check(*resting).crossingFaces, 0) << GV::report(*resting);
    const auto sunk = barAt(0.9);
    EXPECT_GT(GV::check(*sunk).crossingFaces, 0);
}

// A cube and the octahedron whose edges bisect its own: every place they meet
// is an edge on an edge, and the octahedron's faces cut the cube's corners off.
TEST(GeometryValidatorTest, FacesThatCrossOnlyFromEdgeToEdgeAreCaught) {
    std::vector<Vec3> pts;
    for (const Vec3& p : cubeCorners()) pts.push_back(p * 2.0 - Vec3(1.0, 1.0, 1.0));
    const auto n = static_cast<int>(pts.size());
    for (const Vec3& p : {Vec3(2, 0, 0), Vec3(0, 2, 0), Vec3(-2, 0, 0), Vec3(0, -2, 0),
                          Vec3(0, 0, 2), Vec3(0, 0, -2)}) {
        pts.push_back(p);
    }
    std::vector<std::vector<int>> faces = {{0, 3, 2, 1}, {4, 5, 6, 7}, {0, 1, 5, 4},
                                           {1, 2, 6, 5}, {2, 3, 7, 6}, {3, 0, 4, 7}};
    for (int k = 0; k < 4; ++k) {
        faces.push_back({n + k, n + (k + 1) % 4, n + 4});
        faces.push_back({n + (k + 1) % 4, n + k, n + 5});
    }
    const auto solid = Assembler::build(pts, faces);
    EXPECT_GT(GV::check(*solid).crossingFaces, 0);
}

// Two bodies that overlap are two skins, each sound: a part may hold bodies
// that overlap until a Boolean combines them.
TEST(GeometryValidatorTest, OverlappingShellsAreNotCrossings) {
    auto pts = cubeCorners();
    for (const Vec3& p : cubeCorners()) pts.push_back(p + Vec3(0.5, 0.5, 0.5));
    std::vector<std::vector<int>> faces = {{0, 3, 2, 1}, {4, 5, 6, 7}, {0, 1, 5, 4},
                                           {1, 2, 6, 5}, {2, 3, 7, 6}, {3, 0, 4, 7}};
    const size_t n = faces.size();
    for (size_t i = 0; i < n; ++i) {
        std::vector<int> f = faces[i];
        for (int& k : f) k += 8;
        faces.push_back(f);
    }
    auto solid = Assembler::build(pts, faces);
    // The assembler makes one shell; split it in two, a cube each.
    auto& shells = const_cast<std::deque<Shell>&>(solid->shells());
    Shell* second = solid->allocShell();
    second->solid = solid.get();
    auto& first = shells.front();
    for (size_t i = n; i < first.faces.size(); ++i) {
        first.faces[i]->shell = second;
        second->faces.push_back(first.faces[i]);
    }
    first.faces.resize(n);
    EXPECT_EQ(GV::check(*solid).crossingFaces, 0) << GV::report(*solid);
}

// ---------------------------------------------------------------------------
// Holes, and the tolerance a part's size gives.
// ---------------------------------------------------------------------------

namespace {

/// A hole through @p points added to @p face, its half-edges linked round
/// the loop (and to nothing else: these tests are about the face alone).
void addHole(Solid& solid, Face& face, const std::vector<Vec3>& points) {
    std::vector<HalfEdge*> hes;
    for (const Vec3& p : points) {
        Vertex* v = solid.allocVertex();
        v->point = p;
        HalfEdge* he = solid.allocHalfEdge();
        he->origin = v;
        he->face = &face;
        v->halfEdge = he;
        hes.push_back(he);
    }
    for (size_t i = 0; i < hes.size(); ++i) {
        hes[i]->next = hes[(i + 1) % hes.size()];
        hes[(i + 1) % hes.size()]->prev = hes[i];
    }
    Wire* wire = solid.allocWire();
    wire->halfEdge = hes.front();
    face.innerLoops.push_back(wire);
}

/// The unit cube's top face (z = 1).
Face& topOf(Solid& cube) {
    for (auto& face : cube.faces()) {
        bool top = true;
        const HalfEdge* he = face.outerLoop->halfEdge;
        do {
            top = top && he->origin->point.z > 0.5;
            he = he->next;
        } while (he != face.outerLoop->halfEdge);
        if (top) return face;
    }
    return cube.faces().front();
}

}  // namespace

// A hole wound against the top face, in it, off its plane, across its
// outline, outside it: the holes were never looked at.
TEST(GeometryValidatorTest, AHolesPlaceIsChecked) {
    const std::vector<Vec3> inside = {
        {0.25, 0.25, 1}, {0.25, 0.75, 1}, {0.75, 0.75, 1}, {0.75, 0.25, 1}};
    {
        auto cube = makeCube();
        addHole(*cube, topOf(*cube), inside);
        const auto issues = GV::check(*cube);
        EXPECT_EQ(issues.strayHoles, 0) << GV::report(*cube);
        EXPECT_EQ(issues.selfIntersectingLoops, 0) << GV::report(*cube);
        EXPECT_EQ(issues.nonPlanarLoops, 0) << GV::report(*cube);
    }
    {
        auto cube = makeCube();
        auto lifted = inside;
        lifted[1].z = 1.5;
        addHole(*cube, topOf(*cube), lifted);
        EXPECT_EQ(GV::check(*cube).nonPlanarLoops, 1) << GV::report(*cube);
    }
    {
        auto cube = makeCube();
        auto across = inside;
        for (Vec3& p : across) p.x += 0.5;  // half of it past x = 1
        addHole(*cube, topOf(*cube), across);
        EXPECT_EQ(GV::check(*cube).selfIntersectingLoops, 1) << GV::report(*cube);
    }
    {
        auto cube = makeCube();
        auto outside = inside;
        for (Vec3& p : outside) p.x += 2.0;
        addHole(*cube, topOf(*cube), outside);
        const auto issues = GV::check(*cube);
        EXPECT_EQ(issues.strayHoles, 1) << GV::report(*cube);
        EXPECT_FALSE(issues.ok());
        EXPECT_NE(GV::report(*cube).find("Stray holes"), std::string::npos);
    }
    {
        auto cube = makeCube();
        addHole(*cube, topOf(*cube), {{0.25, 0.25, 1}, {0.75, 0.25, 1}, {0.5, 0.25, 1}});
        EXPECT_EQ(GV::check(*cube).degenerateFaces, 1) << "a hole with no area";
    }
}

// A hole that touches the outline at a corner of both, with a vertex of its own there, is sound:
// what a bore tangent to its face's edge makes. One that goes out through the corner, or runs
// along the outline from it, is not.
TEST(GeometryValidatorTest, AHoleMayTouchItsOutlineAtACorner) {
    struct Case {
        const char* what;
        std::vector<Vec3> hole;
        bool sound;
    };
    const std::vector<Case> cases = {
        {"touching", {{0, 0, 1}, {0.5, 0.75, 1}, {0.75, 0.5, 1}}, true},
        {"touching at two", {{0, 0, 1}, {0.25, 0.75, 1}, {1, 1, 1}, {0.75, 0.25, 1}}, true},
        {"out through it",
         {{0, 0, 1}, {0.5, 0.75, 1}, {0.75, 0.5, 1}, {0, 0, 1}, {-1, -2, 1}},
         false},
        {"along an edge", {{0, 0, 1}, {0.5, 0.75, 1}, {0.75, 0, 1}}, false},
        {"along a whole edge", {{0, 0, 1}, {0.5, 0.75, 1}, {1, 0, 1}}, false},
        {"nearly along an edge", {{0, 0, 1}, {0.5, 0.75, 1}, {0.75, 1e-3, 1}}, true},
    };
    for (const Case& c : cases) {
        for (const bool turned : {false, true}) {
            SCOPED_TRACE(std::string(c.what) + (turned ? ", turned" : ""));
            auto cube = makeCube();
            auto hole = c.hole;
            if (turned) std::reverse(hole.begin(), hole.end());
            addHole(*cube, topOf(*cube), hole);
            const auto issues = GV::check(*cube);
            EXPECT_EQ(issues.selfIntersectingLoops + issues.strayHoles == 0, c.sound)
                << GV::report(*cube);
        }
    }
}

// So may two holes at corners of both. Not two that go into one another there, though no edge of
// one crosses an edge of the other but at a corner.
TEST(GeometryValidatorTest, TwoHolesMayTouchAtCorners) {
    struct Case {
        const char* what;
        std::vector<Vec3> one, two;
        bool sound;
    };
    const std::vector<Vec3> square = {{0.1, 0.1, 1}, {0.1, 0.5, 1}, {0.5, 0.5, 1}, {0.5, 0.1, 1}};
    const std::vector<Case> cases = {
        {"corner to corner",
         square,
         {{0.5, 0.5, 1}, {0.5, 0.9, 1}, {0.9, 0.9, 1}, {0.9, 0.5, 1}},
         true},
        {"across one another, where each has corners",
         {{0.1, 0.1, 1}, {0.1, 0.5, 1}, {0.3, 0.5, 1}, {0.5, 0.5, 1}, {0.5, 0.3, 1}, {0.5, 0.1, 1}},
         {{0.3, 0.3, 1}, {0.3, 0.5, 1}, {0.3, 0.7, 1}, {0.7, 0.7, 1}, {0.7, 0.3, 1}, {0.5, 0.3, 1}},
         false},
        {"from corner to corner through the other",
         square,
         {{0.1, 0.1, 1}, {0.5, 0.5, 1}, {0.9, 0.1, 1}, {0.5, 0, 1}},
         false},
        {"within the other, from its corner",
         square,
         {{0.1, 0.1, 1}, {0.2, 0.4, 1}, {0.4, 0.2, 1}},
         false},
        {"one round the other's corner",
         square,
         {{0.5, 0.5, 1}, {0.3, 0.7, 1}, {0.7, 0.7, 1}, {0.7, 0.3, 1}},
         true},
    };
    for (const Case& c : cases) {
        for (const bool turned : {false, true}) {
            SCOPED_TRACE(std::string(c.what) + (turned ? ", turned" : ""));
            auto cube = makeCube();
            addHole(*cube, topOf(*cube), turned ? c.two : c.one);
            addHole(*cube, topOf(*cube), turned ? c.one : c.two);
            const auto issues = GV::check(*cube);
            EXPECT_EQ(issues.selfIntersectingLoops == 0, c.sound) << GV::report(*cube);
            EXPECT_EQ(issues.strayHoles, 0) << GV::report(*cube);
        }
    }
}

// A face may come to one point twice, with a vertex for each: what lies round two pins that touch
// does. A boundary that crosses itself through the point, or runs back along itself from it, does
// not bound a face.
TEST(GeometryValidatorTest, ABoundaryMayTouchItselfAtACorner) {
    struct Case {
        const char* what;
        std::vector<std::pair<double, double>> outline;
        bool sound;
    };
    const std::vector<Case> cases = {
        {"touching", {{0, 0}, {4, 0}, {2, 2}, {4, 4}, {0, 4}, {2, 2}}, true},
        {"touching twice",
         {{0, 0}, {4, 0}, {2, 2}, {4, 4}, {2, 6}, {4, 8}, {0, 8}, {2, 6}, {0, 4}, {2, 2}},
         true},
        {"crossing", {{0, 0}, {4, 0}, {2, 2}, {-1, 5}, {5, 5}, {2, 2}}, false},
        {"running back", {{0, 0}, {4, 0}, {2, 2}, {4, 4}, {0, 4}, {2, 2}, {3, 1}}, false},
    };
    for (const Case& c : cases) {
        for (const bool turned : {false, true}) {
            SCOPED_TRACE(std::string(c.what) + (turned ? ", turned" : ""));
            auto outline = c.outline;
            if (turned) std::reverse(outline.begin(), outline.end());
            const int n = static_cast<int>(outline.size());
            std::vector<Vec3> points;
            for (const double z : {0.0, 1.0}) {
                for (const auto& [x, y] : outline) points.emplace_back(x, y, z);
            }
            std::vector<std::vector<int>> faces(2);
            for (int i = 0; i < n; ++i) {
                faces[0].push_back(n - 1 - i);
                faces[1].push_back(n + i);
                const int next = (i + 1) % n;
                faces.push_back({i, next, n + next, n + i});
            }
            const auto solid = Assembler::build(points, faces);
            ASSERT_NE(solid, nullptr);
            EXPECT_EQ(GV::check(*solid).selfIntersectingLoops == 0, c.sound) << GV::report(*solid);
        }
    }
}

// The feature gate scales the tolerance with the part, and the face checks
// scaled it again with the face: a plate 100 m by 10 m and 10 mm thick got a
// tolerance of 10 mm on its long sides, whose two long edges, 10 mm apart,
// read as one, a boundary crossing itself.
TEST(GeometryValidatorTest, ALongThinFaceAtThePartsToleranceIsSound) {
    std::vector<Vec3> pts = {{0, 0, 0}, {1, 0, 0}, {1, 1, 0}, {0, 1, 0},
                             {0, 0, 1}, {1, 0, 1}, {1, 1, 1}, {0, 1, 1}};
    for (Vec3& p : pts) p = Vec3(p.x * 1e5, p.y * 1e4, p.z * 10.0);
    const std::vector<std::vector<int>> faces = {{0, 3, 2, 1}, {4, 5, 6, 7}, {0, 1, 5, 4},
                                                 {1, 2, 6, 5}, {2, 3, 7, 6}, {3, 0, 4, 7}};
    auto plate = Assembler::build(pts, faces);
    const double size = (pts[6] - pts[0]).length();
    const double tol = std::max(GV::kDefaultTol, 1e-9 * size);  // as the feature gate has it
    const auto issues = GV::check(*plate, tol);
    EXPECT_EQ(issues.selfIntersectingLoops, 0) << GV::report(*plate, tol);
    EXPECT_TRUE(issues.ok()) << GV::report(*plate, tol);

    // And a face that is not flat by a millimetre, 100 m across, is caught
    // there: the tolerance was 10 mm.
    for (auto& v : plate->vertices()) {
        if (v.point.x > 1e4 && v.point.y > 1e3 && v.point.z > 5.0) v.point.z += 1.0;
    }
    EXPECT_GT(GV::check(*plate, tol).nonPlanarLoops, 0) << GV::report(*plate, tol);
}
