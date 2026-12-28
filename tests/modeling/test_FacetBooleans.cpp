// facetExact on what the exact Boolean makes (stage 5): faces with holes, faces whose outline runs
// at a slant, across a seam or round a pole. Each is cut into flat facets with every corner on its
// surface, each face at its own feature's fineness, and the operations that still read facets work
// on them.

#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <functional>
#include <map>
#include <random>
#include <set>
#include <string>
#include <vector>

#include "ExactBooleanResults.h"
#include "horizon/geometry/surfaces/Surface.h"
#include "horizon/math/Mat4.h"
#include "horizon/math/Vec3.h"
#include "horizon/modeling/BooleanOp.h"
#include "horizon/modeling/ChamferOp.h"
#include "horizon/modeling/Draft.h"
#include "horizon/modeling/FacetResolution.h"
#include "horizon/modeling/Faceting.h"
#include "horizon/modeling/FilletOp.h"
#include "horizon/modeling/MassProperties.h"
#include "horizon/modeling/Naming.h"
#include "horizon/modeling/Pattern.h"
#include "horizon/modeling/Shell.h"
#include "horizon/topology/GeometryValidator.h"
#include "horizon/topology/HalfEdge.h"
#include "horizon/topology/Solid.h"

namespace {

namespace model = hz::model;
namespace topo = hz::topo;
using namespace hz::boolean_cases;
using hz::math::Vec3;
using model::BooleanType;
using model::FacetPlan;
using model::FacetResolution;
using model::logicalEdge;
using model::logicalFace;

/// The one body of @p a and @p b by @p type.
SolidPtr made(const SolidPtr& a, const SolidPtr& b, BooleanType type) {
    BooleanResult result = model::exact::combine(*a, *b, type);
    EXPECT_EQ(result.outcome, BooleanOutcome::Made) << result.reason;
    EXPECT_EQ(result.bodies.size(), 1U);
    return result.bodies.size() == 1 ? std::move(result.bodies[0]) : nullptr;
}

FacetResolution segments(int perTurn) {
    FacetResolution resolution;
    resolution.segmentsPerTurn = perTurn;
    return resolution;
}

std::vector<Vec3> cornersOf(const topo::Wire& loop) {
    std::vector<Vec3> corners;
    const topo::HalfEdge* h = loop.halfEdge;
    do {
        corners.push_back(h->origin->point);
        h = h->next;
    } while (h != loop.halfEdge);
    return corners;
}

double volumeOf(const topo::Solid& facets) {
    const auto found = model::MassPropertiesCalculator::compute(facets);
    EXPECT_TRUE(found.valid) << found.problem;
    return found.volume;
}

/// Expects @p facets to be @p exact cut into facets: closed and valid, each face flat, each of its
/// corners on the surface of the face it is a facet of, named `<face>` or `<face>/facet:<k>`; each
/// edge of the exact solid's named `<edge>` or `<edge>/chord:<k>` with its ends on its curve; the
/// numbers from 0 with none left out.
void expectCut(const topo::Solid& facets, const topo::Solid& exact) {
    EXPECT_TRUE(facets.isValid()) << facets.validationReport();
    const double size = topo::exactExtent({&exact});
    const double within = 1e-7 * size;
    std::map<std::string, const topo::Face*> faces;
    for (const auto& face : exact.faces()) faces[face.topoId.tag()] = &face;
    std::map<std::string, std::set<std::string>> cut;
    for (const auto& facet : facets.faces()) {
        const std::string name = facet.topoId.tag();
        const std::string whole = logicalFace(name);
        ASSERT_EQ(faces.count(whole), 1U) << name;
        EXPECT_TRUE(cut[whole].insert(name).second) << name << " twice";
        std::vector<Vec3> corners = cornersOf(*facet.outerLoop);
        ASSERT_GE(corners.size(), 3U);
        Vec3 normal;
        for (std::size_t k = 1; k + 1 < corners.size(); ++k) {
            normal = normal + (corners[k] - corners[0]).cross(corners[k + 1] - corners[0]);
        }
        ASSERT_GT(normal.length(), 0.0) << name;
        normal = normal.normalized();
        for (const topo::Wire* hole : facet.innerLoops) {
            const std::vector<Vec3> more = cornersOf(*hole);
            corners.insert(corners.end(), more.begin(), more.end());
        }
        const hz::geo::Surface& surface = *faces[whole]->exactSurface;
        for (const Vec3& corner : corners) {
            EXPECT_LT(std::abs((corner - corners[0]).dot(normal)), within) << name;
            const auto uv = surface.invert(corner);
            EXPECT_LT((surface.evaluate(uv.x, uv.y) - corner).length(), within) << name;
        }
    }
    EXPECT_EQ(cut.size(), faces.size());
    for (const auto& [face, names] : cut) {
        if (names.size() == 1 && *names.begin() == face) continue;
        for (std::size_t k = 0; k < names.size(); ++k) {
            EXPECT_EQ(names.count(face + "/facet:" + std::to_string(k)), 1U) << face << " " << k;
        }
    }
    std::map<std::string, const topo::Edge*> edges;
    for (const auto& edge : exact.edges()) edges[edge.topoId.tag()] = &edge;
    std::map<std::string, std::set<std::string>> chords;
    for (const auto& edge : facets.edges()) {
        const std::string whole = logicalEdge(edge.topoId.tag());
        const auto found = edges.find(whole);
        if (found == edges.end()) {
            EXPECT_EQ(logicalFace(edge.halfEdge->face->topoId.tag()),
                      logicalFace(edge.halfEdge->twin->face->topoId.tag()))
                << edge.topoId.tag() << " is on no edge, so inside one face";
            continue;
        }
        EXPECT_TRUE(chords[whole].insert(edge.topoId.tag()).second) << edge.topoId.tag();
        const hz::geo::Curve3& curve = *found->second->exactCurve;
        for (const topo::Vertex* end : {edge.halfEdge->origin, edge.halfEdge->twin->origin}) {
            const Vec3 on = curve.evaluate(curve.closestParameter(end->point));
            EXPECT_LT((on - end->point).length(), within) << edge.topoId.tag();
        }
    }
    EXPECT_EQ(chords.size(), edges.size());
    for (const auto& [edge, names] : chords) {
        if (names.size() == 1 && *names.begin() == edge) continue;
        for (std::size_t k = 0; k < names.size(); ++k) {
            EXPECT_EQ(names.count(edge + "/chord:" + std::to_string(k)), 1U) << edge << " " << k;
        }
    }
}

/// Expects @p exact to be cut soundly at 16, 32, 64 and 128 segments a turn, its volume off by at
/// least three times less each time (four in the limit).
void expectConverges(const topo::Solid& exact) {
    const double volume = measure(exact).volume;
    double last = 0.0;
    for (const int perTurn : {16, 32, 64, 128}) {
        SCOPED_TRACE(perTurn);
        const auto cut = model::facetExact(exact, segments(perTurn));
        ASSERT_NE(cut.solid, nullptr) << cut.error;
        EXPECT_TRUE(cut.outlined.empty());
        expectCut(*cut.solid, exact);
        const double off = std::abs(volumeOf(*cut.solid) - volume) / volume;
        EXPECT_LT(off, 40.0 / (perTurn * perTurn));
        if (last > 0.0) {
            EXPECT_LT(off, last / 3.0);
        }
        last = off;
    }
}

/// How many facets each face of @p facets has.
std::map<std::string, int> facetsOf(const topo::Solid& facets) {
    std::map<std::string, int> count;
    for (const auto& facet : facets.faces()) ++count[logicalFace(facet.topoId.tag())];
    return count;
}

/// How many chords each edge of @p exact has in @p facets.
std::map<std::string, int> chordsOf(const topo::Solid& facets, const topo::Solid& exact) {
    std::map<std::string, int> count;
    for (const auto& edge : exact.edges()) count[edge.topoId.tag()] = 0;
    for (const auto& edge : facets.edges()) {
        const auto found = count.find(logicalEdge(edge.topoId.tag()));
        if (found != count.end()) ++found->second;
    }
    return count;
}

}  // namespace

// A rod with a hole drilled across it, its side one face with two holes; and one drilled through
// the side's seam, which the side is given elsewhere.
TEST(FacetExact, ADrilledRod) {
    const SolidPtr shaft = renamed(rod({0, 0, 0}, {0, 0, 20}, 5, {1, 0, 0}), "rod");
    for (const Vec3 way : {Vec3(0, 1, 0), Vec3(1, 0, 0), Vec3(0.3, 1, 0.2)}) {
        SCOPED_TRACE(way.x);
        const Vec3 at(0, 0, 10);
        const SolidPtr drill = renamed(rod(at - way * 8.0, at + way * 8.0, 2, {0, 0, 1}), "drill");
        const SolidPtr drilled = made(shaft, drill, BooleanType::Subtract);
        ASSERT_NE(drilled, nullptr);
        expectConverges(*drilled);
    }
}

// A rod cut off at a slant: its side ends in an ellipse, no rectangle of its (u, v).
TEST(FacetExact, ASlantedCut) {
    const SolidPtr shaft = renamed(rod({0, 0, 0}, {0, 0, 20}, 5, {1, 0, 0}), "rod");
    for (const Vec3 seam : {Vec3(1, 0, 0), Vec3(0, 1, 0), Vec3(-1, 0.4, 0)}) {
        hz::geo::Frame frame = hz::geo::Frame::fromAxis({0, 0, 14}, {0.6, 0.0, 0.8}, seam);
        frame.origin = frame.origin - frame.x * 15.0 - frame.y * 15.0;
        const SolidPtr knife = renamed(model::exact::makeBox(frame, 30, 30, 30), "knife");
        const SolidPtr cut = made(shaft, knife, BooleanType::Subtract);
        ASSERT_NE(cut, nullptr);
        expectConverges(*cut);
    }
}

// A ball with a bore through its middle, one past its middle, and one through its poles.
TEST(FacetExact, ABallWithABore) {
    const SolidPtr ball = renamed(model::exact::makeSphere(frameAt({0, 0, 0}), 6), "ball");
    const SolidPtr across = renamed(rod({-9, 0, 0}, {9, 0, 0}, 2, {0, 0, 1}), "bore");
    const SolidPtr aside = renamed(rod({-9, 2.5, 1}, {9, 2.5, 1}, 2, {0, 0, 1}), "bore");
    const SolidPtr down = renamed(rod({0, 0, -9}, {0, 0, 9}, 2, {1, 0, 0}), "bore");
    const SolidPtr leaning = renamed(rod({0.5, 0, -9}, {-0.5, 0.3, 9}, 2, {1, 0, 0}), "bore");
    for (const SolidPtr* bore : {&across, &aside, &down, &leaning}) {
        SCOPED_TRACE(bore - &across);
        const SolidPtr bored = made(ball, *bore, BooleanType::Subtract);
        ASSERT_NE(bored, nullptr);
        expectConverges(*bored);
    }
}

// A ring bored through its tube, from above and from the side.
TEST(FacetExact, ARingWithABore) {
    const SolidPtr ring = renamed(model::exact::makeTorus(frameAt({0, 0, 0}), 10, 3), "ring");
    const SolidPtr above = renamed(rod({0, 10, -5}, {0, 10, 5}, 1.2, {1, 0, 0}), "bore");
    const SolidPtr seam = renamed(rod({10, 0, -5}, {10, 0, 5}, 1.2, {1, 0, 0}), "bore");
    const SolidPtr side = renamed(rod({0, 5, 0}, {0, 15, 0}, 1.2, {1, 0, 0}), "bore");
    for (const SolidPtr* bore : {&above, &seam, &side}) {
        const SolidPtr bored = made(ring, *bore, BooleanType::Subtract);
        ASSERT_NE(bored, nullptr);
        expectConverges(*bored);
    }
}

// A cone whose tip is cut off, square and at a slant, and one bored beside its tip, which keeps it.
TEST(FacetExact, AConeWithoutItsTip) {
    const SolidPtr cone = renamed(model::exact::makeCone(frameAt({0, 0, 0}), 6, 0, 10), "cone");
    const SolidPtr square = renamed(block({-10, -10, 7}, {10, 10, 20}), "knife");
    hz::geo::Frame frame = hz::geo::Frame::fromAxis({0, 0, 7}, {0.4, 0.1, 1.0}, {1, 0, 0});
    frame.origin = frame.origin - frame.x * 15.0 - frame.y * 15.0;
    const SolidPtr slanted = renamed(model::exact::makeBox(frame, 30, 30, 30), "knife");
    const SolidPtr beside = renamed(rod({3, 0, -1}, {3, 0, 11}, 1, {1, 0, 0}), "bore");
    for (const SolidPtr* tool : {&square, &slanted, &beside}) {
        const SolidPtr cut = made(cone, *tool, BooleanType::Subtract);
        ASSERT_NE(cut, nullptr);
        expectConverges(*cut);
    }
}

// Each face is as fine as the feature it is of asks, whatever the others ask, and an edge as the
// finer of its two faces.
TEST(FacetExact, EachFeatureAtItsOwnFineness) {
    const SolidPtr shaft = renamed(rod({0, 0, 0}, {0, 0, 20}, 5, {1, 0, 0}), "rod");
    const SolidPtr peg = renamed(rod({0, 0, 10}, {12, 0, 10}, 2, {0, 0, 1}), "pin");
    const SolidPtr both = made(shaft, peg, BooleanType::Union);
    ASSERT_NE(both, nullptr);
    FacetPlan plan;
    plan.standard = segments(5);
    plan.byFeature["rod"] = segments(16);
    plan.byFeature["pin"] = segments(64);
    const auto cut = model::facetExact(*both, plan);
    ASSERT_NE(cut.solid, nullptr) << cut.error;
    expectCut(*cut.solid, *both);
    const auto chords = chordsOf(*cut.solid, *both);
    EXPECT_EQ(chords.at("rod/edge:bottom|side"), 16);
    EXPECT_EQ(chords.at("rod/edge:side|top"), 16);
    EXPECT_EQ(chords.at("pin/edge:side|top"), 64);
    EXPECT_GE(chords.at("edge:pin/side|rod/side"), 64);
    // Coarser all over, and the pin's side has as few strips as the rod's.
    const auto coarse = model::facetExact(*both, segments(16));
    ASSERT_NE(coarse.solid, nullptr) << coarse.error;
    EXPECT_EQ(chordsOf(*coarse.solid, *both).at("pin/edge:side|top"), 16);
    EXPECT_LT(facetsOf(*coarse.solid).at("pin/side"), facetsOf(*cut.solid).at("pin/side") / 2);
    // A feature that is not in the plan is cut by its standard.
    plan.byFeature.erase("rod");
    const auto standard = model::facetExact(*both, plan);
    ASSERT_NE(standard.solid, nullptr) << standard.error;
    EXPECT_EQ(chordsOf(*standard.solid, *both).at("rod/edge:side|top"), 5);
    // A hole of a feature's own profile is that feature's: `pin~hole0/side`.
    const auto shell = model::exact::combine(
        *renamed(rod({0, 0, 0}, {0, 0, 5}, 5, {1, 0, 0}), "pin"),
        *renamed(rod({0, 0, -1}, {0, 0, 6}, 2, {1, 0, 0}), "pin~hole0"), BooleanType::Subtract);
    ASSERT_EQ(shell.bodies.size(), 1U) << shell.reason;
    const auto tube = model::facetExact(*shell.bodies[0], plan);
    ASSERT_NE(tube.solid, nullptr) << tube.error;
    EXPECT_EQ(facetsOf(*tube.solid).at("pin~hole0/side"), 64);
}

// A chamfer, a fillet, a shell and a draft of the facets of an exact Boolean: each works wherever
// it works on the faceted Boolean's result, the way these parts are built today.
TEST(FacetExact, WhatStillReadsFacetsWorks) {
    struct Part {
        const char* what;
        SolidPtr exact, faceted;
    };
    const auto part = [](const char* what, SolidPtr body,
                         const std::vector<std::pair<SolidPtr, BooleanType>>& tools) {
        Part out;
        out.what = what;
        out.faceted = std::move(model::facetExact(*body, segments(32)).solid);
        for (const auto& [tool, type] : tools) {
            body = made(body, tool, type);
            std::string why;
            out.faceted = model::BooleanOp::execute(*out.faceted,
                                                    *model::facetExact(*tool, segments(32)).solid,
                                                    type, &why, model::NamingScheme::Stable);
            EXPECT_NE(out.faceted, nullptr) << what << ": " << why;
        }
        auto cut = model::facetExact(*body, segments(32));
        EXPECT_NE(cut.solid, nullptr) << what << ": " << cut.error;
        out.exact = std::move(cut.solid);
        model::nameBridgeEdges(*out.exact, *body);
        return out;
    };
    std::vector<Part> parts;
    const auto plate = [] { return renamed(block({0, 0, 0}, {40, 30, 10}), "plate"); };
    const auto addTool = [](std::vector<std::pair<SolidPtr, BooleanType>>& tools, SolidPtr tool,
                            BooleanType type) { tools.emplace_back(std::move(tool), type); };
    {
        std::vector<std::pair<SolidPtr, BooleanType>> tools;
        addTool(tools, renamed(pin({20, 15, -1}, 5, 12), "hole"), BooleanType::Subtract);
        parts.push_back(part("a plate with a hole", plate(), tools));
    }
    {
        std::vector<std::pair<SolidPtr, BooleanType>> tools;
        addTool(tools, renamed(pin({20, 15, 5}, 6, 15), "hole"), BooleanType::Union);
        parts.push_back(part("a bracket with a boss", plate(), tools));
    }
    {
        std::vector<std::pair<SolidPtr, BooleanType>> tools;
        addTool(tools, renamed(rod({0, -8, 10}, {0, 8, 10}, 2, {0, 0, 1}), "hole"),
                BooleanType::Subtract);
        parts.push_back(part("a drilled rod",
                             renamed(rod({0, 0, 0}, {0, 0, 20}, 5, {1, 0, 0}), "plate"), tools));
    }
    {
        std::vector<std::pair<SolidPtr, BooleanType>> tools;
        for (int i = 0; i < 20; ++i) {
            const int row = i / 5;
            addTool(tools,
                    renamed(pin({4.0 + 8.0 * (i % 5), 4.0 + 7.0 * row, -1}, 2, 12),
                            i == 0 ? "hole" : "hole" + std::to_string(i)),
                    BooleanType::Subtract);
        }
        parts.push_back(part("a plate with 20 holes", plate(), tools));
    }

    /// The edges of @p solid between two faces, named as they are whichever way they were cut.
    const auto between = [](const topo::Solid& solid, const std::string& a, const std::string& b) {
        std::vector<topo::TopologyID> found;
        const auto is = [](const topo::Face* face, const std::string& name) {
            const std::string tag = logicalFace(face->topoId.tag());
            return tag == name || tag.rfind(name + "/piece:", 0) == 0;
        };
        for (const auto& edge : solid.edges()) {
            const topo::Face* one = edge.halfEdge->face;
            const topo::Face* two = edge.halfEdge->twin->face;
            if ((is(one, a) && is(two, b)) || (is(one, b) && is(two, a))) {
                found.push_back(edge.topoId);
            }
        }
        return found;
    };
    using Operation = std::function<std::string(const topo::Solid&)>;
    const auto outcome = [](const SolidPtr& solid, const std::string& why) -> std::string {
        if (solid == nullptr) return why.empty() ? "nothing made" : why;
        return solid->isValid() ? "" : solid->validationReport();
    };
    const auto rim = [&](const topo::Solid& s) {
        auto found = between(s, "plate/top", "hole/side");
        return found.empty() ? between(s, "plate/side", "hole/side") : found;
    };
    const auto outer = [&](const topo::Solid& s) {
        auto found = between(s, "plate/right", "plate/top");
        return found.empty() ? between(s, "plate/top", "plate/side") : found;
    };
    const auto facesNamed = [](const topo::Solid& s, const std::string& name) {
        std::vector<topo::TopologyID> found;
        for (const auto& face : s.faces()) {
            const std::string tag = logicalFace(face.topoId.tag());
            if (tag == name || tag.rfind(name + "/piece:", 0) == 0) found.push_back(face.topoId);
        }
        return found;
    };
    const std::vector<std::pair<std::string, Operation>> operations = {
        {"fillet an outer edge",
         [&](const topo::Solid& s) {
             auto r = model::FilletOp::execute(s, outer(s), 1.0, "fillet", 8,
                                               model::NamingScheme::Stable);
             return outcome(r.solid, r.errorMessage);
         }},
        {"chamfer an outer edge",
         [&](const topo::Solid& s) {
             auto r = model::ChamferOp::executeEqual(s, outer(s), 1.0, "chamfer");
             return outcome(r.solid, r.errorMessage);
         }},
        {"fillet the rim",
         [&](const topo::Solid& s) {
             auto r =
                 model::FilletOp::execute(s, rim(s), 0.5, "fillet", 8, model::NamingScheme::Stable);
             return outcome(r.solid, r.errorMessage);
         }},
        {"chamfer the rim",
         [&](const topo::Solid& s) {
             auto r = model::ChamferOp::executeEqual(s, rim(s), 0.5, "chamfer");
             return outcome(r.solid, r.errorMessage);
         }},
        {"shell, top open",
         [&](const topo::Solid& s) {
             auto r = model::Shell::executeOffset(s, 0.5, facesNamed(s, "plate/top"), "shell");
             return outcome(r.solid, r.message);
         }},
        {"draft the sides",
         [&](const topo::Solid& s) {
             std::string why;
             auto copy = model::Pattern::transformed(s, hz::math::Mat4::identity(), &why);
             if (copy == nullptr) return why;
             return outcome(
                 model::Draft::execute(std::move(copy), {0, 0, 1}, {0, 0, 0}, 2.0 * kPi / 180.0),
                 "");
         }},
    };
    // What works on the facets of the exact result: all that works on the faceted Boolean's, the
    // fillet of a round rim in a flat face, and not yet the chamfer of a rim, nor a rim on a curved
    // face (stage 6 rounds the exact edges).
    const auto expected = [](const std::string& part, const std::string& operation) {
        if (operation == "chamfer the rim") return false;
        if (part == "a drilled rod") {
            return operation != "fillet the rim" && operation != "shell, top open";
        }
        return true;
    };
    for (const Part& p : parts) {
        SCOPED_TRACE(p.what);
        ASSERT_NE(p.exact, nullptr);
        ASSERT_NE(p.faceted, nullptr);
        EXPECT_TRUE(p.exact->isValid()) << p.exact->validationReport();
        for (const auto& [name, operation] : operations) {
            SCOPED_TRACE(name);
            const std::string now = operation(*p.exact);
            EXPECT_EQ(now.empty(), expected(p.what, name)) << now;
            if (operation(*p.faceted).empty()) {
                EXPECT_EQ(now, "") << "it worked on the faceted Boolean's result";
            }
        }
    }
}

// Shapes of the exact Boolean's own random tests whose facets were once refused, or cut far too
// fine: curves that touch a face's seam, another edge or themselves without crossing, edges that
// leave a corner the same way, a corner a hair from a seam's end, a curve that runs round a pole.
TEST(FacetExact, EdgesThatTouchAreCutAbreast) {
    struct Case {
        const char* what;
        bool onGrid;
        unsigned seed;
        int perTurn;
        std::size_t most;  ///< facets of any body
    };
    const std::vector<Case> cases = {
        {"a curve grazes a seam", true, 356, 16, 700},
        {"a corner by a seam's end", true, 2783, 64, 5000},
        {"a curve touches itself on a seam", true, 4283, 8, 250},
        {"the same, of higher order", true, 11209, 16, 2000},
        {"two edges leave a corner alike", true, 4656, 32, 250},
        {"edges run together to a corner", true, 7196, 8, 700},
        {"the same, finer", true, 5973, 32, 250},
        {"the same, coarser", true, 10488, 16, 150},
        {"the same, between close corners", true, 1767, 64, 500},
        {"a facet as flat as the tolerance", true, 9134, 12, 150},
        // Two chords' facets lie on one another at first. Rounding decides whether the next
        // halving parts both (182 facets, with fused multiply-adds) or none, and is not kept (66).
        {"the same, on a tilted pair", false, 7274, 8, 250},
        {"a curve's (u, v) has a tiny gap", false, 7543, 8, 120},
        {"a corner on another facet's side", false, 11548, 24, 400},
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
                const auto cut = model::facetExact(*body, segments(c.perTurn));
                ASSERT_NE(cut.solid, nullptr) << cut.error;
                EXPECT_TRUE(cut.solid->isValid()) << cut.solid->validationReport();
                EXPECT_LT(cut.solid->faceCount(), c.most);
                const double exact = measure(*body).volume;
                EXPECT_NEAR(volumeOf(*cut.solid), exact, 0.4 * exact);
            }
        }
    }
}

// A hole at a slant that comes out through one side of a block, its rim one edge that ends where it
// starts. Its place in the side's (u, v) does not keep step with its place in space, and a point by
// its end was taken for one by its start, a turn away: such an outline crossed itself however
// finely it was cut.
TEST(FacetExact, ASlantedHolesRimEndsWhereItStarts) {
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
            const auto cut = model::facetExact(*bored, segments(perTurn));
            ASSERT_NE(cut.solid, nullptr) << cut.error;
            expectCut(*cut.solid, *bored);
            EXPECT_LT(cut.solid->faceCount(), 400U);
        }
    }
}

// A pocket at a round rim: at 32 chords to the turn the side's facets cut across it below the top
// where the two touch (a hair apart, the top's own facets already ask for a finer rim). Asked to
// keep them apart, only the faces whose facets run through the material are cut finer.
TEST(FacetExact, APocketAtARimIsNotCutAcross) {
    const SolidPtr disc = renamed(rod({0, 0, 0}, {0, 0, 10}, 100.0, {1, 0, 0}), "disc");
    for (const double wall : {0.3, 0.01, 0.0}) {
        SCOPED_TRACE(wall);
        const double out = 95.0 - wall;
        const Vec3 at(out * 0.6, out * 0.8, 0);
        const SolidPtr bored = made(
            disc, renamed(rod(at + Vec3(0, 0, 5), at + Vec3(0, 0, 11), 5.0, {1, 0, 0}), "bore"),
            BooleanType::Subtract);
        ASSERT_NE(bored, nullptr);
        FacetPlan plan;
        const auto across = model::facetExact(*bored, plan);
        ASSERT_NE(across.solid, nullptr) << across.error;
        EXPECT_EQ(topo::GeometryValidator::isGeometricallyValid(*across.solid), wall > 0.0);

        plan.apart = true;
        const auto cut = model::facetExact(*bored, plan);
        ASSERT_NE(cut.solid, nullptr) << cut.error;
        expectCut(*cut.solid, *bored);
        EXPECT_TRUE(topo::GeometryValidator::isGeometricallyValid(*cut.solid))
            << topo::GeometryValidator::report(*cut.solid);
        const double volume = measure(*bored).volume;
        EXPECT_NEAR(volumeOf(*cut.solid), volume, 0.007 * volume);
        EXPECT_LT(cut.solid->faceCount(), 2000U);
    }
    // Where none cross, they are what they were.
    const SolidPtr bored = made(disc, renamed(rod({0, 0, -1}, {0, 0, 11}, 5.0, {1, 0, 0}), "bore"),
                                BooleanType::Subtract);
    ASSERT_NE(bored, nullptr);
    FacetPlan plan;
    const auto before = model::facetExact(*bored, plan);
    plan.apart = true;
    const auto after = model::facetExact(*bored, plan);
    ASSERT_NE(before.solid, nullptr) << before.error;
    ASSERT_NE(after.solid, nullptr) << after.error;
    EXPECT_EQ(before.solid->faceCount(), after.solid->faceCount());
    EXPECT_EQ(before.solid->vertexCount(), after.solid->vertexCount());
}
