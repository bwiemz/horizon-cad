// What an operation names the faces and the edges it leaves, and where each is: a reference saved
// to one names, when the part is built again, the place it named. Each table is a part's names,
// each edge's with the middle of its curve, each face's with the mean of its outer loop's edges'
// middles
// ("{k}" in a name is the k-th entity of the sketch, "e<id>" in the tag).
//
// They are the names that the parts have had since their Booleans came to be done exactly (stage 5;
// the shell's, stage 6). A file of before is read by what it named, or told what it lost
// (test_Migration).

#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <filesystem>
#include <iterator>
#include <map>
#include <memory>
#include <optional>
#include <set>
#include <string>
#include <utility>
#include <vector>

#include "horizon/document/Document.h"
#include "horizon/document/FeatureTree.h"
#include "horizon/document/Sketch.h"
#include "horizon/drafting/DraftArc.h"
#include "horizon/drafting/DraftLine.h"
#include "horizon/drafting/SketchPlane.h"
#include "horizon/fileio/DrawingDocumentIO.h"
#include "horizon/fileio/NativeFormat.h"
#include "horizon/geometry/curves/Curve3.h"
#include "horizon/math/Constants.h"
#include "horizon/modeling/DrawingView.h"
#include "horizon/modeling/FacePlane.h"
#include "horizon/topology/HalfEdge.h"
#include "horizon/topology/Solid.h"

using hz::doc::Document;
using hz::doc::DocumentType;
using hz::doc::PrimitiveFeature;
using hz::math::kPi;
using hz::math::Vec2;
using hz::math::Vec3;
using Profile = std::vector<std::shared_ptr<hz::draft::DraftEntity>>;

namespace {

/// Where a face ("F <name>") or an edge ("E <name>") is, as placesOf() has it.
struct Place {
    const char* tag;
    double x, y, z;
};

// clang-format off
// join: 8 faces, 15 edges.
const Place kJoin[] = {
    {"E edge:primitive_1/top|primitive_2/side", 6, 10, 10},
    {"E primitive_1/edge:back|bottom", 10, 20, 0},
    {"E primitive_1/edge:back|left", 0, 20, 5},
    {"E primitive_1/edge:back|right", 20, 20, 5},
    {"E primitive_1/edge:back|top", 10, 20, 10},
    {"E primitive_1/edge:bottom|front", 10, 0, 0},
    {"E primitive_1/edge:bottom|left", 0, 10, 0},
    {"E primitive_1/edge:bottom|right", 20, 10, 0},
    {"E primitive_1/edge:front|left", 0, 0, 5},
    {"E primitive_1/edge:front|right", 20, 0, 5},
    {"E primitive_1/edge:front|top", 10, 0, 10},
    {"E primitive_1/edge:left|top", 0, 10, 10},
    {"E primitive_1/edge:right|top", 20, 10, 10},
    {"E primitive_2/edge:side|top", 6, 10, 20},
    {"E primitive_2/side/seam:0", 14, 10, 15},
    {"F primitive_1/back", 10, 20, 5},
    {"F primitive_1/bottom", 10, 10, 0},
    {"F primitive_1/front", 10, 0, 5},
    {"F primitive_1/left", 0, 10, 5},
    {"F primitive_1/right", 20, 10, 5},
    {"F primitive_1/top", 10, 10, 10},
    {"F primitive_2/side", 10, 10, 15},
    {"F primitive_2/top", 6, 10, 20},
};
// cut: 10 faces, 24 edges.
const Place kCut[] = {
    {"E edge:extrude_1/side:{0}|primitive_1/bottom", 14, 7, 0},
    {"E edge:extrude_1/side:{0}|primitive_1/top", 14, 7, 10},
    {"E edge:extrude_1/side:{1}|primitive_1/bottom", 23, 10, 0},
    {"E edge:extrude_1/side:{1}|primitive_1/top", 23, 10, 10},
    {"E edge:extrude_1/side:{2}|primitive_1/bottom", 14, 13, 0},
    {"E edge:extrude_1/side:{2}|primitive_1/top", 14, 13, 10},
    {"E edge:extrude_1/side:{3}|primitive_1/bottom", 5, 10, 0},
    {"E edge:extrude_1/side:{3}|primitive_1/top", 5, 10, 10},
    {"E extrude_1/edge:side:{0}|side:{1}", 20, 7, 5},
    {"E extrude_1/edge:side:{0}|side:{3}", 8, 7, 5},
    {"E extrude_1/edge:side:{1}|side:{2}", 20, 13, 5},
    {"E extrude_1/edge:side:{2}|side:{3}", 8, 13, 5},
    {"E primitive_1/edge:back|bottom", 15, 20, 0},
    {"E primitive_1/edge:back|left", 0, 20, 5},
    {"E primitive_1/edge:back|right", 30, 20, 5},
    {"E primitive_1/edge:back|top", 15, 20, 10},
    {"E primitive_1/edge:bottom|front", 15, 0, 0},
    {"E primitive_1/edge:bottom|left", 0, 10, 0},
    {"E primitive_1/edge:bottom|right", 30, 10, 0},
    {"E primitive_1/edge:front|left", 0, 0, 5},
    {"E primitive_1/edge:front|right", 30, 0, 5},
    {"E primitive_1/edge:front|top", 15, 0, 10},
    {"E primitive_1/edge:left|top", 0, 10, 10},
    {"E primitive_1/edge:right|top", 30, 10, 10},
    {"F extrude_1/side:{0}", 14, 7, 5},
    {"F extrude_1/side:{1}", 21.5, 10, 5},
    {"F extrude_1/side:{2}", 14, 13, 5},
    {"F extrude_1/side:{3}", 6.5, 10, 5},
    {"F primitive_1/back", 15, 20, 5},
    {"F primitive_1/bottom", 15, 10, 0},
    {"F primitive_1/front", 15, 0, 5},
    {"F primitive_1/left", 0, 10, 5},
    {"F primitive_1/right", 30, 10, 5},
    {"F primitive_1/top", 15, 10, 10},
};
// shell: 5 faces, 6 edges.
const Place kShell[] = {
    {"E edge:primitive_1/top|shell_1/inner:primitive_1/side", -4, 0, 10},
    {"E primitive_1/edge:bottom|side", -5, 0, 0},
    {"E primitive_1/edge:side|top", -5, 0, 10},
    {"E primitive_1/side/seam:0", 5, 0, 5},
    {"E shell_1/edge:inner:primitive_1/bottom|inner:primitive_1/side", -4, 0, 1},
    {"E shell_1/inner:primitive_1/side/seam:0", 4, 0, 5.5},
    {"F primitive_1/bottom", -5, 0, 0},
    {"F primitive_1/side", 0, 0, 5},
    {"F primitive_1/top", -5, 0, 10},
    {"F shell_1/inner:primitive_1/bottom", -4, 0, 1},
    {"F shell_1/inner:primitive_1/side", 0, 0, 5.5},
};
// pattern: 9 faces, 21 edges.
const Place kPattern[] = {
    {"E edge:hole_1/wall/pattern_1:1|primitive_1/bottom", 16, 10, 0},
    {"E edge:hole_1/wall/pattern_1:1|primitive_1/top", 16, 10, 10},
    {"E edge:hole_1/wall/pattern_1:2|primitive_1/bottom", 26, 10, 0},
    {"E edge:hole_1/wall/pattern_1:2|primitive_1/top", 26, 10, 10},
    {"E edge:hole_1/wall|primitive_1/bottom", 6, 10, 0},
    {"E edge:hole_1/wall|primitive_1/top", 6, 10, 10},
    {"E hole_1/wall/pattern_1:1/seam:0", 20, 10, 5},
    {"E hole_1/wall/pattern_1:2/seam:0", 30, 10, 5},
    {"E hole_1/wall/seam:0", 10, 10, 5},
    {"E primitive_1/edge:back|bottom", 20, 20, 0},
    {"E primitive_1/edge:back|left", 0, 20, 5},
    {"E primitive_1/edge:back|right", 40, 20, 5},
    {"E primitive_1/edge:back|top", 20, 20, 10},
    {"E primitive_1/edge:bottom|front", 20, 0, 0},
    {"E primitive_1/edge:bottom|left", 0, 10, 0},
    {"E primitive_1/edge:bottom|right", 40, 10, 0},
    {"E primitive_1/edge:front|left", 0, 0, 5},
    {"E primitive_1/edge:front|right", 40, 0, 5},
    {"E primitive_1/edge:front|top", 20, 0, 10},
    {"E primitive_1/edge:left|top", 0, 10, 10},
    {"E primitive_1/edge:right|top", 40, 10, 10},
    {"F hole_1/wall", 8, 10, 5},
    {"F hole_1/wall/pattern_1:1", 18, 10, 5},
    {"F hole_1/wall/pattern_1:2", 28, 10, 5},
    {"F primitive_1/back", 20, 20, 5},
    {"F primitive_1/bottom", 20, 10, 0},
    {"F primitive_1/front", 20, 0, 5},
    {"F primitive_1/left", 0, 10, 5},
    {"F primitive_1/right", 40, 10, 5},
    {"F primitive_1/top", 20, 10, 10},
};
// extrude: 7 faces, 15 edges.
const Place kExtrude[] = {
    {"E edge:extrude_1/cap_bottom|hole_1/wall", 4.5, 1, 0},
    {"E edge:extrude_1/cap_top|hole_1/wall", 4.5, 1, 6},
    {"E extrude_1/edge:cap_bottom|side:{0}", 10, -5, 0},
    {"E extrude_1/edge:cap_bottom|side:{1}", 25, 0, 0},
    {"E extrude_1/edge:cap_bottom|side:{2}", 10, 5, 0},
    {"E extrude_1/edge:cap_bottom|side:{3}", -5, 0, 0},
    {"E extrude_1/edge:cap_top|side:{0}", 10, -5, 6},
    {"E extrude_1/edge:cap_top|side:{1}", 25, 0, 6},
    {"E extrude_1/edge:cap_top|side:{2}", 10, 5, 6},
    {"E extrude_1/edge:cap_top|side:{3}", -5, 0, 6},
    {"E extrude_1/edge:side:{0}|side:{1}", 20, -5, 3},
    {"E extrude_1/edge:side:{0}|side:{3}", 0, -5, 3},
    {"E extrude_1/edge:side:{1}|side:{2}", 20, 5, 3},
    {"E extrude_1/edge:side:{2}|side:{3}", 0, 5, 3},
    {"E hole_1/wall/seam:0", 7.5, 1, 3},
    {"F extrude_1/cap_bottom", 10, 0, 0},
    {"F extrude_1/cap_top", 10, 0, 6},
    {"F extrude_1/side:{0}", 10, -5, 3},
    {"F extrude_1/side:{1}", 22.5, 0, 3},
    {"F extrude_1/side:{2}", 10, 5, 3},
    {"F extrude_1/side:{3}", -2.5, 0, 3},
    {"F hole_1/wall", 6, 1, 3},
};
// revolve: 6 faces, 10 edges.
const Place kRevolve[] = {
    {"E edge:hole_1/wall|revolve_1/revolved:{2}", 2, 0, 5},
    {"E hole_1/bottom/seam:0", 2.75, 0, 1.84978484524},
    {"E hole_1/edge:bottom|wall", 2, 0, 2},
    {"E hole_1/wall/seam:0", 3, 0, 3.5},
    {"E revolve_1/edge:revolved:{0}|revolved:{1}", -4, 0, 0},
    {"E revolve_1/edge:revolved:{0}|revolved:{3}", -1, 0, 0},
    {"E revolve_1/edge:revolved:{1}|revolved:{2}", -4, 0, 5},
    {"E revolve_1/edge:revolved:{2}|revolved:{3}", -1, 0, 5},
    {"E revolve_1/revolved:{1}/seam:0", 4, 0, 2.5},
    {"E revolve_1/revolved:{3}/seam:0", 1, 0, 2.5},
    {"F hole_1/bottom", 2.5, 0, 1.8998565635},
    {"F hole_1/wall", 2.5, 0, 3.5},
    {"F revolve_1/revolved:{0}", -4, 0, 0},
    {"F revolve_1/revolved:{1}", 0, 0, 2.5},
    {"F revolve_1/revolved:{2}", -4, 0, 5},
    {"F revolve_1/revolved:{3}", 0, 0, 2.5},
};
// hole: 7 faces, 15 edges.
const Place kHole[] = {
    {"E edge:hole_1/wall|primitive_1/bottom", 4, 10, 0},
    {"E edge:hole_1/wall|primitive_1/top", 4, 10, 10},
    {"E hole_1/wall/seam:0", 8, 10, 5},
    {"E primitive_1/edge:back|bottom", 10, 20, 0},
    {"E primitive_1/edge:back|left", 0, 20, 5},
    {"E primitive_1/edge:back|right", 20, 20, 5},
    {"E primitive_1/edge:back|top", 10, 20, 10},
    {"E primitive_1/edge:bottom|front", 10, 0, 0},
    {"E primitive_1/edge:bottom|left", 0, 10, 0},
    {"E primitive_1/edge:bottom|right", 20, 10, 0},
    {"E primitive_1/edge:front|left", 0, 0, 5},
    {"E primitive_1/edge:front|right", 20, 0, 5},
    {"E primitive_1/edge:front|top", 10, 0, 10},
    {"E primitive_1/edge:left|top", 0, 10, 10},
    {"E primitive_1/edge:right|top", 20, 10, 10},
    {"F hole_1/wall", 6, 10, 5},
    {"F primitive_1/back", 10, 20, 5},
    {"F primitive_1/bottom", 10, 10, 0},
    {"F primitive_1/front", 10, 0, 5},
    {"F primitive_1/left", 0, 10, 5},
    {"F primitive_1/right", 20, 10, 5},
    {"F primitive_1/top", 10, 10, 10},
};
// clang-format on

/// The middle of @p edge, by its curve's parameter.
Vec3 middleOf(const hz::topo::Edge& edge) {
    return edge.exactCurve->evaluate(0.5 * (edge.curveStart + edge.curveEnd));
}

/// The mean of the middles of @p face's outer loop's edges.
Vec3 placeOf(const hz::topo::Face& face) {
    Vec3 sum;
    double count = 0.0;
    const hz::topo::HalfEdge* he = face.outerLoop->halfEdge;
    do {
        sum = sum + middleOf(*he->edge);
        count += 1.0;
        he = he->next;
    } while (he != face.outerLoop->halfEdge);
    return sum / count;
}

/// @p tag with the two faces an edge `<source>/edge:<a>|<b>` is named after in sorted order.
std::string canonical(const std::string& tag) {
    const std::size_t edge = tag.find("/edge:");
    if (edge == std::string::npos) return tag;
    const std::size_t a = edge + 6;
    const std::size_t bar = tag.find('|', a);
    if (bar == std::string::npos || tag.find('/', a) < bar) return tag;
    const std::size_t end = std::min(tag.find('/', bar), tag.size());
    std::string first = tag.substr(a, bar - a);
    std::string second = tag.substr(bar + 1, end - bar - 1);
    if (second < first) std::swap(first, second);
    return tag.substr(0, a) + first + "|" + second + tag.substr(end);
}

/// @p recorded with each "{k}" the k-th entity of @p profile's name, "e<id>".
std::string named(std::string recorded, const Profile& profile) {
    for (std::size_t k = 0; k < profile.size(); ++k) {
        const std::string mark = "{" + std::to_string(k) + "}";
        const std::string id = "e" + std::to_string(profile[k]->id());
        for (std::size_t at = recorded.find(mark); at != std::string::npos;
             at = recorded.find(mark)) {
            recorded.replace(at, mark.size(), id);
        }
    }
    return recorded;
}

/// @p solid's faces and edges, each name with its place; a name twice is said.
std::map<std::string, Vec3> placesOf(const hz::topo::Solid& solid) {
    std::map<std::string, Vec3> places;
    for (const auto& face : solid.faces()) {
        if (!face.alive) continue;
        EXPECT_TRUE(places.emplace("F " + face.topoId.tag(), placeOf(face)).second)
            << face.topoId.tag() << " names two faces";
    }
    for (const auto& edge : solid.edges()) {
        if (!edge.alive) continue;
        EXPECT_TRUE(places.emplace("E " + canonical(edge.topoId.tag()), middleOf(edge)).second)
            << edge.topoId.tag() << " names two edges";
    }
    return places;
}

/// @p solid names every face and edge as @p recorded names it, at the same place (within 1e-9 of
/// 100, the parts' reach), and names nothing else.
template <std::size_t N>
void expectNames(const hz::topo::Solid& solid, const Place (&recorded)[N],
                 const Profile& profile = {}) {
    const auto places = placesOf(solid);
    std::set<std::string> known;
    for (const Place& place : recorded) {
        const std::string tag = canonical(named(place.tag, profile));
        known.insert(tag);
        const auto found = places.find(tag);
        if (found == places.end()) {
            ADD_FAILURE() << tag << " is gone";
            continue;
        }
        EXPECT_LT((found->second - Vec3(place.x, place.y, place.z)).length(), 1e-7) << tag;
    }
    for (const auto& entry : places) {
        EXPECT_EQ(known.count(entry.first), 1u) << entry.first << " is a new name";
    }
}

std::shared_ptr<hz::draft::DraftEntity> line(Vec2 a, Vec2 b) {
    return std::make_shared<hz::draft::DraftLine>(a, b);
}

std::shared_ptr<hz::draft::DraftEntity> arc(Vec2 c, double r, double a0, double a1) {
    return std::make_shared<hz::draft::DraftArc>(c, r, a0, a1);
}

/// A slot of @p len between its arcs' centres, @p r about, from (@p x0, @p y0).
Profile slot(double x0, double y0, double len, double r) {
    return {line({x0, y0 - r}, {x0 + len, y0 - r}), arc({x0 + len, y0}, r, -kPi / 2, kPi / 2),
            line({x0 + len, y0 + r}, {x0, y0 + r}), arc({x0, y0}, r, kPi / 2, 3 * kPi / 2)};
}

std::unique_ptr<PrimitiveFeature> box(double w, double h, double d, const char* id) {
    auto b = PrimitiveFeature::makeBox(w, h, d);
    b->restoreFeatureID(id);
    return b;
}

/// The whole name of @p solid's flat face facing up through @p point.
std::optional<std::string> topAt(const hz::topo::Solid& solid, const Vec3& point) {
    const double outward = hz::model::outwardSign(solid);
    for (const auto& face : solid.faces()) {
        const auto plane = hz::model::planeOf(face, outward);
        if (plane && plane->normal.dot(Vec3(0, 0, 1)) > 0.999 &&
            std::abs((point - plane->origin).dot(plane->normal)) < 1e-6) {
            return hz::model::wholeFaceName(face.topoId.tag());
        }
    }
    return std::nullopt;
}

/// A hole @p dia across into @p part's face facing up at @p at, through all or @p depth deep,
/// @p segments round, as `hole_1`.
void drill(Document& part, const Vec3& at, double dia, int segments, bool through = true,
           double depth = 6.0) {
    ASSERT_TRUE(part.rebuildModel()) << part.lastBuildMessage();
    const auto face = topAt(*part.solid(), at);
    ASSERT_TRUE(face.has_value());
    auto hole = hz::doc::HoleFeature::make(*face, at, dia, depth);
    hole->restoreFeatureID("hole_1");
    ASSERT_TRUE(hole->setParameter("segments", segments));
    if (through) {
        ASSERT_TRUE(hole->setParameter("extent", 1));
    }
    part.featureTree().addFeature(std::move(hole));
}

/// @p part, built: its solid.
const hz::topo::Solid& built(Document& part) {
    EXPECT_TRUE(part.rebuildModel()) << part.lastBuildMessage();
    EXPECT_NE(part.solid(), nullptr);
    return *part.solid();
}

}  // namespace

// A box joined by a cylinder standing in it: the top round the cylinder, one face (its two pieces
// on master), and the cylinder's side above it.
TEST(DownstreamNumbering, AJoinsNames) {
    Document part;
    part.setType(DocumentType::Part);
    part.featureTree().addFeature(box(20, 20, 10, "primitive_1"));
    auto cylinder = PrimitiveFeature::makeCylinder(4, 20);
    cylinder->restoreFeatureID("primitive_2");
    ASSERT_TRUE(cylinder->setParameter("segments", 8));
    ASSERT_TRUE(cylinder->setVector("basePoint", Vec3(10, 10, 0)));
    cylinder->setOperation(hz::doc::BodyOperation::Join);
    part.featureTree().addFeature(std::move(cylinder));
    expectNames(built(part), kJoin);
}

// A box less a slot (lines and arcs) extruded through it.
TEST(DownstreamNumbering, ACutsNames) {
    Document part;
    part.setType(DocumentType::Part);
    part.featureTree().addFeature(box(30, 20, 10, "primitive_1"));
    const Profile profile = slot(8, 10, 12, 3);
    auto sketch = std::make_shared<hz::doc::Sketch>();
    for (const auto& e : profile) sketch->addEntity(e);
    part.addSketch(sketch);
    auto cut = std::make_unique<hz::doc::ExtrudeFeature>(sketch, Vec3(0, 0, 1), 10.0);
    cut->restoreFeatureID("extrude_1");
    ASSERT_TRUE(cut->setParameter("segments", 8));
    cut->setOperation(hz::doc::BodyOperation::Cut);
    part.featureTree().addFeature(std::move(cut));
    expectNames(built(part), kCut, profile);
}

// A cylinder shelled through its top.
TEST(DownstreamNumbering, AShellsNames) {
    Document part;
    part.setType(DocumentType::Part);
    auto cylinder = PrimitiveFeature::makeCylinder(5, 10);
    cylinder->restoreFeatureID("primitive_1");
    ASSERT_TRUE(cylinder->setParameter("segments", 8));
    part.featureTree().addFeature(std::move(cylinder));
    ASSERT_TRUE(part.rebuildModel()) << part.lastBuildMessage();
    const auto top = topAt(*part.solid(), Vec3(0, 0, 10));
    ASSERT_TRUE(top.has_value());
    auto shell = std::make_unique<hz::doc::ShellFeature>(
        1.0, std::vector<hz::topo::TopologyID>{hz::topo::TopologyID::fromTag(*top)});
    shell->restoreFeatureID("shell_1");
    part.featureTree().addFeature(std::move(shell));
    expectNames(built(part), kShell);
}

// A box with a hole through it, the hole patterned three times along it.
TEST(DownstreamNumbering, APatternsNames) {
    Document part;
    part.setType(DocumentType::Part);
    part.featureTree().addFeature(box(40, 20, 10, "primitive_1"));
    drill(part, Vec3(8, 10, 10), 4, 8);
    auto row = hz::doc::PatternFeature::makeLinear(Vec3(1, 0, 0), 10.0, 3);
    row->restoreFeatureID("pattern_1");
    row->setTargets({"hole_1"});
    part.featureTree().addFeature(std::move(row));
    expectNames(built(part), kPattern);
}

// A slot (lines and arcs) extruded, with a hole through it off its middle.
TEST(DownstreamNumbering, ADrilledExtrudesNames) {
    Document part;
    part.setType(DocumentType::Part);
    const Profile profile = slot(0, 0, 20, 5);
    auto sketch = std::make_shared<hz::doc::Sketch>();
    for (const auto& e : profile) sketch->addEntity(e);
    part.addSketch(sketch);
    auto extrude = std::make_unique<hz::doc::ExtrudeFeature>(sketch, Vec3(0, 0, 1), 6.0);
    extrude->restoreFeatureID("extrude_1");
    ASSERT_TRUE(extrude->setParameter("segments", 8));
    part.featureTree().addFeature(std::move(extrude));
    drill(part, Vec3(6, 1, 6), 3, 8);
    expectNames(built(part), kExtrude, profile);
}

// A ring turned from a rectangle on the XZ plane about the z axis, a blind hole into its top.
TEST(DownstreamNumbering, ADrilledRevolvesNames) {
    Document part;
    part.setType(DocumentType::Part);
    const Profile profile = {line({1, 0}, {4, 0}), line({4, 0}, {4, 5}), line({4, 5}, {1, 5}),
                             line({1, 5}, {1, 0})};
    auto sketch = std::make_shared<hz::doc::Sketch>(
        hz::draft::SketchPlane(Vec3(0, 0, 0), Vec3(0, -1, 0), Vec3(1, 0, 0)));
    for (const auto& e : profile) sketch->addEntity(e);
    part.addSketch(sketch);
    auto revolve =
        std::make_unique<hz::doc::RevolveFeature>(sketch, Vec3(0, 0, 0), Vec3(0, 0, 1), 2 * kPi);
    revolve->restoreFeatureID("revolve_1");
    ASSERT_TRUE(revolve->setParameter("segments", 8));
    part.featureTree().addFeature(std::move(revolve));
    drill(part, Vec3(2.5, 0, 5), 1, 8, false, 3.0);
    expectNames(built(part), kRevolve, profile);
}

// A box drilled through off its middle.
TEST(DownstreamNumbering, AHolesNames) {
    Document part;
    part.setType(DocumentType::Part);
    part.featureTree().addFeature(box(20, 20, 10, "primitive_1"));
    drill(part, Vec3(6, 10, 10), 4, 8);
    expectNames(built(part), kHole);
}

// A chamfer round a boss that a box's side cuts in two ends on that side in two lines. A Boolean
// numbers them by the order it has the faces of the chamfer in, which files of format 34 were saved
// with: turned about, `piece:0` was at the other end, and nothing said so.
TEST(DownstreamNumbering, TheEndsOfAChamferKeepTheirNumbers) {
    Document part;
    part.setType(DocumentType::Part);
    part.featureTree().addFeature(box(27, 29, 10, "primitive_1"));
    auto boss = PrimitiveFeature::makeCylinder(1.722, 11.278);
    boss->restoreFeatureID("primitive_2");
    ASSERT_TRUE(boss->setVector("basePoint", Vec3(-0.272, 8.005, 0.809)));
    boss->setOperation(hz::doc::BodyOperation::Join);
    part.featureTree().addFeature(std::move(boss));
    const std::string rim = "primitive_2/edge:bottom|side";
    auto chamfer = std::make_unique<hz::doc::ChamferFeature>(
        std::vector<hz::topo::TopologyID>{hz::topo::TopologyID::fromTag(rim)}, 0.761);
    chamfer->restoreFeatureID("chamfer_1");
    part.featureTree().addFeature(std::move(chamfer));
    ASSERT_TRUE(part.rebuildModel()) << part.lastBuildMessage();
    ASSERT_NE(part.solid(), nullptr);
    std::map<std::string, double> along;  // y
    for (const auto& edge : part.solid()->edges()) {
        const std::string name = edge.topoId.tag();
        if (name.rfind("edge:chamfer_1/chamfer/", 0) != 0) continue;
        if (name.find("|primitive_1/left/piece:") == std::string::npos) continue;
        along[name.substr(name.size() - 2)] =
            0.5 * (edge.halfEdge->origin->point.y + edge.halfEdge->twin->origin->point.y);
    }
    ASSERT_EQ(along.size(), 2U);
    EXPECT_NEAR(along.at(":0"), 9.316, 0.01);
    EXPECT_NEAR(along.at(":1"), 6.694, 0.01);
}

// A length on a sheet measures the edge it names, one of two pieces and never the other. Recorded
// on master with the edges that a drilled box's bottom, in two pieces, had:
// `edge:bottom/piece:0|front` was 14 long and its neighbour 6, and a copy cut from the exact box,
// which numbered them the other way round, read 6 for the first and said nothing (stage 3's
// regression set). A drilled bottom is one face now, its edges the box's own; so the box is grooved
// too, and the groove cuts them in two, 12 and 6 long, called on the sheet what the part calls them
// (until part 2's second reading, after the pieces of the faces beside them, so that a fillet
// anywhere, which leaves the part in facets, lost each). The name of a piece there is none of is
// not drawn. (A sheet of before finds the edges it named:
// test_DrawingDocumentIO.)
TEST(DownstreamNumbering, ASheetsLengthMeasuresTheEdgeItNames) {
    const auto dir = std::filesystem::temp_directory_path() / "hz_downstream_numbering";
    std::filesystem::create_directories(dir);
    Document part;
    part.setType(DocumentType::Part);
    part.featureTree().addFeature(box(20, 20, 10, "primitive_1"));
    drill(part, Vec3(6, 10, 10), 4, 32);
    auto groove = box(2, 30, 3, "primitive_2");
    ASSERT_TRUE(groove->setVector("basePoint", Vec3(12, -5, -1)));
    groove->setOperation(hz::doc::BodyOperation::Cut);
    part.featureTree().addFeature(std::move(groove));
    const hz::topo::Solid& solid = built(part);
    const std::string partPath = (dir / "drilled.hzpart").string();
    ASSERT_TRUE(hz::io::NativeFormat::save(partPath, part));
    hz::io::DrawingDocumentSpec spec;
    spec.partPath = partPath;
    spec.views = hz::io::DrawingDocumentIO::viewsOf(
        hz::model::DrawingGenerator::sheetLayout(solid, spec.sheet, spec.titleBlock));
    const std::vector<std::pair<std::string, double>> lengths = {
        {"primitive_1/edge:bottom|front/piece:1", 12.0},
        {"primitive_1/edge:bottom|front/piece:0", 6.0},
        {"primitive_1/edge:back|bottom/piece:0", 12.0},
        {"primitive_1/edge:front|top", 20.0}};
    const std::string none = "primitive_1/edge:bottom|front/piece:2";
    for (const auto& length : lengths) {
        EXPECT_EQ(hz::model::findEdges(*part.solid(), length.first).size(), 1u);
        EXPECT_EQ(hz::model::findEdges(solid, length.first).size(), 1u);
    }
    ASSERT_FALSE(spec.views.empty());
    for (const auto& length : lengths) {
        spec.views.front().dimensions.push_back(
            {length.first, hz::io::DrawingDimensionSpec::Kind::Length});
    }
    spec.views.front().dimensions.push_back({none, hz::io::DrawingDimensionSpec::Kind::Length});
    const std::string sheet = (dir / "drilled.hzdwg").string();
    ASSERT_TRUE(hz::io::DrawingDocumentIO::save(sheet, spec));
    hz::io::DrawingDocumentSpec read;
    hz::model::Drawing drawing;
    std::string error;
    ASSERT_TRUE(hz::io::DrawingDocumentIO::load(sheet, read, drawing, &error)) << error;
    ASSERT_FALSE(drawing.views.empty());
    std::map<std::string, double> measured;
    for (const auto& dimension : drawing.views.front().dimensions) {
        measured[dimension.edge.tag()] = dimension.value;
    }
    for (const auto& length : lengths) {
        const auto found = measured.find(length.first);
        ASSERT_NE(found, measured.end()) << length.first << " is not drawn";
        EXPECT_NEAR(found->second, length.second, 1e-9) << length.first;
    }
    EXPECT_EQ(measured.count(none), 0u);
    std::filesystem::remove_all(dir);
}
