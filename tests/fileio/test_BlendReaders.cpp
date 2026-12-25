// What reads a part reads its blends as they are (stage 6): a drawing, cut from the exact part,
// draws the edges along which a fillet meets its faces as tangent edges and every other as a sharp
// one, and reads a round edge's radius off it; a mate finds a blend's axis, centre and radius, and
// a round edge's circle; a hole whose rim is blended is still a hole to call out; and the display
// shows every edge.

#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <functional>
#include <map>
#include <memory>
#include <set>
#include <string>
#include <utility>
#include <vector>

#include "horizon/document/Document.h"
#include "horizon/document/FeatureTree.h"
#include "horizon/document/Sketch.h"
#include "horizon/drafting/DraftArc.h"
#include "horizon/drafting/DraftCircle.h"
#include "horizon/drafting/DraftLine.h"
#include "horizon/drafting/SketchPlane.h"
#include "horizon/fileio/DrawingDocumentIO.h"
#include "horizon/geometry/MeshData.h"
#include "horizon/geometry/curves/AnalyticCurves.h"
#include "horizon/geometry/surfaces/AnalyticSurfaces.h"
#include "horizon/math/Constants.h"
#include "horizon/modeling/DrawingDimension.h"
#include "horizon/modeling/DrawingProjection.h"
#include "horizon/modeling/EdgeProjection.h"
#include "horizon/modeling/ExactBlend.h"
#include "horizon/modeling/MateGeometry.h"
#include "horizon/modeling/Naming.h"
#include "horizon/topology/Solid.h"

namespace {

namespace doc = hz::doc;
namespace geo = hz::geo;
namespace model = hz::model;
namespace topo = hz::topo;
using hz::io::DrawingDocumentIO;
using hz::math::Vec2;
using hz::math::Vec3;
using Kind = hz::model::ProjectedEdge::Kind;

template <class Feature>
void add(doc::Document& part, std::unique_ptr<Feature> feature, const std::string& id) {
    feature->restoreFeatureID(id);
    part.featureTree().addFeature(std::move(feature));
}

/// The names of the built part's edges that @p keep says, but for its faces' seams.
std::vector<topo::TopologyID> edgesOf(
    doc::Document& part,
    const std::function<bool(const std::string&)>& keep = [](const auto&) { return true; }) {
    part.setType(doc::DocumentType::Part);
    EXPECT_TRUE(part.rebuildModel()) << part.lastBuildMessage();
    std::vector<topo::TopologyID> names;
    if (part.exactSolid() == nullptr) return names;
    for (const topo::Edge& e : part.exactSolid()->edges()) {
        if (e.halfEdge->face != e.halfEdge->twin->face && keep(e.topoId.tag())) {
            names.push_back(e.topoId);
        }
    }
    EXPECT_FALSE(names.empty());
    return names;
}

/// What reads @p part, against its exact solid.
void check(doc::Document& part) {
    part.setType(doc::DocumentType::Part);
    ASSERT_TRUE(part.rebuildModel()) << part.lastBuildMessage();
    const topo::Solid* exact = part.exactSolid();
    ASSERT_NE(exact, nullptr);
    std::string error;
    const auto sheet = DrawingDocumentIO::cutForSheet(*exact, 1.0, &error);
    ASSERT_NE(sheet, nullptr) << error;

    // The kinds each edge is drawn as, over four views; and the display's lines.
    std::map<std::string, std::set<Kind>> drawn;
    for (const auto view : {model::StandardView::Isometric, model::StandardView::Front,
                            model::StandardView::Top, model::StandardView::Right}) {
        for (const auto& e : model::DrawingProjection::project(
                 *sheet, model::DrawingProjection::standardView(view))) {
            if (e.kind == Kind::Silhouette) continue;
            drawn[model::logicalEdge(e.sourceEdge.tag())].insert(e.kind);
        }
    }
    std::set<std::string> shown;
    ASSERT_NE(part.exactMesh(), nullptr);
    for (const auto& line : part.exactMesh()->edges) shown.insert(line.tag);

    std::size_t edges = 0;
    for (const topo::Edge& e : exact->edges()) {
        if (e.halfEdge->face == e.halfEdge->twin->face) continue;
        const std::string& tag = e.topoId.tag();
        SCOPED_TRACE(tag);
        ++edges;
        EXPECT_EQ(drawn[tag],
                  std::set<Kind>{model::exact::isSmooth(e) ? Kind::Tangent : Kind::Edge});
        EXPECT_EQ(shown.count(tag), 1u);

        const auto* circle = dynamic_cast<const geo::CircleCurve*>(e.exactCurve.get());
        const auto one =
            std::find_if(sheet->edges().begin(), sheet->edges().end(),
                         [&](const auto& c) { return model::logicalEdge(c.topoId.tag()) == tag; });
        ASSERT_NE(one, sheet->edges().end());
        double radius = 0.0;
        EXPECT_EQ(model::DrawingDimensioner::measureRadius(*sheet, one->topoId, radius),
                  circle != nullptr);
        const auto frame = model::MateGeometry::frameForEdge(*part.solid(), tag);
        if (circle != nullptr) {
            EXPECT_NEAR(radius, circle->radius(), 1e-9);
            ASSERT_TRUE(frame.has_value());
            EXPECT_EQ(frame->kind, model::MateFrameKind::Circle);
            EXPECT_NEAR(frame->radius, circle->radius(), 1e-6);
            EXPECT_LT((frame->origin - circle->frame().origin).length(), 1e-6);
        } else if (e.exactCurve->kind() == geo::CurveKind::Line) {
            ASSERT_TRUE(frame.has_value());
            EXPECT_EQ(frame->kind, model::MateFrameKind::Line);
        }
    }
    EXPECT_EQ(drawn.size(), edges) << "no other line is drawn as an edge";
    EXPECT_EQ(shown.size(), edges);

    for (const topo::Face& f : exact->faces()) {
        SCOPED_TRACE(f.topoId.tag());
        const topo::Face* facet = model::MateGeometry::findFace(*part.solid(), f.topoId);
        ASSERT_NE(facet, nullptr);
        const auto frame = model::MateGeometry::frameForFace(*facet);
        if (const auto* rod = dynamic_cast<const geo::Cylinder*>(f.exactSurface.get())) {
            ASSERT_TRUE(frame.has_value());
            EXPECT_EQ(frame->kind, model::MateFrameKind::Cylindrical);
            EXPECT_NEAR(frame->radius, rod->radius(), 1e-9);
            EXPECT_LT(frame->direction.cross(rod->frame().z).length(), 1e-9);
            EXPECT_LT((frame->origin - rod->frame().origin).cross(rod->frame().z).length(), 1e-6);
        } else if (const auto* ball = dynamic_cast<const geo::Sphere*>(f.exactSurface.get())) {
            ASSERT_TRUE(frame.has_value());
            EXPECT_EQ(frame->kind, model::MateFrameKind::Spherical);
            EXPECT_NEAR(frame->radius, ball->radius(), 1e-9);
            EXPECT_LT((frame->origin - ball->frame().origin).length(), 1e-6);
        }
    }
}

std::unique_ptr<doc::PrimitiveFeature> box() {
    return doc::PrimitiveFeature::makeBox(20.0, 16.0, 10.0);
}

/// @p part with an extrusion of @p entities from @p from by @p by, named @p id.
void extrude(doc::Document& part, const hz::draft::SketchPlane& plane,
             const std::vector<std::shared_ptr<hz::draft::DraftEntity>>& entities, double by,
             const std::string& id, doc::BodyOperation how) {
    auto sketch = std::make_shared<doc::Sketch>(plane);
    for (const auto& e : entities) sketch->addEntity(e);
    part.addSketch(sketch);
    auto feature = std::make_unique<doc::ExtrudeFeature>(sketch, plane.normal(), by);
    feature->setOperation(how);
    add(part, std::move(feature), id);
}

}  // namespace

TEST(BlendReaders, ABoxRoundedAllRound) {
    doc::Document part;
    add(part, box(), "box");
    add(part, std::make_unique<doc::FilletFeature>(edgesOf(part), 2.0), "round");
    check(part);
}

TEST(BlendReaders, ARodRoundedAtOneEndAndBevelledAtTheOther) {
    doc::Document part;
    add(part, doc::PrimitiveFeature::makeCylinder(5.0, 10.0), "rod");
    const auto at = [&part](const std::string& end) {
        return edgesOf(part,
                       [&](const std::string& tag) { return tag.find(end) != std::string::npos; });
    };
    add(part, std::make_unique<doc::FilletFeature>(at("top"), 1.5), "round");
    add(part, std::make_unique<doc::ChamferFeature>(at("bottom"), 1.0), "bevel");
    check(part);
}

// The rim of a slot's block: straight, round, and smooth at the joins, which the blend goes on
// round.
TEST(BlendReaders, ASlotsRimRounded) {
    doc::Document part;
    const hz::draft::SketchPlane plane(Vec3(0, 0, 0), Vec3(0, 0, 1), Vec3(1, 0, 0));
    extrude(part, plane,
            {std::make_shared<hz::draft::DraftLine>(Vec2(-6, -3), Vec2(6, -3)),
             std::make_shared<hz::draft::DraftArc>(Vec2(6, 0), 3.0, -hz::math::kPi / 2,
                                                   hz::math::kPi / 2),
             std::make_shared<hz::draft::DraftLine>(Vec2(6, 3), Vec2(-6, 3)),
             std::make_shared<hz::draft::DraftArc>(Vec2(-6, 0), 3.0, hz::math::kPi / 2,
                                                   3 * hz::math::kPi / 2)},
            5.0, "slot", doc::BodyOperation::NewBody);
    auto top = edgesOf(
        part, [](const std::string& tag) { return tag.find("cap_top") != std::string::npos; });
    top.resize(1);
    add(part, std::make_unique<doc::FilletFeature>(top, 1.0), "round");
    check(part);
}

// Where two rods meet the blend is fitted, and its edges are no circles.
TEST(BlendReaders, ARodRoundedWhereItLeavesAnother) {
    doc::Document part;
    add(part, doc::PrimitiveFeature::makeCylinder(5.0, 20.0), "rod");
    const hz::draft::SketchPlane plane(Vec3(0, 0, 10), Vec3(1, 0, 0), Vec3(0, 1, 0));
    extrude(part, plane, {std::make_shared<hz::draft::DraftCircle>(Vec2(0, 0), 3.0)}, 12.0,
            "branch", doc::BodyOperation::Join);
    const auto foot = edgesOf(part, [](const std::string& tag) {
        return tag.find("rod/side") != std::string::npos && tag.find("branch") != std::string::npos;
    });
    add(part, std::make_unique<doc::FilletFeature>(foot, 0.8), "round");
    check(part);
}

// A hole whose rim is rounded or bevelled is called out from the edge its wall ends at now, or from
// the one on the face, by the hole's own sizes.
TEST(BlendReaders, ABlendedHoleIsStillAHoleToCallOut) {
    for (const bool bevel : {false, true}) {
        SCOPED_TRACE(bevel);
        doc::Document part;
        add(part, box(), "box");
        add(part, doc::HoleFeature::make("box/top", Vec3(10, 8, 10), 5.0, 6.0), "hole_1");
        const auto rim =
            edgesOf(part, [](const std::string& tag) { return tag == "edge:box/top|hole_1/wall"; });
        if (bevel) {
            add(part, std::make_unique<doc::ChamferFeature>(rim, 1.0), "fillet_1");
        } else {
            add(part, std::make_unique<doc::FilletFeature>(rim, 1.0), "fillet_1");
        }
        check(part);
        const auto holes = DrawingDocumentIO::holesOf(part);
        ASSERT_EQ(holes.size(), 1u);
        const std::string face =
            std::string("fillet_1/") + (bevel ? "chamfer" : "fillet") + "/edge:box/top|hole_1/wall";
        std::map<std::string, double> radii;
        for (const topo::Edge& e : part.exactSolid()->edges()) {
            if (const auto* c = dynamic_cast<const geo::CircleCurve*>(e.exactCurve.get())) {
                if (e.halfEdge->face != e.halfEdge->twin->face) {
                    radii[e.topoId.tag()] = c->radius();
                }
            }
        }
        for (const auto& [name, radius] :
             {std::pair{"edge:" + face + "|hole_1/wall", 2.5}, {"edge:box/top|" + face, 3.5}}) {
            SCOPED_TRACE(name);
            ASSERT_EQ(radii.count(name), 1u);
            EXPECT_NEAR(radii[name], radius, 1e-12);
            const auto* hole = DrawingDocumentIO::holeOfEdge(holes, name);
            ASSERT_NE(hole, nullptr);
            EXPECT_EQ(hole->diameter, 5.0);
        }
    }
}
