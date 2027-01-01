#include <gtest/gtest.h>

#include <algorithm>
#include <cstdio>
#include <filesystem>
#include <fstream>
#include <memory>
#include <nlohmann/json.hpp>
#include <set>
#include <string>

#include "../Solids.h"
#include "StepTestText.h"
#include "horizon/constraint/Constraint.h"
#include "horizon/constraint/ConstraintSystem.h"
#include "horizon/document/Document.h"
#include "horizon/document/FeatureTree.h"
#include "horizon/document/Sketch.h"
#include "horizon/drafting/DraftArc.h"
#include "horizon/drafting/DraftCircle.h"
#include "horizon/drafting/DraftEllipse.h"
#include "horizon/drafting/DraftLine.h"
#include "horizon/drafting/DraftSpline.h"
#include "horizon/drafting/SketchPlane.h"
#include "horizon/fileio/ImportReport.h"
#include "horizon/fileio/NativeFormat.h"
#include "horizon/fileio/StepFormat.h"
#include "horizon/geometry/MeshData.h"
#include "horizon/geometry/surfaces/AnalyticSurfaces.h"
#include "horizon/math/Constants.h"
#include "horizon/modeling/ChordResolution.h"
#include "horizon/modeling/MassProperties.h"
#include "horizon/topology/ExactTolerance.h"
#include "horizon/topology/ExactValidator.h"
#include "horizon/topology/Solid.h"

using namespace hz::doc;
using hz::io::NativeFormat;
using hz::math::Vec2;
using hz::math::Vec3;

namespace {

std::shared_ptr<Sketch> makeRectSketch(double w, double h) {
    auto sketch = std::make_shared<Sketch>();
    sketch->addEntity(std::make_shared<hz::draft::DraftLine>(Vec2(0, 0), Vec2(w, 0)));
    sketch->addEntity(std::make_shared<hz::draft::DraftLine>(Vec2(w, 0), Vec2(w, h)));
    sketch->addEntity(std::make_shared<hz::draft::DraftLine>(Vec2(w, h), Vec2(0, h)));
    sketch->addEntity(std::make_shared<hz::draft::DraftLine>(Vec2(0, h), Vec2(0, 0)));
    return sketch;
}

std::string tempPath(const std::string& name) {
    return (std::filesystem::temp_directory_path() / name).string();
}

// Build a part document: rectangle sketch + extrude along a NON-default
// direction so the round-trip test catches direction loss.
void buildBoxPart(Document& doc, const Vec3& direction, double distance) {
    doc.setType(DocumentType::Part);
    auto sketch = makeRectSketch(10.0, 5.0);
    sketch->setName("Profile");
    doc.addSketch(sketch);
    doc.featureTree().addFeature(std::make_unique<ExtrudeFeature>(sketch, direction, distance));
    doc.rebuildModel();
}

}  // namespace

// ---------------------------------------------------------------------------
// PartRoundTripPreservesTypeAndFeatureTree
// ---------------------------------------------------------------------------

TEST(PartFormatTest, PartRoundTripPreservesTypeAndFeatureTree) {
    Document original;
    buildBoxPart(original, Vec3(0, 0, -1), 7.5);
    ASSERT_NE(original.solid(), nullptr);

    std::string path = tempPath("hz_test_part_roundtrip.hzpart");
    ASSERT_TRUE(NativeFormat::save(path, original));

    Document loaded;
    ASSERT_TRUE(NativeFormat::load(path, loaded));

    EXPECT_EQ(loaded.type(), DocumentType::Part);
    ASSERT_EQ(loaded.featureTree().featureCount(), 1u);

    const auto* ext = dynamic_cast<const ExtrudeFeature*>(loaded.featureTree().feature(0));
    ASSERT_NE(ext, nullptr);
    EXPECT_DOUBLE_EQ(ext->distance(), 7.5);
    EXPECT_DOUBLE_EQ(ext->direction().x, 0.0);
    EXPECT_DOUBLE_EQ(ext->direction().y, 0.0);
    EXPECT_DOUBLE_EQ(ext->direction().z, -1.0);

    // The feature references the real profile sketch, not an arbitrary index.
    ASSERT_NE(ext->sketch(), nullptr);
    EXPECT_EQ(ext->sketch()->name(), "Profile");
    EXPECT_EQ(ext->sketch()->entities().size(), 4u);

    // The loaded feature tree must replay successfully.
    EXPECT_TRUE(loaded.rebuildModel());
    EXPECT_NE(loaded.solid(), nullptr);

    std::remove(path.c_str());
}

// ---------------------------------------------------------------------------
// RevolveRoundTripPreservesAxis
// ---------------------------------------------------------------------------

TEST(PartFormatTest, RevolveRoundTripPreservesAxis) {
    Document original;
    original.setType(DocumentType::Part);

    auto sketch = std::make_shared<Sketch>();
    sketch->setName("RevProfile");
    sketch->addEntity(std::make_shared<hz::draft::DraftLine>(Vec2(5, 0), Vec2(10, 0)));
    sketch->addEntity(std::make_shared<hz::draft::DraftLine>(Vec2(10, 0), Vec2(10, 5)));
    sketch->addEntity(std::make_shared<hz::draft::DraftLine>(Vec2(10, 5), Vec2(5, 5)));
    sketch->addEntity(std::make_shared<hz::draft::DraftLine>(Vec2(5, 5), Vec2(5, 0)));
    original.addSketch(sketch);

    original.featureTree().addFeature(
        std::make_unique<RevolveFeature>(sketch, Vec3(1, 2, 3), Vec3(0, 0, 1), 3.14159));

    std::string path = tempPath("hz_test_revolve_roundtrip.hzpart");
    ASSERT_TRUE(NativeFormat::save(path, original));

    Document loaded;
    ASSERT_TRUE(NativeFormat::load(path, loaded));
    ASSERT_EQ(loaded.featureTree().featureCount(), 1u);

    const auto* rev = dynamic_cast<const RevolveFeature*>(loaded.featureTree().feature(0));
    ASSERT_NE(rev, nullptr);
    EXPECT_DOUBLE_EQ(rev->angle(), 3.14159);
    EXPECT_DOUBLE_EQ(rev->axisPoint().x, 1.0);
    EXPECT_DOUBLE_EQ(rev->axisPoint().y, 2.0);
    EXPECT_DOUBLE_EQ(rev->axisPoint().z, 3.0);
    EXPECT_DOUBLE_EQ(rev->axisDir().z, 1.0);
    ASSERT_NE(rev->sketch(), nullptr);
    EXPECT_EQ(rev->sketch()->name(), "RevProfile");

    std::remove(path.c_str());
}

// Ellipses and splines in a profile, with corners and without, come back as what they made, and
// what was picked of it is found again.
TEST(PartFormatTest, ProfilesOfEllipsesAndSplinesRoundTrip) {
    using hz::draft::DraftEllipse;
    using hz::draft::DraftSpline;
    Document original;
    original.setType(DocumentType::Part);
    auto plate = makeRectSketch(100.0, 60.0);
    const auto oval = std::make_shared<DraftEllipse>(Vec2(25, 30), 15.0, 8.0, 0.3);
    plate->addEntity(oval);
    const auto cam = std::make_shared<DraftSpline>(
        std::vector<Vec2>{{85, 30}, {80, 40}, {70, 38}, {60, 45}, {55, 25}, {70, 15}}, true);
    plate->addEntity(cam);
    const Vec2 tip(70, 50);  // a corner of the next one
    const auto drop =
        DraftSpline::onKnots({tip, {90, 58}, {50, 58}, tip}, {}, 3, {0, 0, 0, 0, 1, 1, 1, 1});
    ASSERT_TRUE(drop);
    plate->addEntity(drop);
    original.addSketch(plate);
    auto extrude = std::make_unique<ExtrudeFeature>(plate, Vec3(0, 0, 1), 10.0);
    extrude->restoreFeatureID("extrude_1");
    original.featureTree().addFeature(std::move(extrude));
    auto dome = std::make_shared<Sketch>();
    const auto half = std::make_shared<DraftEllipse>(Vec2(120, 30), 12.0, 7.0);
    half->setPart(0.0, hz::math::kPi);
    dome->addEntity(half);
    dome->addEntity(std::make_shared<hz::draft::DraftLine>(half->endPoint(), half->startPoint()));
    original.addSketch(dome);
    original.featureTree().addFeature(
        std::make_unique<RevolveFeature>(dome, Vec3(0, 30, 0), Vec3(1, 0, 0), 2.0 * hz::math::kPi));
    ASSERT_TRUE(original.rebuildModel()) << original.lastBuildMessage();
    const std::string rim =
        "edge:extrude_1/cap_top|extrude_1~hole0/side:e" + std::to_string(oval->id());
    original.featureTree().addFeature(std::make_unique<FilletFeature>(
        std::vector<hz::topo::TopologyID>{hz::topo::TopologyID::fromTag(rim)}, 1.0));
    ASSERT_TRUE(original.rebuildModel()) << original.lastBuildMessage();

    const auto namesOf = [](const Document& of) {
        std::set<std::string> names;
        for (const auto& face : of.solid()->faces()) names.insert(face.topoId.tag());
        return names;
    };
    const auto volumeOf = [](const Document& of) {
        return hz::model::MassPropertiesCalculator::compute(*of.solid()).volume;
    };
    ASSERT_NE(original.solid(), nullptr);
    const std::set<std::string> names = namesOf(original);
    const auto sideOf = [](int hole, const auto& entity) {
        return "extrude_1~hole" + std::to_string(hole) + "/side:e" + std::to_string(entity->id());
    };
    for (const std::string& side :
         {sideOf(0, oval), sideOf(1, cam), sideOf(2, drop) + ".0", sideOf(2, drop) + ".1"}) {
        EXPECT_EQ(names.count(side), 1u) << side;
    }

    const std::string path = tempPath("hz_test_part_free_profiles.hzpart");
    ASSERT_TRUE(NativeFormat::save(path, original));
    Document loaded;
    ASSERT_TRUE(NativeFormat::load(path, loaded));
    ASSERT_TRUE(loaded.rebuildModel()) << loaded.lastBuildMessage();
    ASSERT_NE(loaded.solid(), nullptr);
    EXPECT_EQ(namesOf(loaded), names);
    EXPECT_NEAR(volumeOf(loaded), volumeOf(original), 1e-9 * volumeOf(original));
    std::remove(path.c_str());
}

// A base flange (sheet metal) comes back with its sketch and every size, and
// builds the same sheet.
TEST(PartFormatTest, ABaseFlangeRoundTrips) {
    Document original;
    original.setType(DocumentType::Part);
    auto sketch = std::make_shared<Sketch>();
    sketch->setName("Bracket");
    sketch->addEntity(std::make_shared<hz::draft::DraftLine>(Vec2(0, 0), Vec2(50, 0)));
    sketch->addEntity(std::make_shared<hz::draft::DraftLine>(Vec2(50, 0), Vec2(50, 30)));
    original.addSketch(sketch);
    auto flange = std::make_unique<hz::doc::SheetMetalFeature>(sketch, 2.0, 1.5, 20.0);
    ASSERT_TRUE(flange->setParameter("kFactor", 0.33));
    ASSERT_TRUE(flange->setParameter("flip", 1.0));
    ASSERT_TRUE(flange->setParameter("bendSegments", 12.0));
    const std::string id = flange->featureID();
    original.featureTree().addFeature(std::move(flange));
    ASSERT_TRUE(original.rebuildModel()) << original.lastBuildMessage();
    const double volume = hz::model::MassPropertiesCalculator::compute(*original.solid()).volume;

    const std::string path = tempPath("hz_test_base_flange.hzpart");
    ASSERT_TRUE(NativeFormat::save(path, original));
    Document loaded;
    ASSERT_TRUE(NativeFormat::load(path, loaded));
    ASSERT_EQ(loaded.featureTree().featureCount(), 1u);
    const auto* back =
        dynamic_cast<const hz::doc::SheetMetalFeature*>(loaded.featureTree().feature(0));
    ASSERT_NE(back, nullptr);
    EXPECT_EQ(back->featureID(), id);
    ASSERT_NE(back->sketch(), nullptr);
    EXPECT_EQ(back->sketch()->name(), "Bracket");
    const auto sizes = back->parameters();
    EXPECT_EQ(sizes.at("thickness"), 2.0);
    EXPECT_EQ(sizes.at("bendRadius"), 1.5);
    EXPECT_EQ(sizes.at("kFactor"), 0.33);
    EXPECT_EQ(sizes.at("width"), 20.0);
    EXPECT_EQ(sizes.at("flip"), 1.0);
    EXPECT_EQ(sizes.at("bendSegments"), 12.0);
    ASSERT_TRUE(loaded.rebuildModel()) << loaded.lastBuildMessage();
    EXPECT_NEAR(hz::model::MassPropertiesCalculator::compute(*loaded.solid()).volume, volume, 1e-9);
    std::remove(path.c_str());
}

// ---------------------------------------------------------------------------
// TessellationCacheIsWrittenForBuiltParts
// ---------------------------------------------------------------------------

TEST(PartFormatTest, TessellationCacheIsWrittenForBuiltParts) {
    Document doc;
    buildBoxPart(doc, Vec3(0, 0, 1), 3.0);
    ASSERT_NE(doc.solid(), nullptr);

    std::string path = tempPath("hz_test_part_cache.hzpart");
    ASSERT_TRUE(NativeFormat::save(path, doc));

    auto mesh = NativeFormat::loadPartMesh(path);
    ASSERT_NE(mesh, nullptr);
    EXPECT_FALSE(mesh->positions.empty());
    EXPECT_FALSE(mesh->normals.empty());
    EXPECT_FALSE(mesh->indices.empty());
    EXPECT_EQ(mesh->positions.size() % 3, 0u);
    EXPECT_EQ(mesh->indices.size() % 3, 0u);
    // With its faces and edges by name (Phase 143), as the mesh the part is
    // shown with (Document::mesh) has them: a component drawn from the cache
    // can be clicked.
    EXPECT_TRUE(mesh->hasFaces());
    ASSERT_NE(doc.mesh(), nullptr);
    const hz::geo::MeshData& own = *doc.mesh();
    EXPECT_EQ(mesh->faceTags, own.faceTags);
    EXPECT_EQ(mesh->triangleFaces, own.triangleFaces);
    EXPECT_EQ(mesh->edges.size(), own.edges.size());
    EXPECT_FALSE(mesh->edges.empty());

    std::remove(path.c_str());
}

// ---------------------------------------------------------------------------
// LoadPartMeshReturnsNullWithoutCache
// ---------------------------------------------------------------------------

TEST(PartFormatTest, LoadPartMeshReturnsNullWithoutCache) {
    // A part that was never rebuilt has no solid, hence no cache.
    Document doc;
    doc.setType(DocumentType::Part);

    std::string path = tempPath("hz_test_part_nocache.hzpart");
    ASSERT_TRUE(NativeFormat::save(path, doc));

    EXPECT_EQ(NativeFormat::loadPartMesh(path), nullptr);
    EXPECT_EQ(NativeFormat::loadPartMesh("/nonexistent/file.hzpart"), nullptr);

    std::remove(path.c_str());
}

// ---------------------------------------------------------------------------
// DrawingsKeepHcadTypeTag
// ---------------------------------------------------------------------------

TEST(PartFormatTest, DrawingsKeepHcadTypeTag) {
    Document doc;  // default type: Drawing

    std::string path = tempPath("hz_test_drawing.hcad");
    ASSERT_TRUE(NativeFormat::save(path, doc));

    {
        std::ifstream in(path);
        std::string content((std::istreambuf_iterator<char>(in)), std::istreambuf_iterator<char>());
        EXPECT_NE(content.find("\"hcad\""), std::string::npos);
    }

    Document loaded;
    ASSERT_TRUE(NativeFormat::load(path, loaded));
    EXPECT_EQ(loaded.type(), DocumentType::Drawing);

    std::remove(path.c_str());
}

// ---------------------------------------------------------------------------
// LegacyV15FileStillLoads
// ---------------------------------------------------------------------------

TEST(PartFormatTest, LegacyV15FileStillLoads) {
    // Minimal v15 file with the legacy sketchIndex feature reference.
    const char* v15 = R"({
        "version": 15,
        "type": "hcad",
        "entities": [],
        "sketches": [
            {
                "id": 1,
                "name": "Default Sketch",
                "plane": {"origin": [0,0,0], "normal": [0,0,1], "xAxis": [1,0,0]},
                "entities": [
                    {"type": "line", "layer": "0", "start": {"x":0,"y":0}, "end": {"x":4,"y":0}},
                    {"type": "line", "layer": "0", "start": {"x":4,"y":0}, "end": {"x":4,"y":4}},
                    {"type": "line", "layer": "0", "start": {"x":4,"y":4}, "end": {"x":0,"y":4}},
                    {"type": "line", "layer": "0", "start": {"x":0,"y":4}, "end": {"x":0,"y":0}}
                ]
            }
        ],
        "featureTree": [
            {"featureID": "extrude_1", "type": "extrude", "distance": 2.0, "sketchIndex": 0}
        ]
    })";

    std::string path = tempPath("hz_test_v15_compat.hcad");
    {
        std::ofstream out(path);
        out << v15;
    }

    Document loaded;
    ASSERT_TRUE(NativeFormat::load(path, loaded));
    EXPECT_EQ(loaded.type(), DocumentType::Drawing);
    ASSERT_EQ(loaded.featureTree().featureCount(), 1u);

    const auto* ext = dynamic_cast<const ExtrudeFeature*>(loaded.featureTree().feature(0));
    ASSERT_NE(ext, nullptr);
    EXPECT_DOUBLE_EQ(ext->distance(), 2.0);
    // Legacy files carry no direction — the default must apply.
    EXPECT_DOUBLE_EQ(ext->direction().z, 1.0);

    std::remove(path.c_str());
}

// ---------------------------------------------------------------------------
// MalformedTypeFieldDoesNotThrow
// ---------------------------------------------------------------------------

TEST(PartFormatTest, MalformedTypeFieldDoesNotThrow) {
    std::string path = tempPath("hz_test_bad_type.hcad");
    {
        std::ofstream out(path);
        out << R"({"version": 16, "type": null, "entities": []})";
    }

    Document loaded;
    // Must not throw; the malformed tag falls back to Drawing.
    ASSERT_TRUE(NativeFormat::load(path, loaded));
    EXPECT_EQ(loaded.type(), DocumentType::Drawing);

    std::remove(path.c_str());
}

// ---------------------------------------------------------------------------
// LoadPartMeshRejectsInvalidIndices
// ---------------------------------------------------------------------------

TEST(PartFormatTest, LoadPartMeshRejectsInvalidIndices) {
    // Out-of-range index (only 3 vertices, index 999) and negative index
    // must both be rejected instead of producing a mesh that crashes the
    // renderer. (Format 32: a cache of 31 or older is not read at all.)
    std::string outOfRange = tempPath("hz_test_bad_indices.hzpart");
    {
        std::ofstream out(outOfRange);
        out << R"({"version": 33, "type": "hzpart", "entities": [],
                   "tessellationCache": {
                       "positions": [0,0,0, 1,0,0, 0,1,0],
                       "normals": [0,0,1, 0,0,1, 0,0,1],
                       "indices": [0, 1, 999]}})";
    }
    EXPECT_EQ(NativeFormat::loadPartMesh(outOfRange), nullptr);

    std::string negative = tempPath("hz_test_neg_indices.hzpart");
    {
        std::ofstream out(negative);
        out << R"({"version": 33, "type": "hzpart", "entities": [],
                   "tessellationCache": {
                       "positions": [0,0,0, 1,0,0, 0,1,0],
                       "normals": [0,0,1, 0,0,1, 0,0,1],
                       "indices": [0, 1, -1]}})";
    }
    EXPECT_EQ(NativeFormat::loadPartMesh(negative), nullptr);

    // A well-formed cache still loads.
    std::string good = tempPath("hz_test_good_indices.hzpart");
    {
        std::ofstream out(good);
        out << R"({"version": 33, "type": "hzpart", "entities": [],
                   "tessellationCache": {
                       "positions": [0,0,0, 1,0,0, 0,1,0],
                       "normals": [0,0,1, 0,0,1, 0,0,1],
                       "indices": [0, 1, 2]}})";
    }
    auto mesh = NativeFormat::loadPartMesh(good);
    ASSERT_NE(mesh, nullptr);
    EXPECT_EQ(mesh->indices.size(), 3u);

    std::remove(outOfRange.c_str());
    std::remove(negative.c_str());
    std::remove(good.c_str());
}

// ---------------------------------------------------------------------------
// LoftFeatureRoundTrip
// ---------------------------------------------------------------------------

static std::shared_ptr<Sketch> squareOnPlane(double s, double z) {
    const double h = s * 0.5;
    auto sketch = std::make_shared<Sketch>(
        hz::draft::SketchPlane(Vec3(0, 0, z), Vec3(0, 0, 1), Vec3(1, 0, 0)));
    sketch->addEntity(std::make_shared<hz::draft::DraftLine>(Vec2(-h, -h), Vec2(h, -h)));
    sketch->addEntity(std::make_shared<hz::draft::DraftLine>(Vec2(h, -h), Vec2(h, h)));
    sketch->addEntity(std::make_shared<hz::draft::DraftLine>(Vec2(h, h), Vec2(-h, h)));
    sketch->addEntity(std::make_shared<hz::draft::DraftLine>(Vec2(-h, h), Vec2(-h, -h)));
    return sketch;
}

TEST(PartFormatTest, LoftFeatureRoundTrip) {
    Document original;
    original.setType(DocumentType::Part);
    auto s0 = squareOnPlane(6.0, 0.0);
    auto s1 = squareOnPlane(3.0, 10.0);
    original.addSketch(s0);
    original.addSketch(s1);
    original.featureTree().addFeature(
        std::make_unique<LoftFeature>(std::vector<std::shared_ptr<Sketch>>{s0, s1}));
    ASSERT_TRUE(original.rebuildModel());

    std::string path = tempPath("hz_test_loft_roundtrip.hzpart");
    ASSERT_TRUE(NativeFormat::save(path, original));

    Document loaded;
    ASSERT_TRUE(NativeFormat::load(path, loaded));
    ASSERT_EQ(loaded.featureTree().featureCount(), 1u);

    const auto* loft = dynamic_cast<const LoftFeature*>(loaded.featureTree().feature(0));
    ASSERT_NE(loft, nullptr);
    EXPECT_EQ(loft->sections().size(), 2u);
    EXPECT_TRUE(loaded.rebuildModel());
    ASSERT_NE(loaded.solid(), nullptr);
    EXPECT_EQ(loaded.solid()->faceCount(), 6u);

    std::remove(path.c_str());
}

// A loft keeps its guides, each a sketch of its own beside its sections'. One that has none says
// nothing of them, and one whose guide is not there is left out and reported: it would be of
// another shape without it.
TEST(PartFormatTest, ALoftKeepsItsGuides) {
    Document original;
    original.setType(DocumentType::Part);
    auto low = squareOnPlane(6.0, 0.0);
    auto high = squareOnPlane(6.0, 10.0);
    // Along the middles of two of its sides, out by 1 and back.
    const auto side = [](double way) {
        auto sketch = std::make_shared<Sketch>(
            hz::draft::SketchPlane(Vec3(0, 0, 0), Vec3(0, -1, 0), Vec3(1, 0, 0)));
        const double half = std::asin(5.0 / 13.0);
        const double at = way > 0.0 ? 0.0 : std::acos(-1.0);
        sketch->addEntity(std::make_shared<hz::draft::DraftArc>(Vec2(-way * 9.0, 5.0), 13.0,
                                                                at - half, at + half));
        return sketch;
    };
    auto right = side(1.0), left = side(-1.0);
    for (const auto& sketch : {low, high, right, left}) original.addSketch(sketch);
    original.featureTree().addFeature(
        std::make_unique<LoftFeature>(std::vector<std::shared_ptr<Sketch>>{low, high},
                                      std::vector<std::shared_ptr<Sketch>>{right, left}));
    original.featureTree().addFeature(
        std::make_unique<LoftFeature>(std::vector<std::shared_ptr<Sketch>>{low, high}));
    original.featureTree().feature(1)->setOperation(hz::doc::BodyOperation::NewBody);
    ASSERT_TRUE(original.rebuildModel()) << original.lastBuildMessage();

    const std::string text = NativeFormat::documentToJson(original, false);
    Document loaded;
    hz::io::ImportReport report;
    ASSERT_TRUE(NativeFormat::documentFromJson(text, loaded, nullptr, &report));
    EXPECT_TRUE(report.skipped.empty());
    ASSERT_EQ(loaded.featureTree().featureCount(), 2u);
    const auto* loft = dynamic_cast<const LoftFeature*>(loaded.featureTree().feature(0));
    ASSERT_NE(loft, nullptr);
    ASSERT_EQ(loft->sections().size(), 2u);
    ASSERT_EQ(loft->guides().size(), 2u);
    EXPECT_EQ(loft->guides()[0]->id(), right->id());
    EXPECT_EQ(loft->guides()[1]->id(), left->id());
    EXPECT_EQ(loft->sketches().size(), 4u);
    const auto* plain = dynamic_cast<const LoftFeature*>(loaded.featureTree().feature(1));
    ASSERT_NE(plain, nullptr);
    EXPECT_TRUE(plain->guides().empty());
    ASSERT_TRUE(loaded.rebuildModel()) << loaded.lastBuildMessage();
    EXPECT_EQ(NativeFormat::documentToJson(loaded, false), text);

    nlohmann::json root = nlohmann::json::parse(text);
    nlohmann::json& saved = root["featureTree"];
    ASSERT_TRUE(saved[0].contains("guideSketchIds"));
    EXPECT_FALSE(saved[1].contains("guideSketchIds"));
    saved[0]["guideSketchIds"][1] = 999999;
    Document without;
    ASSERT_TRUE(NativeFormat::documentFromJson(root.dump(), without, nullptr, &report));
    EXPECT_EQ(without.featureTree().featureCount(), 1u);
    ASSERT_EQ(report.skipped.size(), 1u);
    EXPECT_NE(report.skipped[0].find("a sketch that guides it is missing"), std::string::npos)
        << report.skipped[0];
}

// A loft keeps the points it starts and ends at, and with one goes through a single section. One
// that has none says nothing of them, and one that does not say where its point is is left out.
TEST(PartFormatTest, ALoftKeepsItsPoints) {
    Document original;
    original.setType(DocumentType::Part);
    auto square = squareOnPlane(6.0, 0.0);
    original.addSketch(square);
    auto made = std::make_unique<LoftFeature>(std::vector<std::shared_ptr<Sketch>>{square});
    made->setEnds(
        {hz::model::LoftPoint{2.5, {}, false}, hz::model::LoftPoint{7.0, {0.5, -1.0}, true}});
    original.featureTree().addFeature(std::move(made));
    ASSERT_TRUE(original.rebuildModel()) << original.lastBuildMessage();

    const std::string text = NativeFormat::documentToJson(original, false);
    Document loaded;
    hz::io::ImportReport report;
    ASSERT_TRUE(NativeFormat::documentFromJson(text, loaded, nullptr, &report));
    EXPECT_TRUE(report.skipped.empty());
    ASSERT_EQ(loaded.featureTree().featureCount(), 1u);
    const auto* loft = dynamic_cast<const LoftFeature*>(loaded.featureTree().feature(0));
    ASSERT_NE(loft, nullptr);
    const hz::model::LoftEnds ends = loft->ends();
    ASSERT_TRUE(ends.start && ends.end);
    EXPECT_EQ(ends.start->height, 2.5);
    EXPECT_FALSE(ends.start->isRounded);
    EXPECT_EQ(ends.end->height, 7.0);
    EXPECT_EQ(ends.end->aside.x, 0.5);
    EXPECT_EQ(ends.end->aside.y, -1.0);
    EXPECT_TRUE(ends.end->isRounded);
    ASSERT_TRUE(loaded.rebuildModel()) << loaded.lastBuildMessage();
    EXPECT_EQ(loaded.solid()->faceCount(), 8u);
    EXPECT_EQ(NativeFormat::documentToJson(loaded, false), text);

    const auto skippedWith = [&](const auto& change) {
        nlohmann::json root = nlohmann::json::parse(text);
        change(root["featureTree"][0]);
        Document without;
        hz::io::ImportReport said;
        EXPECT_TRUE(NativeFormat::documentFromJson(root.dump(), without, nullptr, &said));
        EXPECT_EQ(without.featureTree().featureCount(), 0u);
        return said.skipped.empty() ? std::string() : said.skipped[0];
    };
    EXPECT_NE(skippedWith([](nlohmann::json& saved) {
                  saved.erase("startPoint");
                  saved.erase("endPoint");
              }).find("two or more section sketches, and 1 could be found"),
              std::string::npos);
    EXPECT_NE(skippedWith([](nlohmann::json& saved) {
                  saved["sketchIds"] = {999999};
              }).find("a section sketch, and 0 could be found"),
              std::string::npos);
    EXPECT_FALSE(
        skippedWith([](nlohmann::json& saved) { saved["endPoint"].erase("height"); }).empty());
    EXPECT_FALSE(
        skippedWith([](nlohmann::json& saved) { saved["endPoint"]["aside"] = {1.0}; }).empty());
    EXPECT_FALSE(skippedWith([](nlohmann::json& saved) { saved["startPoint"] = 3; }).empty());

    original.featureTree().feature(0)->setParameter("start", 0);
    original.featureTree().feature(0)->setParameter("stop", 0);
    const nlohmann::json plain =
        nlohmann::json::parse(NativeFormat::documentToJson(original, false));
    EXPECT_FALSE(plain["featureTree"][0].contains("startPoint"));
    EXPECT_FALSE(plain["featureTree"][0].contains("endPoint"));
}

// ---------------------------------------------------------------------------
// SweepFeatureRoundTrip
// ---------------------------------------------------------------------------

TEST(PartFormatTest, SweepFeatureRoundTrip) {
    Document original;
    original.setType(DocumentType::Part);
    auto profile = squareOnPlane(4.0, 0.0);
    auto pathSketch = std::make_shared<Sketch>(
        hz::draft::SketchPlane(Vec3(0, 0, 0), Vec3(0, 1, 0), Vec3(1, 0, 0)));
    pathSketch->addEntity(std::make_shared<hz::draft::DraftLine>(Vec2(0, 0), Vec2(0, 10)));
    original.addSketch(profile);
    original.addSketch(pathSketch);
    original.featureTree().addFeature(std::make_unique<SweepFeature>(profile, pathSketch));
    ASSERT_TRUE(original.rebuildModel());

    std::string path = tempPath("hz_test_sweep_roundtrip.hzpart");
    ASSERT_TRUE(NativeFormat::save(path, original));

    Document loaded;
    ASSERT_TRUE(NativeFormat::load(path, loaded));
    ASSERT_EQ(loaded.featureTree().featureCount(), 1u);

    const auto* sweep = dynamic_cast<const SweepFeature*>(loaded.featureTree().feature(0));
    ASSERT_NE(sweep, nullptr);
    ASSERT_NE(sweep->profile(), nullptr);
    ASSERT_NE(sweep->path(), nullptr);
    EXPECT_TRUE(loaded.rebuildModel());
    ASSERT_NE(loaded.solid(), nullptr);
    EXPECT_EQ(loaded.solid()->faceCount(), 6u);

    std::remove(path.c_str());
}

// ---------------------------------------------------------------------------
// ShellAndDraftFeatureRoundTrip
// ---------------------------------------------------------------------------

TEST(PartFormatTest, ShellFeatureRoundTrip) {
    Document original;
    original.setType(DocumentType::Part);
    auto sketch = makeRectSketch(10.0, 8.0);
    original.addSketch(sketch);
    original.featureTree().addFeature(std::make_unique<ExtrudeFeature>(sketch, Vec3(0, 0, 1), 5.0));
    std::string extId = original.featureTree().feature(0)->featureID();
    original.featureTree().addFeature(std::make_unique<ShellFeature>(
        1.0, std::vector<hz::topo::TopologyID>{hz::topo::TopologyID::make(extId, "cap_top")}));
    ASSERT_TRUE(original.rebuildModel());
    ASSERT_NE(original.solid(), nullptr);

    std::string path = tempPath("hz_test_shell_roundtrip.hzpart");
    ASSERT_TRUE(NativeFormat::save(path, original));

    Document loaded;
    ASSERT_TRUE(NativeFormat::load(path, loaded));
    ASSERT_EQ(loaded.featureTree().featureCount(), 2u);

    const auto* shell = dynamic_cast<const ShellFeature*>(loaded.featureTree().feature(1));
    ASSERT_NE(shell, nullptr);
    EXPECT_DOUBLE_EQ(shell->thickness(), 1.0);
    ASSERT_EQ(shell->removedFaceIds().size(), 1u);
    EXPECT_EQ(shell->removedFaceIds()[0].tag(), extId + "/cap_top");

    EXPECT_EQ(shell->method(), ShellFeature::Method::Offset);

    EXPECT_TRUE(loaded.rebuildModel());
    ASSERT_NE(loaded.solid(), nullptr);
    EXPECT_NEAR(hz::model::MassPropertiesCalculator::compute(*loaded.solid()).volume,
                hz::model::MassPropertiesCalculator::compute(*original.solid()).volume, 1e-9);

    // A shell saved before Phase 163 (no "method") is read as it was made then,
    // for a part in facets; an exact part it hollows as any shell does (stage
    // 6: the prism's cup had 14 faces, the rim in four pieces).
    Document older;
    std::string text = NativeFormat::documentToJson(original, false);
    const std::string method = ",\"method\":\"offset\"";
    const auto at = text.find(method);
    ASSERT_NE(at, std::string::npos) << text;
    text.erase(at, method.size());
    std::string error;
    ASSERT_TRUE(NativeFormat::documentFromJson(text, older, &error)) << error;
    const auto* prism = dynamic_cast<const ShellFeature*>(older.featureTree().feature(1));
    ASSERT_NE(prism, nullptr);
    EXPECT_EQ(prism->method(), ShellFeature::Method::Prism);
    ASSERT_TRUE(older.rebuildModel());
    ASSERT_NE(older.solid(), nullptr) << older.partNote();
    EXPECT_EQ(older.solid()->faceCount(), loaded.solid()->faceCount());
    EXPECT_NEAR(hz::model::MassPropertiesCalculator::compute(*older.solid()).volume,
                hz::model::MassPropertiesCalculator::compute(*original.solid()).volume, 1e-9);

    std::remove(path.c_str());
}

TEST(PartFormatTest, DraftFeatureRoundTrip) {
    Document original;
    original.setType(DocumentType::Part);
    auto sketch = makeRectSketch(10.0, 10.0);
    original.addSketch(sketch);
    original.featureTree().addFeature(std::make_unique<ExtrudeFeature>(sketch, Vec3(0, 0, 1), 5.0));
    original.featureTree().addFeature(
        std::make_unique<DraftFeature>(Vec3(0, 0, 1), Vec3(0, 0, 0), 0.15));
    ASSERT_TRUE(original.rebuildModel());

    std::string path = tempPath("hz_test_draft_roundtrip.hzpart");
    ASSERT_TRUE(NativeFormat::save(path, original));

    Document loaded;
    ASSERT_TRUE(NativeFormat::load(path, loaded));
    ASSERT_EQ(loaded.featureTree().featureCount(), 2u);

    const auto* draft = dynamic_cast<const DraftFeature*>(loaded.featureTree().feature(1));
    ASSERT_NE(draft, nullptr);
    EXPECT_DOUBLE_EQ(draft->angle(), 0.15);
    EXPECT_DOUBLE_EQ(draft->pullDir().z, 1.0);
    EXPECT_TRUE(loaded.rebuildModel());
    ASSERT_NE(loaded.solid(), nullptr);

    std::remove(path.c_str());
}

// ---------------------------------------------------------------------------
// PatternFeatureRoundTrip
// ---------------------------------------------------------------------------

TEST(PartFormatTest, LinearPatternRoundTrip) {
    Document original;
    original.setType(DocumentType::Part);
    auto sketch = makeRectSketch(2.0, 2.0);
    original.addSketch(sketch);
    original.featureTree().addFeature(std::make_unique<ExtrudeFeature>(sketch, Vec3(0, 0, 1), 2.0));
    original.featureTree().addFeature(PatternFeature::makeLinear(Vec3(1, 0, 0), 5.0, 4, {2}));
    ASSERT_TRUE(original.rebuildModel());

    std::string path = tempPath("hz_test_pattern_roundtrip.hzpart");
    ASSERT_TRUE(NativeFormat::save(path, original));

    Document loaded;
    ASSERT_TRUE(NativeFormat::load(path, loaded));
    ASSERT_EQ(loaded.featureTree().featureCount(), 2u);

    const auto* pat = dynamic_cast<const PatternFeature*>(loaded.featureTree().feature(1));
    ASSERT_NE(pat, nullptr);
    EXPECT_EQ(pat->kind(), PatternFeature::Kind::Linear);
    EXPECT_EQ(pat->count(), 4);
    EXPECT_DOUBLE_EQ(pat->scalar(), 5.0);
    ASSERT_EQ(pat->suppressedInstances().size(), 1u);
    EXPECT_EQ(pat->suppressedInstances()[0], 2);

    EXPECT_TRUE(loaded.rebuildModel());
    ASSERT_NE(loaded.solid(), nullptr);
    // 4 instances minus 1 suppressed = 3 bodies.
    EXPECT_EQ(loaded.solid()->shellCount(), 3u);

    std::remove(path.c_str());
}

// ---------------------------------------------------------------------------
// DatumFeatureRoundTrip — reference geometry persists and stays transparent
// ---------------------------------------------------------------------------

TEST(PartFormatTest, DatumFeatureRoundTrip) {
    Document original;
    original.setType(DocumentType::Part);
    auto sketch = makeRectSketch(3.0, 3.0);
    original.addSketch(sketch);
    // Datum plane, then a solid; the datum must survive save/load and not
    // disturb the rebuilt body.
    original.featureTree().addFeature(DatumFeature::makePlane(
        hz::model::DatumPlane{Vec3(0, 0, 7), Vec3(0, 0, 1), Vec3(1, 0, 0)}));
    original.featureTree().addFeature(std::make_unique<ExtrudeFeature>(sketch, Vec3(0, 0, 1), 2.0));
    ASSERT_TRUE(original.rebuildModel());

    std::string path = tempPath("hz_test_datum_roundtrip.hzpart");
    ASSERT_TRUE(NativeFormat::save(path, original));

    Document loaded;
    ASSERT_TRUE(NativeFormat::load(path, loaded));
    ASSERT_EQ(loaded.featureTree().featureCount(), 2u);

    const auto* datum = dynamic_cast<const DatumFeature*>(loaded.featureTree().feature(0));
    ASSERT_NE(datum, nullptr);
    EXPECT_EQ(datum->datumKind(), DatumFeature::DatumKind::Plane);
    EXPECT_TRUE(datum->isConstruction());
    EXPECT_DOUBLE_EQ(datum->origin().z, 7.0);
    EXPECT_DOUBLE_EQ(datum->dirA().z, 1.0);
    EXPECT_DOUBLE_EQ(datum->dirB().x, 1.0);

    EXPECT_TRUE(loaded.rebuildModel());
    ASSERT_NE(loaded.solid(), nullptr);
    EXPECT_EQ(loaded.solid()->faceCount(), 6u);  // just the box

    std::remove(path.c_str());
}

// ---------------------------------------------------------------------------
// PrimitiveFeatureRoundTrip — parametric primitives persist and rebuild
// ---------------------------------------------------------------------------

TEST(PartFormatTest, PrimitiveFeatureRoundTrip) {
    Document original;
    original.setType(DocumentType::Part);
    original.featureTree().addFeature(PrimitiveFeature::makeCone(4.0, 2.0, 6.0));
    ASSERT_TRUE(original.rebuildModel());

    std::string path = tempPath("hz_test_primitive_roundtrip.hzpart");
    ASSERT_TRUE(NativeFormat::save(path, original));

    Document loaded;
    ASSERT_TRUE(NativeFormat::load(path, loaded));
    ASSERT_EQ(loaded.featureTree().featureCount(), 1u);

    const auto* prim = dynamic_cast<const PrimitiveFeature*>(loaded.featureTree().feature(0));
    ASSERT_NE(prim, nullptr);
    EXPECT_EQ(prim->kind(), PrimitiveFeature::Kind::Cone);
    EXPECT_DOUBLE_EQ(prim->p0(), 4.0);
    EXPECT_DOUBLE_EQ(prim->p1(), 2.0);
    EXPECT_DOUBLE_EQ(prim->p2(), 6.0);

    EXPECT_TRUE(loaded.rebuildModel());
    ASSERT_NE(loaded.solid(), nullptr);
    EXPECT_TRUE(loaded.solid()->isValid());

    std::remove(path.c_str());
}

// ---------------------------------------------------------------------------
// FilletFeatureRoundTrip — parametric fillet persists (edge tags + radius)
// ---------------------------------------------------------------------------

TEST(PartFormatTest, FilletFeatureRoundTrip) {
    Document original;
    original.setType(DocumentType::Part);
    original.featureTree().addFeature(PrimitiveFeature::makeBox(10.0, 10.0, 10.0));
    ASSERT_TRUE(original.rebuildModel());
    ASSERT_NE(original.solid(), nullptr);
    ASSERT_FALSE(original.solid()->edges().empty());
    const auto edgeId = original.solid()->edges().front().topoId;
    original.featureTree().addFeature(
        std::make_unique<FilletFeature>(std::vector<hz::topo::TopologyID>{edgeId}, 1.5));
    ASSERT_TRUE(original.rebuildModel());

    std::string path = tempPath("hz_test_fillet_roundtrip.hzpart");
    ASSERT_TRUE(NativeFormat::save(path, original));

    Document loaded;
    ASSERT_TRUE(NativeFormat::load(path, loaded));
    ASSERT_EQ(loaded.featureTree().featureCount(), 2u);

    const auto* fillet = dynamic_cast<const FilletFeature*>(loaded.featureTree().feature(1));
    ASSERT_NE(fillet, nullptr);
    EXPECT_DOUBLE_EQ(fillet->radius(), 1.5);
    ASSERT_EQ(fillet->edgeIds().size(), 1u);
    // The stored edge tag round-trips and still resolves against the rebuilt box.
    EXPECT_TRUE(loaded.rebuildModel());
    ASSERT_NE(loaded.solid(), nullptr);
    EXPECT_TRUE(loaded.solid()->isValid());

    std::remove(path.c_str());
}

// The radii along an edge, and which of its ends they start at.
TEST(PartFormatTest, RadiiAlongAFilletsEdgeAreKept) {
    using hz::doc::EdgeRadii;
    Document original;
    original.setType(DocumentType::Part);
    original.parameterRegistry().setDefinitions({{"r", "3 mm"}});
    original.featureTree().addFeature(PrimitiveFeature::makeBox(20.0, 20.0, 10.0));
    ASSERT_TRUE(original.rebuildModel());
    const std::string box = original.featureTree().feature(0)->featureID();
    const auto along = [&](const std::string& edge, std::vector<hz::model::exact::RadiusAt> radii) {
        return *EdgeRadii::along(*original.solid(), box + "/edge:" + edge, std::move(radii));
    };
    const auto one = hz::topo::TopologyID::fromTag(box + "/edge:back|bottom");
    auto made = std::make_unique<FilletFeature>(
        std::vector<hz::topo::TopologyID>{one}, 0.5,
        std::vector<EdgeRadii>{along("right|top", {{0, 1}, {0.3, 2.5}, {1, 1.75}}),
                               along("left|top", {{0, 1}, {1, 2}})});
    made->setParameterExpression("radius2Stop", "(r / 2)");
    original.featureTree().addFeature(std::move(made));
    ASSERT_TRUE(original.rebuildModel()) << original.lastBuildMessage();
    const auto& kept = dynamic_cast<const FilletFeature&>(*original.featureTree().feature(1));

    const std::string path = tempPath("hz_test_changing_fillet.hzpart");
    ASSERT_TRUE(NativeFormat::save(path, original));
    Document loaded;
    ASSERT_TRUE(NativeFormat::load(path, loaded));
    std::remove(path.c_str());
    const auto* fillet = dynamic_cast<const FilletFeature*>(loaded.featureTree().feature(1));
    ASSERT_NE(fillet, nullptr);
    EXPECT_EQ(fillet->edgeIds(), kept.edgeIds());
    EXPECT_EQ(fillet->parameters(), kept.parameters());
    EXPECT_DOUBLE_EQ(fillet->parameters().at("radius2Stop"), 1.5);
    EXPECT_EQ(fillet->parameterExpressions(), kept.parameterExpressions());
    ASSERT_EQ(fillet->changing().size(), 2u);
    for (std::size_t k = 0; k < 2; ++k) {
        const hz::model::EdgeWay& way = fillet->changing()[k].way;
        const hz::model::EdgeWay& was = kept.changing()[k].way;
        EXPECT_FALSE(way.atStart.empty());
        EXPECT_EQ(way.atStart, was.atStart);
        EXPECT_EQ(way.atEnd, was.atEnd);
        EXPECT_EQ(way.left, was.left);
    }
    ASSERT_TRUE(loaded.rebuildModel()) << loaded.lastBuildMessage();
    const auto measured = [](const Document& of) {
        return hz::model::MassPropertiesCalculator::compute(*of.solid());
    };
    EXPECT_DOUBLE_EQ(measured(loaded).volume, measured(original).volume);
    EXPECT_NEAR(measured(loaded).centerOfMass.distanceTo(measured(original).centerOfMass), 0.0,
                1e-12);
}

// A fillet with one radius all along says nothing of others, as before.
TEST(PartFormatTest, AFilletOfOneRadiusIsWrittenAsBefore) {
    Document original;
    original.setType(DocumentType::Part);
    original.featureTree().addFeature(PrimitiveFeature::makeBox(10.0, 10.0, 10.0));
    ASSERT_TRUE(original.rebuildModel());
    original.featureTree().addFeature(std::make_unique<FilletFeature>(
        std::vector<hz::topo::TopologyID>{original.solid()->edges().front().topoId}, 1.5));
    const std::string path = tempPath("hz_test_plain_fillet.hzpart");
    ASSERT_TRUE(NativeFormat::save(path, original));
    std::ifstream in(path);
    const nlohmann::json file = nlohmann::json::parse(in);
    in.close();
    std::remove(path.c_str());
    const nlohmann::json* fillet = nullptr;
    for (const auto& feature : file.at("featureTree")) {
        if (feature.at("type") == "fillet") fillet = &feature;
    }
    ASSERT_NE(fillet, nullptr);
    EXPECT_FALSE(fillet->contains("changing"));
}

// ---------------------------------------------------------------------------
// ChamferFeatureRoundTrip — parametric chamfer persists (edge tags + distance)
// ---------------------------------------------------------------------------

TEST(PartFormatTest, ChamferFeatureRoundTrip) {
    Document original;
    original.setType(DocumentType::Part);
    original.featureTree().addFeature(PrimitiveFeature::makeBox(10.0, 10.0, 10.0));
    ASSERT_TRUE(original.rebuildModel());
    ASSERT_NE(original.solid(), nullptr);
    ASSERT_FALSE(original.solid()->edges().empty());
    const auto edgeId = original.solid()->edges().front().topoId;
    original.featureTree().addFeature(
        std::make_unique<ChamferFeature>(std::vector<hz::topo::TopologyID>{edgeId}, 0.8));
    ASSERT_TRUE(original.rebuildModel());

    std::string path = tempPath("hz_test_chamfer_roundtrip.hzpart");
    ASSERT_TRUE(NativeFormat::save(path, original));

    Document loaded;
    ASSERT_TRUE(NativeFormat::load(path, loaded));
    ASSERT_EQ(loaded.featureTree().featureCount(), 2u);

    const auto* chamfer = dynamic_cast<const ChamferFeature*>(loaded.featureTree().feature(1));
    ASSERT_NE(chamfer, nullptr);
    EXPECT_DOUBLE_EQ(chamfer->distance(), 0.8);
    ASSERT_EQ(chamfer->edgeIds().size(), 1u);
    EXPECT_TRUE(loaded.rebuildModel());
    ASSERT_NE(loaded.solid(), nullptr);
    EXPECT_TRUE(loaded.solid()->isValid());

    std::remove(path.c_str());
}

// ---------------------------------------------------------------------------
// BooleanFeatureRoundTrip — Boolean operation type persists across save/load
// ---------------------------------------------------------------------------

TEST(PartFormatTest, BooleanFeatureRoundTrip) {
    Document original;
    original.setType(DocumentType::Part);
    original.featureTree().addFeature(PrimitiveFeature::makeBox(10.0, 10.0, 10.0));
    original.featureTree().addFeature(PrimitiveFeature::makeBox(6.0, 6.0, 6.0));
    original.featureTree().addFeature(
        std::make_unique<BooleanFeature>(hz::model::BooleanType::Subtract));

    std::string path = tempPath("hz_test_boolean_roundtrip.hzpart");
    ASSERT_TRUE(NativeFormat::save(path, original));

    Document loaded;
    ASSERT_TRUE(NativeFormat::load(path, loaded));
    ASSERT_EQ(loaded.featureTree().featureCount(), 3u);

    const auto* boolean = dynamic_cast<const BooleanFeature*>(loaded.featureTree().feature(2));
    ASSERT_NE(boolean, nullptr);
    EXPECT_EQ(boolean->booleanType(), hz::model::BooleanType::Subtract);
    EXPECT_EQ(boolean->name(), "Boolean Subtract");

    // The build folds the two boxes through the persisted Boolean.
    ASSERT_TRUE(loaded.rebuildModel()) << loaded.lastBuildMessage();
    EXPECT_EQ(loaded.bodyCount(), 1u);

    std::remove(path.c_str());
}

// ---------------------------------------------------------------------------
// How finely a feature is drawn survives a round trip (Phase 88)
//
// Files written before it was a feature property carry no such field and must still load.
// ---------------------------------------------------------------------------

TEST(PartFormatTest, PrimitiveSegmentsRoundTrip) {
    Document original;
    original.setType(DocumentType::Part);
    auto cylinder = PrimitiveFeature::makeCylinder(5.0, 10.0);
    ASSERT_TRUE(cylinder->setParameter("segments", 96.0));
    original.featureTree().addFeature(std::move(cylinder));
    ASSERT_TRUE(original.rebuildModel());
    const size_t originalFaces = original.solid()->faceCount();

    std::string path = tempPath("hz_test_primitive_segments.hzpart");
    ASSERT_TRUE(NativeFormat::save(path, original));

    Document loaded;
    ASSERT_TRUE(NativeFormat::load(path, loaded));
    const auto* prim = dynamic_cast<const PrimitiveFeature*>(loaded.featureTree().feature(0));
    ASSERT_NE(prim, nullptr);
    EXPECT_EQ(prim->segments(), 96);

    // The reloaded feature must rebuild the same solid, not the default one.
    ASSERT_TRUE(loaded.rebuildModel());
    EXPECT_EQ(loaded.solid()->faceCount(), originalFaces);

    std::remove(path.c_str());
}

TEST(PartFormatTest, RevolveSegmentsRoundTrip) {
    Document original;
    original.setType(DocumentType::Part);
    auto sketch = std::make_shared<Sketch>();
    sketch->addEntity(std::make_shared<hz::draft::DraftLine>(Vec2(5, 0), Vec2(10, 0)));
    sketch->addEntity(std::make_shared<hz::draft::DraftLine>(Vec2(10, 0), Vec2(10, 5)));
    sketch->addEntity(std::make_shared<hz::draft::DraftLine>(Vec2(10, 5), Vec2(5, 5)));
    sketch->addEntity(std::make_shared<hz::draft::DraftLine>(Vec2(5, 5), Vec2(5, 0)));
    original.addSketch(sketch);
    auto revolve = std::make_unique<RevolveFeature>(sketch, Vec3::Zero, Vec3::UnitY, 3.14159265);
    ASSERT_TRUE(revolve->setParameter("segments", 48.0));
    original.featureTree().addFeature(std::move(revolve));
    ASSERT_TRUE(original.rebuildModel());
    const size_t originalFaces = original.solid()->faceCount();

    std::string path = tempPath("hz_test_revolve_segments.hzpart");
    ASSERT_TRUE(NativeFormat::save(path, original));

    Document loaded;
    ASSERT_TRUE(NativeFormat::load(path, loaded));
    const auto* rev = dynamic_cast<const RevolveFeature*>(loaded.featureTree().feature(0));
    ASSERT_NE(rev, nullptr);
    EXPECT_EQ(rev->segments(), 48);

    ASSERT_TRUE(loaded.rebuildModel());
    EXPECT_EQ(loaded.solid()->faceCount(), originalFaces);

    std::remove(path.c_str());
}

TEST(PartFormatTest, SweepSegmentsRoundTrip) {
    Document original;
    original.setType(DocumentType::Part);
    auto profile = squareOnPlane(2.0, 0.0);
    auto pathSketch = std::make_shared<Sketch>(
        hz::draft::SketchPlane(Vec3(0, 0, 0), Vec3(0, -1, 0), Vec3(1, 0, 0)));
    pathSketch->addEntity(std::make_shared<hz::draft::DraftLine>(Vec2(0, 0), Vec2(0, 10)));
    pathSketch->addEntity(
        std::make_shared<hz::draft::DraftArc>(Vec2(10, 10), 10.0, 3.14159265 * 0.5, 3.14159265));
    original.addSketch(profile);
    original.addSketch(pathSketch);
    auto sweep = std::make_unique<SweepFeature>(profile, pathSketch);
    ASSERT_TRUE(sweep->setParameter("segments", 64.0));
    original.featureTree().addFeature(std::move(sweep));
    ASSERT_TRUE(original.rebuildModel());
    const size_t originalFaces = original.solid()->faceCount();

    std::string path = tempPath("hz_test_sweep_segments.hzpart");
    ASSERT_TRUE(NativeFormat::save(path, original));

    Document loaded;
    ASSERT_TRUE(NativeFormat::load(path, loaded));
    const auto* reloaded = dynamic_cast<const SweepFeature*>(loaded.featureTree().feature(0));
    ASSERT_NE(reloaded, nullptr);
    EXPECT_EQ(reloaded->segments(), 64);

    ASSERT_TRUE(loaded.rebuildModel());
    EXPECT_EQ(loaded.solid()->faceCount(), originalFaces);

    std::remove(path.c_str());
}

TEST(PartFormatTest, ExtrudeResolutionRoundTrips) {
    Document original;
    original.setType(DocumentType::Part);
    auto disc = std::make_shared<Sketch>();
    disc->addEntity(std::make_shared<hz::draft::DraftCircle>(Vec2(0, 0), 5.0));
    original.addSketch(disc);
    auto extrude = std::make_unique<ExtrudeFeature>(disc, Vec3(0, 0, 1), 10.0);
    ASSERT_TRUE(extrude->setParameter("segments", 72.0));
    original.featureTree().addFeature(std::move(extrude));
    ASSERT_TRUE(original.rebuildModel());
    EXPECT_EQ(original.solid()->faceCount(), 3u);

    std::string path = tempPath("hz_test_extrude_segments.hzpart");
    ASSERT_TRUE(NativeFormat::save(path, original));

    Document loaded;
    ASSERT_TRUE(NativeFormat::load(path, loaded));
    const auto* ext = dynamic_cast<const ExtrudeFeature*>(loaded.featureTree().feature(0));
    ASSERT_NE(ext, nullptr);
    EXPECT_EQ(ext->segments(), 72);
    ASSERT_TRUE(loaded.rebuildModel());
    EXPECT_EQ(loaded.solid()->faceCount(), 3u);

    std::remove(path.c_str());
}

TEST(PartFormatTest, FilletArcSegmentsRoundTrip) {
    Document original;
    original.setType(DocumentType::Part);
    original.featureTree().addFeature(PrimitiveFeature::makeBox(10.0, 10.0, 10.0));
    ASSERT_TRUE(original.rebuildModel());
    const auto edgeId = original.solid()->edges().front().topoId;

    auto fillet = std::make_unique<FilletFeature>(std::vector<hz::topo::TopologyID>{edgeId}, 1.0);
    ASSERT_TRUE(fillet->setParameter("arcSegments", 24.0));
    original.featureTree().addFeature(std::move(fillet));
    ASSERT_TRUE(original.rebuildModel());
    const size_t originalFaces = original.solid()->faceCount();

    std::string path = tempPath("hz_test_fillet_arcsegments.hzpart");
    ASSERT_TRUE(NativeFormat::save(path, original));

    Document loaded;
    ASSERT_TRUE(NativeFormat::load(path, loaded));
    const auto* reloaded = dynamic_cast<const FilletFeature*>(loaded.featureTree().feature(1));
    ASSERT_NE(reloaded, nullptr);
    EXPECT_EQ(reloaded->arcSegments(), 24);

    ASSERT_TRUE(loaded.rebuildModel());
    EXPECT_EQ(loaded.solid()->faceCount(), originalFaces);

    std::remove(path.c_str());
}

TEST(PartFormatTest, ChordToleranceRoundTrips) {
    Document original;
    original.setType(DocumentType::Part);
    auto cylinder = PrimitiveFeature::makeCylinder(20.0, 5.0);
    ASSERT_TRUE(cylinder->setParameter("chordTolerance", 0.002));
    original.featureTree().addFeature(std::move(cylinder));
    ASSERT_TRUE(original.rebuildModel());
    const size_t originalFaces = original.solid()->faceCount();

    std::string path = tempPath("hz_test_chord_tolerance.hzpart");
    ASSERT_TRUE(NativeFormat::save(path, original));

    Document loaded;
    ASSERT_TRUE(NativeFormat::load(path, loaded));
    auto* prim = dynamic_cast<PrimitiveFeature*>(loaded.featureTree().feature(0));
    ASSERT_NE(prim, nullptr);
    EXPECT_DOUBLE_EQ(prim->chordTolerance(), 0.002);
    ASSERT_TRUE(loaded.rebuildModel());
    EXPECT_EQ(loaded.solid()->faceCount(), originalFaces);

    // It reloads as a tolerance, not as the count it happened to produce: a
    // radius edit after reload still re-derives the count.
    const int before = prim->segments();
    ASSERT_TRUE(prim->setParameter("radius", 40.0));
    EXPECT_GT(prim->segments(), before);

    std::remove(path.c_str());
}

TEST(PartFormatTest, FilesWithoutResolutionFieldsLoadAtTheFeatureDefaults) {
    // A part envelope as written before the resolution became a property: the
    // primitive and fillet entries carry no "segments"/"arcSegments" key.
    const std::string legacy = R"({
      "version": 16,
      "type": "hzpart",
      "entities": [],
      "sketches": [],
      "featureTree": [
        {"type": "primitive", "primitiveKind": "cylinder", "p0": 5.0, "p1": 10.0, "p2": 1.0,
         "featureId": "primitive_1"}
      ]
    })";

    std::string path = tempPath("hz_test_legacy_resolution.hzpart");
    {
        std::ofstream out(path);
        out << legacy;
    }

    Document loaded;
    ASSERT_TRUE(NativeFormat::load(path, loaded));
    ASSERT_EQ(loaded.featureTree().featureCount(), 1u);
    const auto* prim = dynamic_cast<const PrimitiveFeature*>(loaded.featureTree().feature(0));
    ASSERT_NE(prim, nullptr);
    EXPECT_EQ(prim->segments(), hz::model::ChordResolution::kUsual);
    EXPECT_TRUE(loaded.rebuildModel());

    std::remove(path.c_str());
}

// ---------------------------------------------------------------------------
// Body operations (Phase 102)
// ---------------------------------------------------------------------------

TEST(PartFormatTest, BodyOperationsRoundTrip) {
    Document original;
    original.setType(DocumentType::Part);
    auto plate = makeRectSketch(10.0, 10.0);
    auto hole = std::make_shared<Sketch>();
    hole->addEntity(std::make_shared<hz::draft::DraftCircle>(Vec2(5, 5), 2.0));
    original.addSketch(plate);
    original.addSketch(hole);
    original.featureTree().addFeature(std::make_unique<ExtrudeFeature>(plate, Vec3(0, 0, 1), 2.0));
    auto cut = std::make_unique<ExtrudeFeature>(hole, Vec3(0, 0, 1), 2.0);
    cut->setOperation(BodyOperation::Cut);
    original.featureTree().addFeature(std::move(cut));
    ASSERT_TRUE(original.rebuildModel()) << original.lastBuildMessage();

    std::string path = tempPath("hz_test_body_operations.hzpart");
    ASSERT_TRUE(NativeFormat::save(path, original));
    Document loaded;
    ASSERT_TRUE(NativeFormat::load(path, loaded));
    std::remove(path.c_str());

    ASSERT_EQ(loaded.featureTree().featureCount(), 2u);
    EXPECT_EQ(loaded.featureTree().feature(0)->operation(), BodyOperation::NewBody);
    EXPECT_EQ(loaded.featureTree().feature(1)->operation(), BodyOperation::Cut);
    ASSERT_TRUE(loaded.rebuildModel()) << loaded.lastBuildMessage();
    EXPECT_NEAR(hz::model::MassPropertiesCalculator::compute(*loaded.solid()).volume,
                hz::model::MassPropertiesCalculator::compute(*original.solid()).volume, 1e-9)
        << "the reloaded part still has its hole";
}

TEST(PartFormatTest, FilesWrittenBeforeBodyOperationsLoadAsSeparateBodies) {
    // Before Phase 102 the rebuild kept only the last created body; loading
    // such a file as New body shows every body it describes.
    Document original;
    original.setType(DocumentType::Part);
    auto a = makeRectSketch(10.0, 10.0);
    original.addSketch(a);
    original.featureTree().addFeature(std::make_unique<ExtrudeFeature>(a, Vec3(0, 0, 1), 1.0));
    original.featureTree().addFeature(std::make_unique<ExtrudeFeature>(a, Vec3(0, 0, -1), 1.0));
    for (size_t i = 0; i < 2; ++i) {
        original.featureTree().feature(i)->setOperation(BodyOperation::Join);
    }

    nlohmann::json root = nlohmann::json::parse(NativeFormat::documentToJson(original, false));
    for (auto& feature : root.at("featureTree")) feature.erase("bodyOperation");

    Document loaded;
    std::string error;
    ASSERT_TRUE(NativeFormat::documentFromJson(root.dump(), loaded, &error)) << error;
    ASSERT_EQ(loaded.featureTree().featureCount(), 2u);
    EXPECT_EQ(loaded.featureTree().feature(0)->operation(), BodyOperation::NewBody);
    EXPECT_EQ(loaded.featureTree().feature(1)->operation(), BodyOperation::NewBody);
}

// ---------------------------------------------------------------------------
// Feature suppression (Phase 104)
// ---------------------------------------------------------------------------

TEST(PartFormatTest, ASuppressedFeatureStaysSuppressed) {
    Document original;
    original.setType(DocumentType::Part);
    auto plate = makeRectSketch(10.0, 10.0);
    original.addSketch(plate);
    original.featureTree().addFeature(std::make_unique<ExtrudeFeature>(plate, Vec3(0, 0, 1), 2.0));
    original.featureTree().addFeature(PatternFeature::makeLinear(Vec3(1, 0, 0), 20.0, 3, {1}));
    original.featureTree().feature(1)->setSuppressed(true);

    nlohmann::json root = nlohmann::json::parse(NativeFormat::documentToJson(original, false));
    EXPECT_GE(root.at("version").get<int>(), 17)
        << "an older build would build the suppressed feature: it must refuse the file";
    const auto& pattern = root.at("featureTree").at(1);
    EXPECT_TRUE(pattern.at("featureSuppressed").get<bool>());
    EXPECT_EQ(pattern.at("suppressed"), nlohmann::json::array({1}))
        << "the pattern's own instance list keeps its key";
    EXPECT_FALSE(root.at("featureTree").at(0).contains("featureSuppressed"))
        << "only written when set";

    Document loaded;
    std::string error;
    ASSERT_TRUE(NativeFormat::documentFromJson(root.dump(), loaded, &error)) << error;
    ASSERT_EQ(loaded.featureTree().featureCount(), 2u);
    EXPECT_FALSE(loaded.featureTree().feature(0)->isSuppressed());
    EXPECT_TRUE(loaded.featureTree().feature(1)->isSuppressed());
    ASSERT_TRUE(loaded.rebuildModel()) << loaded.lastBuildMessage();
    EXPECT_EQ(loaded.solid()->shellCount(), 1u) << "the suppressed pattern adds nothing";
}

// A pattern in two directions comes back a grid: its second direction,
// spacing and count, and an instance suppressed in a later row.
TEST(PartFormatTest, APatternInTwoDirectionsRoundTrips) {
    Document original;
    original.setType(DocumentType::Part);
    auto sketch = makeRectSketch(2.0, 2.0);
    original.addSketch(sketch);
    original.featureTree().addFeature(std::make_unique<ExtrudeFeature>(sketch, Vec3(0, 0, 1), 2.0));
    auto grid = PatternFeature::makeLinear(Vec3(1, 0, 0), 5.0, 3, {4});
    ASSERT_TRUE(grid->setSecondDirection(Vec3(0, 1, 0), 6.0, 2));
    original.featureTree().addFeature(std::move(grid));
    ASSERT_TRUE(original.rebuildModel()) << original.lastBuildMessage();
    EXPECT_EQ(original.solid()->shellCount(), 5u) << "3 by 2, one left out";

    Document loaded;
    std::string error;
    ASSERT_TRUE(NativeFormat::documentFromJson(NativeFormat::documentToJson(original, false),
                                               loaded, &error))
        << error;
    const auto* pat = dynamic_cast<const PatternFeature*>(loaded.featureTree().feature(1));
    ASSERT_NE(pat, nullptr);
    EXPECT_EQ(pat->count(), 3);
    EXPECT_EQ(pat->secondCount(), 2);
    EXPECT_DOUBLE_EQ(pat->secondSpacing(), 6.0);
    EXPECT_NEAR(pat->secondDirection().y, 1.0, 1e-12);
    ASSERT_EQ(pat->suppressedInstances(), std::vector<int>{4}) << "an instance of the second row";
    ASSERT_TRUE(loaded.rebuildModel()) << loaded.lastBuildMessage();
    EXPECT_EQ(loaded.solid()->shellCount(), 5u);

    EXPECT_TRUE(pat->combinesTogether()) << "kept as it was made";

    // A pattern of one row is written as it always was: no second direction.
    Document row;
    row.featureTree().addFeature(PatternFeature::makeLinear(Vec3(1, 0, 0), 5.0, 3));
    auto json = nlohmann::json::parse(NativeFormat::documentToJson(row, false));
    EXPECT_FALSE(json.at("featureTree").at(0).contains("count2"));

    // One from a file made before copies were combined together combines
    // them in turn, as it was built then, and is written so again.
    json.at("featureTree").at(0).erase("together");
    Document older;
    ASSERT_TRUE(NativeFormat::documentFromJson(json.dump(), older, &error)) << error;
    const auto* old = dynamic_cast<const PatternFeature*>(older.featureTree().feature(0));
    ASSERT_NE(old, nullptr);
    EXPECT_FALSE(old->combinesTogether());
    EXPECT_FALSE(nlohmann::json::parse(NativeFormat::documentToJson(older, false))
                     .at("featureTree")
                     .at(0)
                     .contains("together"));
}

TEST(PartFormatTest, AFeatureSuppressionOfTheWrongTypeSkipsOnlyThatFeature) {
    Document original;
    original.setType(DocumentType::Part);
    auto plate = makeRectSketch(10.0, 10.0);
    original.addSketch(plate);
    original.featureTree().addFeature(std::make_unique<ExtrudeFeature>(plate, Vec3(0, 0, 1), 2.0));
    original.featureTree().addFeature(std::make_unique<ExtrudeFeature>(plate, Vec3(0, 0, 1), 3.0));
    nlohmann::json root = nlohmann::json::parse(NativeFormat::documentToJson(original, false));
    root.at("featureTree").at(1)["featureSuppressed"] = "yes";

    Document loaded;
    std::string error;
    ASSERT_TRUE(NativeFormat::documentFromJson(root.dump(), loaded, &error)) << error;
    EXPECT_EQ(loaded.featureTree().featureCount(), 1u);
}

// ---------------------------------------------------------------------------
// Sketches keep their constraints; the old empty default sketch goes
// ---------------------------------------------------------------------------

// A sketch's constraints are saved with it. They were lost: only the
// top-level drawing's were written.
TEST(PartFormatTest, ASketchKeepsItsConstraints) {
    Document doc;
    auto sketch = std::make_shared<Sketch>();
    sketch->setName("Bracket");
    auto a = std::make_shared<hz::draft::DraftLine>(Vec2(0, 0), Vec2(5, 0.1));
    sketch->addEntity(a);
    hz::cstr::GeometryRef ref{a->id(), hz::cstr::FeatureType::Line, 0};
    sketch->constraintSystem().addConstraint(
        std::make_shared<hz::cstr::HorizontalConstraint>(ref, ref));
    doc.addSketch(sketch);

    Document back;
    std::string error;
    ASSERT_TRUE(
        NativeFormat::documentFromJson(NativeFormat::documentToJson(doc, false), back, &error))
        << error;
    ASSERT_EQ(back.sketches().size(), 1u);
    EXPECT_EQ(back.sketches()[0]->name(), "Bracket");
    EXPECT_EQ(back.sketches()[0]->constraintSystem().constraints().size(), 1u);
    EXPECT_TRUE(back.constraintSystem().empty()) << "not moved to the top level";
}

// Every document used to have an empty "Default Sketch", saved in every file.
// One nothing uses is dropped on reading; one a feature uses, or with
// entities, stays.
TEST(PartFormatTest, AnOldEmptyDefaultSketchIsDropped) {
    const auto load = [](const std::string& sketchEntities, const std::string& features) {
        auto doc = std::make_unique<Document>();
        std::string error;
        EXPECT_TRUE(NativeFormat::documentFromJson(
            R"({"version": 18, "type": "hcad", "entities": [], "sketches": [{"id": 900,)"
            R"( "name": "Default Sketch", "plane": {"origin": [0,0,0], "normal": [0,0,1],)"
            R"( "xAxis": [1,0,0]}, "entities": [)" +
                sketchEntities + R"(]}], "featureTree": [)" + features + "]}",
            *doc, &error))
            << error;
        return doc;
    };
    EXPECT_TRUE(load("", "")->sketches().empty());
    EXPECT_EQ(load(R"({"type": "line", "layer": "0", "start": {"x":0,"y":0},)"
                   R"( "end": {"x":4,"y":0}})",
                   "")
                  ->sketches()
                  .size(),
              1u)
        << "a default sketch with something in it is kept";
    const auto used = load("", R"({"featureID": "extrude_1", "type": "extrude", "distance": 2.0,)"
                               R"( "sketchId": 900})");
    EXPECT_EQ(used->sketches().size(), 1u) << "one a feature uses is kept";
}

// Where the part is rolled back to is saved: a save used to roll it forward.
TEST(PartFormatTest, TheRollbackPointIsKept) {
    Document doc;
    auto square = std::make_shared<Sketch>();
    square->addEntity(std::make_shared<hz::draft::DraftLine>(Vec2(0, 0), Vec2(4, 0)));
    square->addEntity(std::make_shared<hz::draft::DraftLine>(Vec2(4, 0), Vec2(4, 4)));
    square->addEntity(std::make_shared<hz::draft::DraftLine>(Vec2(4, 4), Vec2(0, 4)));
    square->addEntity(std::make_shared<hz::draft::DraftLine>(Vec2(0, 4), Vec2(0, 0)));
    doc.addSketch(square);
    doc.featureTree().addFeature(std::make_unique<ExtrudeFeature>(square, Vec3(0, 0, 1), 2.0));
    doc.featureTree().addFeature(std::make_unique<ExtrudeFeature>(square, Vec3(0, 0, 1), 5.0));
    doc.featureTree().setRollbackIndex(0);

    Document back;
    std::string error;
    ASSERT_TRUE(
        NativeFormat::documentFromJson(NativeFormat::documentToJson(doc, false), back, &error))
        << error;
    EXPECT_EQ(back.featureTree().rollbackIndex(), 0);

    // A rollback past the features read is no rollback.
    Document odd;
    ASSERT_TRUE(NativeFormat::documentFromJson(
        R"({"version": 18, "type": "hzpart", "entities": [], "rollbackIndex": 7})", odd, &error))
        << error;
    EXPECT_EQ(odd.featureTree().rollbackIndex(), -1);
}

// An extrusion's extent, a pattern's features and a primitive's placement are
// saved (Phase 134).
TEST(PartFormatTest, ExtentsPatternedFeaturesAndPlacementsAreKept) {
    Document doc;
    auto box = PrimitiveFeature::makeBox(10, 10, 10);
    box->setVector("basePoint", Vec3(1, 2, 3));
    box->setVector("axisDirection", Vec3(0, 1, 0));
    doc.featureTree().addFeature(std::move(box));
    auto square = std::make_shared<Sketch>();
    square->addEntity(std::make_shared<hz::draft::DraftLine>(Vec2(0, 0), Vec2(1, 0)));
    square->addEntity(std::make_shared<hz::draft::DraftLine>(Vec2(1, 0), Vec2(1, 1)));
    square->addEntity(std::make_shared<hz::draft::DraftLine>(Vec2(1, 1), Vec2(0, 1)));
    square->addEntity(std::make_shared<hz::draft::DraftLine>(Vec2(0, 1), Vec2(0, 0)));
    doc.addSketch(square);
    auto cut = std::make_unique<ExtrudeFeature>(square, Vec3(0, 0, 1), 1.0);
    cut->setExtent(ExtrudeFeature::Extent::ThroughAllBoth);
    const std::string cutId = cut->featureID();
    doc.featureTree().addFeature(std::move(cut));
    auto pattern = PatternFeature::makeLinear(Vec3(1, 0, 0), 3.0, 2);
    pattern->setTargets({cutId});
    doc.featureTree().addFeature(std::move(pattern));

    Document back;
    std::string error;
    ASSERT_TRUE(
        NativeFormat::documentFromJson(NativeFormat::documentToJson(doc, false), back, &error))
        << error;
    ASSERT_EQ(back.featureTree().featureCount(), 3u);
    const auto* placed = dynamic_cast<const PrimitiveFeature*>(back.featureTree().feature(0));
    ASSERT_NE(placed, nullptr);
    EXPECT_NEAR((placed->basePoint() - Vec3(1, 2, 3)).length(), 0.0, 1e-12);
    EXPECT_NEAR((placed->axisDirection() - Vec3(0, 1, 0)).length(), 0.0, 1e-12);
    const auto* through = dynamic_cast<const ExtrudeFeature*>(back.featureTree().feature(1));
    ASSERT_NE(through, nullptr);
    EXPECT_EQ(through->extent(), ExtrudeFeature::Extent::ThroughAllBoth);
    const auto* repeated = dynamic_cast<const PatternFeature*>(back.featureTree().feature(2));
    ASSERT_NE(repeated, nullptr);
    EXPECT_EQ(repeated->targets(), std::vector<std::string>{cutId});
}

// Phase 162: a mirror keeps its plane, the face it follows and what it
// mirrors; a plane of nothing is a damaged feature, left out and said.
TEST(PartFormatTest, AMirrorRoundTrips) {
    Document doc;
    doc.featureTree().addFeature(hz::doc::PrimitiveFeature::makeBox(10, 10, 10));
    auto mirror = hz::doc::MirrorFeature::make(Vec3(1, 2, 3), Vec3(0, 0, 2));
    mirror->setReference("planeFace", "primitive_1/top");
    mirror->setTargets({"extrude_4"});
    const std::string id = mirror->featureID();
    doc.featureTree().addFeature(std::move(mirror));

    const std::string text = NativeFormat::documentToJson(doc, false);
    Document back;
    std::string error;
    ASSERT_TRUE(NativeFormat::documentFromJson(text, back, &error)) << error;
    ASSERT_EQ(back.featureTree().featureCount(), 2u);
    const auto* kept = dynamic_cast<const hz::doc::MirrorFeature*>(back.featureTree().feature(1));
    ASSERT_NE(kept, nullptr);
    EXPECT_EQ(kept->featureID(), id);
    EXPECT_NEAR((kept->planePoint() - Vec3(1, 2, 3)).length(), 0.0, 1e-12);
    EXPECT_NEAR((kept->planeNormal() - Vec3(0, 0, 1)).length(), 0.0, 1e-12) << "unit";
    EXPECT_EQ(kept->planeFace(), "primitive_1/top");
    EXPECT_EQ(kept->targets(), std::vector<std::string>{"extrude_4"});

    std::string broken = text;
    const std::string normal = "\"planeNormal\":[0.0,0.0,1.0]";
    const auto at = broken.find(normal);
    ASSERT_NE(at, std::string::npos) << text;
    broken.replace(at, normal.size(), "\"planeNormal\":[0.0,0.0,0.0]");
    Document damaged;
    hz::io::ImportReport report;
    ASSERT_TRUE(NativeFormat::documentFromJson(broken, damaged, &error, &report)) << error;
    EXPECT_EQ(damaged.featureTree().featureCount(), 1u);
    ASSERT_EQ(report.skipped.size(), 1u);
    EXPECT_NE(report.skipped.front().find("mirror"), std::string::npos) << report.skipped.front();
}

// Phase 162: a hole keeps its face, its point, its extent's face and every
// size; one a build refuses (a diameter of nothing) is a damaged feature,
// left out and said.
TEST(PartFormatTest, AHoleRoundTrips) {
    Document doc;
    doc.featureTree().addFeature(hz::doc::PrimitiveFeature::makeBox(10, 10, 10));
    auto hole = hz::doc::HoleFeature::make("primitive_1/top", Vec3(3, 4, 10), 4.0, 6.0);
    ASSERT_TRUE(hole->setParameter("type", 1));
    ASSERT_TRUE(hole->setParameter("extent", 2));
    ASSERT_TRUE(hole->setParameter("boreDiameter", 7.5));
    ASSERT_TRUE(hole->setParameter("pointAngle", 0.0));
    hole->setReference("upToFace", "primitive_1/bottom");
    const std::string id = hole->featureID();
    doc.featureTree().addFeature(std::move(hole));

    const std::string text = NativeFormat::documentToJson(doc, false);
    Document back;
    std::string error;
    ASSERT_TRUE(NativeFormat::documentFromJson(text, back, &error)) << error;
    ASSERT_EQ(back.featureTree().featureCount(), 2u);
    const auto* kept = dynamic_cast<const hz::doc::HoleFeature*>(back.featureTree().feature(1));
    ASSERT_NE(kept, nullptr);
    EXPECT_EQ(kept->featureID(), id);
    EXPECT_EQ(kept->operation(), hz::doc::BodyOperation::Cut);
    EXPECT_EQ(kept->face(), "primitive_1/top");
    EXPECT_EQ(kept->upToFace(), "primitive_1/bottom");
    EXPECT_NEAR((kept->position() - Vec3(3, 4, 10)).length(), 0.0, 1e-12);
    EXPECT_EQ(kept->type(), hz::doc::HoleFeature::Type::Counterbore);
    EXPECT_EQ(kept->extent(), hz::doc::HoleFeature::Extent::UpToFace);
    const auto sizes = kept->parameters();
    EXPECT_DOUBLE_EQ(sizes.at("diameter"), 4.0);
    EXPECT_DOUBLE_EQ(sizes.at("depth"), 6.0);
    EXPECT_DOUBLE_EQ(sizes.at("boreDiameter"), 7.5);
    EXPECT_DOUBLE_EQ(sizes.at("pointAngle"), 0.0);

    std::string broken = text;
    const std::string diameter = "\"diameter\":4.0";
    const auto at = broken.find(diameter);
    ASSERT_NE(at, std::string::npos) << text;
    broken.replace(at, diameter.size(), "\"diameter\":0.0");
    Document damaged;
    hz::io::ImportReport report;
    ASSERT_TRUE(NativeFormat::documentFromJson(broken, damaged, &error, &report)) << error;
    EXPECT_EQ(damaged.featureTree().featureCount(), 1u);
    ASSERT_EQ(report.skipped.size(), 1u);
    EXPECT_NE(report.skipped.front().find("diameter"), std::string::npos) << report.skipped.front();
}

// A sketch's groups are read with their IDs, and a group made after reading
// takes one none of them has. The sketch's counter started again at 1, so a
// new group took an ID read from the file and joined that group.
TEST(PartFormatTest, ASketchsGroupsKeepTheirIdsApartFromNewOnes) {
    Document doc;
    auto sketch = makeRectSketch(10.0, 5.0);
    doc.addSketch(sketch);
    for (const auto& entity : sketch->entities()) {
        entity->setGroupId(sketch->drawing().nextGroupId());
    }

    const std::string text = NativeFormat::documentToJson(doc, false);
    Document back;
    std::string error;
    ASSERT_TRUE(NativeFormat::documentFromJson(text, back, &error)) << error;
    ASSERT_EQ(back.sketches().size(), 1u);
    auto& drawing = back.sketches().front()->drawing();
    ASSERT_EQ(drawing.entities().size(), 4u);
    const uint64_t fresh = drawing.nextGroupId();
    for (const auto& entity : drawing.entities()) {
        EXPECT_NE(entity->groupId(), 0u) << "read with its group";
        EXPECT_NE(entity->groupId(), fresh) << "a new group is not one of them";
    }
}

// ---------------------------------------------------------------------------
// Imported bodies and the exact kernel (stage 2, Ruling 10): a part saved before stage 2 holds
// its imported body as STEP that no exact form may hold. It still opens, the body as it was.
// ---------------------------------------------------------------------------

namespace {

/// @p body imported into a part, saved and opened again: the opened part's imported body.
std::shared_ptr<const hz::topo::Solid> savedAndOpened(std::unique_ptr<hz::topo::Solid> body,
                                                      const std::string& source,
                                                      hz::io::ImportReport& report) {
    Document original;
    original.setType(DocumentType::Part);
    original.featureTree().addFeature(std::make_unique<ImportedBodyFeature>(
        std::shared_ptr<const hz::topo::Solid>(std::move(body)), source));
    EXPECT_TRUE(original.rebuildModel()) << original.lastBuildMessage();
    Document opened;
    std::string error;
    EXPECT_TRUE(NativeFormat::documentFromJson(NativeFormat::documentToJson(original, false),
                                               opened, &error, &report))
        << error;
    EXPECT_TRUE(opened.rebuildModel()) << opened.lastBuildMessage();
    const auto* imported =
        opened.featureTree().featureCount() == 1
            ? dynamic_cast<const ImportedBodyFeature*>(opened.featureTree().feature(0))
            : nullptr;
    EXPECT_NE(imported, nullptr);
    return imported != nullptr ? imported->solid() : nullptr;
}

}  // namespace

// A box whose corner stands 0.15 off its faces' planes, as a Creo part's did: no exact form holds
// it (a STEP import has it in flat faces), and a part that holds it as its imported body opens with
// it kept as master kept it, carriers and no exact fields, and the report says so.
TEST(PartFormat, AnOldImportedBodyThatCannotBeExactStillOpens) {
    auto box = hz::test::makeBox(7.0, 11.0, 13.0);
    std::string text = hz::io::StepFormat::toString({box.get()});
    const std::string corner = "(7.,11.,13.)";
    ASSERT_NE(text.find(corner), std::string::npos);
    text.replace(text.find(corner), corner.size(), "(7.,11.,13.15)");
    const auto flat = hz::io::StepFormat::fromString(text);
    ASSERT_EQ(flat.size(), 1u) << hz::io::StepFormat::lastError();
    EXPECT_FALSE(hz::topo::hasExactFaces(*flat[0])) << "as the file has it: the part makes them";
    hz::io::StepReadOptions keep;
    keep.keepWhenNotExact = true;
    auto read = hz::io::StepFormat::fromString(text, nullptr, nullptr, keep);
    ASSERT_EQ(read.size(), 1u) << hz::io::StepFormat::lastError();
    EXPECT_FALSE(hz::topo::hasExactFaces(*read[0])) << "nothing half-exact";

    hz::io::ImportReport report;
    const auto body = savedAndOpened(std::move(read[0]), "creo.step", report);
    ASSERT_NE(body, nullptr);
    EXPECT_EQ(body->faceCount(), 6u);
    EXPECT_FALSE(hz::topo::hasExactFaces(*body));
    for (const auto& f : body->faces()) EXPECT_NE(f.surface, nullptr) << "its carriers";
    const bool said =
        std::any_of(report.converted.begin(), report.converted.end(), [](const std::string& line) {
            const std::string tail = "); kept as it was";
            return line.rfind("imported body \"creo.step\": not exact (", 0) == 0 &&
                   line.size() >= tail.size() &&
                   line.compare(line.size() - tail.size(), tail.size(), tail) == 0;
        });
    EXPECT_TRUE(said) << (report.converted.empty() ? "nothing said" : report.converted.front());
    EXPECT_TRUE(report.empty()) << "nothing was left out";
}

// A copy of a part for this process (a rebuild on a worker) shares its imported bodies: the copy
// holds no STEP to read, and its imports are the document's very bodies, each with what its read
// said of it. Without them, the copy does not make up a body it was not given.
TEST(PartFormat, ACopyThatSharesItsImportsHoldsTheDocumentsOwnBodiesAndNoStep) {
    hz::io::StepReadOptions inMillimetres;
    inMillimetres.unknownLengthUnit = hz::math::LengthUnit::Millimetre;
    auto read = hz::io::StepFormat::fromString(hz::step_text::externalStyleCylinder(), nullptr,
                                               nullptr, inMillimetres);
    ASSERT_EQ(read.size(), 1u) << hz::io::StepFormat::lastError();
    Document original;
    original.setType(DocumentType::Part);
    auto cylinder = std::make_unique<ImportedBodyFeature>(
        std::shared_ptr<const hz::topo::Solid>(std::move(read[0])), "cylinder.step");
    auto box = std::make_unique<ImportedBodyFeature>(
        std::shared_ptr<const hz::topo::Solid>(hz::test::makeBox(1, 2, 3)), "old.step");
    box->setNote("imported body \"old.step\": not exact (as it was saved); kept as it was");
    const ImportedBodyFeature* const imports[] = {cylinder.get(), box.get()};
    original.featureTree().addFeature(std::move(cylinder));
    original.featureTree().addFeature(std::move(box));

    hz::io::SharedImports shared;
    const std::string copy = NativeFormat::documentToJson(original, false, &shared);
    EXPECT_EQ(copy.find("ISO-10303-21"), std::string::npos) << "no STEP to read";
    ASSERT_EQ(shared.size(), 2u);

    Document worker;
    std::string error;
    hz::io::ImportReport report;
    ASSERT_TRUE(NativeFormat::documentFromJson(copy, worker, &error, &report, &shared)) << error;
    ASSERT_EQ(worker.featureTree().featureCount(), 2u);
    for (std::size_t i = 0; i < 2; ++i) {
        const auto* imported =
            dynamic_cast<const ImportedBodyFeature*>(worker.featureTree().feature(i));
        ASSERT_NE(imported, nullptr);
        EXPECT_EQ(imported->featureID(), imports[i]->featureID());
        EXPECT_EQ(imported->solid(), imports[i]->solid()) << "the document's own body";
        EXPECT_EQ(imported->note(), imports[i]->note());
        EXPECT_EQ(imported->source(), imports[i]->source());
    }
    EXPECT_TRUE(report.empty());
    EXPECT_EQ(report.converted, std::vector<std::string>{imports[1]->note()}) << "said as read";

    // Not given the bodies, the copy has none: each import is left out, and says why.
    Document alone;
    hz::io::ImportReport leftOut;
    ASSERT_TRUE(NativeFormat::documentFromJson(copy, alone, &error, &leftOut)) << error;
    EXPECT_EQ(alone.featureTree().featureCount(), 0u);
    ASSERT_EQ(leftOut.skipped.size(), 2u);
    EXPECT_NE(leftOut.skipped.front().find("its body is shared, and was not given with the copy"),
              std::string::npos)
        << leftOut.skipped.front();
}

// A body that can be exact opens with its exact faces, and nothing is said of it.
TEST(PartFormat, AnImportedBodyThatCanBeExactOpensExact) {
    hz::io::StepReadOptions inMillimetres;
    inMillimetres.unknownLengthUnit = hz::math::LengthUnit::Millimetre;
    auto read = hz::io::StepFormat::fromString(hz::step_text::externalStyleCylinder(), nullptr,
                                               nullptr, inMillimetres);
    ASSERT_EQ(read.size(), 1u) << hz::io::StepFormat::lastError();
    hz::io::ImportReport report;
    const auto body = savedAndOpened(std::move(read[0]), "cylinder.step", report);
    ASSERT_NE(body, nullptr);
    EXPECT_TRUE(hz::topo::hasExactFaces(*body));
    EXPECT_TRUE(hz::topo::validateExact(*body, hz::topo::exactTolerance(*body)).empty());
    for (const auto& line : report.converted) {
        EXPECT_EQ(line.find("not exact"), std::string::npos) << line;
    }
}

// Task 8: a part keeps its imported body as STEP the writer writes, each exact face as its kind, so
// the body opens exact with its faces on their own surfaces: an OpenCASCADE cylinder's side on its
// cylinder and its caps on their planes, as it was read, not as B-splines.
TEST(PartFormat, AnImportedBodyStaysExactThroughThePartFile) {
    hz::io::StepReadOptions inMillimetres;
    inMillimetres.unknownLengthUnit = hz::math::LengthUnit::Millimetre;
    auto read = hz::io::StepFormat::fromString(hz::step_text::externalStyleCylinder(), nullptr,
                                               nullptr, inMillimetres);
    ASSERT_EQ(read.size(), 1u) << hz::io::StepFormat::lastError();
    hz::io::ImportReport report;
    const auto body = savedAndOpened(std::move(read[0]), "cylinder.step", report);
    ASSERT_NE(body, nullptr);
    ASSERT_TRUE(hz::topo::hasExactFaces(*body));
    EXPECT_TRUE(hz::topo::validateExact(*body, hz::topo::exactTolerance(*body)).empty());
    std::multiset<hz::geo::SurfaceKind> kinds;
    for (const auto& f : body->faces()) {
        ASSERT_NE(f.exactSurface, nullptr);
        kinds.insert(f.exactSurface->kind());
        if (const auto* side = dynamic_cast<const hz::geo::Cylinder*>(f.exactSurface.get())) {
            EXPECT_NEAR(side->radius(), 1.0, 1e-15);
            EXPECT_NEAR((side->frame().z - Vec3{0, 0, 1}).length(), 0.0, 1e-15);
        }
    }
    EXPECT_EQ(kinds, (std::multiset<hz::geo::SurfaceKind>{hz::geo::SurfaceKind::Plane,
                                                          hz::geo::SurfaceKind::Cylinder,
                                                          hz::geo::SurfaceKind::Plane}));
    EXPECT_NEAR(hz::model::MassPropertiesCalculator::compute(*body).volume, 2.0 * hz::math::kPi,
                2.0 * hz::math::kPi * 1e-9);
}
