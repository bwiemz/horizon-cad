// Format 36 (stage 7, Task 8): a part of format 35 or older with a loft or a sweep has it built
// exactly on its first build, with what follows it, reads what it kept from after one so, and says
// where a sweep's path was not read as it is drawn.
// Format 35 (stage 6, Task 17): a part of format 34 or older with a shell or a draft has them built
// exactly on its first build, which reads what it kept from after one.
// Format 34 (stage 6, Task 13): a part of format 33 or older with a fillet or a chamfer has its
// blends built exactly on its first build, which reads what it kept from after one so too, and says
// where one goes round more of the part than it did.
// Format 33 (stage 5, Task 15): a part of format 32 or older has its Booleans done exactly on its
// first build, which reads each name it kept from when they were done on facets as the part has it
// now, and says which it cannot.
// Format 32 (stage 3, Task 11): a part of format 31 or older is migrated on open and says what
// changed. Its features named the old ways become Stable, and each reference that can no longer
// mean what it meant is dropped and reported (so the part is read in part); a curve drawn with few
// chords before is said to be round now; its file's tessellation cache is not read.

#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <functional>
#include <memory>
#include <nlohmann/json.hpp>
#include <set>
#include <sstream>
#include <string>
#include <vector>

#include "BodyInFacets.h"
#include "horizon/document/AssemblyDocument.h"
#include "horizon/document/Document.h"
#include "horizon/document/FeatureTree.h"
#include "horizon/document/FormerNames.h"
#include "horizon/document/Sketch.h"
#include "horizon/drafting/DraftArc.h"
#include "horizon/drafting/DraftCircle.h"
#include "horizon/drafting/DraftLine.h"
#include "horizon/drafting/DraftPolyline.h"
#include "horizon/drafting/DraftSpline.h"
#include "horizon/drafting/SketchPlane.h"
#include "horizon/fileio/ImportReport.h"
#include "horizon/fileio/NativeFormat.h"
#include "horizon/math/Constants.h"
#include "horizon/modeling/FacePlane.h"
#include "horizon/modeling/MassProperties.h"
#include "horizon/modeling/Naming.h"
#include "horizon/topology/Solid.h"
#include "horizon/topology/TopologyID.h"

using namespace hz::doc;
using hz::io::ImportReport;
using hz::io::NativeFormat;
using hz::math::kPi;
using hz::math::Vec2;
using hz::math::Vec3;
using hz::model::NamingScheme;
using hz::topo::TopologyID;
using json = nlohmann::json;

namespace {

/// @p doc as a file of format @p version holds it.
std::string asFormat(const Document& doc, int version) {
    json root = json::parse(NativeFormat::documentToJson(doc, false));
    root["version"] = version;
    return root.dump();
}

/// A document read from text, with what its read reported.
struct Opened {
    std::unique_ptr<Document> doc = std::make_unique<Document>();
    ImportReport report;
};

Opened openText(const std::string& text) {
    Opened opened;
    std::string error;
    EXPECT_TRUE(NativeFormat::documentFromJson(text, *opened.doc, &error, &opened.report)) << error;
    return opened;
}

std::string joined(const std::vector<std::string>& lines) {
    std::string all;
    for (const auto& line : lines) all += line + "\n";
    return all;
}

/// The line a reference not carried over is reported with.
std::string notCarried(const std::string& owner, const std::string& name, const std::string& what,
                       const std::string& why) {
    return owner + ": its reference to " + name + ", " + what + ", is not carried over (" + why +
           ")";
}

/// Lines through @p points, end to end, and back to the first when @p closed.
std::shared_ptr<Sketch> lines(const std::vector<Vec2>& points, bool closed = true) {
    auto sketch = std::make_shared<Sketch>();
    const std::size_t n = points.size();
    const std::size_t count = closed ? n : n - 1;
    for (std::size_t i = 0; i < count; ++i) {
        sketch->addEntity(std::make_shared<hz::draft::DraftLine>(points[i], points[(i + 1) % n]));
    }
    return sketch;
}

std::shared_ptr<Sketch> square(double side) {
    return lines({{0, 0}, {side, 0}, {side, side}, {0, side}});
}

/// A line along x and the half circle over it: an extrusion of it has an arc's rim.
std::shared_ptr<Sketch> dShape() {
    auto sketch = std::make_shared<Sketch>();
    sketch->addEntity(std::make_shared<hz::draft::DraftLine>(Vec2(-5, 0), Vec2(5, 0)));
    sketch->addEntity(std::make_shared<hz::draft::DraftArc>(Vec2(0, 0), 5.0, 0.0, kPi));
    return sketch;
}

/// Entity @p i of @p sketch as a profile names it.
std::string entity(const Sketch& sketch, std::size_t i) {
    return "e" + std::to_string(sketch.entities().at(i)->id());
}

double volumeOf(const hz::topo::Solid& solid) {
    return hz::model::MassPropertiesCalculator::compute(solid).volume;
}

std::vector<std::string> tagsOf(const std::vector<TopologyID>& ids) {
    std::vector<std::string> tags;
    tags.reserve(ids.size());
    for (const auto& id : ids) tags.push_back(id.tag());
    return tags;
}

std::filesystem::path tempPath(const std::string& name) {
    return std::filesystem::temp_directory_path() / name;
}

std::string readText(const std::filesystem::path& path) {
    std::ifstream in(path, std::ios::binary);
    std::ostringstream text;
    text << in.rdbuf();
    return text.str();
}

}  // namespace

// Review Focus 4, part side: a Stable part saved before format 32, with a fillet on one chord of an
// extruded arc's rim, or saved at format 33, whose blends were still cut from facets. An exact
// blend stops nowhere on an edge: it is on all of the rim now, by the rim's name, and says so
// (re-baselined, stage 6: the chord was kept as it was, and rounded alone on facets).
TEST(Migration, AChordsFilletIsOnAllOfItsEdgeAndSaysSo) {
    Document doc;
    doc.setType(DocumentType::Part);
    auto sketch = dShape();
    doc.addSketch(sketch);
    auto extrude = std::make_unique<ExtrudeFeature>(sketch, Vec3(0, 0, 1), 10.0);
    const std::string rim = extrude->featureID() + "/edge:cap_top|side:" + entity(*sketch, 1);
    const std::string chord = rim + "/chord:3";
    doc.featureTree().addFeature(std::move(extrude));
    doc.featureTree().addFeature(
        std::make_unique<FilletFeature>(std::vector<TopologyID>{TopologyID::fromTag(chord)}, 0.1));

    for (const int version : {31, 32, 33}) {
        SCOPED_TRACE(version);
        Opened opened = openText(asFormat(doc, version));
        EXPECT_TRUE(opened.report.empty())
            << opened.report.summary() << "\n"
            << joined(opened.report.skipped) << joined(opened.report.approximated);
        EXPECT_FALSE(opened.doc->readInPart());
        const auto* fillet =
            dynamic_cast<const FilletFeature*>(opened.doc->featureTree().feature(1));
        ASSERT_NE(fillet, nullptr);
        EXPECT_EQ(tagsOf(fillet->edgeIds()), std::vector<std::string>{chord})
            << "kept as it was, until it is built";

        ASSERT_TRUE(opened.doc->rebuildModel()) << opened.doc->lastBuildMessage();
        EXPECT_EQ(tagsOf(fillet->edgeIds()), std::vector<std::string>{rim});
        EXPECT_EQ(opened.doc->leftOut(),
                  std::vector<std::string>{"feature 2 (Fillet): an edge it rounds is all of " +
                                           rim + " now, one chord of it before"});
        // The half disc, less what the round leaves of a 0.1 square, turned half round.
        ASSERT_NE(opened.doc->solid(), nullptr) << opened.doc->partNote();
        const double r = 0.1;
        const double left = r * r * (1.0 - kPi / 4.0);
        const double middle = r * (10.0 - 3.0 * kPi) / (3.0 * (4.0 - kPi));
        const double volume = kPi * 25.0 / 2.0 * 10.0 - kPi * (5.0 - middle) * left;
        EXPECT_NEAR(volumeOf(*opened.doc->solid()), volume, volume * 1e-9);
    }
}

// A part from before persistent naming: its fillet's edge was named by position, which an exact
// rebuild cannot keep, so it is dropped and said; the part is read in part, and its features are
// Stable.
TEST(Migration, APositionalPartsReferencesAreReported) {
    Document doc;
    doc.setType(DocumentType::Part);
    auto sketch = square(10.0);
    doc.addSketch(sketch);
    auto extrude = std::make_unique<ExtrudeFeature>(sketch, Vec3(0, 0, 1), 5.0);
    extrude->setNaming(NamingScheme::Positional);
    const std::string edge7 = extrude->featureID() + "/edge7";
    doc.featureTree().addFeature(std::move(extrude));
    auto fillet =
        std::make_unique<FilletFeature>(std::vector<TopologyID>{TopologyID::fromTag(edge7)}, 1.0);
    fillet->setNaming(NamingScheme::Positional);
    doc.featureTree().addFeature(std::move(fillet));
    const std::string text = asFormat(doc, 18);
    ASSERT_EQ(text.find("\"naming\""), std::string::npos) << "positional: as format 18 kept it";

    Opened opened = openText(text);
    const std::string line =
        notCarried("feature 2 (Fillet)", edge7, "an edge it rounds", "named the old way");
    EXPECT_EQ(opened.report.skipped, std::vector<std::string>{line});
    EXPECT_TRUE(opened.doc->readInPart());
    EXPECT_EQ(opened.doc->leftOut(), opened.report.skipped);
    const FeatureTree& tree = opened.doc->featureTree();
    EXPECT_EQ(tree.feature(0)->naming(), NamingScheme::Stable);
    EXPECT_EQ(tree.feature(1)->naming(), NamingScheme::Stable);
    const auto* kept = dynamic_cast<const FilletFeature*>(tree.feature(1));
    ASSERT_NE(kept, nullptr);
    EXPECT_TRUE(kept->edgeIds().empty()) << "dropped, never guessed";

    // Read without a report, it is read in part all the same.
    Document quiet;
    std::string error;
    ASSERT_TRUE(NativeFormat::documentFromJson(text, quiet, &error)) << error;
    EXPECT_EQ(quiet.leftOut(), std::vector<std::string>{line});
}

TEST(Migration, ASixSidedCylinderIsNowRound) {
    Document doc;
    doc.setType(DocumentType::Part);
    auto cylinder = PrimitiveFeature::makeCylinder(2.0, 5.0);
    ASSERT_TRUE(cylinder->setParameter("segments", 6));
    doc.featureTree().addFeature(std::move(cylinder));

    Opened opened = openText(asFormat(doc, 31));
    EXPECT_EQ(opened.report.approximated,
              std::vector<std::string>{
                  "feature 1 (Cylinder): drawn as a 6-sided prism before; round now"});
    EXPECT_TRUE(opened.report.skipped.empty()) << joined(opened.report.skipped);
    EXPECT_FALSE(opened.doc->readInPart()) << "nothing was left out";

    ASSERT_TRUE(opened.doc->rebuildModel()) << opened.doc->lastBuildMessage();
    ASSERT_NE(opened.doc->solid(), nullptr) << opened.doc->partNote();
    const double volume = kPi * 4.0 * 5.0;
    EXPECT_NEAR(volumeOf(*opened.doc->solid()), volume, volume * 1e-9);
}

TEST(Migration, SavedPartsAreVersion36) {
    Document doc;
    doc.setType(DocumentType::Part);
    doc.featureTree().addFeature(PrimitiveFeature::makeBox(1, 2, 3));
    EXPECT_EQ(json::parse(NativeFormat::documentToJson(doc, false)).at("version").get<int>(), 36);

    // An old part opened and saved again is a format 36 part, its features Stable.
    auto old = PrimitiveFeature::makeBox(1, 2, 3);
    old->setNaming(NamingScheme::FromGeometry);
    Document older;
    older.setType(DocumentType::Part);
    older.featureTree().addFeature(std::move(old));
    Opened opened = openText(asFormat(older, 25));
    const json saved = json::parse(NativeFormat::documentToJson(*opened.doc, false));
    EXPECT_EQ(saved.at("version").get<int>(), 36);
    EXPECT_EQ(saved.at("featureTree").at(0).value("naming", 1), 3);

    // And an assembly, whose mates a later step checks (Task 12).
    AssemblyDocument assembly;
    ComponentInstance component;
    component.name = "base";
    component.partPath = "base.hzpart";
    assembly.addComponent(component);
    EXPECT_EQ(json::parse(NativeFormat::assemblyToJson(assembly, "")).at("version").get<int>(), 36);
}

// An assembly saved before format 32 still opens.
TEST(Migration, AnAssemblyOfFormat31StillOpens) {
    AssemblyDocument assembly;
    ComponentInstance component;
    component.name = "base";
    component.partPath = "base.hzpart";
    assembly.addComponent(component);
    json root = json::parse(NativeFormat::assemblyToJson(assembly, ""));
    root["version"] = 31;

    AssemblyDocument opened;
    std::string error;
    ImportReport report;
    ASSERT_TRUE(NativeFormat::assemblyFromJson(root.dump(), opened, "", &error, &report)) << error;
    EXPECT_EQ(opened.components().size(), 1u);
    EXPECT_TRUE(report.empty()) << joined(report.skipped);
}

// The mesh a part file keeps for an assembly to draw it without building it: one of format 32 or
// older is of a part whose Booleans were done on facets, one of format 33 with a fillet or a
// chamfer of one blended on them, one of 33 or 34 with a shell or a draft of one hollowed or
// drafted on them, and one of 33 to 35 with a loft or a sweep of one made of them, not of the exact
// part this build makes: none of these is read.
TEST(Migration, AStaleCacheIsDropped) {
    Document doc;
    doc.setType(DocumentType::Part);
    doc.featureTree().addFeature(PrimitiveFeature::makeCylinder(2.0, 5.0));
    ASSERT_TRUE(doc.rebuildModel()) << doc.lastBuildMessage();
    const auto path = tempPath("hz_test_migration_cache.hzpart");
    ASSERT_TRUE(NativeFormat::save(path.string(), doc));
    ASSERT_NE(NativeFormat::loadPartMesh(path.string()), nullptr) << "format 36's is read";

    json root = json::parse(readText(path));
    ASSERT_TRUE(root.contains("tessellationCache"));
    for (const int older : {32, 31}) {
        root["version"] = older;
        std::ofstream(path, std::ios::binary | std::ios::trunc) << root.dump();
        EXPECT_EQ(NativeFormat::loadPartMesh(path.string()), nullptr) << older << "'s is not";
    }
    for (const int version : {33, 34}) {
        root["version"] = version;
        std::ofstream(path, std::ios::binary | std::ios::trunc) << root.dump();
        EXPECT_NE(NativeFormat::loadPartMesh(path.string()), nullptr)
            << version << "'s with nothing in it that was done on facets is";
    }
    const std::string rod = doc.featureTree().feature(0)->featureID();
    const std::vector<TopologyID> rim{TopologyID::fromTag(rod + "/edge:side|top")};
    const std::vector<std::shared_ptr<Sketch>> sections{square(1.0), square(1.0)};
    sections.back()->setPlane(hz::draft::SketchPlane(Vec3(0, 0, 7), Vec3(0, 0, 1), Vec3(1, 0, 0)));
    const auto way = lines({{0, 0}, {0, 7}}, false);
    way->setPlane(hz::draft::SketchPlane(Vec3(0, 0, 0), Vec3(0, -1, 0), Vec3(1, 0, 0)));
    for (const auto& sketch : {sections.front(), sections.back(), way}) doc.addSketch(sketch);
    struct Case {
        const char* what;
        std::function<std::unique_ptr<Feature>()> feature;
        int last;  ///< the newest format it was done on facets in
    };
    const std::vector<Case> cases{
        {"filleted", [&] { return std::make_unique<FilletFeature>(rim, 0.5); }, 33},
        {"chamfered", [&] { return std::make_unique<ChamferFeature>(rim, 0.5); }, 33},
        {"shelled",
         [&] {
             return std::make_unique<ShellFeature>(
                 0.5, std::vector<TopologyID>{TopologyID::fromTag(rod + "/top")});
         },
         34},
        {"drafted",
         [] { return std::make_unique<DraftFeature>(Vec3(0, 0, 1), Vec3(0, 0, 0), 0.05); }, 34},
        {"lofted", [&] { return std::make_unique<LoftFeature>(sections); }, 35},
        {"swept", [&] { return std::make_unique<SweepFeature>(sections.front(), way); }, 35}};
    for (const Case& c : cases) {
        SCOPED_TRACE(c.what);
        doc.featureTree().addFeature(c.feature());
        ASSERT_TRUE(doc.rebuildModel()) << doc.lastBuildMessage();
        ASSERT_TRUE(NativeFormat::save(path.string(), doc));
        json saved = json::parse(readText(path));
        ASSERT_TRUE(saved.contains("tessellationCache"));
        for (const int version : {33, 34, 35, 36}) {
            saved["version"] = version;
            std::ofstream(path, std::ios::binary | std::ios::trunc) << saved.dump();
            EXPECT_EQ(NativeFormat::loadPartMesh(path.string()) != nullptr, version > c.last)
                << version;
        }
        doc.featureTree().removeFeature(1);
    }

    // The part itself still opens, and builds.
    Document reopened;
    std::string error;
    ASSERT_TRUE(NativeFormat::load(path.string(), reopened, &error)) << error;
    EXPECT_TRUE(reopened.rebuildModel()) << reopened.lastBuildMessage();
    std::filesystem::remove(path);
}

// A part of format 36 is not migrated: what it holds is as this build wrote it (a scheme set by
// code or a test stays as it was set).
TEST(Migration, AFileOfFormat36IsNotMigrated) {
    Document doc;
    doc.setType(DocumentType::Part);
    auto cylinder = PrimitiveFeature::makeCylinder(2.0, 5.0);
    ASSERT_TRUE(cylinder->setParameter("segments", 6));
    cylinder->setNaming(NamingScheme::Positional);
    doc.featureTree().addFeature(std::move(cylinder));
    doc.featureTree().addFeature(std::make_unique<FilletFeature>(
        std::vector<TopologyID>{TopologyID::fromTag("cylinder/edge3")}, 0.1));

    Opened opened = openText(NativeFormat::documentToJson(doc, false));
    EXPECT_TRUE(opened.report.empty()) << joined(opened.report.skipped);
    EXPECT_FALSE(opened.doc->migrated());
    EXPECT_EQ(opened.doc->featureTree().feature(0)->naming(), NamingScheme::Positional);
    EXPECT_FALSE(opened.doc->featureTree().feature(1)->formerNames());

    // One of the next format is refused, as a build of format 35 refuses this one's.
    Document newer;
    std::string error;
    EXPECT_FALSE(NativeFormat::documentFromJson(asFormat(doc, 37), newer, &error));
    EXPECT_NE(error.find("newer version"), std::string::npos) << error;
}

// A sketch on a face of a feature named the old way stops following it, and an edge projected
// from it stops being drawn again from it: each is said, and the sketch stays where it was last
// placed, its edge as it was last drawn.
TEST(Migration, AnOldFaceASketchIsOnIsReportedAndTheSketchStaysWhereItWas) {
    Document doc;
    doc.setType(DocumentType::Part);
    auto base = square(10.0);
    doc.addSketch(base);
    auto extrude = std::make_unique<ExtrudeFeature>(base, Vec3(0, 0, 1), 5.0);
    extrude->setNaming(NamingScheme::FromGeometry);
    const std::string id = extrude->featureID();
    doc.featureTree().addFeature(std::move(extrude));

    auto top = lines({{2, 2}, {4, 2}, {4, 4}, {2, 4}});
    top->setName("Top");
    top->setFace(id + "/cap_top");
    top->setPlaced(hz::draft::SketchPlane(Vec3(0, 0, 5), Vec3(0, 0, 1), Vec3(1, 0, 0)));
    auto guide = std::make_shared<hz::draft::DraftLine>(Vec2(0, 0), Vec2(10, 0));
    guide->setConstruction(true);
    const std::string edge = id + "/edge:cap_top|side:" + entity(*base, 0);
    guide->setSourceEdge(edge);
    top->addEntity(guide);
    doc.addSketch(top);
    doc.featureTree().addFeature(std::make_unique<ExtrudeFeature>(top, Vec3(0, 0, 1), 2.0));

    Opened opened = openText(asFormat(doc, 25));
    const std::vector<std::string> expected = {
        notCarried("feature 2 (Extrude)", id + "/cap_top", "the face sketch 'Top' is on",
                   "named the old way"),
        notCarried("feature 2 (Extrude)", edge, "an edge projected into sketch 'Top'",
                   "named the old way")};
    EXPECT_EQ(opened.report.skipped, expected) << joined(opened.report.skipped);
    EXPECT_TRUE(opened.doc->readInPart());

    const Sketch* sketch = opened.doc->sketches().at(1).get();
    EXPECT_TRUE(sketch->face().empty());
    ASSERT_TRUE(sketch->placed().has_value()) << "where it was last placed";
    EXPECT_NEAR((sketch->plane().origin() - Vec3(0, 0, 5)).length(), 0.0, 1e-12);
    for (const auto& e : sketch->entities()) {
        EXPECT_TRUE(e->sourceEdge().empty());
    }
    EXPECT_EQ(sketch->entities().size(), 5u) << "the guide stays, as it was last drawn";
}

// Ruling 23: a profile with holes (or of several regions) was master's Boolean, which named the
// pieces of its caps and the chords and seams of what it merged; the exact extrusion is one face a
// cap, numbered its own way. A reference to such a part is said and dropped; one to a whole face or
// edge is kept.
TEST(Migration, AHoledProfilesPiecesChordsAndSeamsAreReported) {
    Document doc;
    doc.setType(DocumentType::Part);
    auto plate = square(20.0);
    plate->addEntity(std::make_shared<hz::draft::DraftCircle>(Vec2(10, 10), 3.0));
    doc.addSketch(plate);
    auto extrude = std::make_unique<ExtrudeFeature>(plate, Vec3(0, 0, 1), 5.0);
    const std::string id = extrude->featureID();
    doc.featureTree().addFeature(std::move(extrude));
    const std::string rim =
        "edge:" + id + "/cap_top|" + id + "~hole0/side:" + entity(*plate, 4) + "/chord:2";
    const std::string side = id + "/edge:cap_top|side:" + entity(*plate, 0);
    doc.featureTree().addFeature(std::make_unique<ChamferFeature>(
        std::vector<TopologyID>{TopologyID::fromTag(side), TopologyID::fromTag(rim)}, 0.2));
    auto mirror = MirrorFeature::make(Vec3(0, 0, 0), Vec3(1, 0, 0));
    mirror->setReference("planeFace", id + "/cap_bottom/piece:0");
    doc.featureTree().addFeature(std::move(mirror));
    doc.featureTree().addFeature(HoleFeature::make(id + "/cap_top", Vec3(3, 3, 5), 1.0, 2.0));

    Opened opened = openText(asFormat(doc, 31));
    const std::vector<std::string> expected = {
        notCarried("feature 2 (Chamfer)", rim, "an edge it bevels", "built from pieces before"),
        notCarried("feature 3 (Mirror)", id + "/cap_bottom/piece:0", "the face it mirrors in",
                   "built from pieces before")};
    EXPECT_EQ(opened.report.skipped, expected) << joined(opened.report.skipped);
    const FeatureTree& tree = opened.doc->featureTree();
    const auto* chamfer = dynamic_cast<const ChamferFeature*>(tree.feature(1));
    ASSERT_NE(chamfer, nullptr);
    EXPECT_EQ(tagsOf(chamfer->edgeIds()), std::vector<std::string>{side}) << "a whole edge stays";
    const auto* mirrored = dynamic_cast<const MirrorFeature*>(tree.feature(2));
    ASSERT_NE(mirrored, nullptr);
    EXPECT_TRUE(mirrored->planeFace().empty());
    const auto* hole = dynamic_cast<const HoleFeature*>(tree.feature(3));
    ASSERT_NE(hole, nullptr);
    EXPECT_EQ(hole->face(), id + "/cap_top") << "a whole face stays";
}

// Ruling 28: master named a sheet's faces after lines it made anew in each build, so no reference
// into a sheet from before format 32 means what it meant.
TEST(Migration, EveryReferenceIntoAnOldSheetIsReported) {
    Document doc;
    doc.setType(DocumentType::Part);
    auto bent = lines({{0, 0}, {50, 0}, {50, 30}}, /*closed=*/false);
    doc.addSketch(bent);
    auto sheet = std::make_unique<SheetMetalFeature>(bent, 2.0, 1.0, 20.0);
    const std::string id = sheet->featureID();
    doc.featureTree().addFeature(std::move(sheet));
    doc.featureTree().addFeature(HoleFeature::make(id + "/side:e9", Vec3(10, 0, 10), 3.0, 2.0));

    Opened opened = openText(asFormat(doc, 31));
    EXPECT_EQ(opened.report.skipped,
              std::vector<std::string>{notCarried("feature 2 (Hole)", id + "/side:e9",
                                                  "the face it is drilled into",
                                                  "a sheet's faces are named anew")})
        << joined(opened.report.skipped);
    const auto* hole = dynamic_cast<const HoleFeature*>(opened.doc->featureTree().feature(1));
    ASSERT_NE(hole, nullptr);
    EXPECT_TRUE(hole->face().empty());
}

// A Join made the old way leaves the names of the faces it does not make: a reference made after
// it, to a face of a Stable feature before it, means what it meant. It is kept, nothing is said,
// and it finds its face once the Join is named Stable (the review of Task 11, finding 1). A name
// the old Join made or rewrote carries its id, and is said (APositionalPartsReferencesAreReported).
TEST(Migration, AStableFeaturesFaceIsKeptThroughAnOldJoin) {
    Document doc;
    doc.setType(DocumentType::Part);
    auto box = PrimitiveFeature::makeBox(10, 10, 10);
    const std::string bottom = box->featureID() + "/bottom";
    doc.featureTree().addFeature(std::move(box));
    // A post standing out of the box's top, joined the old way.
    auto post = lines({{1, 1}, {3, 1}, {3, 3}, {1, 3}});
    post->setPlane(hz::draft::SketchPlane(Vec3(0, 0, 5), Vec3(0, 0, 1), Vec3(1, 0, 0)));
    doc.addSketch(post);
    auto join = std::make_unique<ExtrudeFeature>(post, Vec3(0, 0, 1), 10.0);
    join->setOperation(BodyOperation::Join);
    join->setNaming(NamingScheme::Positional);
    doc.featureTree().addFeature(std::move(join));
    // A hole drilled up into the box's bottom, which the Join does not reach.
    doc.featureTree().addFeature(HoleFeature::make(bottom, Vec3(7, 7, 0), 2.0, 3.0));

    Opened opened = openText(asFormat(doc, 25));
    EXPECT_TRUE(opened.report.skipped.empty()) << joined(opened.report.skipped);
    EXPECT_FALSE(opened.doc->readInPart());
    const FeatureTree& tree = opened.doc->featureTree();
    EXPECT_EQ(tree.feature(1)->naming(), NamingScheme::Stable);
    const auto* hole = dynamic_cast<const HoleFeature*>(tree.feature(2));
    ASSERT_NE(hole, nullptr);
    EXPECT_EQ(hole->face(), bottom) << "kept as it was";
    ASSERT_TRUE(opened.doc->rebuildModel()) << opened.doc->lastBuildMessage();
    // The box and the post above its top (1000 + 2 x 2 x 5), less the hole: it found its face.
    const double volume = volumeOf(*opened.doc->solid());
    EXPECT_LT(volume, 1020.0 - kPi * 3.0) << "the hole is cut";
    EXPECT_GT(volume, 1000.0);

    // The old one first: a Stable feature after it names what it makes its own way.
    Document later;
    later.setType(DocumentType::Part);
    auto oldBox = PrimitiveFeature::makeBox(10, 10, 10);
    oldBox->setNaming(NamingScheme::Positional);
    later.featureTree().addFeature(std::move(oldBox));
    auto profile = square(4.0);
    later.addSketch(profile);
    auto stable = std::make_unique<ExtrudeFeature>(profile, Vec3(0, 0, 1), 12.0);
    stable->setOperation(BodyOperation::Join);
    const std::string own = stable->featureID() + "/edge:cap_top|side:" + entity(*profile, 0);
    later.featureTree().addFeature(std::move(stable));
    later.featureTree().addFeature(
        std::make_unique<FilletFeature>(std::vector<TopologyID>{TopologyID::fromTag(own)}, 0.5));
    const Opened laterOpened = openText(asFormat(later, 25));
    EXPECT_TRUE(laterOpened.report.skipped.empty()) << joined(laterOpened.report.skipped);
}

// A face to go up to refers to something only while the extent goes up to a face: one kept beside
// another extent (a file keeps it, and a change of extent leaves it) is not judged, says nothing,
// and stays as it was (the review of Task 11, finding 2). One in use is judged as any reference.
TEST(Migration, AFaceToGoUpToIsJudgedOnlyWhileItIsGoneUpTo) {
    Document doc;
    doc.setType(DocumentType::Part);
    auto base = square(10.0);
    doc.addSketch(base);
    auto old = std::make_unique<ExtrudeFeature>(base, Vec3(0, 0, 1), 5.0);
    old->setNaming(NamingScheme::Positional);
    const std::string top = old->featureID() + "/cap_top";
    const std::string bottom = old->featureID() + "/cap_bottom";
    doc.featureTree().addFeature(std::move(old));

    auto blindSketch = square(2.0);
    doc.addSketch(blindSketch);
    auto blind = std::make_unique<ExtrudeFeature>(blindSketch, Vec3(0, 0, 1), 2.0);
    blind->setUpToFace(top);  // to the distance: its face to go up to is kept, unused
    doc.featureTree().addFeature(std::move(blind));
    auto box = PrimitiveFeature::makeBox(4, 4, 4);
    const std::string boxTop = box->featureID() + "/top";
    doc.featureTree().addFeature(std::move(box));
    auto blindHole = HoleFeature::make(boxTop, Vec3(2, 2, 4), 1.0, 2.0);
    blindHole->setReference("upToFace", bottom);  // blind: kept, unused
    doc.featureTree().addFeature(std::move(blindHole));

    auto upToSketch = square(2.0);
    doc.addSketch(upToSketch);
    auto upTo = std::make_unique<ExtrudeFeature>(upToSketch, Vec3(0, 0, 1), 2.0);
    upTo->setExtent(ExtrudeFeature::Extent::UpToFace);
    upTo->setUpToFace(top);
    doc.featureTree().addFeature(std::move(upTo));
    auto upToHole = HoleFeature::make(boxTop, Vec3(1, 1, 4), 1.0, 2.0);
    ASSERT_TRUE(upToHole->setParameter("extent", 2));  // up to a face
    upToHole->setReference("upToFace", bottom);
    doc.featureTree().addFeature(std::move(upToHole));

    Opened opened = openText(asFormat(doc, 31));
    const std::vector<std::string> expected = {
        notCarried("feature 5 (Extrude)", top, "the face it goes up to", "named the old way"),
        notCarried("feature 6 (Hole)", bottom, "the face it goes up to", "named the old way")};
    EXPECT_EQ(opened.report.skipped, expected) << joined(opened.report.skipped);
    const FeatureTree& tree = opened.doc->featureTree();
    const auto* keptExtrude = dynamic_cast<const ExtrudeFeature*>(tree.feature(1));
    ASSERT_NE(keptExtrude, nullptr);
    EXPECT_EQ(keptExtrude->upToFace(), top) << "as it was";
    const auto* keptHole = dynamic_cast<const HoleFeature*>(tree.feature(3));
    ASSERT_NE(keptHole, nullptr);
    EXPECT_EQ(keptHole->face(), boxTop);
    EXPECT_EQ(keptHole->upToFace(), bottom) << "as it was";
    const auto* droppedExtrude = dynamic_cast<const ExtrudeFeature*>(tree.feature(4));
    ASSERT_NE(droppedExtrude, nullptr);
    EXPECT_TRUE(droppedExtrude->upToFace().empty());
    const auto* droppedHole = dynamic_cast<const HoleFeature*>(tree.feature(5));
    ASSERT_NE(droppedHole, nullptr);
    EXPECT_TRUE(droppedHole->upToFace().empty());
    EXPECT_EQ(droppedHole->face(), boxTop);
}

// Each converted feature drawn with fewer than 12 chords a turn is said to be round now, in words
// for what it is; one drawn finer, a box and a polygon say nothing.
TEST(Migration, ACoarseFeatureIsSaidToBeRoundNow) {
    Document doc;
    doc.setType(DocumentType::Part);
    auto sphere = PrimitiveFeature::makeSphere(3.0);
    ASSERT_TRUE(sphere->setParameter("segments", 8));
    doc.featureTree().addFeature(std::move(sphere));
    auto fine = PrimitiveFeature::makeCylinder(1.0, 1.0);
    ASSERT_TRUE(fine->setParameter("segments", 12));
    doc.featureTree().addFeature(std::move(fine));
    doc.featureTree().addFeature(PrimitiveFeature::makeBox(1, 1, 1));

    auto disc = std::make_shared<Sketch>();
    disc->addEntity(std::make_shared<hz::draft::DraftCircle>(Vec2(0, 0), 2.0));
    doc.addSketch(disc);
    auto rod = std::make_unique<ExtrudeFeature>(disc, Vec3(0, 0, 1), 3.0);
    ASSERT_TRUE(rod->setParameter("segments", 6));
    doc.featureTree().addFeature(std::move(rod));
    auto d = dShape();
    doc.addSketch(d);
    auto slab = std::make_unique<ExtrudeFeature>(d, Vec3(0, 0, 1), 3.0);
    ASSERT_TRUE(slab->setParameter("segments", 8));
    doc.featureTree().addFeature(std::move(slab));
    auto plain = square(3.0);
    doc.addSketch(plain);
    doc.featureTree().addFeature(std::make_unique<ExtrudeFeature>(plain, Vec3(0, 0, 1), 1.0));

    auto ring = lines({{2, 0}, {4, 0}, {4, 3}, {2, 3}});
    doc.addSketch(ring);
    auto turned = std::make_unique<RevolveFeature>(ring, Vec3(0, 0, 0), Vec3(0, 1, 0), 2.0 * kPi);
    ASSERT_TRUE(turned->setParameter("segments", 10));
    doc.featureTree().addFeature(std::move(turned));
    auto drilled = HoleFeature::make("primitive_1/top", Vec3(0, 0, 0), 1.0, 1.0);
    ASSERT_TRUE(drilled->setParameter("segments", 6));
    doc.featureTree().addFeature(std::move(drilled));
    auto bent = lines({{0, 0}, {50, 0}, {50, 30}}, /*closed=*/false);
    doc.addSketch(bent);
    auto sheet = std::make_unique<SheetMetalFeature>(bent, 2.0, 1.0, 20.0);
    ASSERT_TRUE(sheet->setParameter("bendSegments", 2));
    doc.featureTree().addFeature(std::move(sheet));

    Opened opened = openText(asFormat(doc, 31));
    const std::vector<std::string> expected = {
        "feature 1 (Sphere): drawn with 8 sides a turn before; round now",
        "feature 4 (Extrude): drawn as a 6-sided prism before; round now",
        "feature 5 (Extrude): its arcs were drawn with 8 chords a turn before; round now",
        "feature 7 (Revolve): turned in 10 steps a turn before; round now",
        "feature 8 (Hole): drawn as a 6-sided hole before; round now",
        "feature 9 (Base Flange): its bends were drawn with 2 chords each before; round now"};
    EXPECT_EQ(opened.report.approximated, expected) << joined(opened.report.approximated);
}

// Task 12: a migrated part is marked so (Document::migrated), and its first exact build that fails
// (a fillet on an edge its migration kept as it was, which the exact build does not have) is left
// out of it, "after the exact rebuild: <why>", once: a cancelled build is no first build, and a
// later one says nothing more. A copy of it, as a rebuild on a worker makes one (format 35), is not
// migrated, so its build applied to the part is the part's; a part of format 35 that fails is not
// read in part.
TEST(Migration, AMigratedPartsFirstBuildThatFailsIsLeftOutOnce) {
    Document doc;
    doc.setType(DocumentType::Part);
    auto sketch = square(10.0);
    doc.addSketch(sketch);
    auto extrude = std::make_unique<ExtrudeFeature>(sketch, Vec3(0, 0, 1), 5.0);
    const std::string gone = extrude->featureID() + "/edge:cap_top|side:e0";
    doc.featureTree().addFeature(std::move(extrude));
    doc.featureTree().addFeature(
        std::make_unique<FilletFeature>(std::vector<TopologyID>{TopologyID::fromTag(gone)}, 1.0));

    Opened opened = openText(asFormat(doc, 31));
    Document& part = *opened.doc;
    EXPECT_TRUE(opened.report.empty()) << joined(opened.report.skipped);
    EXPECT_TRUE(part.migrated());
    EXPECT_TRUE(part.firstBuildPending());
    EXPECT_FALSE(part.readInPart()) << "nothing left out until it is built";

    Document copy;
    std::string error;
    ASSERT_TRUE(
        NativeFormat::documentFromJson(NativeFormat::documentToJson(part, false), copy, &error))
        << error;
    EXPECT_FALSE(copy.migrated()) << "a copy is of format 35";
    EXPECT_FALSE(copy.firstBuildPending());

    BuildResult cancelled;
    cancelled.cancelled = true;
    part.applyBuild(std::move(cancelled));
    EXPECT_TRUE(part.firstBuildPending()) << "a cancelled build is none";

    EXPECT_FALSE(part.applyBuild(copy.buildWithDiagnostics()));
    EXPECT_FALSE(part.firstBuildPending());
    ASSERT_EQ(part.failedFeatureIndex(), 1) << part.lastBuildMessage();
    const std::string failure = "after the exact rebuild: " + part.lastBuildMessage();
    EXPECT_EQ(part.leftOut(), std::vector<std::string>{failure});
    EXPECT_NE(failure.find(gone), std::string::npos) << failure;
    EXPECT_TRUE(part.readInPart());

    part.featureTree().markChanged();
    EXPECT_FALSE(part.rebuildModel());
    EXPECT_EQ(part.leftOut(), std::vector<std::string>{failure}) << "said once";

    // Of format 35: its build fails as any does, and nothing is left out.
    Opened current = openText(asFormat(doc, 35));
    EXPECT_FALSE(current.doc->migrated());
    EXPECT_FALSE(current.doc->rebuildModel());
    EXPECT_FALSE(current.doc->readInPart());

    // A part read whole, and built whole, says nothing.
    Document plain;
    plain.setType(DocumentType::Part);
    auto block = square(4.0);
    plain.addSketch(block);
    plain.featureTree().addFeature(std::make_unique<ExtrudeFeature>(block, Vec3(0, 0, 1), 2.0));
    Opened builds = openText(asFormat(plain, 31));
    EXPECT_TRUE(builds.doc->rebuildModel()) << builds.doc->lastBuildMessage();
    EXPECT_FALSE(builds.doc->readInPart());
}

// ---------------------------------------------------------------------------
// Format 33 (stage 5, Task 15): names kept from when Booleans were done on facets
// ---------------------------------------------------------------------------

namespace {

/// A box of @p size with a corner at @p at, `id`.
std::unique_ptr<PrimitiveFeature> boxAt(const std::string& id, const Vec3& size, const Vec3& at,
                                        BodyOperation operation = BodyOperation::NewBody) {
    auto box = PrimitiveFeature::makeBox(size.x, size.y, size.z);
    box->restoreFeatureID(id);
    EXPECT_TRUE(box->setVector("basePoint", at));
    box->setOperation(operation);
    return box;
}

/// A cylinder of radius @p r and height @p h standing on @p at, 8 facets round, `id`.
std::unique_ptr<PrimitiveFeature> cylinderAt(const std::string& id, double r, double h,
                                             const Vec3& at, BodyOperation operation) {
    auto cylinder = PrimitiveFeature::makeCylinder(r, h);
    cylinder->restoreFeatureID(id);
    EXPECT_TRUE(cylinder->setParameter("segments", 8));
    EXPECT_TRUE(cylinder->setVector("basePoint", at));
    cylinder->setOperation(operation);
    return cylinder;
}

std::unique_ptr<FilletFeature> filletOf(const std::vector<std::string>& edges, double radius) {
    std::vector<TopologyID> ids;
    for (const auto& edge : edges) ids.push_back(TopologyID::fromTag(edge));
    return std::make_unique<FilletFeature>(ids, radius);
}

/// A plate 40 by 20 by 5 with a groove 4 wide and 2 deep across the middle of its top: `plate` and
/// `groove`.
void addGroovedPlate(Document& doc) {
    doc.setType(DocumentType::Part);
    doc.featureTree().addFeature(boxAt("plate", Vec3(40, 20, 5), Vec3(0, 0, 0)));
    doc.featureTree().addFeature(
        boxAt("groove", Vec3(4, 30, 3), Vec3(18, -5, 3), BodyOperation::Cut));
}

/// The same plate with a hole of radius 3 through it, at (10, 10), instead: `plate` and `drill`.
void addDrilledPlate(Document& doc) {
    doc.setType(DocumentType::Part);
    doc.featureTree().addFeature(boxAt("plate", Vec3(40, 20, 5), Vec3(0, 0, 0)));
    doc.featureTree().addFeature(cylinderAt("drill", 3, 10, Vec3(10, 10, -1), BodyOperation::Cut));
}

/// What feature @p index of @p doc keeps now.
std::vector<std::string> kept(const Document& doc, std::size_t index) {
    std::vector<std::string> names;
    for (const auto& reference : doc.featureTree().feature(index)->storedReferences()) {
        names.push_back(reference.name);
    }
    return names;
}

/// The middle of the edge of @p doc's part named @p name.
Vec3 middleOf(const Document& doc, const std::string& name) {
    const auto edges = hz::model::findEdges(*doc.solid(), name);
    EXPECT_EQ(edges.size(), 1u) << name;
    if (edges.empty()) return {};
    const auto* h = edges.front()->halfEdge;
    return (h->origin->point + h->twin->origin->point) * 0.5;
}

}  // namespace

// Review Focus 5: the pieces of the grooved plate's top are numbered the other way round now (the
// Boolean on facets called the right one 0, the exact one the left), so each name of one finds the
// other. What is known by such a name is lost, and said; what lies on the top whichever piece it
// names (a hole's plane) is kept; and the groove's own edge, the only one between the top and that
// wall, is kept by its name now.
TEST(Migration, APieceNeverMovesToAnother) {
    for (const int version : {31, 32}) {
        SCOPED_TRACE(version);
        Document doc;
        addGroovedPlate(doc);
        const std::string right = "plate/edge:front|top/piece:0";  // x from 22 to 40, then
        const std::string rim = "edge:groove/right|plate/top/piece:0";
        doc.featureTree().addFeature(filletOf({right, "plate/edge:back|bottom"}, 0.5));
        doc.featureTree().addFeature(std::make_unique<ChamferFeature>(
            std::vector<TopologyID>{TopologyID::fromTag(rim)}, 0.25));
        doc.featureTree().addFeature(HoleFeature::make("plate/top/piece:0", Vec3(31, 10, 5), 2, 2));
        doc.featureTree().addFeature(std::make_unique<ShellFeature>(
            0.5, std::vector<TopologyID>{TopologyID::fromTag("plate/top/piece:0")}));
        doc.featureTree().feature(5)->setSuppressed(true);

        Opened opened = openText(asFormat(doc, version));
        Document& part = *opened.doc;
        EXPECT_TRUE(opened.report.skipped.empty()) << "nothing is known until it is built";
        EXPECT_TRUE(part.featureTree().feature(2)->formerNames());
        ASSERT_TRUE(part.rebuildModel()) << part.lastBuildMessage();
        const std::string lost = notCarried("feature 3 (Fillet)", right, "an edge it rounds",
                                            "the pieces are numbered anew");
        EXPECT_EQ(part.leftOut(), std::vector<std::string>{lost}) << joined(part.leftOut());
        EXPECT_TRUE(part.readInPart());
        EXPECT_EQ(kept(part, 2), std::vector<std::string>{"plate/edge:back|bottom"});
        EXPECT_EQ(kept(part, 3), std::vector<std::string>{"edge:groove/right|plate/top/piece:1"});
        EXPECT_EQ(kept(part, 4), std::vector<std::string>{"plate/top"}) << "the plane of any piece";
        EXPECT_FALSE(part.featureTree().feature(4)->formerNames());

        // The shell, suppressed, has not been built: its face is read when it is.
        EXPECT_TRUE(part.featureTree().feature(5)->formerNames());
        EXPECT_EQ(kept(part, 5), std::vector<std::string>{"plate/top/piece:0"});
        part.featureTree().feature(5)->setSuppressed(false);
        part.featureTree().markChanged();
        part.rebuildModel();
        EXPECT_TRUE(kept(part, 5).empty());
        ASSERT_EQ(part.leftOut().size(), 2u) << joined(part.leftOut());
        EXPECT_EQ(part.leftOut().back(),
                  notCarried("feature 6 (Shell)", "plate/top/piece:0", "a face it removes",
                             "the pieces are numbered anew"));
    }
}

// The same for the edges of a plate drilled through: the Boolean on facets cut its top and bottom
// in two at the hole, and their edges with them; each is one again, and a name of a piece is the
// whole one's. The two pieces of one edge a fillet had are one.
TEST(Migration, APieceOfWhatIsOneNowIsTheWhole) {
    for (const int version : {31, 32}) {
        SCOPED_TRACE(version);
        Document doc;
        addDrilledPlate(doc);
        doc.featureTree().addFeature(
            filletOf({"plate/edge:left|top/piece:1", "plate/edge:left|top/piece:0"}, 0.5));
        doc.featureTree().addFeature(std::make_unique<ShellFeature>(
            0.5, std::vector<TopologyID>{TopologyID::fromTag("plate/bottom/piece:1")}));
        doc.featureTree().feature(3)->setSuppressed(true);

        Opened opened = openText(asFormat(doc, version));
        Document& part = *opened.doc;
        ASSERT_TRUE(part.rebuildModel()) << part.lastBuildMessage();
        EXPECT_TRUE(part.leftOut().empty()) << joined(part.leftOut());
        EXPECT_EQ(kept(part, 2), std::vector<std::string>{"plate/edge:left|top"});
        // Rounded once, all along: a plate of today with the fillet on the whole edge.
        Document now;
        addDrilledPlate(now);
        now.featureTree().addFeature(filletOf({"plate/edge:left|top"}, 0.5));
        ASSERT_TRUE(now.rebuildModel()) << now.lastBuildMessage();
        EXPECT_NEAR(volumeOf(*part.solid()), volumeOf(*now.solid()), 1e-9);

        part.featureTree().feature(3)->setSuppressed(false);
        part.featureTree().markChanged();
        part.rebuildModel();
        EXPECT_EQ(kept(part, 3), std::vector<std::string>{"plate/bottom"});
        EXPECT_FALSE(part.featureTree().feature(3)->formerNames());
    }
}

// Since a part is drawn from its exact faces, a feature's count is how finely it is drawn, and none
// is drawn coarser than the others. So a file from before whose feature was cut into fewer chords
// than a part is drawn with keeps its count, and is drawn round, as it was then.
TEST(Migration, ACoarseCountOfBeforeIsDrawnRound) {
    const auto rods = [](double count, double tolerance) {
        auto doc = std::make_unique<Document>();
        doc->setType(DocumentType::Part);
        auto rod = PrimitiveFeature::makeCylinder(10.0, 40.0);
        rod->restoreFeatureID("rod");
        EXPECT_TRUE(rod->setParameter("segments", count));
        if (tolerance > 0.0) {
            EXPECT_TRUE(rod->setParameter("chordTolerance", tolerance));
        }
        doc->featureTree().addFeature(std::move(rod));
        return doc;
    };
    const auto trianglesOf = [](Document& doc) {
        EXPECT_TRUE(doc.rebuildModel()) << doc.lastBuildMessage();
        return doc.mesh() != nullptr ? doc.mesh()->indices.size() / 3 : 0;
    };
    const std::size_t usual = trianglesOf(*rods(32, 0.0));
    ASSERT_GT(usual, 100u);
    for (const int version : {31, 33, 35, 36}) {
        for (const auto& [count, tolerance] :
             std::vector<std::pair<double, double>>{{6, 0.0}, {25, 0.0}, {32, 2.0}, {6, 2.0}}) {
            SCOPED_TRACE(std::to_string(version) + ": " + std::to_string(count) + ", " +
                         std::to_string(tolerance));
            const auto saved = rods(count, tolerance);
            Opened opened = openText(asFormat(*saved, version));
            EXPECT_EQ(opened.doc->featureTree().feature(0)->parameters(),
                      saved->featureTree().feature(0)->parameters());
            EXPECT_EQ(trianglesOf(*opened.doc), usual);
        }
    }
    Opened opened = openText(asFormat(*rods(100, 0.0), 35));
    EXPECT_GT(trianglesOf(*opened.doc), usual);
}

// The lines between the steps of a turn, on its flat faces (through part of a turn) and its round
// ones, are on no edge now: a blend on one is not carried over, once the part is built, and said.
TEST(Migration, ABlendBetweenTheStepsOfATurnIsLeftOut) {
    for (const double angle : {kPi / 2.0, 2.0 * kPi}) {
        SCOPED_TRACE(angle);
        Document doc;
        doc.setType(DocumentType::Part);
        auto ring = lines({{2, 0}, {4, 0}, {4, 3}, {2, 3}});
        doc.addSketch(ring);
        auto revolve = std::make_unique<RevolveFeature>(ring, Vec3(0, 0, 0), Vec3(0, 1, 0), angle);
        const std::string id = revolve->featureID();
        doc.featureTree().addFeature(std::move(revolve));
        const std::string flat = id + "/revolved:" + entity(*ring, 0) + "/seam:2";
        const std::string curved = id + "/revolved:" + entity(*ring, 1) + "/seam:2";
        doc.featureTree().addFeature(filletOf({flat, curved}, 0.1));

        Opened opened = openText(asFormat(doc, 31));
        EXPECT_TRUE(opened.report.skipped.empty()) << joined(opened.report.skipped);
        EXPECT_EQ(kept(*opened.doc, 1), (std::vector<std::string>{flat, curved})) << "not built";
        opened.doc->rebuildModel();
        const std::string why = "it is a line on a face, and no edge";
        const auto& said = opened.doc->leftOut();
        ASSERT_EQ(said.size(), 3u) << joined(said);
        EXPECT_EQ(said[0], notCarried("feature 2 (Fillet)", flat, "an edge it rounds", why));
        EXPECT_EQ(said[1], notCarried("feature 2 (Fillet)", curved, "an edge it rounds", why));
        EXPECT_EQ(said[2], "after the exact rebuild: Feature 'Fillet' failed: no edge is chosen");
        EXPECT_TRUE(kept(*opened.doc, 1).empty());
    }
}

// The lines inside a round face, its rim's chords and its facets are not there now: each is lost,
// but for a chord a blend is on, which is on all of the edge.
TEST(Migration, AFacetAChordAndASeamOfACutPartAreLost) {
    for (const int version : {31, 32}) {
        SCOPED_TRACE(version);
        Document doc;
        doc.setType(DocumentType::Part);
        doc.featureTree().addFeature(
            cylinderAt("post", 5, 10, Vec3(0, 0, 0), BodyOperation::NewBody));
        doc.featureTree().addFeature(
            boxAt("slot", Vec3(20, 2, 2), Vec3(0, -1, 4), BodyOperation::Cut));
        const std::vector<std::string> rounded = {"post/side/seam:4", "post/edge:side|top/chord:2",
                                                  "slot/edge:back|left"};
        doc.featureTree().addFeature(filletOf(rounded, 0.1));
        doc.featureTree().addFeature(std::make_unique<ShellFeature>(
            0.5, std::vector<TopologyID>{TopologyID::fromTag("post/side/facet:3"),
                                         TopologyID::fromTag("post/side/facet:0")}));
        doc.featureTree().feature(2)->setSuppressed(true);

        Opened opened = openText(asFormat(doc, version));
        Document& part = *opened.doc;
        part.rebuildModel();
        EXPECT_EQ(kept(part, 2), rounded) << "not built yet";
        const std::vector<std::string> facets = {
            notCarried("feature 4 (Shell)", "post/side/facet:3", "a face it removes",
                       "its facets are cut anew"),
            notCarried("feature 4 (Shell)", "post/side/facet:0", "a face it removes",
                       "its facets are cut anew")};
        ASSERT_GE(part.leftOut().size(), 2u);
        EXPECT_TRUE(std::equal(facets.begin(), facets.end(), part.leftOut().begin()))
            << joined(part.leftOut());
        EXPECT_EQ(kept(part, 3), std::vector<std::string>{});
        const std::size_t before = part.leftOut().size();
        StoredReference chord{StoredReference::Kind::Edge, rounded[1], {}};
        chord.given = NameAge::BeforeBooleans;
        EXPECT_NE(readFormerName(part, chord)->lost, nullptr) << "for a mate, or a sheet";

        part.featureTree().feature(2)->setSuppressed(false);
        part.featureTree().feature(3)->setSuppressed(true);
        part.featureTree().markChanged();
        ASSERT_TRUE(part.rebuildModel()) << part.lastBuildMessage();
        const std::vector<std::string> lost = {
            notCarried("feature 3 (Fillet)", "post/side/seam:4", "an edge it rounds",
                       "its chords and seams are numbered anew"),
            "feature 3 (Fillet): an edge it rounds is all of post/edge:side|top now, one chord of "
            "it before"};
        const auto& said = part.leftOut();
        ASSERT_EQ(said.size(), before + lost.size()) << joined(said);
        EXPECT_TRUE(std::equal(lost.begin(), lost.end(),
                               said.begin() + static_cast<std::ptrdiff_t>(before)))
            << joined(said);
        EXPECT_EQ(kept(part, 2),
                  (std::vector<std::string>{"post/edge:side|top", "slot/edge:back|left"}));
    }
}

// A cut that misses the part numbers nothing anew, nor does a body of its own beside it: every
// name of an edge is what it was. (A fillet on a chord is on all of its edge now, and says so.)
TEST(Migration, APartNoBooleanHasMetKeepsEveryName) {
    for (const int version : {31, 32}) {
        SCOPED_TRACE(version);
        Document doc;
        doc.setType(DocumentType::Part);
        auto post = PrimitiveFeature::makeCylinder(5, 10);
        post->restoreFeatureID("post");
        doc.featureTree().addFeature(std::move(post));
        doc.featureTree().addFeature(
            boxAt("miss", Vec3(2, 2, 2), Vec3(20, 20, 0), BodyOperation::Cut));
        doc.featureTree().addFeature(boxAt("beside", Vec3(2, 2, 2), Vec3(30, 0, 0)));
        const std::string rim = "post/edge:side|top";
        const std::string other = "beside/edge:back|top";
        doc.featureTree().addFeature(filletOf({rim + "/chord:4", other}, 0.1));
        doc.featureTree().feature(3)->setSuppressed(true);

        Opened opened = openText(asFormat(doc, version));
        ASSERT_TRUE(opened.doc->rebuildModel()) << opened.doc->lastBuildMessage();
        for (const std::string& name : {rim, rim + "/chord:4", other}) {
            StoredReference reference{StoredReference::Kind::Edge, name, {}};
            reference.given = NameAge::BeforeBooleans;
            const auto read = readFormerName(*opened.doc, reference);
            ASSERT_TRUE(read.has_value());
            if (name.find("/chord:") != std::string::npos) {
                EXPECT_NE(read->lost, nullptr) << "there are no chords now";
            } else {
                EXPECT_EQ(read->name, name);
            }
        }
        opened.doc->featureTree().feature(3)->setSuppressed(false);
        opened.doc->featureTree().markChanged();
        ASSERT_TRUE(opened.doc->rebuildModel()) << opened.doc->lastBuildMessage();
        EXPECT_EQ(kept(*opened.doc, 3), (std::vector<std::string>{rim, other}));
        EXPECT_FALSE(opened.doc->featureTree().feature(3)->formerNames());
        for (const auto& line : opened.doc->leftOut()) {
            EXPECT_EQ(line.find("is not carried over"), std::string::npos) << line;
        }
    }
}

// The build that reads the names is a copy's, on a worker: what it read goes to the part, once,
// with what it lost; and a part saved before its first build, or with features no build has got to,
// keeps those names marked as old ones, to be read when it is.
TEST(Migration, NamesNotYetReadAreKeptAsOldOnes) {
    Document doc;
    addGroovedPlate(doc);
    const std::string lost = "plate/edge:front|top/piece:0";
    doc.featureTree().addFeature(filletOf({lost, "plate/edge:back|bottom"}, 0.5));
    auto guide = std::make_shared<hz::draft::DraftLine>(Vec2(0, 0), Vec2(10, 0));
    guide->setConstruction(true);
    guide->setSourceEdge("plate/edge:left|top/piece:1");
    auto unused = std::make_shared<Sketch>();
    unused->setName("Notes");
    unused->setFace("plate/top/piece:1");
    unused->addEntity(guide);
    doc.addSketch(unused);

    Opened opened = openText(asFormat(doc, 32));
    Document& part = *opened.doc;
    const auto copyOf = [](const Document& from) {
        auto copy = std::make_unique<Document>();
        std::string error;
        EXPECT_TRUE(NativeFormat::documentFromJson(NativeFormat::documentToJson(from, false), *copy,
                                                   &error))
            << error;
        return copy;
    };
    const auto copy = copyOf(part);
    EXPECT_FALSE(copy->migrated());
    EXPECT_TRUE(copy->featureTree().feature(2)->formerNames()) << "saved as an old name still";
    EXPECT_TRUE(copy->sketches().front()->formerNames());

    const std::string line =
        notCarried("feature 3 (Fillet)", lost, "an edge it rounds", "the pieces are numbered anew");
    ASSERT_TRUE(part.applyBuild(copy->buildWithDiagnostics())) << part.lastBuildMessage();
    EXPECT_EQ(part.leftOut(), std::vector<std::string>{line});
    EXPECT_EQ(kept(part, 2), std::vector<std::string>{"plate/edge:back|bottom"});
    EXPECT_FALSE(part.featureTree().feature(2)->formerNames());
    const Sketch& sketch = *part.sketches().front();
    EXPECT_EQ(sketch.face(), "plate/top");
    EXPECT_EQ(sketch.entities().front()->sourceEdge(), "plate/edge:left|top");
    EXPECT_FALSE(sketch.formerNames());

    // Built again, and saved: nothing more is said, and nothing is marked.
    ASSERT_TRUE(part.rebuildModel());
    EXPECT_EQ(part.leftOut(), std::vector<std::string>{line});
    EXPECT_EQ(NativeFormat::documentToJson(part, false).find("formerNames"), std::string::npos);

    // Rolled back before the fillet, its names are not read; rolled on, they are.
    Opened back = openText(asFormat(doc, 32));
    back.doc->featureTree().setRollbackIndex(1);
    ASSERT_TRUE(back.doc->rebuildModel()) << back.doc->lastBuildMessage();
    EXPECT_TRUE(back.doc->leftOut().empty()) << joined(back.doc->leftOut());
    const auto saved = copyOf(*back.doc);
    EXPECT_TRUE(saved->featureTree().feature(2)->formerNames());
    saved->featureTree().setRollbackIndex(-1);
    ASSERT_TRUE(saved->rebuildModel()) << saved->lastBuildMessage();
    EXPECT_EQ(saved->leftOut(), std::vector<std::string>{line}) << "said when it is read";
}

// "Less the second" took each piece of a sawn body for a body, so all but one of the first body's
// were lost. They stay now (stage 5's Ruling 29), which makes an old part another part: its first
// build says so, once. One whose first body is whole is what it was, and nothing is said.
TEST(Migration, ACombineThatLostAPieceSaysThatItKeepsIt) {
    for (const bool sawn : {true, false}) {
        SCOPED_TRACE(sawn ? "sawn" : "whole");
        Document doc;
        doc.setType(DocumentType::Part);
        doc.featureTree().addFeature(boxAt("bar", Vec3(40, 10, 10), Vec3(0, 0, 0)));
        doc.featureTree().addFeature(
            boxAt("saw", Vec3(2, 30, 30), Vec3(19, -5, sawn ? -5 : 5), BodyOperation::Cut));
        doc.featureTree().addFeature(boxAt("block", Vec3(10, 10, 20), Vec3(-5, 0, 5)));
        doc.featureTree().addFeature(
            std::make_unique<BooleanFeature>(hz::model::BooleanType::Subtract));
        const double bar = 4000.0 - 2.0 * 10.0 * (sawn ? 10.0 : 5.0) - 5.0 * 10.0 * 5.0;

        Opened opened = openText(asFormat(doc, 32));
        Document& part = *opened.doc;
        for (int build = 0; build < 2; ++build) {
            ASSERT_TRUE(part.rebuildModel()) << part.lastBuildMessage();
            EXPECT_NEAR(hz::model::MassPropertiesCalculator::compute(*part.solid()).volume, bar,
                        1e-9);
            const std::vector<std::string> said{
                "feature 4 (Boolean Subtract): the pieces a cut left of the first body are one "
                "body to it now, and stay; all but one of them were lost here before"};
            EXPECT_EQ(part.leftOut(), sawn ? said : std::vector<std::string>{})
                << joined(part.leftOut());
        }
        EXPECT_EQ(NativeFormat::documentToJson(part, false).find("formerNames"), std::string::npos);
    }
}

// The groove's edge kept by the piece it is on now is the edge it was: where it was.
TEST(Migration, AGroovesEdgeStaysWhereItWas) {
    Document doc;
    addGroovedPlate(doc);
    doc.featureTree().addFeature(filletOf({"edge:groove/left|plate/top/piece:1"}, 0.25));
    doc.featureTree().feature(2)->setSuppressed(true);
    Opened opened = openText(asFormat(doc, 32));
    ASSERT_TRUE(opened.doc->rebuildModel()) << opened.doc->lastBuildMessage();
    StoredReference edge = opened.doc->featureTree().feature(2)->storedReferences().front();
    edge.given = opened.doc->featureTree().feature(2)->namesGiven();
    const auto now = readFormerName(*opened.doc, edge);
    ASSERT_TRUE(now.has_value());
    EXPECT_EQ(now->name, "edge:groove/left|plate/top/piece:0");
    EXPECT_NEAR((middleOf(*opened.doc, now->name) - Vec3(18, 10, 5)).length(), 0.0, 1e-9);
}

// Which piece of an edge a name says cannot be told while the groove that cut it is suppressed: it
// waits as it is, works as it did, and is read when the groove is back. It was read, and marked
// read, with the edge whole, and the fillet moved to the other side of the groove when that came
// back, and nothing was said.
TEST(Migration, APieceOfWhatIsSuppressedWaits) {
    Document doc;
    addGroovedPlate(doc);
    const std::string right = "plate/edge:front|top/piece:0";  // x from 22 to 40, then
    doc.featureTree().addFeature(filletOf({right}, 0.5));
    doc.featureTree().feature(1)->setSuppressed(true);
    Opened opened = openText(asFormat(doc, 32));
    Document& part = *opened.doc;
    ASSERT_TRUE(part.rebuildModel()) << part.lastBuildMessage();
    EXPECT_TRUE(part.leftOut().empty()) << joined(part.leftOut());
    EXPECT_TRUE(part.featureTree().feature(2)->formerNames());
    EXPECT_EQ(kept(part, 2), std::vector<std::string>{right});

    // Saved and opened again, it still waits.
    Opened again = openText(NativeFormat::documentToJson(part, false));
    for (Document* each : {opened.doc.get(), again.doc.get()}) {
        each->featureTree().feature(1)->setSuppressed(false);
        each->featureTree().markChanged();
        EXPECT_FALSE(each->rebuildModel()) << "its only edge is lost";
        ASSERT_FALSE(each->leftOut().empty());
        EXPECT_EQ(each->leftOut().front(),
                  notCarried("feature 3 (Fillet)", right, "an edge it rounds",
                             "the pieces are numbered anew"));
        EXPECT_TRUE(kept(*each, 2).empty());
    }
}

// A Boolean on facets named every edge after the faces beside it, so that a copy's had the copy's
// number on each side; an exact one keeps the name the edge has, one number for the edge. What was
// kept by the first is found by the faces.
TEST(Migration, AnEdgeOfACopyIsFoundByItsFaces) {
    const auto start = [](Document& doc) {
        doc.setType(DocumentType::Part);
        doc.featureTree().addFeature(boxAt("plate", Vec3(100, 30, 5), Vec3(-10, 0, 0)));
        doc.featureTree().addFeature(
            boxAt("boss", Vec3(10, 10, 10), Vec3(10, 10, 5), BodyOperation::Join));
    };
    const auto rounded = [](Document& doc, const std::string& then, const std::string& now) {
        doc.featureTree().addFeature(filletOf({then}, 1.0));
        Opened opened = openText(asFormat(doc, 32));
        Document& part = *opened.doc;
        ASSERT_TRUE(part.rebuildModel()) << part.lastBuildMessage();
        EXPECT_TRUE(part.leftOut().empty()) << joined(part.leftOut());
        EXPECT_EQ(kept(part, 3), std::vector<std::string>{now});
        const double sharp = 100 * 30 * 5 + 1000 * (volumeOf(*part.solid()) > 17500 ? 3 : 2);
        EXPECT_LT(volumeOf(*part.solid()), sharp - 1.0) << "one edge is rounded";
        EXPECT_GT(volumeOf(*part.solid()), sharp - 4.0);
    };
    Document row;
    start(row);
    auto pattern = hz::doc::PatternFeature::makeLinear(Vec3(1, 0, 0), 30.0, 3);
    pattern->restoreFeatureID("pattern_1");
    pattern->setTargets({"boss"});
    row.featureTree().addFeature(std::move(pattern));
    rounded(row, "boss/edge:front/pattern_1:1|top/pattern_1:1", "boss/edge:front|top/pattern_1:1");

    Document mirrored;
    start(mirrored);
    auto mirror = hz::doc::MirrorFeature::make(Vec3(40, 0, 0), Vec3(1, 0, 0));
    mirror->restoreFeatureID("mirror_1");
    mirror->setTargets({"boss"});
    mirrored.featureTree().addFeature(std::move(mirror));
    rounded(mirrored, "boss/edge:front/mirror_1:1|top/mirror_1:1",
            "boss/edge:front|top/mirror_1:1");
}

// ---------------------------------------------------------------------------
// Format 34 (stage 6, Task 13): names kept from when fillets and chamfers were made on facets
// ---------------------------------------------------------------------------

namespace {

/// The plate of addGroovedPlate, 10 thick, its edges @p rounded by `round`, of radius 1.
void addRoundedPlate(Document& doc, const std::vector<std::string>& rounded, bool grooved = true) {
    doc.setType(DocumentType::Part);
    doc.featureTree().addFeature(boxAt("plate", Vec3(40, 20, 10), Vec3(0, 0, 0)));
    if (grooved) {
        doc.featureTree().addFeature(
            boxAt("groove", Vec3(4, 30, 3), Vec3(18, -5, 8), BodyOperation::Cut));
    }
    auto round = filletOf(rounded, 1.0);
    round->restoreFeatureID("round");
    doc.featureTree().addFeature(std::move(round));
}

/// @p doc's part with a loft standing at @p at beside it.
void addLoft(Document& doc, const Vec3& at) {
    auto low = square(4.0);
    low->setPlane(hz::draft::SketchPlane(at, Vec3(0, 0, 1), Vec3(1, 0, 0)));
    auto high = square(3.0);
    high->setPlane(hz::draft::SketchPlane(at + Vec3(0, 0, 5), Vec3(0, 0, 1), Vec3(1, 0, 0)));
    doc.addSketch(low);
    doc.addSketch(high);
    doc.featureTree().addFeature(
        std::make_unique<hz::doc::LoftFeature>(std::vector<std::shared_ptr<Sketch>>{low, high}));
}

/// The name @p doc's part has now for the face or edge a file of format 33, or of what @p given
/// says, called @p name; what is lost, "lost: <why>".
std::string nameNow(const Document& doc, StoredReference::Kind kind, const std::string& name,
                    bool anyPiece = false, NameAge given = NameAge::BeforeBlends,
                    bool orAxis = false) {
    StoredReference kept{kind, name, {}};
    kept.anyPiece = anyPiece;
    kept.orAxis = orAxis;
    kept.given = given;
    const auto now = readFormerName(doc, kept);
    if (!now) return "unread";
    return now->lost != nullptr ? std::string("lost: ") + now->lost : now->name;
}

constexpr auto kFace = StoredReference::Kind::Face;
constexpr auto kEdge = StoredReference::Kind::Edge;

}  // namespace

// A part of format 33 without a fillet or a chamfer is what this build makes: it is not migrated,
// and nothing is said. One with either is, whether anything it keeps is a name of then or not.
TEST(Migration, APartOfFormat33IsMigratedForItsBlendsAlone) {
    Document plain;
    addGroovedPlate(plain);
    plain.featureTree().addFeature(HoleFeature::make("plate/top/piece:0", Vec3(5, 10, 5), 2, 2));
    Opened whole = openText(asFormat(plain, 33));
    EXPECT_FALSE(whole.doc->migrated());
    EXPECT_FALSE(whole.doc->featureTree().feature(2)->formerNames());
    EXPECT_TRUE(whole.report.empty());

    Document blended;
    addRoundedPlate(blended, {"plate/edge:front|right"});
    blended.featureTree().addFeature(HoleFeature::make("plate/top/piece:0", Vec3(5, 10, 10), 2, 2));
    Opened opened = openText(asFormat(blended, 33));
    EXPECT_TRUE(opened.doc->migrated());
    EXPECT_TRUE(opened.report.empty()) << joined(opened.report.approximated);
    EXPECT_EQ(opened.doc->featureTree().feature(1)->namesGiven(), NameAge::Now) << "keeps none";
    EXPECT_EQ(opened.doc->featureTree().feature(2)->namesGiven(), NameAge::BeforeBlends);
    EXPECT_EQ(opened.doc->featureTree().feature(3)->namesGiven(), NameAge::BeforeBlends);
    // Saved before it is built, each is of its own age still, and one of 32 is not made younger.
    json saved = json::parse(NativeFormat::documentToJson(*opened.doc, false));
    EXPECT_EQ(saved["featureTree"][2]["formerNames"], 33);
    EXPECT_FALSE(saved["featureTree"][1].contains("formerNames"));
    saved["featureTree"][3]["formerNames"] = 32;
    for (const int version : {33, 34, 35}) {
        SCOPED_TRACE(version);
        saved["version"] = version;
        Opened again = openText(saved.dump());
        EXPECT_EQ(again.doc->featureTree().feature(2)->namesGiven(), NameAge::BeforeBlends);
        EXPECT_EQ(again.doc->featureTree().feature(3)->namesGiven(), NameAge::BeforeBooleans);
    }
    saved["featureTree"][3]["formerNames"] = true;  // as format 33 said it
    EXPECT_EQ(openText(saved.dump()).doc->featureTree().feature(3)->namesGiven(),
              NameAge::BeforeBooleans);
    ASSERT_TRUE(opened.doc->rebuildModel()) << opened.doc->lastBuildMessage();
    EXPECT_TRUE(opened.doc->leftOut().empty()) << joined(opened.doc->leftOut());
    EXPECT_EQ(NativeFormat::documentToJson(*opened.doc, false).find("formerNames"),
              std::string::npos);
}

// Which pieces there are, and by which numbers, a blend does not change: what is kept of a piece of
// the grooved plate's top or of its front edge is of that piece after one, as before it. A Boolean
// after a blend was done on facets, and numbered every face's pieces anew: then a name of a piece
// is lost, but where the face or the edge is in one now.
TEST(Migration, APieceKeptAfterABlendIsLostOnlyAfterABoolean) {
    Document doc;
    addRoundedPlate(doc, {"plate/edge:front|right", "plate/edge:right|top"});
    const std::string left = "plate/edge:front|top/piece:0";
    doc.featureTree().addFeature(filletOf({left}, 0.5));
    Opened opened = openText(asFormat(doc, 33));
    Document& part = *opened.doc;
    ASSERT_TRUE(part.rebuildModel()) << part.lastBuildMessage();
    EXPECT_TRUE(part.leftOut().empty()) << joined(part.leftOut());
    EXPECT_EQ(kept(part, 3), std::vector<std::string>{left});
    EXPECT_EQ(nameNow(part, kFace, "plate/top/piece:1"), "plate/top/piece:1");
    EXPECT_EQ(nameNow(part, kEdge, "edge:plate/top/piece:1|round/fillet/plate/edge:right|top"),
              "edge:plate/top/piece:1|round/fillet/plate/edge:right|top");

    Document cut;
    addRoundedPlate(cut, {"plate/edge:front|right", "plate/edge:right|top"});
    cut.featureTree().addFeature(boxAt("slot", Vec3(60, 2, 3), Vec3(-5, 9, 8), BodyOperation::Cut));
    cut.featureTree().addFeature(filletOf({left, "plate/edge:back|bottom"}, 0.5));
    Opened later = openText(asFormat(cut, 33));
    ASSERT_TRUE(later.doc->rebuildModel()) << later.doc->lastBuildMessage();
    EXPECT_EQ(later.doc->leftOut(),
              std::vector<std::string>{notCarried("feature 5 (Fillet)", left, "an edge it rounds",
                                                  "the pieces are numbered anew")});
    EXPECT_EQ(kept(*later.doc, 4), std::vector<std::string>{"plate/edge:back|bottom"});
    EXPECT_EQ(nameNow(*later.doc, kFace, "plate/top/piece:1/piece:0"),
              "lost: the pieces are numbered anew");
    EXPECT_EQ(nameNow(*later.doc, kFace, "plate/top/piece:1/piece:0", true), "plate/top");
    // A Boolean on facets cut a face it did not cross in two; it is whole now.
    EXPECT_EQ(nameNow(*later.doc, kFace, "plate/bottom/piece:1"), "plate/bottom");
}

// What a part was made of when it was read is kept with it: a name of then goes by that, whatever
// is there now. A blend before a Boolean, deleted or suppressed since, had its pieces numbered on
// facets still, and they were read as if it had not: the bevel moved to the slot's other side.
TEST(Migration, ABlendThatIsGoneStillNumberedThePieces) {
    Document doc;
    addRoundedPlate(doc, {"plate/edge:front|left"}, /*grooved=*/false);
    doc.featureTree().addFeature(
        boxAt("slot", Vec3(4, 30, 3), Vec3(24, -5, 8), BodyOperation::Cut));
    const std::string piece = "plate/edge:front|top/piece:0";
    doc.featureTree().addFeature(std::make_unique<ChamferFeature>(
        std::vector<TopologyID>{TopologyID::fromTag(piece),
                                TopologyID::fromTag("plate/edge:back|bottom")},
        0.5));
    const std::vector<std::string> others{"plate/edge:back|bottom"};
    for (const bool saved : {false, true}) {
        for (const bool deleted : {false, true}) {
            SCOPED_TRACE((saved ? "saved and opened, " : "at once, ") +
                         std::string(deleted ? "deleted" : "suppressed"));
            Opened opened = openText(asFormat(doc, 33));
            if (saved) opened = openText(NativeFormat::documentToJson(*opened.doc, false));
            Document& part = *opened.doc;
            FeatureTree& tree = part.featureTree();
            ASSERT_EQ(tree.formerFeatures().size(), 4u);
            if (deleted) {
                tree.removeFeature(1);
            } else {
                tree.feature(1)->setSuppressed(true);
                tree.markChanged();
            }
            ASSERT_TRUE(part.rebuildModel()) << part.lastBuildMessage();
            EXPECT_EQ(kept(part, deleted ? 2 : 3), others);
            ASSERT_EQ(part.leftOut().size(), 1u) << joined(part.leftOut());
            EXPECT_NE(part.leftOut().front().find("(the pieces are numbered anew)"),
                      std::string::npos)
                << part.leftOut().front();
            // And so for what a sheet or an assembly of then keeps.
            EXPECT_EQ(nameNow(part, kEdge, piece), "lost: the pieces are numbered anew");
            EXPECT_EQ(nameNow(part, kFace, "plate/front"), "plate/front");
        }
    }
}

// Nor is what a feature made to be told while it is not there: a mate on a corner that is
// suppressed waits, as a piece does that nothing has cut. The corner was taken for the part's by
// that name now, and was another one once the blend was back.
TEST(Migration, WhatAFeatureMadeWaitsWhileItIsNotThere) {
    Document doc;
    addRoundedPlate(doc, {"plate/edge:front|left", "plate/edge:front|top", "plate/edge:left|top",
                          "plate/edge:front|right", "plate/edge:right|top"});
    Opened opened = openText(asFormat(doc, 33));
    Document& part = *opened.doc;
    FeatureTree& tree = part.featureTree();
    ASSERT_TRUE(part.rebuildModel()) << part.lastBuildMessage();
    const std::string corner = "round/blend/corner:1";
    const std::string across = "edge:plate/front|round/fillet/plate/edge:front|left";
    const std::string piece = "plate/top/piece:1";
    const std::string lost = nameNow(part, kFace, corner);
    EXPECT_EQ(lost.rfind("lost: ", 0), 0u) << lost;
    EXPECT_EQ(nameNow(part, kEdge, across), across);
    EXPECT_EQ(nameNow(part, kFace, piece), piece);

    const auto hidden = [&](const std::function<void()>& hide, const std::function<void()>& show) {
        hide();
        ASSERT_TRUE(part.rebuildModel()) << part.lastBuildMessage();
        EXPECT_EQ(nameNow(part, kFace, corner), "unread");
        EXPECT_EQ(nameNow(part, kEdge, across), "unread");
        EXPECT_EQ(nameNow(part, kFace, "plate/front"), "plate/front");
        show();
        ASSERT_TRUE(part.rebuildModel()) << part.lastBuildMessage();
        EXPECT_EQ(nameNow(part, kFace, corner), lost);
        EXPECT_EQ(nameNow(part, kEdge, across), across);
    };
    {
        SCOPED_TRACE("suppressed");
        hidden(
            [&] {
                tree.feature(2)->setSuppressed(true);
                tree.markChanged();
            },
            [&] {
                tree.feature(2)->setSuppressed(false);
                tree.markChanged();
            });
    }
    {
        SCOPED_TRACE("rolled back");
        hidden([&] { tree.setRollbackIndex(1); }, [&] { tree.setRollbackIndex(-1); });
    }
    // Back before the groove as well, no face is in pieces: which one is meant is not to be told.
    tree.setRollbackIndex(0);
    ASSERT_TRUE(part.rebuildModel()) << part.lastBuildMessage();
    EXPECT_EQ(nameNow(part, kFace, piece), "unread");

    // A sketch no feature is made from waits too, as it is.
    auto notes = std::make_shared<Sketch>();
    notes->setName("Notes");
    notes->setFace("round/fillet/plate/edge:front|top");
    Document drawn;
    addRoundedPlate(drawn, {"plate/edge:front|top"});
    drawn.addSketch(notes);
    drawn.featureTree().feature(2)->setSuppressed(true);
    Opened waiting = openText(asFormat(drawn, 33));
    ASSERT_TRUE(waiting.doc->rebuildModel()) << waiting.doc->lastBuildMessage();
    EXPECT_TRUE(waiting.doc->leftOut().empty()) << joined(waiting.doc->leftOut());
    EXPECT_TRUE(waiting.doc->sketches().front()->formerNames());
}

// A blend's own faces and edges are called what they were, whole: a facet of one is on its round
// face, which serves what is on a face's axis, and nothing that is on a plane; a chord is lost, but
// for a blend, which is on all of the edge now. The patch over the only corner of a blend is its
// patch, whatever facet of it was kept; one of several is not told from the others.
TEST(Migration, WhatABlendMadeIsReadByItsWholeNames) {
    Document doc;
    addRoundedPlate(doc, {"plate/edge:front|right", "plate/edge:right|top", "plate/edge:front|top"},
                    /*grooved=*/false);
    Opened opened = openText(asFormat(doc, 33));
    const Document& part = *opened.doc;
    ASSERT_TRUE(opened.doc->rebuildModel()) << part.lastBuildMessage();
    const std::string round = "round/fillet/plate/edge:front|right";
    const std::string rim = "edge:plate/bottom|" + round;
    const std::string flatNoMore = "lost: it was on one flat of a side that is curved now";
    EXPECT_EQ(nameNow(part, kFace, round), round);
    EXPECT_EQ(nameNow(part, kFace, round + "/facet:3"), "lost: its facets are cut anew");
    EXPECT_EQ(nameNow(part, kFace, round + "/facet:3", true), flatNoMore);
    EXPECT_EQ(nameNow(part, kFace, round + "/facet:3", true, NameAge::BeforeBlends, true), round);
    EXPECT_EQ(nameNow(part, kEdge, "edge:plate/right|" + round), "edge:plate/right|" + round);
    EXPECT_EQ(nameNow(part, kEdge, rim + "/chord:2"),
              "lost: its chords and seams are numbered anew");
    EXPECT_EQ(nameNow(part, kEdge, round + "/seam:4"),
              "lost: its chords and seams are numbered anew");
    for (const std::string facet : {"", "/piece:0", "/piece:11"}) {
        EXPECT_EQ(nameNow(part, kFace, "round/blend/corner:0" + facet), "round/blend/corner:0");
    }
    for (const std::string& name :
         {round, std::string("round/blend/corner:0"), std::string("plate/top")}) {
        EXPECT_FALSE(hz::model::findFaces(*part.solid(), name).empty()) << name;
    }
    EXPECT_FALSE(hz::model::findEdges(*part.solid(), rim).empty());

    Document two;
    addRoundedPlate(two,
                    {"plate/edge:front|right", "plate/edge:right|top", "plate/edge:front|top",
                     "plate/edge:back|right", "plate/edge:back|top"},
                    /*grooved=*/false);
    Opened corners = openText(asFormat(two, 33));
    ASSERT_TRUE(corners.doc->rebuildModel()) << corners.doc->lastBuildMessage();
    EXPECT_EQ(nameNow(*corners.doc, kFace, "round/blend/corner:0"),
              "lost: the corners are numbered anew");

    // A fillet on a chord of the round's end, and one on a line of its face, which is no edge.
    Document more;
    addRoundedPlate(more, {"plate/edge:front|right"}, /*grooved=*/false);
    more.featureTree().addFeature(filletOf({rim + "/chord:2"}, 0.25));
    more.featureTree().addFeature(filletOf({round + "/seam:4", "plate/edge:back|left"}, 0.25));
    Opened chord = openText(asFormat(more, 33));
    ASSERT_TRUE(chord.doc->rebuildModel()) << chord.doc->lastBuildMessage();
    EXPECT_EQ(kept(*chord.doc, 2), std::vector<std::string>{rim});
    EXPECT_EQ(kept(*chord.doc, 3), std::vector<std::string>{"plate/edge:back|left"});
    ASSERT_EQ(chord.doc->leftOut().size(), 3u) << joined(chord.doc->leftOut());
    EXPECT_EQ(chord.doc->leftOut()[0], "feature 3 (Fillet): an edge it rounds is all of " + rim +
                                           " now, one chord of it before");
    EXPECT_EQ(chord.doc->leftOut()[1],
              "feature 3 (Fillet): it takes the edges that run smoothly on from those chosen now, "
              "too: 2 more");
    EXPECT_EQ(chord.doc->leftOut()[2],
              notCarried("feature 4 (Fillet)", round + "/seam:4", "an edge it rounds",
                         "its chords and seams are numbered anew"));
}

// What a blend made of a second body was called by its place among them: it is called as the
// first's is now.
TEST(Migration, WhatABlendMadeOfASecondBodyIsReadWithoutItsNumber) {
    Document doc;
    addRoundedPlate(doc, {"plate/edge:front|right", "block/edge:front|right"}, /*grooved=*/false);
    auto block = boxAt("block", Vec3(10, 10, 10), Vec3(60, 0, 0));
    doc.featureTree().insertFeature(1, std::move(block));
    Opened opened = openText(asFormat(doc, 33));
    ASSERT_TRUE(opened.doc->rebuildModel()) << opened.doc->lastBuildMessage();
    const std::string now = "round/fillet/block/edge:front|right";
    EXPECT_EQ(nameNow(*opened.doc, kFace, "round/body:1/fillet/block/edge:front|right"), now);
    EXPECT_FALSE(hz::model::findFaces(*opened.doc->solid(), now).empty());
    const std::string edge = "edge:block/right|" + now;
    EXPECT_EQ(
        nameNow(*opened.doc, kEdge, "edge:block/right|round/body:1/fillet/block/edge:front|right"),
        edge);
    EXPECT_FALSE(hz::model::findEdges(*opened.doc->solid(), edge).empty());
}

// A blend on facets stopped where the edges chosen for it did; an exact one goes on along those
// that run smoothly from them, and an old part's says how many. Once: built again, or saved and
// opened, it is a fillet of today.
TEST(Migration, ABlendThatGoesOnFurtherNowSaysSo) {
    Document doc;
    addRoundedPlate(doc, {"plate/edge:front|right", "plate/edge:back|right"}, /*grooved=*/false);
    doc.featureTree().addFeature(filletOf({"plate/edge:right|top"}, 0.5));
    for (const int version : {32, 33}) {
        SCOPED_TRACE(version);
        Opened opened = openText(asFormat(doc, version));
        ASSERT_TRUE(opened.doc->rebuildModel()) << opened.doc->lastBuildMessage();
        // The two rounded corners, and the front and the back edge after them.
        const std::vector<std::string> said{
            "feature 3 (Fillet): it takes the edges that run smoothly on from those chosen now, "
            "too: 4 more"};
        EXPECT_EQ(opened.doc->leftOut(), said) << joined(opened.doc->leftOut());
        ASSERT_TRUE(opened.doc->rebuildModel());
        EXPECT_EQ(opened.doc->leftOut(), said) << "said once";
        Opened again = openText(NativeFormat::documentToJson(*opened.doc, false));
        ASSERT_TRUE(again.doc->rebuildModel());
        EXPECT_TRUE(again.doc->leftOut().empty()) << joined(again.doc->leftOut());
    }
}

// The line where a fillet runs into a flat face was a fold between facets, which another could
// round. It is smooth now, and there is nothing to round: a blend that has other edges leaves it
// out, and says so, rather than fail.
TEST(Migration, ABlendLeavesOutAnEdgeThatIsSmoothNow) {
    const std::string smooth = "edge:plate/top|round/fillet/plate/edge:front|top";
    Document doc;
    addRoundedPlate(doc, {"plate/edge:front|top"}, /*grooved=*/false);
    doc.featureTree().addFeature(filletOf({smooth, "plate/edge:back|bottom"}, 0.5));
    Opened opened = openText(asFormat(doc, 33));
    ASSERT_TRUE(opened.doc->rebuildModel()) << opened.doc->lastBuildMessage();
    EXPECT_EQ(opened.doc->leftOut(),
              std::vector<std::string>{notCarried("feature 3 (Fillet)", smooth, "an edge it rounds",
                                                  "its faces meet smoothly")});
    EXPECT_EQ(kept(*opened.doc, 2), std::vector<std::string>{"plate/edge:back|bottom"});
    // One of today says what is wrong with it.
    Opened now = openText(asFormat(doc, 34));
    EXPECT_FALSE(now.doc->rebuildModel());
    EXPECT_NE(now.doc->lastBuildMessage().find("its faces already meet smoothly there"),
              std::string::npos)
        << now.doc->lastBuildMessage();
}

// A blend saved on a line between two facets of a round face, a sphere's meridian, a torus's
// equator or its tube's circle, a turned half disc's meridian or a cylinder's side: the face is
// smooth there, and the line no edge. It is left out and said, and a blend with other edges goes on
// without it. (Re-baselined, stage 6: such a blend was on the one chord of the seam it was named
// by, Ruling 51, and failed there, as on master, or cut the fold between two facets.)
TEST(Migration, ABlendOnALineOfARoundFaceIsLeftOut) {
    struct Case {
        const char* what;
        std::function<std::unique_ptr<Feature>(Document&)> base;
        std::string named;  ///< master's name of the chord, after the base feature's ID
        bool chamfer = false;
    };
    const auto sphere = [](Document&) -> std::unique_ptr<Feature> {
        auto made = PrimitiveFeature::makeSphere(3.0);
        EXPECT_TRUE(made->setParameter("segments", 8));
        return made;
    };
    const auto torus = [](Document&) -> std::unique_ptr<Feature> {
        auto made = PrimitiveFeature::makeTorus(5.0, 1.5);
        EXPECT_TRUE(made->setParameter("segments", 8));
        return made;
    };
    const auto halfDisc = [](Document& doc) -> std::unique_ptr<Feature> {
        auto sketch = std::make_shared<Sketch>();
        sketch->addEntity(
            std::make_shared<hz::draft::DraftArc>(Vec2(0, 0), 2.0, -kPi / 2, kPi / 2));
        sketch->addEntity(std::make_shared<hz::draft::DraftLine>(Vec2(0, 2), Vec2(0, -2)));
        doc.addSketch(sketch);
        auto revolve =
            std::make_unique<RevolveFeature>(sketch, Vec3(0, 0, 0), Vec3(0, 1, 0), 2 * kPi);
        EXPECT_TRUE(revolve->setParameter("segments", 8));
        return revolve;
    };
    const auto rod = [](Document&) -> std::unique_ptr<Feature> {
        return PrimitiveFeature::makeCylinder(3.0, 5.0);
    };
    const std::vector<Case> cases = {
        {"a sphere's meridian", sphere, "/band/seam:49"},
        {"a torus's equator", torus, "/patch/seam:0", true},
        {"a torus's tube circle", torus, "/patch/seam:3"},
        {"a turned half disc's meridian", halfDisc, "/revolved:{arc}/seam:1"},
        {"a cylinder's side", rod, "/side/seam:9", true}};
    for (const Case& c : cases) {
        SCOPED_TRACE(c.what);
        for (const int version : {31, 32, 33}) {
            SCOPED_TRACE(version);
            Document doc;
            doc.setType(DocumentType::Part);
            doc.featureTree().addFeature(c.base(doc));
            std::string named = doc.featureTree().feature(0)->featureID() + c.named;
            const std::size_t mark = named.find("{arc}");
            if (mark != std::string::npos) {
                named.replace(mark, 5, entity(*doc.sketches().front(), 0));
            }
            doc.featureTree().addFeature(boxAt("beside", Vec3(4, 4, 4), Vec3(20, 0, 0)));
            const std::string edge = "beside/edge:back|top";
            const std::vector<TopologyID> ids{TopologyID::fromTag(named),
                                              TopologyID::fromTag(edge)};
            if (c.chamfer) {
                doc.featureTree().addFeature(std::make_unique<ChamferFeature>(ids, 0.2));
            } else {
                doc.featureTree().addFeature(std::make_unique<FilletFeature>(ids, 0.2));
            }

            Opened opened = openText(asFormat(doc, version));
            EXPECT_TRUE(opened.report.skipped.empty()) << joined(opened.report.skipped);
            EXPECT_FALSE(opened.doc->readInPart());
            ASSERT_TRUE(opened.doc->rebuildModel()) << opened.doc->lastBuildMessage();
            const std::string line =
                notCarried(c.chamfer ? "feature 3 (Chamfer)" : "feature 3 (Fillet)", named,
                           c.chamfer ? "an edge it bevels" : "an edge it rounds",
                           "it is a line on a face, and no edge");
            EXPECT_EQ(opened.doc->leftOut(), std::vector<std::string>{line});
            const auto refs = opened.doc->featureTree().feature(2)->storedReferences();
            ASSERT_EQ(refs.size(), 1u);
            EXPECT_EQ(refs.front().name, edge);
        }
    }
}

// A fillet cut in fewer than 4 flats was no round to look at: that it is now is said. One cut
// finer, and a chamfer, which is flat both ways, say nothing.
TEST(Migration, AFilletCutInFewFlatsIsSaidToBeRoundNow) {
    Document doc;
    addRoundedPlate(doc, {"plate/edge:front|right"}, /*grooved=*/false);
    ASSERT_TRUE(doc.featureTree().feature(1)->setParameter("arcSegments", 2));
    auto fine = filletOf({"plate/edge:back|left"}, 1.0);
    ASSERT_TRUE(fine->setParameter("arcSegments", 4));
    doc.featureTree().addFeature(std::move(fine));
    doc.featureTree().addFeature(std::make_unique<ChamferFeature>(
        std::vector<TopologyID>{TopologyID::fromTag("plate/edge:front|left")}, 0.5));
    for (const int version : {31, 32, 33}) {
        SCOPED_TRACE(version);
        const Opened opened = openText(asFormat(doc, version));
        EXPECT_EQ(opened.report.approximated,
                  std::vector<std::string>{
                      "feature 2 (Fillet): its arcs were cut in 2 flats before; round now"})
            << joined(opened.report.approximated);
        EXPECT_TRUE(opened.report.skipped.empty()) << joined(opened.report.skipped);
    }
    for (const int version : {34, 35}) {
        EXPECT_TRUE(openText(asFormat(doc, version)).report.approximated.empty()) << version;
    }
}

// So was a rod of few sides, once something had left the part in facets: its first Boolean in
// format 32, its first blend, shell or draft in 33, its first shell or draft in 34, and in any of
// them, as in 35, its first loft or sweep. Nothing said that it is round now. A part that was round
// already, or that is in facets still, is as it was, and is not said to be otherwise.
TEST(Migration, ACoarseRodOfAPartThatWasInFacetsIsSaidToBeRoundNow) {
    const auto rod = [](Document& doc) {
        doc.setType(DocumentType::Part);
        doc.featureTree().addFeature(
            cylinderAt("rod", 10, 20, Vec3(0, 0, 0), BodyOperation::NewBody));
    };
    const auto said = [](const Document& doc, int version) {
        return openText(asFormat(doc, version)).report.approximated;
    };
    const std::vector<std::string> none;
    const std::vector<std::string> round{
        "feature 1 (Cylinder): drawn as a 8-sided prism before; round now"};
    Document alone;
    rod(alone);
    EXPECT_EQ(said(alone, 31), round);
    EXPECT_EQ(said(alone, 32), none);
    EXPECT_EQ(said(alone, 33), none);
    Document cut;
    rod(cut);
    cut.featureTree().addFeature(
        boxAt("slot", Vec3(4, 30, 3), Vec3(-2, -15, 18), BodyOperation::Cut));
    EXPECT_EQ(said(cut, 32), round);
    EXPECT_EQ(said(cut, 33), none);
    Document beveled;
    rod(beveled);
    beveled.featureTree().addFeature(std::make_unique<ChamferFeature>(
        std::vector<TopologyID>{TopologyID::fromTag("rod/edge:side|top")}, 1.0));
    EXPECT_EQ(said(beveled, 32), round);
    EXPECT_EQ(said(beveled, 33), round);
    beveled.featureTree().feature(1)->setSuppressed(true);
    EXPECT_EQ(said(beveled, 33), none);
    beveled.featureTree().feature(1)->setSuppressed(false);

    Document hollow;
    rod(hollow);
    hollow.featureTree().addFeature(std::make_unique<ShellFeature>(
        1.0, std::vector<TopologyID>{TopologyID::fromTag("rod/top")}));
    EXPECT_EQ(said(hollow, 33), round);
    EXPECT_EQ(said(hollow, 34), round);
    EXPECT_EQ(said(hollow, 35), none);

    // A draft left the part in facets too, and the fillet after it in its two flats; one before it
    // was round already in format 34, until the draft was made of what it had been cut into.
    Document drafted;
    addRoundedPlate(drafted, {"plate/edge:front|top"}, /*grooved=*/false);
    ASSERT_TRUE(drafted.featureTree().feature(1)->setParameter("arcSegments", 2));
    drafted.featureTree().insertFeature(
        1, std::make_unique<DraftFeature>(Vec3(0, 0, 1), Vec3(0, 0, 0), 0.05));
    ASSERT_TRUE(drafted.rebuildModel()) << drafted.lastBuildMessage();
    EXPECT_NE(drafted.solid(), nullptr) << drafted.partNote();
    const std::vector<std::string> flats{
        "feature 3 (Fillet): its arcs were cut in 2 flats before; round now"};
    for (const int version : {31, 32, 33, 34}) EXPECT_EQ(said(drafted, version), flats) << version;
    EXPECT_EQ(said(drafted, 35), none);

    // An import that is not read exactly left the part in facets up to format 35, whatever was done
    // to it before or after. It is in flat faces since.
    drafted.featureTree().addFeature(hz::in_facets::importedFlat(Vec3(80, 0, 0)));
    ASSERT_TRUE(drafted.rebuildModel()) << drafted.lastBuildMessage();
    EXPECT_NE(drafted.solid(), nullptr) << drafted.partNote();
    for (const int version : {31, 32, 33, 34, 35}) {
        EXPECT_EQ(said(drafted, version), flats) << version;
    }
    EXPECT_EQ(said(drafted, 36), none);

    // A loft left it in facets up to format 35, and with it the blend after it, but not what is
    // drawn by the build alone.
    Document lofted;
    rod(lofted);
    addLoft(lofted, Vec3(80, 0, 0));
    EXPECT_EQ(said(lofted, 32), round);
    EXPECT_EQ(said(lofted, 35), round);
    EXPECT_EQ(said(lofted, 36), none);
    lofted.featureTree().feature(1)->setSuppressed(true);
    EXPECT_EQ(said(lofted, 35), none);
}

// A part with an import that is not read exactly was in facets up to format 35, and is exact since
// (stage 7, Task 13): a blend of a chord of a round edge beside it is of the whole edge now, and is
// said to be, and one of an edge of the import's own is where it was.
TEST(Migration, ABlendBesideAnImportInFlatFacesIsOfTheWholeEdge) {
    for (const int format : {33, 35}) {
        SCOPED_TRACE(format);
        Document doc;
        doc.setType(DocumentType::Part);
        doc.featureTree().addFeature(
            cylinderAt("post", 5, 10, Vec3(0, 0, 0), BodyOperation::NewBody));
        doc.featureTree().addFeature(hz::in_facets::importedFlat(Vec3(20, 0, 0)));
        ASSERT_TRUE(doc.rebuildModel()) << doc.lastBuildMessage();
        const std::string import = doc.featureTree().feature(1)->featureID();
        std::string own;
        for (const auto& edge : doc.solid()->edges()) {
            const std::string& tag = edge.topoId.tag();
            if (own.empty() && tag.rfind(import + "/", 0) == 0) own = tag;
        }
        ASSERT_FALSE(own.empty());
        doc.featureTree().addFeature(std::make_unique<ChamferFeature>(
            std::vector<TopologyID>{TopologyID::fromTag("post/edge:side|top/chord:3")}, 0.2));
        doc.featureTree().addFeature(std::make_unique<ChamferFeature>(
            std::vector<TopologyID>{TopologyID::fromTag(own)}, 0.2));
        Opened opened = openText(asFormat(doc, format));
        ASSERT_TRUE(opened.doc->rebuildModel()) << opened.doc->lastBuildMessage();
        EXPECT_NE(opened.doc->solid(), nullptr) << opened.doc->partNote();
        EXPECT_EQ(opened.doc->leftOut(),
                  std::vector<std::string>{"feature 3 (Chamfer): an edge it bevels is all of "
                                           "post/edge:side|top now, one chord of it before"});
        EXPECT_EQ(kept(*opened.doc, 2), std::vector<std::string>{"post/edge:side|top"});
        EXPECT_EQ(kept(*opened.doc, 3), std::vector<std::string>{own});
    }
}

// ---------------------------------------------------------------------------
// Format 35 (stage 6, Task 17): names kept from when shells and drafts were made on facets
// ---------------------------------------------------------------------------

namespace {

/// A shell of @p thickness with @p open open, `shell`.
std::unique_ptr<ShellFeature> shellOf(double thickness, const std::vector<std::string>& open,
                                      ShellFeature::Method method = ShellFeature::Method::Offset) {
    std::vector<TopologyID> ids;
    for (const auto& face : open) ids.push_back(TopologyID::fromTag(face));
    auto shell = std::make_unique<ShellFeature>(thickness, ids, method);
    shell->restoreFeatureID("shell");
    return shell;
}

/// A draft of a twentieth along z about the ground, `draft`.
std::unique_ptr<DraftFeature> draftOf() {
    auto draft =
        std::make_unique<DraftFeature>(Vec3(0, 0, 1), Vec3(0, 0, 0), std::atan(1.0 / 20.0));
    draft->restoreFeatureID("draft");
    return draft;
}

/// nameNow() of what a file of format 34 called @p name.
std::string nameSince34(const Document& doc, StoredReference::Kind kind, const std::string& name,
                        bool anyPiece = false, bool orAxis = false) {
    return nameNow(doc, kind, name, anyPiece, NameAge::BeforeShells, orAxis);
}

}  // namespace

// A part of format 34 with neither a shell nor a draft is what this build makes: it is not
// migrated, its fillets' names being of now. One with either is, and what it keeps is marked, each
// name with the oldest format it was kept in.
TEST(Migration, APartOfFormat34IsMigratedForItsShellsAndDraftsAlone) {
    Document blended;
    addRoundedPlate(blended, {"plate/edge:front|right"});
    blended.featureTree().addFeature(filletOf({"plate/edge:back|left"}, 0.25));
    Opened whole = openText(asFormat(blended, 34));
    EXPECT_FALSE(whole.doc->migrated());
    EXPECT_TRUE(whole.report.empty());
    EXPECT_EQ(whole.doc->featureTree().feature(3)->namesGiven(), NameAge::Now);

    for (const bool shelled : {true, false}) {
        SCOPED_TRACE(shelled ? "a shell" : "a draft");
        Document doc;
        addRoundedPlate(doc, {"plate/edge:front|right"});
        if (shelled) {
            doc.featureTree().addFeature(shellOf(1.0, {"plate/bottom"}));
        } else {
            doc.featureTree().addFeature(draftOf());
        }
        doc.featureTree().addFeature(filletOf({"plate/edge:back|left"}, 0.5));
        doc.featureTree().addFeature(HoleFeature::make("plate/back", Vec3(20, 20, 5), 2, 1));
        Opened opened = openText(asFormat(doc, 34));
        EXPECT_TRUE(opened.doc->migrated());
        EXPECT_TRUE(opened.report.empty()) << joined(opened.report.approximated);
        for (const std::size_t i : {std::size_t{2}, std::size_t{4}, std::size_t{5}}) {
            EXPECT_EQ(opened.doc->featureTree().feature(i)->namesGiven(), NameAge::BeforeShells);
        }
        // Saved before it is built, each is of its own age still, and an older one not younger.
        json saved = json::parse(NativeFormat::documentToJson(*opened.doc, false));
        EXPECT_EQ(saved["featureTree"][4]["formerNames"], 34);
        saved["featureTree"][4]["formerNames"] = 33;
        saved["featureTree"][5]["formerNames"] = 32;
        for (const int version : {34, 35}) {
            SCOPED_TRACE(version);
            saved["version"] = version;
            Opened again = openText(saved.dump());
            const FeatureTree& tree = again.doc->featureTree();
            EXPECT_EQ(tree.feature(2)->namesGiven(), NameAge::BeforeShells);
            EXPECT_EQ(tree.feature(4)->namesGiven(), NameAge::BeforeBlends);
            EXPECT_EQ(tree.feature(5)->namesGiven(), NameAge::BeforeBooleans);
        }
        ASSERT_TRUE(opened.doc->rebuildModel()) << opened.doc->lastBuildMessage();
        EXPECT_NE(opened.doc->solid(), nullptr) << opened.doc->partNote();
        EXPECT_TRUE(opened.doc->leftOut().empty()) << joined(opened.doc->leftOut());
        EXPECT_EQ(kept(*opened.doc, 4), std::vector<std::string>{"plate/edge:back|left"});
        EXPECT_EQ(kept(*opened.doc, 5), std::vector<std::string>{"plate/back"});
        EXPECT_EQ(NativeFormat::documentToJson(*opened.doc, false).find("formerNames"),
                  std::string::npos);
    }
}

// A whole face or edge of what a shell made is called what it was. Its facets, its chords and its
// seams are numbered anew; the rim, which facets had in two pieces, is in one.
TEST(Migration, WhatAShellMadeIsReadByItsWholeNames) {
    Document doc;
    doc.setType(DocumentType::Part);
    doc.featureTree().addFeature(cylinderAt("rod", 5, 10, Vec3(0, 0, 0), BodyOperation::NewBody));
    doc.featureTree().addFeature(shellOf(1.0, {"rod/top"}));
    Opened opened = openText(asFormat(doc, 34));
    const Document& part = *opened.doc;
    ASSERT_TRUE(opened.doc->rebuildModel()) << part.lastBuildMessage();
    const std::string wall = "shell/inner:rod/side";
    const std::string floor = "shell/edge:inner:rod/bottom|inner:rod/side";
    for (const std::string& name : {wall, std::string("shell/inner:rod/bottom"),
                                    std::string("rod/top"), std::string("rod/side")}) {
        EXPECT_EQ(nameSince34(part, kFace, name), name);
        EXPECT_FALSE(hz::model::findFaces(*part.solid(), name).empty()) << name;
    }
    EXPECT_EQ(nameSince34(part, kFace, "rod/top/piece:1"), "rod/top");
    EXPECT_EQ(nameSince34(part, kFace, wall + "/facet:3"), "lost: its facets are cut anew");
    EXPECT_EQ(nameSince34(part, kFace, wall + "/facet:3", true),
              "lost: it was on one flat of a side that is curved now");
    EXPECT_EQ(nameSince34(part, kFace, wall + "/facet:3", true, true), wall);
    EXPECT_EQ(nameSince34(part, kEdge, floor + "/chord:3"),
              "lost: its chords and seams are numbered anew");
    EXPECT_EQ(nameSince34(part, kEdge, wall + "/seam:3"),
              "lost: its chords and seams are numbered anew");

    // A fillet was on that one chord, and is on all of the floor's edge.
    doc.featureTree().addFeature(filletOf({floor + "/chord:3"}, 0.25));
    Opened chord = openText(asFormat(doc, 34));
    ASSERT_TRUE(chord.doc->rebuildModel()) << chord.doc->lastBuildMessage();
    EXPECT_EQ(kept(*chord.doc, 2), std::vector<std::string>{floor});
    EXPECT_EQ(chord.doc->leftOut(),
              std::vector<std::string>{"feature 3 (Fillet): an edge it rounds is all of " + floor +
                                       " now, one chord of it before"});
}

// What a draft made to lean keeps its name, and so do the pieces a cut before it left, which it
// numbers as they were. A Boolean after it was done on facets, and numbered them anew.
TEST(Migration, APieceKeptAfterADraftIsLostOnlyAfterABoolean) {
    const std::string left = "plate/edge:front|top/piece:0";
    Document doc;
    addGroovedPlate(doc);
    doc.featureTree().addFeature(draftOf());
    doc.featureTree().addFeature(filletOf({left}, 0.5));
    Opened opened = openText(asFormat(doc, 34));
    ASSERT_TRUE(opened.doc->rebuildModel()) << opened.doc->lastBuildMessage();
    EXPECT_TRUE(opened.doc->leftOut().empty()) << joined(opened.doc->leftOut());
    EXPECT_EQ(kept(*opened.doc, 3), std::vector<std::string>{left});
    EXPECT_EQ(nameSince34(*opened.doc, kFace, "plate/top/piece:1"), "plate/top/piece:1");

    Document cut;
    addGroovedPlate(cut);
    cut.featureTree().addFeature(draftOf());
    cut.featureTree().addFeature(boxAt("slot", Vec3(60, 2, 3), Vec3(-5, 9, 3), BodyOperation::Cut));
    const std::string corner = left + "/piece:0";  // facets were cut along the slot all round
    cut.featureTree().addFeature(filletOf({corner, "plate/edge:back|bottom"}, 0.5));
    Opened later = openText(asFormat(cut, 34));
    ASSERT_TRUE(later.doc->rebuildModel()) << later.doc->lastBuildMessage();
    EXPECT_EQ(later.doc->leftOut(),
              std::vector<std::string>{notCarried("feature 5 (Fillet)", corner, "an edge it rounds",
                                                  "the pieces are numbered anew")});
    EXPECT_EQ(kept(*later.doc, 4), std::vector<std::string>{"plate/edge:back|bottom"});
    EXPECT_EQ(nameSince34(*later.doc, kFace, "plate/top/piece:1/piece:0"),
              "lost: the pieces are numbered anew");
    EXPECT_EQ(nameSince34(*later.doc, kFace, "plate/top/piece:1/piece:0", true), "plate/top");
    EXPECT_EQ(nameSince34(*later.doc, kEdge, "edge:groove/bottom|plate/back"),
              "edge:groove/bottom|plate/back");
}

// Which stretch of an edge a name says waits while a feature is suppressed whatever else the part
// has met, and works as it did. The name was read as all of the edge where a shell had met the
// part, and the bevel was on both sides of the groove once that was back, with nothing said. One
// that is lost at once is so, whichever others wait.
TEST(Migration, APieceWaitsWhateverElseHasMetThePart) {
    const std::string stretch = "plate/edge:front|top/piece:1";
    const std::string lost = "plate/edge:left|top/piece:0";
    Document doc;
    doc.setType(DocumentType::Part);
    doc.featureTree().addFeature(boxAt("plate", Vec3(40, 20, 10), Vec3(0, 0, 0)));
    doc.featureTree().addFeature(shellOf(2.0, {"plate/bottom"}));
    doc.featureTree().addFeature(boxAt("slot", Vec3(60, 2, 3), Vec3(-5, 9, 9), BodyOperation::Cut));
    doc.featureTree().addFeature(
        boxAt("groove", Vec3(4, 5, 3), Vec3(18, -4, 9), BodyOperation::Cut));
    doc.featureTree().addFeature(filletOf({lost, stretch, "plate/edge:back|top"}, 0.5));
    doc.featureTree().feature(3)->setSuppressed(true);
    const std::vector<std::string> others{stretch, "plate/edge:back|top"};
    const std::string why = "the pieces are numbered anew";
    for (const bool copied : {false, true}) {
        SCOPED_TRACE(copied ? "built as a copy" : "built itself");
        Opened opened = openText(asFormat(doc, 34));
        Document& part = *opened.doc;
        Feature& round = *part.featureTree().feature(4);
        const auto build = [&] {
            if (!copied) return part.rebuildModel();
            Opened copy = openText(NativeFormat::documentToJson(part, false));
            return part.applyBuild(copy.doc->buildWithDiagnostics());
        };
        ASSERT_TRUE(build()) << part.lastBuildMessage();
        std::vector<std::string> said{
            notCarried("feature 5 (Fillet)", lost, "an edge it rounds", why)};
        EXPECT_EQ(part.leftOut(), said);
        EXPECT_EQ(kept(part, 4), others);
        EXPECT_EQ(round.namesGiven(), NameAge::BeforeShells) << "one waits";
        EXPECT_EQ(nameSince34(part, kEdge, "plate/edge:back|bottom/piece:1"), "unread");
        const double whole = hz::model::MassPropertiesCalculator::compute(*part.solid()).volume;

        part.featureTree().markChanged();
        ASSERT_TRUE(build()) << part.lastBuildMessage();
        EXPECT_EQ(part.leftOut(), said) << "no more is";
        EXPECT_EQ(kept(part, 4), others);
        EXPECT_DOUBLE_EQ(hz::model::MassPropertiesCalculator::compute(*part.solid()).volume, whole);

        part.featureTree().feature(3)->setSuppressed(false);
        part.featureTree().markChanged();
        ASSERT_TRUE(build()) << part.lastBuildMessage();
        said.push_back(notCarried("feature 5 (Fillet)", stretch, "an edge it rounds", why));
        EXPECT_EQ(part.leftOut(), said);
        EXPECT_EQ(kept(part, 4), std::vector<std::string>{"plate/edge:back|top"});
        EXPECT_FALSE(round.formerNames());
    }
}

// What an older build had read a part to be made of stays with it when it is read once more: a
// sheet of then may be older than that. Its fillet was forgotten, deleted before the second time,
// and a dimension went to the groove's other side.
TEST(Migration, WhatAPartWasMadeOfIsKeptWhenItIsReadOnceMore) {
    Document doc;
    addGroovedPlate(doc);
    doc.featureTree().addFeature(draftOf());
    json since34 = json::parse(asFormat(doc, 34));
    since34["formerFeatures"] = json::array(
        {{{"id", "plate"}, {"suppressed", true}}, {{"id", "round"}}, {{"id", "groove"}}});
    Opened opened = openText(since34.dump());
    std::vector<std::string> ids;
    for (const hz::doc::FormerFeature& feature : opened.doc->featureTree().formerFeatures()) {
        ids.push_back(feature.id);
        EXPECT_TRUE(feature.stood) << feature.id;
    }
    EXPECT_EQ(ids, (std::vector<std::string>{"plate", "round", "groove", "draft"}));
    ASSERT_TRUE(opened.doc->rebuildModel()) << opened.doc->lastBuildMessage();
    EXPECT_EQ(nameNow(*opened.doc, kEdge, "plate/edge:front|top/piece:0"),
              "lost: the pieces are numbered anew");
}

// Nor does it help that a feature is there still where it has been moved past another: the pieces
// were numbered on facets where the draft, or the fillet, came first.
TEST(Migration, APieceIsLostWhereWhatCameFirstWasMoved) {
    const std::string piece = "plate/edge:front|top/piece:0";
    for (const bool drafted : {false, true}) {
        SCOPED_TRACE(drafted ? "a draft" : "a fillet");
        Document doc;
        doc.setType(DocumentType::Part);
        doc.featureTree().addFeature(boxAt("plate", Vec3(40, 20, 10), Vec3(0, 0, 0)));
        if (drafted) {
            doc.featureTree().addFeature(draftOf());
        } else {
            doc.featureTree().addFeature(filletOf({"plate/edge:back|left"}, 1.0));
        }
        doc.featureTree().addFeature(
            boxAt("groove", Vec3(4, 30, 3), Vec3(18, -5, 8), BodyOperation::Cut));
        Opened opened = openText(asFormat(doc, drafted ? 34 : 33));
        Document& part = *opened.doc;
        const NameAge then = drafted ? NameAge::BeforeShells : NameAge::BeforeBlends;
        for (const bool moved : {false, true}) {
            if (moved) part.featureTree().moveFeature(1, 2);
            ASSERT_TRUE(part.rebuildModel()) << part.lastBuildMessage();
            EXPECT_EQ(nameNow(part, kEdge, piece, false, then),
                      "lost: the pieces are numbered anew");
            EXPECT_EQ(nameNow(part, kEdge, "plate/edge:bottom|front", false, then),
                      "plate/edge:bottom|front");
        }
    }
}

// A fillet of format 34 that was made exactly goes where it did, whatever else has the part read
// anew. It was said to go on further now. One a draft had come before was cut from facets.
TEST(Migration, AFilletThatWentRoundItsEdgesThenSaysNothing) {
    for (const bool drafted : {false, true}) {
        SCOPED_TRACE(drafted ? "drafted first" : "a draft suppressed after it");
        Document doc;
        doc.setType(DocumentType::Part);
        doc.featureTree().addFeature(boxAt("plate", Vec3(40, 20, 10), Vec3(0, 0, 0)));
        if (drafted) doc.featureTree().addFeature(draftOf());
        doc.featureTree().addFeature(filletOf({"plate/edge:front|right"}, 3.0));
        doc.featureTree().addFeature(filletOf({"plate/edge:front|top"}, 1.0));
        if (!drafted) {
            doc.featureTree().addFeature(draftOf());
            doc.featureTree().feature(3)->setSuppressed(true);
        }
        Opened opened = openText(asFormat(doc, 34));
        ASSERT_TRUE(opened.doc->migrated());
        ASSERT_TRUE(opened.doc->rebuildModel()) << opened.doc->lastBuildMessage();
        const auto said = opened.doc->leftOut();
        EXPECT_EQ(said, drafted ? std::vector<std::string>{"feature 4 (Fillet): it takes the edges "
                                                           "that run smoothly on from those chosen "
                                                           "now, too: 2 more"}
                                : std::vector<std::string>{});
    }
}

// Half of a face or an edge that is in halves still, one of them taken in by a face of another
// body: which it was cannot be told once the pieces are numbered anew. It was read as all of it.
TEST(Migration, AHalfIsNotTheWholeWhereAnotherBodyTookTheOther) {
    Document doc;
    doc.setType(DocumentType::Part);
    doc.featureTree().addFeature(boxAt("end", Vec3(10, 20, 10), Vec3(-10, 0, 0)));
    doc.featureTree().addFeature(
        boxAt("base", Vec3(40, 20, 10), Vec3(0, 0, 0), BodyOperation::NewBody));
    doc.featureTree().addFeature(
        boxAt("tower", Vec3(10, 22, 12), Vec3(15, -1, -1), BodyOperation::Join));
    doc.featureTree().addFeature(filletOf({"base/edge:right|top"}, 1.0));
    doc.featureTree().addFeature(
        std::make_unique<hz::doc::BooleanFeature>(hz::model::BooleanType::Union));
    doc.featureTree().addFeature(
        boxAt("groove", Vec3(4, 30, 3), Vec3(30, -5, 8), BodyOperation::Cut));
    Opened opened = openText(asFormat(doc, 33));
    ASSERT_TRUE(opened.doc->rebuildModel()) << opened.doc->lastBuildMessage();
    for (const char* half : {"base/top/piece:0", "base/top/piece:1"}) {
        EXPECT_EQ(nameNow(*opened.doc, kFace, half), "lost: the pieces are numbered anew") << half;
    }
    for (const char* half : {"base/edge:back|top/piece:0", "base/edge:back|top/piece:1"}) {
        EXPECT_EQ(nameNow(*opened.doc, kEdge, half), "lost: the pieces are numbered anew") << half;
    }
    EXPECT_EQ(nameNow(*opened.doc, kFace, "base/top"), "base/top");
    EXPECT_EQ(nameNow(*opened.doc, kEdge, "base/edge:back|top"), "base/edge:back|top");
}

// A fillet cut from facets rounded the copies of its edge in the part's other bodies too, and a
// shell opened every copy of its face, as neither does now. The part is what it was: they are named
// beside it. A chamfer took what was chosen alone.
TEST(Migration, CopiesThatWentWithWhatWasChosenAreNamedToo) {
    enum class Made { Fillet, Chamfer, Shell };
    const auto row = [](double step, Made made) {
        auto doc = std::make_unique<Document>();
        doc->setType(DocumentType::Part);
        const bool posts = made == Made::Shell;
        if (posts) doc->featureTree().addFeature(boxAt("plate", Vec3(100, 20, 10), Vec3(0, 0, 0)));
        doc->featureTree().addFeature(boxAt("post", Vec3(10, 10, 10),
                                            posts ? Vec3(5, 5, 10) : Vec3(0, 0, 0),
                                            posts ? BodyOperation::Join : BodyOperation::NewBody));
        auto pattern = hz::doc::PatternFeature::makeLinear(Vec3(1, 0, 0), step, 3);
        pattern->restoreFeatureID("row");
        if (posts) pattern->setTargets({"post"});
        doc->featureTree().addFeature(std::move(pattern));
        if (made == Made::Fillet) {
            doc->featureTree().addFeature(filletOf({"post/edge:front|left"}, 2.0));
        } else if (made == Made::Chamfer) {
            doc->featureTree().addFeature(std::make_unique<hz::doc::ChamferFeature>(
                std::vector<TopologyID>{TopologyID::fromTag("post/edge:front|left")}, 2.0));
        } else {
            doc->featureTree().addFeature(shellOf(1.0, {"post/top"}));
        }
        return doc;
    };
    const auto exact = [](const Document& doc) {
        return hz::model::MassPropertiesCalculator::compute(*doc.solid()).volume;
    };
    const std::string edge = "post/edge:front|left";
    const double fillet = (1 - hz::math::kPi / 4) * 4 * 10;
    struct Case {
        const char* what;
        Made made;
        double step;
        int version;
        std::vector<std::string> names;
        double volume;
    };
    const std::vector<std::string> tops{"post/top", "post/top/row:1", "post/top/row:2"};
    const double lids = 23000 - 98 * 18 * 8 - 3 * 8 * 8 * 10;
    for (const Case& c : std::vector<Case>{
             {"rounded in each body",
              Made::Fillet,
              30,
              33,
              {edge, edge + "/pattern:1", edge + "/pattern:2"},
              3000 - 3 * fillet},
             {"rounded once in one body", Made::Fillet, 10, 33, {edge}, 3000 - fillet},
             {"bevelled once", Made::Chamfer, 30, 33, {edge}, 3000 - 20},
             {"opened everywhere", Made::Shell, 30, 34, tops, lids - 3 * 64},
             {"opened everywhere, before", Made::Shell, 30, 32, tops, lids - 3 * 64},
             {"saved now", Made::Shell, 30, 35, {"post/top"}, lids - 64}}) {
        SCOPED_TRACE(c.what);
        const auto doc = row(c.step, c.made);
        const int last = static_cast<int>(doc->featureTree().featureCount()) - 1;
        for (const bool suppressed : {false, true}) {
            SCOPED_TRACE(suppressed ? "the pattern suppressed at first" : "all there");
            doc->featureTree().feature(last - 1)->setSuppressed(suppressed);
            for (const bool copied : {false, true}) {
                SCOPED_TRACE(copied ? "built as a copy" : "built itself");
                Opened opened = openText(asFormat(*doc, c.version));
                Document& part = *opened.doc;
                const auto build = [&] {
                    if (!copied) return part.rebuildModel();
                    Opened copy = openText(NativeFormat::documentToJson(part, false));
                    return part.applyBuild(copy.doc->buildWithDiagnostics());
                };
                ASSERT_TRUE(build()) << part.lastBuildMessage();
                if (suppressed) {
                    EXPECT_EQ(kept(part, last), std::vector<std::string>{c.names.front()});
                    part.featureTree().feature(last - 1)->setSuppressed(false);
                    part.featureTree().markChanged();
                    ASSERT_TRUE(build()) << part.lastBuildMessage();
                }
                EXPECT_EQ(kept(part, last), c.names);
                EXPECT_NEAR(exact(part), c.volume, 1e-6);
                EXPECT_TRUE(part.leftOut().empty()) << joined(part.leftOut());
                EXPECT_EQ(part.featureTree().feature(last)->namesGiven(), NameAge::Now);
            }
        }
    }
}

// A rod open all along its side has two rims, pieces of that side, which facets left without a
// number. The line where one of them meets the hollow is still the only one between the two faces.
TEST(Migration, AnEdgeOfAFaceThatIsInPiecesNowIsStillThatEdge) {
    Document doc;
    doc.setType(DocumentType::Part);
    doc.featureTree().addFeature(cylinderAt("rod", 10, 12, Vec3(0, 0, 0), BodyOperation::NewBody));
    doc.featureTree().addFeature(shellOf(2.0, {"rod/side"}));
    const std::string inner = "edge:rod/side|shell/inner:rod/bottom";
    doc.featureTree().addFeature(filletOf({inner + "/chord:0"}, 0.5));
    Opened opened = openText(asFormat(doc, 34));
    ASSERT_TRUE(opened.doc->rebuildModel()) << opened.doc->lastBuildMessage();
    const std::string now = "edge:rod/side/piece:0|shell/inner:rod/bottom";
    EXPECT_EQ(kept(*opened.doc, 2), std::vector<std::string>{now});
    EXPECT_EQ(opened.doc->leftOut(),
              std::vector<std::string>{"feature 3 (Fillet): an edge it rounds is all of " + now +
                                       " now, one chord of it before"});
}

// A shell of before Phase 163 made a new part of its own, with names of its own. An exact one keeps
// the part's, so what was kept of those is lost, and said.
TEST(Migration, WhatAnOldPrismsShellNamedIsLost) {
    Document doc;
    doc.setType(DocumentType::Part);
    doc.featureTree().addFeature(boxAt("plate", Vec3(40, 20, 10), Vec3(0, 0, 0)));
    doc.featureTree().addFeature(shellOf(1.0, {"plate/top"}, ShellFeature::Method::Prism));
    doc.featureTree().addFeature(HoleFeature::make("shell/outer_wall_0", Vec3(20, 0, 5), 2, 1));
    doc.featureTree().addFeature(filletOf({"shell/edge:outer_wall_0|outer_wall_1"}, 0.25));
    Opened opened = openText(asFormat(doc, 34));
    opened.doc->rebuildModel();
    const char* const why = "the shell names what it makes after the part's faces now";
    EXPECT_EQ(nameSince34(*opened.doc, kFace, "plate/top"), "plate/top");
    ASSERT_GE(opened.doc->leftOut().size(), 1u);
    EXPECT_NE(opened.doc->leftOut().front().find(why), std::string::npos)
        << joined(opened.doc->leftOut());
}

// ---------------------------------------------------------------------------
// Format 36 (stage 7, Task 8): names kept from when lofts and sweeps were made of facets
// ---------------------------------------------------------------------------

namespace {

/// @p sketch on the plane @p z above the ground.
std::shared_ptr<Sketch> raised(std::shared_ptr<Sketch> sketch, double z) {
    sketch->setPlane(hz::draft::SketchPlane(Vec3(0, 0, z), Vec3(0, 0, 1), Vec3(1, 0, 0)));
    return sketch;
}

/// A square @p half to each side of the z axis, @p z above the ground.
std::shared_ptr<Sketch> squareAbout(double half, double z) {
    return raised(lines({{-half, -half}, {half, -half}, {half, half}, {-half, half}}), z);
}

/// Adds a loft through squares 10, 8 and 4 wide, each 10 above the last, `loft`.
std::vector<std::shared_ptr<Sketch>> addSteeple(Document& doc) {
    const std::vector<std::shared_ptr<Sketch>> sections{squareAbout(5, 0), squareAbout(4, 10),
                                                        squareAbout(2, 20)};
    doc.setType(DocumentType::Part);
    for (const auto& section : sections) doc.addSketch(section);
    auto loft = std::make_unique<LoftFeature>(sections);
    loft->restoreFeatureID("loft");
    doc.featureTree().addFeature(std::move(loft));
    return sections;
}

/// Its volume, straight from each section to the next.
constexpr double kSteeple = 10.0 / 3.0 * ((100 + 64 + 80) + (64 + 16 + 32));

/// A path up from the origin on the plane of x and z.
std::shared_ptr<Sketch> upright(std::shared_ptr<Sketch> path) {
    path->setPlane(hz::draft::SketchPlane(Vec3(0, 0, 0), Vec3(0, -1, 0), Vec3(1, 0, 0)));
    return path;
}

/// Adds a sweep of a square 4 wide 10 up, round a quarter circle of 8 and 12 along x, `sweep`; the
/// profile and the path.
std::pair<std::shared_ptr<Sketch>, std::shared_ptr<Sketch>> addElbow(Document& doc) {
    const auto profile = squareAbout(2, 0);
    const auto path = upright(lines({{0, 0}, {0, 10}}, false));
    path->addEntity(std::make_shared<hz::draft::DraftArc>(Vec2(8, 10), 8.0, kPi / 2, kPi));
    path->addEntity(std::make_shared<hz::draft::DraftLine>(Vec2(8, 18), Vec2(20, 18)));
    doc.setType(DocumentType::Part);
    for (const auto& sketch : {profile, path}) doc.addSketch(sketch);
    auto sweep = std::make_unique<SweepFeature>(profile, path);
    sweep->restoreFeatureID("sweep");
    doc.featureTree().addFeature(std::move(sweep));
    return {profile, path};
}

/// Its volume: Pappus's.
constexpr double kElbow = 16.0 * (10.0 + 4.0 * kPi + 12.0);

/// nameNow() of what a file of format 35 called @p name.
std::string nameSince35(const Document& doc, StoredReference::Kind kind, const std::string& name,
                        bool anyPiece = false) {
    return nameNow(doc, kind, name, anyPiece, NameAge::BeforeLofts);
}

double idealVolume(const Document& doc) {
    if (doc.solid() == nullptr) return 0.0;
    return hz::model::MassPropertiesCalculator::compute(*doc.solid()).volume;
}

}  // namespace

// A part of format 35 with neither a loft nor a sweep is what this build makes, its shells and
// drafts too: it is not migrated. One with either is, and what it keeps is marked, each name with
// the oldest format it was kept in.
TEST(Migration, APartOfFormat35IsMigratedForItsLoftsAndSweepsAlone) {
    Document hollow;
    addRoundedPlate(hollow, {"plate/edge:front|right"});
    hollow.featureTree().addFeature(shellOf(1.0, {"plate/bottom"}));
    hollow.featureTree().addFeature(filletOf({"plate/edge:back|left"}, 0.25));
    Opened whole = openText(asFormat(hollow, 35));
    EXPECT_FALSE(whole.doc->migrated());
    EXPECT_TRUE(whole.report.empty());
    EXPECT_EQ(whole.doc->featureTree().feature(3)->namesGiven(), NameAge::Now);

    for (const bool lofted : {true, false}) {
        SCOPED_TRACE(lofted ? "a loft" : "a sweep");
        Document doc;
        std::string side;
        if (lofted) {
            side = "loft/lofted:" + entity(*addSteeple(doc).front(), 0);
        } else {
            side = "sweep/swept:" + entity(*addElbow(doc).first, 0);
        }
        doc.featureTree().addFeature(HoleFeature::make(side + "/facet:0", Vec3(0, -2, 5), 1, 1));
        Opened opened = openText(asFormat(doc, 35));
        EXPECT_TRUE(opened.doc->migrated());
        EXPECT_TRUE(opened.report.empty()) << joined(opened.report.approximated);
        EXPECT_EQ(opened.doc->featureTree().feature(1)->namesGiven(), NameAge::BeforeLofts);
        // Saved before it is built, each is of its own age still, and an older one not younger.
        json saved = json::parse(NativeFormat::documentToJson(*opened.doc, false));
        EXPECT_EQ(saved["featureTree"][1]["formerNames"], 35);
        saved["featureTree"][1]["formerNames"] = 33;
        for (const int version : {35, 36}) {
            saved["version"] = version;
            Opened again = openText(saved.dump());
            EXPECT_EQ(again.doc->featureTree().feature(1)->namesGiven(), NameAge::BeforeBlends)
                << version;
        }
        ASSERT_TRUE(opened.doc->rebuildModel()) << opened.doc->lastBuildMessage();
        EXPECT_NE(opened.doc->solid(), nullptr) << opened.doc->partNote();
        EXPECT_TRUE(opened.doc->leftOut().empty()) << joined(opened.doc->leftOut());
        EXPECT_EQ(NativeFormat::documentToJson(*opened.doc, false).find("formerNames"),
                  std::string::npos);
    }
}

// Every loft of format 35 or older went straight from each section to the next, and does still,
// whatever its file says. One of format 36 goes as it says, and is written so.
TEST(Migration, AnOldLoftStaysStraightBetweenItsSections) {
    Document doc;
    addSteeple(doc);
    ASSERT_TRUE(doc.rebuildModel()) << doc.lastBuildMessage();
    const double smooth = idealVolume(doc);
    EXPECT_GT(std::abs(smooth - kSteeple), 1.0) << "a new one is smooth";
    json saved = json::parse(NativeFormat::documentToJson(doc, false));
    EXPECT_EQ(saved["featureTree"][0]["between"], "smooth");
    Opened same = openText(saved.dump());
    ASSERT_TRUE(same.doc->rebuildModel()) << same.doc->lastBuildMessage();
    EXPECT_EQ(idealVolume(*same.doc), smooth);

    for (const bool said : {true, false}) {
        SCOPED_TRACE(said ? "a file that says smooth" : "one that says nothing");
        json old = saved;
        old["version"] = 35;
        if (!said) old["featureTree"][0].erase("between");
        Opened opened = openText(old.dump());
        EXPECT_TRUE(opened.report.empty()) << joined(opened.report.approximated);
        ASSERT_TRUE(opened.doc->rebuildModel()) << opened.doc->lastBuildMessage();
        EXPECT_NEAR(idealVolume(*opened.doc), kSteeple, 1e-9 * kSteeple);
        const json now = json::parse(NativeFormat::documentToJson(*opened.doc, false));
        EXPECT_EQ(now["version"], 36);
        EXPECT_EQ(now["featureTree"][0]["between"], "straight");
        Opened again = openText(now.dump());
        ASSERT_TRUE(again.doc->rebuildModel()) << again.doc->lastBuildMessage();
        EXPECT_NEAR(idealVolume(*again.doc), kSteeple, 1e-9 * kSteeple);
    }
}

// A facet of a loft's side is the stretch of it that it was cut from; the whole of one, and an edge
// between two, was all along the loft, and is each of its stretches for a list of what is rounded,
// or the first of them for a face's name; one edge's is lost, for being several.
TEST(Migration, WhatALoftMadeIsReadAsItIsNow) {
    Document doc;
    const auto sections = addSteeple(doc);
    const std::string first = "loft/lofted:" + entity(*sections.front(), 0);
    const std::string corner = "loft/edge:lofted:" + entity(*sections.front(), 0) +
                               "|lofted:" + entity(*sections.front(), 1);
    doc.featureTree().addFeature(filletOf({corner}, 0.5));
    Opened opened = openText(asFormat(doc, 35));
    const Document& part = *opened.doc;
    ASSERT_TRUE(opened.doc->rebuildModel()) << part.lastBuildMessage();
    ASSERT_NE(part.solid(), nullptr) << part.partNote();
    EXPECT_TRUE(part.leftOut().empty()) << joined(part.leftOut());
    EXPECT_EQ(nameSince35(part, kFace, first + "/facet:0"), first + "/level:0");
    EXPECT_EQ(nameSince35(part, kFace, first + "/facet:1"), first + "/level:1");
    // The whole of it was its first facet to what is on one face.
    EXPECT_EQ(nameSince35(part, kFace, first), first + "/level:0");
    EXPECT_EQ(nameSince35(part, kFace, first, true), first + "/level:0");
    EXPECT_EQ(nameSince35(part, kFace, "loft/cap_top"), "loft/cap_top");
    const std::string rim = "loft/edge:cap_bottom|lofted:" + entity(*sections.front(), 2);
    EXPECT_EQ(nameSince35(part, kEdge, rim), rim + "/level:0");
    EXPECT_EQ(nameSince35(part, kEdge, first + "/seam:0"),
              "lost: its chords and seams are numbered anew");
    const std::string next = "loft/edge:lofted:" + entity(*sections.front(), 1) +
                             "|lofted:" + entity(*sections.front(), 2);
    EXPECT_EQ(nameSince35(part, kEdge, next), "lost: it is several edges now");

    const auto stretch = [&](int level) {
        const std::string on = "/level:" + std::to_string(level);
        return "loft/edge:lofted:" + entity(*sections.front(), 0) + on +
               "|lofted:" + entity(*sections.front(), 1) + on;
    };
    EXPECT_EQ(kept(part, 1), (std::vector<std::string>{stretch(0), stretch(1)}));
    EXPECT_LT(idealVolume(part), kSteeple);

    // The same of an arc's side, whose facets were numbered by the chord and then the stretch.
    Document round;
    round.setType(DocumentType::Part);
    std::vector<std::shared_ptr<Sketch>> domes{dShape(), dShape(), dShape()};
    for (std::size_t i = 0; i < domes.size(); ++i) {
        round.addSketch(raised(domes[i], 10.0 * static_cast<double>(i)));
    }
    auto loft = std::make_unique<LoftFeature>(domes);
    loft->restoreFeatureID("loft");
    round.featureTree().addFeature(std::move(loft));
    Opened dome = openText(asFormat(round, 35));
    ASSERT_TRUE(dome.doc->rebuildModel()) << dome.doc->lastBuildMessage();
    const std::string flat = "loft/lofted:" + entity(*domes.front(), 0);
    const std::string arc = "loft/lofted:" + entity(*domes.front(), 1);
    EXPECT_EQ(nameSince35(*dome.doc, kFace, flat + "/facet:1"), flat + "/level:1");
    EXPECT_EQ(nameSince35(*dome.doc, kFace, arc + "/facet:10.0"), arc + "/level:0");
    EXPECT_EQ(nameSince35(*dome.doc, kFace, arc + "/facet:0.1"), arc + "/level:1");
    // What needs a flat face was on one flat of the round side, which it is no more.
    const std::string curved = "lost: it was on one flat of a side that is curved now";
    EXPECT_EQ(nameSince35(*dome.doc, kFace, arc + "/facet:0.1", true), curved);
    EXPECT_EQ(nameSince35(*dome.doc, kFace, arc, true), curved);
    EXPECT_EQ(nameSince35(*dome.doc, kFace, flat + "/facet:1", true), flat + "/level:1");
}

// Where the first stretch of a loft's side is gone, the whole of it was the first facet left, which
// is not to be told from the others: that is said, and it is not taken for another of them.
TEST(Migration, AWholeSideWhoseFirstStretchIsGoneIsLost) {
    Document doc;
    doc.setType(DocumentType::Part);
    std::vector<std::shared_ptr<Sketch>> sections{squareAbout(5, 0), squareAbout(4, 10),
                                                  squareAbout(2, 20), squareAbout(3, 30)};
    for (const auto& section : sections) doc.addSketch(section);
    auto loft = std::make_unique<LoftFeature>(sections);
    loft->restoreFeatureID("loft");
    doc.featureTree().addFeature(std::move(loft));
    auto cut = boxAt("cut", Vec3(20, 20, 12), Vec3(-10, -10, -1));
    cut->setOperation(BodyOperation::Cut);
    doc.featureTree().addFeature(std::move(cut));
    Opened opened = openText(asFormat(doc, 35));
    ASSERT_TRUE(opened.doc->rebuildModel()) << opened.doc->lastBuildMessage();
    const std::string side = "loft/lofted:" + entity(*sections.front(), 0);
    EXPECT_EQ(nameSince35(*opened.doc, kFace, side), "lost: it is several faces now");
    EXPECT_EQ(nameSince35(*opened.doc, kFace, side + "/facet:2"), side + "/level:2");
}

// A loft of a circle to a shape of many corners had one facet, or two, for each of its chords; what
// was on one of them is not told from the flats that are there now, and is not taken for all.
TEST(Migration, AChordOfACircleThatGoesToCornersIsLost) {
    Document doc;
    doc.setType(DocumentType::Part);
    const auto round = raised(std::make_shared<Sketch>(), 0.0);
    round->addEntity(std::make_shared<hz::draft::DraftCircle>(Vec2(0, 0), 5.0));
    std::vector<std::shared_ptr<Sketch>> sections{round, squareAbout(4, 10)};
    for (const auto& section : sections) doc.addSketch(section);
    auto loft = std::make_unique<LoftFeature>(sections);
    loft->restoreFeatureID("loft");
    doc.featureTree().addFeature(std::move(loft));
    Opened opened = openText(asFormat(doc, 35));
    ASSERT_TRUE(opened.doc->rebuildModel()) << opened.doc->lastBuildMessage();
    const std::string side = "loft/lofted:" + entity(*round, 0);
    ASSERT_GT(hz::model::findFaces(*opened.doc->solid(), side).size(), 1u);
    EXPECT_EQ(nameSince35(*opened.doc, kFace, side + "/facet:5.0"),
              "lost: it is several faces now");
}

// A facet of a sweep's side is the face along the same curve of its path, and a flat side that
// goes along all of it in one is one face still.
TEST(Migration, WhatASweepMadeIsReadAsItIsNow) {
    Document doc;
    const auto [profile, path] = addElbow(doc);
    const std::string flat = "swept:" + entity(*profile, 0);
    const std::string bent = "swept:" + entity(*profile, 1);
    std::vector<std::string> along;
    for (std::size_t i = 0; i < 3; ++i) along.push_back("/along:" + entity(*path, i));
    doc.featureTree().addFeature(filletOf({"sweep/edge:" + flat + "|" + bent}, 0.5));
    Opened opened = openText(asFormat(doc, 35));
    const Document& part = *opened.doc;
    ASSERT_TRUE(opened.doc->rebuildModel()) << part.lastBuildMessage();
    ASSERT_NE(part.solid(), nullptr) << part.partNote();
    EXPECT_TRUE(part.leftOut().empty()) << joined(part.leftOut());
    for (const char* facet : {"/facet:0", "/facet:5", "/facet:9"}) {
        EXPECT_EQ(nameSince35(part, kFace, "sweep/" + flat + facet), "sweep/" + flat + along[0])
            << facet;
    }
    // The line, eight chords of the arc's quarter, and the other line.
    EXPECT_EQ(nameSince35(part, kFace, "sweep/" + bent + "/facet:0"), "sweep/" + bent + along[0]);
    EXPECT_EQ(nameSince35(part, kFace, "sweep/" + bent + "/facet:1"), "sweep/" + bent + along[1]);
    EXPECT_EQ(nameSince35(part, kFace, "sweep/" + bent + "/facet:8"), "sweep/" + bent + along[1]);
    EXPECT_EQ(nameSince35(part, kFace, "sweep/" + bent + "/facet:9"), "sweep/" + bent + along[2]);
    EXPECT_EQ(nameSince35(part, kEdge, "sweep/edge:cap_top|" + bent),
              "sweep/edge:cap_top|" + bent + along[2]);
    std::vector<std::string> rounded;
    rounded.reserve(along.size());
    for (const std::string& stretch : along) {
        rounded.push_back("sweep/edge:" + flat + along[0] + "|" + bent + stretch);
    }
    EXPECT_EQ(kept(part, 1), rounded);
    EXPECT_LT(idealVolume(part), kElbow - 1.0);
    EXPECT_GT(idealVolume(part), kElbow - 3.0);
    // What needs a flat face is on none along the arc, and is where it was along the lines.
    EXPECT_EQ(nameSince35(part, kFace, "sweep/" + bent + "/facet:4", true),
              "lost: it was on one flat of a side that is curved now");
    EXPECT_EQ(nameSince35(part, kFace, "sweep/" + bent + "/facet:9", true),
              "sweep/" + bent + along[2]);
}

// The facets along a sweep were numbered by the chords its path was cut into then: what was kept is
// read by those, after the sweep is asked to be shown finer and after its path is drawn anew too,
// when it is saved and opened between as well.
TEST(Migration, ASweepsFacetsAreCountedAsItWasThen) {
    Document doc;
    const auto [profile, path] = addElbow(doc);
    const std::string bent = "sweep/swept:" + entity(*profile, 1);
    const std::vector<std::string> expected{
        bent + "/along:" + entity(*path, 0), bent + "/along:" + entity(*path, 1),
        bent + "/along:" + entity(*path, 1), bent + "/along:" + entity(*path, 2)};
    const std::vector<std::string> facets{"/facet:0", "/facet:1", "/facet:8", "/facet:9"};
    Opened opened = openText(asFormat(doc, 35));
    ASSERT_TRUE(opened.doc->rebuildModel()) << opened.doc->lastBuildMessage();
    const auto expectSame = [&](const Document& part, const std::string& when) {
        for (std::size_t i = 0; i < facets.size(); ++i) {
            EXPECT_EQ(nameSince35(part, kFace, bent + facets[i]), expected[i]) << when << facets[i];
        }
    };
    expectSame(*opened.doc, "as it was opened");
    ASSERT_TRUE(opened.doc->featureTree().feature(0)->setParameter("segments", 64));
    ASSERT_TRUE(opened.doc->rebuildModel()) << opened.doc->lastBuildMessage();
    expectSame(*opened.doc, "shown finer");
    Opened again = openText(NativeFormat::documentToJson(*opened.doc, false));
    ASSERT_TRUE(again.doc->rebuildModel()) << again.doc->lastBuildMessage();
    expectSame(*again.doc, "opened again");
    // What cannot be read of it is as if it were not there: the path is counted as it is drawn.
    json spoilt = json::parse(NativeFormat::documentToJson(*again.doc, false));
    ASSERT_EQ(spoilt["featureTree"][0]["formerPath"].size(), 3u);
    for (const json& bad :
         {json("none"), json::array({1}), json::array({{{"curve", 1}, {"stretches", 1}}}),
          json::array({{{"curve", "e1"}, {"stretches", -1}}})}) {
        spoilt["featureTree"][0]["formerPath"] = bad;
        Opened read = openText(spoilt.dump());
        ASSERT_TRUE(read.doc->rebuildModel()) << read.doc->lastBuildMessage();
        EXPECT_EQ(nameSince35(*read.doc, kFace, bent + facets[1]), expected[1]) << bad;
    }
}

// A sweep cut into fewer chords than the usual has fewer facets along its arcs: they are counted by
// what its file says it was cut into. And a feature that is on such a facet is on the stretch that
// it was, once the part is opened.
TEST(Migration, ACoarseSweepsFacetsAreCountedAsItWasCut) {
    Document doc;
    const auto [profile, path] = addElbow(doc);
    ASSERT_TRUE(doc.featureTree().feature(0)->setParameter("segments", 12));
    const std::string bent = "sweep/swept:" + entity(*profile, 1);
    // The line, three chords of the arc's quarter, and the other line.
    auto hole = HoleFeature::make(bent + "/facet:4", Vec3(14, 0, 16), 1, 1);
    doc.featureTree().addFeature(std::move(hole));
    Opened opened = openText(asFormat(doc, 35));
    opened.doc->rebuildModel();
    for (std::size_t i = 0; i < 5; ++i) {
        const std::size_t stretch = i == 0 ? 0 : i < 4 ? 1 : 2;
        EXPECT_EQ(nameSince35(*opened.doc, kFace, bent + "/facet:" + std::to_string(i)),
                  bent + "/along:" + entity(*path, stretch))
            << i;
    }
    EXPECT_EQ(static_cast<const HoleFeature*>(opened.doc->featureTree().feature(1))->face(),
              bent + "/along:" + entity(*path, 2));
}

// A shell or a blend numbered on the facets of a sweep's side, so that which of its faces one was
// on is not to be told: it is said, and not taken for the first.
TEST(Migration, AFacetOfAHollowedSweepIsOnNoOneFace) {
    Document doc;
    const auto [profile, path] = addElbow(doc);
    doc.featureTree().addFeature(shellOf(0.5, {"sweep/cap_bottom"}));
    const std::string bent = "sweep/swept:" + entity(*profile, 1);
    Opened opened = openText(asFormat(doc, 35));
    ASSERT_TRUE(opened.doc->rebuildModel()) << opened.doc->lastBuildMessage();
    const std::string shell = opened.doc->featureTree().feature(1)->featureID();
    const std::string inner = shell + "/inner:" + bent;
    std::size_t faces = 0;
    for (const auto& face : opened.doc->solid()->faces()) {
        faces += face.topoId.tag().compare(0, inner.size(), inner) == 0 ? 1 : 0;
    }
    ASSERT_GT(faces, 1u);
    EXPECT_EQ(nameSince35(*opened.doc, kFace, inner + "/facet:9", true),
              "lost: it is several faces now");
}

// The flat end of a turn through part of a circle was cut into facets, and a feature that took a
// flat face was put on one: it is on the end, at the place it was.
TEST(Migration, WhatWasOnAFacetOfAFlatFaceIsOnTheFace) {
    for (const int version : {33, 35, 36}) {
        SCOPED_TRACE(version);
        Document doc;
        doc.setType(DocumentType::Part);
        auto profile = upright(lines({{0, 0}, {10, 0}, {10, 20}, {0, 20}}));
        doc.addSketch(profile);
        auto half = std::make_unique<RevolveFeature>(profile, Vec3(0, 0, 0), Vec3(0, 0, 1), kPi);
        half->restoreFeatureID("half");
        doc.featureTree().addFeature(std::move(half));
        const std::string end = "half/revolved:" + entity(*profile, 2);
        ASSERT_TRUE(doc.rebuildModel()) << doc.lastBuildMessage();
        ASSERT_TRUE(hz::model::planeOfFace(*doc.solid(), end).has_value()) << end;
        doc.featureTree().addFeature(HoleFeature::make(end, Vec3(0, 4, 20), 2, 5));
        ASSERT_TRUE(doc.rebuildModel()) << doc.lastBuildMessage();
        const double drilled = idealVolume(doc);
        ASSERT_LT(drilled, 1000.0 * kPi - 5.0 * kPi);
        doc.featureTree().takeFeature(1);
        doc.featureTree().addFeature(HoleFeature::make(end + "/facet:7", Vec3(0, 4, 20), 2, 5));
        Opened opened = openText(asFormat(doc, version));
        ASSERT_TRUE(opened.doc->rebuildModel()) << opened.doc->lastBuildMessage();
        EXPECT_NEAR(idealVolume(*opened.doc), drilled, 1e-6);
    }
}

// Where the stretch of a sweep that a face was on is cut away, the face is not there, as it was not
// then: it is not taken for another stretch of the same side.
TEST(Migration, AFaceOfAStretchThatIsCutAwayIsNotAnother) {
    Document doc;
    doc.setType(DocumentType::Part);
    const auto profile = squareAbout(2, 0);
    const auto path = upright(lines({{0, 0}, {0, 20}, {20, 30}}, false));
    for (const auto& sketch : {profile, path}) doc.addSketch(sketch);
    auto sweep = std::make_unique<SweepFeature>(profile, path);
    sweep->restoreFeatureID("sweep");
    doc.featureTree().addFeature(std::move(sweep));
    auto cut = boxAt("cut", Vec3(60, 20, 40), Vec3(-20, -10, 15));
    cut->setOperation(BodyOperation::Cut);
    doc.featureTree().addFeature(std::move(cut));
    Opened opened = openText(asFormat(doc, 35));
    ASSERT_TRUE(opened.doc->rebuildModel()) << opened.doc->lastBuildMessage();
    const std::string bent = "sweep/swept:" + entity(*profile, 1);
    EXPECT_EQ(nameSince35(*opened.doc, kFace, bent + "/facet:0"),
              bent + "/along:" + entity(*path, 0));
    const std::string gone = nameSince35(*opened.doc, kFace, bent + "/facet:1");
    EXPECT_EQ(hz::model::findFace(*opened.doc->solid(), gone), nullptr) << gone;
    EXPECT_EQ(gone, bent + "/along:" + entity(*path, 1));
}

// A sweep's path was read as its lines and arcs in the order they were drawn: a spline was left
// out, and a gap gone straight across. It is followed as it is drawn now, which is said when the
// part is opened, or refused where it has a gap still; the part is read whole, and one whose path
// was read as it is says nothing.
TEST(Migration, APathReadOtherwiseIsSaid) {
    const auto opened = [](const std::shared_ptr<Sketch>& path) {
        Document doc;
        doc.setType(DocumentType::Part);
        const auto profile = squareAbout(1, 0);
        doc.addSketch(profile);
        doc.addSketch(upright(path));
        doc.featureTree().addFeature(std::make_unique<SweepFeature>(profile, path));
        return openText(asFormat(doc, 35));
    };
    const Opened plain = opened(lines({{0, 0}, {0, 10}, {5, 15}}, false));
    EXPECT_TRUE(plain.report.empty()) << joined(plain.report.approximated);

    // Up 12, a bend over to x = 10 and up 10 again: the spline is followed now.
    auto bend = lines({{0, 0}, {0, 12}}, false);
    bend->addEntity(std::make_shared<hz::draft::DraftSpline>(
        std::vector<Vec2>{{0, 6}, {0, 12}, {0, 18}, {10, 24}, {10, 30}, {10, 36}}));
    bend->addEntity(std::make_shared<hz::draft::DraftLine>(Vec2(10, 30), Vec2(10, 40)));
    const Opened splined = opened(bend);
    EXPECT_EQ(splined.report.approximated,
              std::vector<std::string>{"feature 1 (Sweep): its path has a spline, left out of it "
                                       "before; it is followed as it is drawn now"});
    EXPECT_FALSE(splined.doc->readInPart());
    ASSERT_TRUE(splined.doc->rebuildModel()) << splined.doc->lastBuildMessage();
    EXPECT_NE(splined.doc->solid(), nullptr) << splined.doc->partNote();

    auto apart = lines({{0, 0}, {0, 10}}, false);
    apart->addEntity(std::make_shared<hz::draft::DraftLine>(Vec2(0, 12), Vec2(0, 20)));
    const Opened gapped = opened(apart);
    EXPECT_EQ(
        gapped.report.approximated,
        std::vector<std::string>{"feature 1 (Sweep): its path was taken straight across a gap "
                                 "of 2 before; it is followed as it is drawn now"});
    EXPECT_FALSE(gapped.doc->rebuildModel());
    EXPECT_NE(gapped.doc->lastBuildMessage().find("(0, 10)"), std::string::npos)
        << gapped.doc->lastBuildMessage();

    // A path that closes was left open at its last side, or at its first corner; one through the
    // profile was followed to one end only, and one drawn towards it from there.
    const auto closing = [](const std::vector<Vec2>& corners) {
        auto path = std::make_shared<Sketch>();
        path->addEntity(std::make_shared<hz::draft::DraftPolyline>(corners, true));
        return path;
    };
    const auto arcAway = [] {
        auto path = std::make_shared<Sketch>();
        path->addEntity(std::make_shared<hz::draft::DraftArc>(Vec2(-30, 20), 30.0, 0.0, kPi / 2));
        return path;
    };
    struct Case {
        std::shared_ptr<Sketch> path;
        std::string before;
        double length;
    };
    const std::vector<Case> cases{
        {closing({{0, 0}, {0, 10}, {10, 10}, {10, 0}}),
         "its path closes, and its last side was left out", 40.0},
        {lines({{0, 0}, {0, 10}, {10, 10}, {10, 0}}), "its path closes, and was left open", 40.0},
        {lines({{0, -20}, {0, 6}, {10, 6}}, false),
         "its path goes through its profile, and was followed only on one side of it", 36.0},
        {lines({{10, 30}, {0, 30}, {0, 0}}, false), "its path was followed from its other end",
         40.0},
        {arcAway(), "its path starts away from its profile with an arc, and was reached aslant",
         20.0 + 15.0 * kPi},
    };
    for (const Case& one : cases) {
        SCOPED_TRACE(one.before);
        const Opened now = opened(one.path);
        EXPECT_EQ(now.report.approximated,
                  std::vector<std::string>{"feature 1 (Sweep): " + one.before +
                                           " before; it is followed as it is drawn now"});
        EXPECT_FALSE(now.doc->readInPart());
        ASSERT_TRUE(now.doc->rebuildModel()) << now.doc->lastBuildMessage();
        EXPECT_NEAR(idealVolume(*now.doc), 4.0 * one.length, 1e-8 * one.length);
    }
    // One only made longer from a little way off, or drawn as open, says nothing.
    for (const auto& path : {lines({{0, 4}, {0, 20}}, false), lines({{0, 0}, {5, 15}}, false),
                             lines({{0, 0}, {0, 10}, {10, 10}, {10, 1}}, false)}) {
        const Opened now = opened(path);
        EXPECT_TRUE(now.report.empty()) << joined(now.report.approximated);
    }
}

// A loft of format 36 says whether it is smooth: one that does not is not taken for either, but
// left out and reported.
TEST(Migration, ALoftThatDoesNotSayHowItGoesIsReported) {
    Document doc;
    addSteeple(doc);
    json saved = json::parse(NativeFormat::documentToJson(doc, false));
    for (const json& bad : {json(), json("Smooth"), json(1), json("missing")}) {
        SCOPED_TRACE(bad.dump());
        json spoilt = saved;
        spoilt["featureTree"][0]["between"] = bad;
        if (bad == "missing") spoilt["featureTree"][0].erase("between");
        const Opened opened = openText(spoilt.dump());
        EXPECT_EQ(opened.doc->featureTree().featureCount(), 0u);
        ASSERT_EQ(opened.report.skipped.size(), 1u) << joined(opened.report.skipped);
        EXPECT_NE(opened.report.skipped.front().find("smooth or straight"), std::string::npos)
            << opened.report.skipped.front();
        EXPECT_TRUE(opened.doc->readInPart());
    }
}

// A sweep drawn in few chords is said to be round now.
TEST(Migration, ACoarseSweepIsSaidToBeRoundNow) {
    Document doc;
    doc.setType(DocumentType::Part);
    const auto profile = raised(std::make_shared<Sketch>(), 0.0);
    profile->addEntity(std::make_shared<hz::draft::DraftCircle>(Vec2(0, 0), 1.0));
    const auto path = upright(lines({{0, 0}, {0, 10}}, false));
    for (const auto& sketch : {profile, path}) doc.addSketch(sketch);
    auto sweep = std::make_unique<SweepFeature>(profile, path);
    ASSERT_TRUE(sweep->setParameter("segments", 8));
    doc.featureTree().addFeature(std::move(sweep));
    Opened opened = openText(asFormat(doc, 35));
    EXPECT_EQ(opened.report.approximated,
              std::vector<std::string>{
                  "feature 1 (Sweep): its arcs were drawn with 8 chords a turn before; round now"});
    ASSERT_TRUE(opened.doc->rebuildModel()) << opened.doc->lastBuildMessage();
    EXPECT_NEAR(idealVolume(*opened.doc), 10.0 * kPi, 1e-9);
}

// An edge between a face of a shell of before Phase 163 and another feature's is lost for what the
// shell's own are: its walls are named after the part's now.
TEST(Migration, AnEdgeBesideAnOldPrismsShellIsLostForIt) {
    Document doc;
    addSteeple(doc);
    doc.featureTree().addFeature(boxAt("box", Vec3(10, 10, 10), Vec3(20, 0, 0)));
    doc.featureTree().addFeature(shellOf(1.0, {"box/top"}, ShellFeature::Method::Prism));
    Opened opened = openText(asFormat(doc, 34));
    opened.doc->rebuildModel();
    EXPECT_EQ(nameSince34(*opened.doc, kEdge, "edge:box/left|shell/outer_wall_1"),
              "lost: the shell names what it makes after the part's faces now");
}
