#include <gtest/gtest.h>

#include <cmath>
#include <cstdio>
#include <filesystem>
#include <fstream>
#include <memory>
#include <nlohmann/json.hpp>
#include <string>
#include <utility>
#include <vector>

#include "horizon/document/Document.h"
#include "horizon/document/FeatureTree.h"
#include "horizon/document/Sketch.h"
#include "horizon/drafting/DimensionStyle.h"
#include "horizon/drafting/DraftLine.h"
#include "horizon/drafting/DraftLinearDimension.h"
#include "horizon/drafting/DraftText.h"
#include "horizon/drafting/SketchPlane.h"
#include "horizon/fileio/DrawingDimensionRenderer.h"
#include "horizon/fileio/DrawingDocumentIO.h"
#include "horizon/fileio/DrawingExport.h"
#include "horizon/fileio/NativeFormat.h"
#include "horizon/math/BoundingBox.h"
#include "horizon/modeling/DrawingView.h"
#include "horizon/modeling/Naming.h"
#include "horizon/topology/Solid.h"

using hz::doc::Document;
using hz::doc::DocumentType;
using hz::doc::NameAge;
using hz::doc::PrimitiveFeature;
using hz::io::DrawingDocumentIO;
using hz::io::DrawingDocumentSpec;
using hz::io::NativeFormat;
using hz::model::Drawing;

namespace {
std::string tempPath(const std::string& name) {
    return (std::filesystem::temp_directory_path() / name).string();
}
}  // namespace

// A .hzdwg references a part and regenerates its views on load, so the drawing
// tracks the model rather than storing a stale snapshot.
TEST(DrawingDocumentIOTest, ReferencesPartAndRegeneratesViews) {
    // 1. Author and save a part.
    const std::string partPath = tempPath("hz_test_dwg_part.hzpart");
    {
        Document part;
        part.setType(DocumentType::Part);
        part.featureTree().addFeature(PrimitiveFeature::makeBox(4.0, 3.0, 2.0));
        ASSERT_TRUE(part.rebuildModel());
        ASSERT_TRUE(NativeFormat::save(partPath, part));
    }

    // 2. Save a drawing document referencing the part.
    const std::string dwgPath = tempPath("hz_test_drawing.hzdwg");
    DrawingDocumentSpec spec;
    spec.partPath = partPath;
    spec.gap = 12.0;
    ASSERT_TRUE(DrawingDocumentIO::save(dwgPath, spec));

    // 3. Load the drawing: it re-opens the part and regenerates the views.
    DrawingDocumentSpec loadedSpec;
    Drawing drawing;
    ASSERT_TRUE(DrawingDocumentIO::load(dwgPath, loadedSpec, drawing));

    EXPECT_EQ(loadedSpec.partPath, partPath);
    EXPECT_DOUBLE_EQ(loadedSpec.gap, 12.0);
    ASSERT_EQ(drawing.views.size(), 4u);  // front, top, right, isometric
    for (const auto& v : drawing.views) {
        EXPECT_FALSE(v.edges.empty());
    }

    std::remove(dwgPath.c_str());
    std::remove(partPath.c_str());
}

// A drawing document whose part reference is missing fails to load rather than
// producing an empty drawing.
TEST(DrawingDocumentIOTest, MissingPartReferenceFailsToLoad) {
    const std::string dwgPath = tempPath("hz_test_drawing_missing.hzdwg");
    DrawingDocumentSpec spec;
    spec.partPath = tempPath("hz_test_nonexistent_part.hzpart");
    ASSERT_TRUE(DrawingDocumentIO::save(dwgPath, spec));

    DrawingDocumentSpec loadedSpec;
    Drawing drawing;
    EXPECT_FALSE(DrawingDocumentIO::load(dwgPath, loadedSpec, drawing));

    std::remove(dwgPath.c_str());
}

// The final review's A M4: a sheet whose part does not rebuild (here a fillet on an edge the part
// has not; a part migrated to format 32 can fail so on any refusal of the regression list) is not
// opened, and says why: the build's own message, after "did not rebuild".
TEST(DrawingDocumentIOTest, ASheetWhosePartDoesNotRebuildSaysWhy) {
    const std::string partPath = tempPath("hz_test_dwg_failing_part.hzpart");
    std::string why;
    {
        Document part;
        part.setType(DocumentType::Part);
        part.featureTree().addFeature(PrimitiveFeature::makeBox(4.0, 3.0, 2.0));
        part.featureTree().addFeature(std::make_unique<hz::doc::FilletFeature>(
            std::vector<hz::topo::TopologyID>{hz::topo::TopologyID::fromTag("nowhere")}, 0.5));
        ASSERT_FALSE(part.rebuildModel());
        why = part.lastBuildMessage();
        ASSERT_FALSE(why.empty());
        ASSERT_TRUE(NativeFormat::save(partPath, part));
    }
    const std::string dwgPath = tempPath("hz_test_drawing_failing.hzdwg");
    DrawingDocumentSpec spec;
    spec.partPath = partPath;
    ASSERT_TRUE(DrawingDocumentIO::save(dwgPath, spec));

    DrawingDocumentSpec loadedSpec;
    Drawing drawing;
    std::string error;
    EXPECT_FALSE(DrawingDocumentIO::load(dwgPath, loadedSpec, drawing, &error));
    EXPECT_EQ(error, "its part \"" + partPath + "\" did not rebuild: " + why);

    std::remove(dwgPath.c_str());
    std::remove(partPath.c_str());
}

// ---------------------------------------------------------------------------
// Version 2 (Phase 148): the sheet, title block and views are kept.
// ---------------------------------------------------------------------------

namespace {

/// A 4 x 3 x 2 box part saved at @p path.
void saveBox(const std::string& path) {
    Document part;
    part.setType(DocumentType::Part);
    part.featureTree().addFeature(PrimitiveFeature::makeBox(4.0, 3.0, 2.0));
    ASSERT_TRUE(part.rebuildModel());
    ASSERT_TRUE(NativeFormat::save(path, part));
}

void write(const std::string& path, const std::string& content) {
    std::ofstream(path) << content;
}

/// The file at @p path, as written.
nlohmann::json readJson(const std::string& path) {
    std::ifstream in(path);
    return nlohmann::json::parse(in);
}

}  // namespace

// A drawing keeps its sheet, title block and each view's direction, scale and
// placement: it was saved as a part and a gap, and read back as four views
// at 1:1 wherever they had been.
TEST(DrawingDocumentIOTest, ADrawingKeepsItsSheetAndViews) {
    const auto dir = std::filesystem::temp_directory_path() / "hz_dwg_v2";
    std::filesystem::create_directories(dir);
    const std::string partPath = (dir / "box.hzpart").string();
    saveBox(partPath);

    DrawingDocumentSpec spec;
    spec.partPath = partPath;
    spec.sheet.size = hz::model::PaperSize::A4;
    spec.sheet.orientation = hz::model::Orientation::Portrait;
    spec.titleBlock.title = "Bracket";
    spec.titleBlock.drawnBy = "HZ";
    {
        Document part;
        ASSERT_TRUE(NativeFormat::load(partPath, part));
        ASSERT_TRUE(part.rebuildModel());
        double scale = 0.0;
        auto laid = hz::model::DrawingGenerator::sheetLayout(*part.solid(), spec.sheet,
                                                             spec.titleBlock, 10.0, &scale);
        laid.views.pop_back();  // no isometric
        laid.views[0].placement = {33.0, 77.0};
        laid.views[1].showHidden = false;
        spec.views = DrawingDocumentIO::viewsOf(laid);
        spec.titleBlock.scale = hz::model::DrawingGenerator::scaleName(scale);
    }
    const std::string dwgPath = (dir / "bracket.hzdwg").string();
    ASSERT_TRUE(DrawingDocumentIO::save(dwgPath, spec));

    DrawingDocumentSpec back;
    Drawing drawing;
    std::string error;
    ASSERT_TRUE(DrawingDocumentIO::load(dwgPath, back, drawing, &error)) << error;
    EXPECT_EQ(back.sheet.size, hz::model::PaperSize::A4);
    EXPECT_EQ(back.sheet.orientation, hz::model::Orientation::Portrait);
    EXPECT_EQ(back.titleBlock.title, "Bracket");
    EXPECT_EQ(back.titleBlock.drawnBy, "HZ");
    EXPECT_EQ(back.titleBlock.scale, spec.titleBlock.scale);
    ASSERT_EQ(drawing.views.size(), 3u);
    for (size_t i = 0; i < 3; ++i) {
        EXPECT_EQ(drawing.views[i].kind, spec.views[i].kind);
        EXPECT_DOUBLE_EQ(drawing.views[i].scale, spec.views[i].scale);
        EXPECT_DOUBLE_EQ(drawing.views[i].placement.x, spec.views[i].placement.x);
        EXPECT_DOUBLE_EQ(drawing.views[i].placement.y, spec.views[i].placement.y);
        EXPECT_FALSE(drawing.views[i].edges.empty()) << "projected again from the part";
    }
    EXPECT_DOUBLE_EQ(drawing.views[0].placement.x, 33.0);
    EXPECT_FALSE(drawing.views[1].showHidden);
    std::filesystem::remove_all(dir);
}

// The part beside a drawing is saved relative to it, so the two can move
// together; it was saved as given, and read from the working folder.
TEST(DrawingDocumentIOTest, APartBesideTheDrawingMovesWithIt) {
    const auto base = std::filesystem::temp_directory_path() / "hz_dwg_move";
    std::filesystem::remove_all(base);
    const auto first = base / "first";
    std::filesystem::create_directories(first / "parts");
    saveBox((first / "parts" / "box.hzpart").string());
    DrawingDocumentSpec spec;
    spec.partPath = (first / "parts" / "box.hzpart").string();
    ASSERT_TRUE(DrawingDocumentIO::save((first / "box.hzdwg").string(), spec));

    const auto second = base / "second";
    std::filesystem::rename(first, second);
    DrawingDocumentSpec back;
    Drawing drawing;
    std::string error;
    ASSERT_TRUE(DrawingDocumentIO::load((second / "box.hzdwg").string(), back, drawing, &error))
        << error;
    EXPECT_EQ(std::filesystem::path(back.partPath), second / "parts" / "box.hzpart");
    EXPECT_EQ(drawing.views.size(), 4u) << "no views saved: the sheet layout";
    std::filesystem::remove_all(base);
}

// A drawing file with fields of the wrong kind is read or refused with a
// reason; it does not throw. A part named by a number threw from the reader.
TEST(DrawingDocumentIOTest, AHostileDrawingIsReadOrRefusedNotThrown) {
    const auto dir = std::filesystem::temp_directory_path() / "hz_dwg_hostile";
    std::filesystem::create_directories(dir);
    saveBox((dir / "box.hzpart").string());
    const std::string dwg = (dir / "d.hzdwg").string();
    DrawingDocumentSpec spec;
    Drawing drawing;
    std::string error;

    write(dwg, R"({"part": 5, "version": 2})");
    EXPECT_FALSE(DrawingDocumentIO::load(dwg, spec, drawing, &error));
    EXPECT_FALSE(error.empty());

    write(dwg, R"([1, 2, 3])");
    EXPECT_FALSE(DrawingDocumentIO::load(dwg, spec, drawing, &error));

    write(dwg, R"({"part": "box.hzpart", "version": 3, "gap": "wide",
                   "sheet": {"paper": 3, "margin": -4},
                   "titleBlock": {"title": 7, "width": "x"},
                   "views": [{"kind": 1, "direction": [0, 0], "scale": -2,
                              "placement": ["a", 1]}, 5, {"direction": [1e308, 1e308, 1e308]}]})");
    ASSERT_TRUE(DrawingDocumentIO::load(dwg, spec, drawing, &error)) << error;
    EXPECT_DOUBLE_EQ(spec.gap, 10.0);
    EXPECT_DOUBLE_EQ(spec.sheet.margin, 10.0);
    ASSERT_EQ(drawing.views.size(), 2u);
    for (const auto& v : drawing.views) {
        EXPECT_DOUBLE_EQ(v.scale, 1.0);
        EXPECT_FALSE(v.edges.empty());
        for (const auto& e : v.edges) {
            EXPECT_TRUE(std::isfinite(e.a.x) && std::isfinite(e.a.y) && std::isfinite(e.b.x) &&
                        std::isfinite(e.b.y))
                << "a direction too long to normalize is the view's standard one";
        }
    }
    std::filesystem::remove_all(dir);
}

// A view drawn at a scale draws its edges at that scale, and states its
// dimensions at 1:1; it leaves out the hidden and tangent edges it says to.
TEST(DrawingDocumentIOTest, AScaledViewDrawsAtScaleAndStatesTrueLengths) {
    hz::model::DrawingView view;
    hz::model::ProjectedEdge edge;
    edge.a = {0.0, 0.0};
    edge.b = {40.0, 0.0};
    edge.sourceEdge = hz::topo::TopologyID::make("box", "edge0");
    view.edges.push_back(edge);
    hz::model::ProjectedEdge hidden = edge;
    hidden.a = {0.0, 10.0};
    hidden.b = {40.0, 10.0};
    hidden.visibility = hz::model::ProjectedEdge::Visibility::Hidden;
    hidden.sourceEdge = hz::topo::TopologyID::make("box", "edge1");
    view.edges.push_back(hidden);
    hz::model::ProjectedEdge tangent = edge;
    tangent.a = {0.0, 20.0};
    tangent.b = {40.0, 20.0};
    tangent.kind = hz::model::ProjectedEdge::Kind::Tangent;
    view.edges.push_back(tangent);
    view.boundsMin = {0.0, 0.0};
    view.boundsMax = {40.0, 20.0};
    view.placement = {100.0, 50.0};
    view.scale = 0.5;
    view.showHidden = false;
    view.showTangentEdges = false;

    hz::model::LinearDimension dim;
    dim.edge = edge.sourceEdge;
    dim.value = 40.0;
    const auto drafted = hz::io::DrawingDimensionRenderer::render(view, dim, 5.0);
    ASSERT_NE(drafted, nullptr);
    EXPECT_EQ(drafted->textOverride(), hz::draft::DimensionStyle{}.formatLength(40.0))
        << "40 long, drawn 20 long at 1:2";

    // In the document's style: a drawing in inches states inches.
    hz::draft::DimensionStyle inches;
    inches.unit = "in";
    inches.precision = 3;
    inches.showUnits = true;
    const auto styled = hz::io::DrawingDimensionRenderer::render(view, dim, 5.0, inches);
    ASSERT_NE(styled, nullptr);
    EXPECT_EQ(styled->textOverride(), inches.formatLength(40.0));
    EXPECT_NE(styled->textOverride(), drafted->textOverride());

    Document sheet;
    Drawing drawing;
    drawing.views.push_back(view);
    hz::io::DrawingExport::populate(sheet, drawing);
    int lines = 0;
    for (const auto& e : sheet.draftDocument().entities()) {
        const auto* line = dynamic_cast<const hz::draft::DraftLine*>(e.get());
        if (line == nullptr) continue;
        ++lines;
        EXPECT_NEAR((line->end() - line->start()).length(), 20.0, 1e-9) << "at 1:2";
        EXPECT_NEAR(line->start().x, 100.0, 1e-9);
    }
    EXPECT_EQ(lines, 1) << "the hidden and the tangent edge are left out";
}

// A file asking for thousands of views is refused, not read: each is a
// projection of the whole part, and the file's size did not bound them.
TEST(DrawingDocumentIOTest, TooManyViewsAreRefused) {
    const auto dir = std::filesystem::temp_directory_path() / "hz_dwg_views";
    std::filesystem::create_directories(dir);
    saveBox((dir / "box.hzpart").string());
    std::string views = "[";
    for (int i = 0; i < 5000; ++i) views += i == 0 ? "{}" : ",{}";
    views += "]";
    const std::string dwg = (dir / "d.hzdwg").string();
    write(dwg, R"({"part": "box.hzpart", "version": 2, "views": )" + views + "}");
    DrawingDocumentSpec spec;
    Drawing drawing;
    std::string error;
    EXPECT_FALSE(DrawingDocumentIO::load(dwg, spec, drawing, &error));
    EXPECT_NE(error.find("views"), std::string::npos) << error;
    std::filesystem::remove_all(dir);
}

// The scale chosen for the sheet is kept; none, or one that is no scale,
// reads as the largest that fits. The spec reads without its part, which
// need not be there yet.
TEST(DrawingDocumentIOTest, TheSheetScaleIsKeptAndReadWithoutThePart) {
    const auto dir = std::filesystem::temp_directory_path() / "hz_dwg_scale";
    std::filesystem::create_directories(dir);
    const std::string dwg = (dir / "d.hzdwg").string();
    DrawingDocumentSpec spec;
    spec.partPath = (dir / "not-yet.hzpart").string();
    spec.scale = 0.5;
    ASSERT_TRUE(DrawingDocumentIO::save(dwg, spec));
    DrawingDocumentSpec read;
    std::string error;
    ASSERT_TRUE(DrawingDocumentIO::readSpec(dwg, read, &error)) << error;
    EXPECT_DOUBLE_EQ(read.scale, 0.5);
    EXPECT_EQ(read.version, 3);
    EXPECT_TRUE(
        std::filesystem::equivalent(dir, std::filesystem::path(read.partPath).parent_path()));
    Drawing drawing;
    EXPECT_FALSE(DrawingDocumentIO::load(dwg, read, drawing, &error)) << "load needs the part";

    for (const char* scale : {"-2", "0", "1e300", "\"big\""}) {
        write(dwg, std::string(R"({"part": "p.hzpart", "version": 2, "scale": )") + scale + "}");
        ASSERT_TRUE(DrawingDocumentIO::readSpec(dwg, read)) << scale;
        EXPECT_DOUBLE_EQ(read.scale, 0.0) << scale;
    }
    std::filesystem::remove_all(dir);
}

// ---------------------------------------------------------------------------
// Version 3 (Phase 149): sections and details.
// ---------------------------------------------------------------------------

namespace {

/// The box part at @p path, read into @p part and rebuilt: its solid.
const hz::topo::Solid* boxSolid(const std::string& path, Document& part) {
    EXPECT_TRUE(NativeFormat::load(path, part));
    EXPECT_TRUE(part.rebuildModel());
    return part.solid();
}

/// A sheet of the box: its standard views, section A-A cut through the
/// Front view's middle, and detail B of the Front view at twice its scale.
DrawingDocumentSpec sectionedSpec(const std::string& partPath, const hz::topo::Solid& solid) {
    DrawingDocumentSpec spec;
    spec.partPath = partPath;
    const Drawing laid =
        hz::model::DrawingGenerator::sheetLayout(solid, spec.sheet, spec.titleBlock);
    spec.views = DrawingDocumentIO::viewsOf(laid);
    const auto& front = laid.views[0];
    hz::math::BoundingBox box;
    for (const auto& v : solid.vertices()) box.expand(v.point);

    hz::io::DrawingViewSpec section;
    section.role = hz::model::ViewRole::Section;
    section.label = "A";
    section.source = 0;
    section.projection.origin = box.center();
    section.projection.dir = {-1.0, 0.0, 0.0};  // Front's right: a vertical cut, looking left
    section.scale = front.scale;
    section.placement = {20.0, 200.0};
    spec.views.push_back(section);

    hz::io::DrawingViewSpec detail;
    detail.role = hz::model::ViewRole::Detail;
    detail.label = "B";
    detail.source = 0;
    detail.detailCenter = {front.boundsMin.x, front.boundsMin.y};  // a corner
    detail.detailRadius = 1.0;
    detail.scale = 2.0 * front.scale;
    detail.placement = {20.0, 60.0};
    spec.views.push_back(detail);
    return spec;
}

}  // namespace

// A section and a detail are saved with their role, label and source, and
// built again from the part: the section cut and hatched, the detail the
// part of its source inside its circle.
TEST(DrawingDocumentIOTest, SectionsAndDetailsAreKept) {
    const auto dir = std::filesystem::temp_directory_path() / "hz_dwg_v3";
    std::filesystem::create_directories(dir);
    const std::string partPath = (dir / "box.hzpart").string();
    saveBox(partPath);
    Document part;
    const hz::topo::Solid* solid = boxSolid(partPath, part);
    ASSERT_NE(solid, nullptr);
    const DrawingDocumentSpec spec = sectionedSpec(partPath, *solid);

    const std::string dwg = (dir / "d.hzdwg").string();
    ASSERT_TRUE(DrawingDocumentIO::save(dwg, spec));
    DrawingDocumentSpec read;
    std::string error;
    ASSERT_TRUE(DrawingDocumentIO::readSpec(dwg, read, &error)) << error;
    EXPECT_EQ(read.version, 3);
    ASSERT_EQ(read.views.size(), 6u);
    EXPECT_EQ(read.views[4].role, hz::model::ViewRole::Section);
    EXPECT_EQ(read.views[4].label, "A");
    EXPECT_EQ(read.views[4].source, 0);
    EXPECT_EQ(read.views[5].role, hz::model::ViewRole::Detail);
    EXPECT_EQ(read.views[5].label, "B");
    EXPECT_EQ(read.views[5].source, 0);
    EXPECT_DOUBLE_EQ(read.views[5].detailRadius, 1.0);
    EXPECT_DOUBLE_EQ(read.views[5].detailCenter.x, spec.views[5].detailCenter.x);

    const Drawing built = DrawingDocumentIO::build(*solid, read);
    ASSERT_EQ(built.views.size(), 6u);
    const auto& section = built.views[4];
    EXPECT_EQ(section.role, hz::model::ViewRole::Section);
    EXPECT_FALSE(section.sectionHatch.empty()) << "cut through the middle";
    const auto& detail = built.views[5];
    EXPECT_EQ(detail.source, 0);
    ASSERT_FALSE(detail.edges.empty());
    for (const auto& e : detail.edges) {
        for (const auto& p : {e.a, e.b}) {
            EXPECT_LE(std::hypot(p.x - detail.detailCenter.x, p.y - detail.detailCenter.y),
                      1.0 + 1e-9)
                << "inside its circle, not enlarged";
        }
    }
    EXPECT_DOUBLE_EQ(detail.scale, 2.0 * built.views[0].scale);
    std::filesystem::remove_all(dir);
}

// An auxiliary view is saved with its camera, label and source, as format
// 6: a version that reads 5 would draw it as a plain view, its arrow and
// caption lost, and save it so. Built again, it is the part seen through its
// camera; a sheet without one is still written as the older format.
TEST(DrawingDocumentIOTest, AnAuxiliaryViewIsKept) {
    const auto dir = std::filesystem::temp_directory_path() / "hz_dwg_auxiliary";
    std::filesystem::create_directories(dir);
    const std::string partPath = (dir / "box.hzpart").string();
    saveBox(partPath);
    Document part;
    const hz::topo::Solid* solid = boxSolid(partPath, part);
    ASSERT_NE(solid, nullptr);
    DrawingDocumentSpec spec;
    spec.partPath = partPath;
    const Drawing laid =
        hz::model::DrawingGenerator::sheetLayout(*solid, spec.sheet, spec.titleBlock);
    spec.views = DrawingDocumentIO::viewsOf(laid);
    const auto& front = laid.views[0];
    ASSERT_EQ(front.kind, hz::model::StandardView::Front);

    const std::string plain = (dir / "plain.hzdwg").string();
    ASSERT_TRUE(DrawingDocumentIO::save(plain, spec));
    EXPECT_EQ(readJson(plain)["version"], 3);

    // Square to the front view's top edge, from above.
    const auto camera = hz::model::DrawingGenerator::auxiliaryProjection(
        front.projection, {front.boundsMin.x, front.boundsMax.y},
        {front.boundsMax.x, front.boundsMax.y},
        {(front.boundsMin.x + front.boundsMax.x) / 2.0,
         (front.boundsMin.y + front.boundsMax.y) / 2.0});
    ASSERT_TRUE(camera.has_value());
    hz::io::DrawingViewSpec auxiliary;
    auxiliary.role = hz::model::ViewRole::Auxiliary;
    auxiliary.label = "A";
    auxiliary.source = 0;
    auxiliary.projection = *camera;
    auxiliary.scale = front.scale;
    auxiliary.placement = {20.0, 200.0};
    spec.views.push_back(auxiliary);

    const std::string dwg = (dir / "d.hzdwg").string();
    ASSERT_TRUE(DrawingDocumentIO::save(dwg, spec));
    EXPECT_EQ(readJson(dwg)["version"], 6);
    DrawingDocumentSpec read;
    std::string error;
    ASSERT_TRUE(DrawingDocumentIO::readSpec(dwg, read, &error)) << error;
    ASSERT_EQ(read.views.size(), 5u);
    const auto& kept = read.views[4];
    EXPECT_EQ(kept.role, hz::model::ViewRole::Auxiliary);
    EXPECT_EQ(kept.label, "A");
    EXPECT_EQ(kept.source, 0);
    EXPECT_NEAR(kept.projection.dir.normalized().dot(camera->dir.normalized()), 1.0, 1e-12);
    EXPECT_NEAR(kept.projection.up.normalized().dot(camera->up.normalized()), 1.0, 1e-12);
    EXPECT_NEAR((kept.projection.origin - camera->origin).length(), 0.0, 1e-9);

    const Drawing built = DrawingDocumentIO::build(*solid, read);
    ASSERT_EQ(built.views.size(), 5u);
    const auto& seen = built.views[4];
    EXPECT_EQ(seen.role, hz::model::ViewRole::Auxiliary);
    EXPECT_EQ(seen.source, 0);
    EXPECT_EQ(seen.label, "A");
    // Square to the top edge, from above: the top view, edge for edge.
    const auto& top = built.views[1];
    ASSERT_EQ(top.kind, hz::model::StandardView::Top);
    EXPECT_EQ(seen.edges.size(), top.edges.size());
    EXPECT_NEAR(seen.width(), top.width(), 1e-9);
    EXPECT_NEAR(seen.height(), top.height(), 1e-9);
    std::filesystem::remove_all(dir);
}

// What readSpec cannot read of a sheet is said, and goes with it: saved over
// its file, the sheet would lose it.
TEST(DrawingDocumentIOTest, WhatASheetLeavesOutIsSaid) {
    const auto dir = std::filesystem::temp_directory_path() / "hz_dwg_left_out";
    std::filesystem::create_directories(dir);
    const std::string dwg = (dir / "d.hzdwg").string();
    write(dwg, R"({"part": "box.hzpart", "partFormat": 36, "version": 3, "views": [
        {"kind": "Front", "dimensions": [
            {"kind": "length", "edge": "extrude_1/edge:a"},
            {"kind": "torque", "edge": "extrude_1/edge:b"},
            {"kind": "length"}]},
        7],
        "annotations": {"version": 16, "type": "hcad", "entities": [
            {"type": "line", "id": 1, "start": {"x": 0, "y": 0}, "end": {"x": 1, "y": 0}},
            {"type": "hologram", "id": 2}]}})");
    DrawingDocumentSpec spec;
    std::string error;
    ASSERT_TRUE(DrawingDocumentIO::readSpec(dwg, spec, &error)) << error;
    ASSERT_EQ(spec.views.size(), 1u);
    EXPECT_EQ(spec.views[0].dimensions.size(), 1u);
    std::string all;
    for (const auto& line : spec.leftOut) all += line + "\n";
    EXPECT_NE(all.find("view 1, dimension 2: not a kind of dimension"), std::string::npos) << all;
    EXPECT_NE(all.find("view 1, dimension 3: it names no edge"), std::string::npos) << all;
    EXPECT_NE(all.find("view 2: it is not a view"), std::string::npos) << all;
    EXPECT_NE(all.find("annotations, entity 2 (hologram)"), std::string::npos) << all;
    EXPECT_EQ(spec.leftOut.size(), 4u) << all;
    ASSERT_NE(spec.annotations, nullptr);
    EXPECT_FALSE(spec.annotations->readInPart()) << "said once, by the sheet";
    std::filesystem::remove_all(dir);
}

// A section or detail taken from nothing, from itself or a later view, or
// from another section is refused with a reason; a detail needs a circle; a label is
// kept to a few characters on one line.
TEST(DrawingDocumentIOTest, ABrokenSectionOrDetailIsRefused) {
    const auto dir = std::filesystem::temp_directory_path() / "hz_dwg_v3_bad";
    std::filesystem::create_directories(dir);
    const std::string dwg = (dir / "d.hzdwg").string();
    const std::string front = R"({"kind": "Front"})";
    const auto file = [&](const std::string& views) {
        write(dwg, R"({"part": "box.hzpart", "version": 3, "views": [)" + views + "]}");
    };
    DrawingDocumentSpec spec;
    std::string error;

    file(front + R"(, {"role": "detail", "source": 2, "detailCenter": [0, 0], "detailRadius": 1})");
    EXPECT_FALSE(DrawingDocumentIO::readSpec(dwg, spec, &error));
    EXPECT_NE(error.find("view 2"), std::string::npos) << error;

    file(front + R"(, {"role": "detail", "source": 0, "detailCenter": [0, 0], "detailRadius": 0})");
    EXPECT_FALSE(DrawingDocumentIO::readSpec(dwg, spec, &error));
    EXPECT_NE(error.find("circle"), std::string::npos) << error;

    file(front + R"(, {"role": "section", "source": 0, "direction": [1, 0, 0]},)" +
         R"({"role": "section", "source": 1, "direction": [0, 0, 1]})");
    EXPECT_FALSE(DrawingDocumentIO::readSpec(dwg, spec, &error));
    EXPECT_NE(error.find("not a projection"), std::string::npos) << error;

    // A section says where it cuts, on a view before it: none, itself or a
    // later one is refused. It was read: a caption marking nothing.
    for (const std::string& source :
         {std::string(), std::string(R"("source": -1, )"), std::string(R"("source": 1, )"),
          std::string(R"("source": 5, )")}) {
        file(front + R"(, {"role": "section", )" + source + R"("direction": [1, 0, 0]})");
        EXPECT_FALSE(DrawingDocumentIO::readSpec(dwg, spec, &error)) << source;
        EXPECT_NE(error.find("section of no view"), std::string::npos) << error;
    }

    // An auxiliary view's arrow is drawn on the view it is taken from, a
    // projection before it: none, or a section, is refused.
    for (const std::string& source :
         {std::string(), std::string(R"("source": -1, )"), std::string(R"("source": 1, )")}) {
        file(front + R"(, {"role": "auxiliary", )" + source + R"("direction": [0, 0, -1]})");
        EXPECT_FALSE(DrawingDocumentIO::readSpec(dwg, spec, &error)) << source;
        EXPECT_NE(error.find("auxiliary view of no view"), std::string::npos) << error;
    }
    file(front + R"(, {"role": "section", "source": 0, "direction": [1, 0, 0]},)" +
         R"({"role": "auxiliary", "source": 1, "direction": [0, 0, -1]})");
    EXPECT_FALSE(DrawingDocumentIO::readSpec(dwg, spec, &error));
    EXPECT_NE(error.find("not a projection"), std::string::npos) << error;

    file(front + R"(, {"role": "section", "source": 0, "direction": [1, 0, 0],)" +
         R"( "label": "A\nBCDEFGHIJKLMNOP"})");
    ASSERT_TRUE(DrawingDocumentIO::readSpec(dwg, spec, &error)) << error;
    EXPECT_EQ(spec.views[1].label, "ABCDEFGH");
    std::filesystem::remove_all(dir);
}

// A label is kept to eight characters as it is typed: counted by
// character, not byte. "Détail-A" lost its "A", and "断面図A" was cut inside
// "図", which left bytes that are not UTF-8.
TEST(DrawingDocumentIOTest, ALabelIsCutBetweenCharacters) {
    const auto dir = std::filesystem::temp_directory_path() / "hz_dwg_labels";
    std::filesystem::create_directories(dir);
    const std::string dwg = (dir / "d.hzdwg").string();
    const std::string detail = "D\xC3\xA9tail-A";                     // "Détail-A"
    const std::string word = "\xE6\x96\xAD\xE9\x9D\xA2\xE5\x9B\xB3";  // "断面図"
    const std::string ruler = "\xF0\x9F\x93\x90";                     // "📐", 2 in UTF-16
    std::string rulers;
    for (int i = 0; i < 9; ++i) rulers += ruler;
    const auto section = [](const std::string& label) {
        return nlohmann::json{
            {"role", "section"}, {"source", 0}, {"direction", {1, 0, 0}}, {"label", label}};
    };
    nlohmann::json file = {
        {"part", "box.hzpart"},
        {"version", 3},
        {"views",
         {{{"kind", "front"}},
          section(detail),
          section(word + "A"),
          section(word + word + word),
          section(rulers)}},
        {"frames",
         {{{"role", "section"}, {"label", word + "A"}, {"low", {0, 0}}, {"high", {1, 1}}}}}};
    write(dwg, file.dump());

    DrawingDocumentSpec spec;
    std::string error;
    ASSERT_TRUE(DrawingDocumentIO::readSpec(dwg, spec, &error)) << error;
    ASSERT_EQ(spec.views.size(), 5u);
    EXPECT_EQ(spec.views[1].label, detail);
    EXPECT_EQ(spec.views[2].label, word + "A");
    EXPECT_EQ(spec.views[3].label, word + word + word.substr(0, 6)) << "eight of nine";
    EXPECT_EQ(spec.views[4].label, rulers.substr(0, 8 * ruler.size()));
    ASSERT_EQ(spec.frames.size(), 1u);
    EXPECT_EQ(spec.frames[0].label, word + "A");
    std::filesystem::remove_all(dir);
}

// A drawing from a newer version is refused, as a newer part is: it was read
// as version 3, without a word, and saving it destroyed what the newer
// version had written.
TEST(DrawingDocumentIOTest, ANewerDrawingIsRefusedAndSaysWhich) {
    const auto dir = std::filesystem::temp_directory_path() / "hz_dwg_newer";
    std::filesystem::create_directories(dir);
    const std::string dwg = (dir / "d.hzdwg").string();
    DrawingDocumentSpec spec;
    std::string error;

    // Version 6 (auxiliary views) is this version's; 7 would be a newer one's.
    write(dwg, R"({"part": "box.hzpart", "version": 7, "views": [{"kind": "front"}]})");
    EXPECT_FALSE(DrawingDocumentIO::readSpec(dwg, spec, &error));
    EXPECT_NE(error.find("newer version"), std::string::npos) << error;
    EXPECT_NE(error.find('7'), std::string::npos) << error;

    // Compared as a number: a version of 1e300 cast to int was undefined.
    write(dwg, R"({"part": "box.hzpart", "version": 1e300})");
    EXPECT_FALSE(DrawingDocumentIO::readSpec(dwg, spec, &error));
    EXPECT_NE(error.find("newer version"), std::string::npos) << error;

    write(dwg, R"({"part": "box.hzpart", "version": 3, "views": [{"kind": "front"}]})");
    ASSERT_TRUE(DrawingDocumentIO::readSpec(dwg, spec, &error)) << error;
    EXPECT_EQ(spec.version, 3);
    std::filesystem::remove_all(dir);
}

// Dimensions are kept by their edges' names and measured again from the
// part; one whose edge the part no longer has is said, not drawn; the
// centre-line switch is kept. A file asking for thousands is refused.
TEST(DrawingDocumentIOTest, DimensionsAreKeptByTheirEdges) {
    const auto dir = std::filesystem::temp_directory_path() / "hz_dwg_dims";
    std::filesystem::create_directories(dir);
    const std::string partPath = (dir / "box.hzpart").string();
    saveBox(partPath);
    Document part;
    const hz::topo::Solid* solid = boxSolid(partPath, part);
    ASSERT_NE(solid, nullptr);

    DrawingDocumentSpec spec;
    spec.partPath = partPath;
    spec.views = DrawingDocumentIO::viewsOf(
        hz::model::DrawingGenerator::sheetLayout(*solid, spec.sheet, spec.titleBlock));
    const Drawing laid = DrawingDocumentIO::build(*solid, spec);
    // Front's first edge seen along its length.
    std::string edge;
    for (const auto& e : laid.views[0].edges) {
        if ((e.b - e.a).length() > 1e-6 && !e.sourceEdge.tag().empty()) {
            edge = e.sourceEdge.tag();
            break;
        }
    }
    ASSERT_FALSE(edge.empty());
    spec.views[0].dimensions.push_back({edge, hz::io::DrawingDimensionSpec::Kind::Length});
    spec.views[0].dimensions.push_back(
        {"box/no-such-edge", hz::io::DrawingDimensionSpec::Kind::Length});
    spec.views[1].showCentreLines = false;

    const std::string dwg = (dir / "d.hzdwg").string();
    ASSERT_TRUE(DrawingDocumentIO::save(dwg, spec));
    DrawingDocumentSpec read;
    std::string error;
    ASSERT_TRUE(DrawingDocumentIO::readSpec(dwg, read, &error)) << error;
    ASSERT_EQ(read.views[0].dimensions.size(), 2u);
    EXPECT_EQ(read.views[0].dimensions[0].edge, edge);
    EXPECT_FALSE(read.views[1].showCentreLines);
    EXPECT_TRUE(read.views[0].showCentreLines);

    std::vector<std::string> lost;
    const Drawing built = DrawingDocumentIO::build(*solid, read, &lost);
    ASSERT_EQ(built.views[0].dimensions.size(), 1u) << "the edge the part has";
    EXPECT_GT(built.views[0].dimensions[0].value, 0.0) << "measured from the part";
    ASSERT_EQ(lost.size(), 1u);
    EXPECT_NE(lost[0].find("view 1"), std::string::npos) << lost[0];
    EXPECT_FALSE(built.views[1].showCentreLines);

    std::string many = "[";
    for (int i = 0; i < 300; ++i)
        many += std::string(i == 0 ? "" : ",") + R"({"edge": "e", "kind": "length"})";
    many += "]";
    write(dwg,
          R"({"part": "box.hzpart", "version": 3, "views": [{"kind": "Front", "dimensions": )" +
              many + "}]}");
    EXPECT_FALSE(DrawingDocumentIO::readSpec(dwg, read, &error));
    EXPECT_NE(error.find("dimensions"), std::string::npos) << error;
    write(dwg, R"({"part": "box.hzpart", "version": 3, "views": [{"kind": "Front", "dimensions": )"
               R"([{"edge": "e", "kind": "wingspan"}, {"kind": "length"}, 7]}]})");
    ASSERT_TRUE(DrawingDocumentIO::readSpec(dwg, read, &error)) << error;
    EXPECT_TRUE(read.views[0].dimensions.empty()) << "none it could not read";
    std::filesystem::remove_all(dir);
}

// Stage 3 (Task 12): a dimension, callout, tolerance or datum whose edge the part no longer has
// is not drawn, and is said to be (DrawingDocumentSpec::notDrawn), whatever its file's age: one
// on an edge no part has, and one on an outline line of an exact cylinder's copy placed at 1:1,
// whose name the copy cut for 2:1 has not (Rulings 34 and 36), said for what it is: the face is
// there, its outline drawn at another place (the final review's A-I2). The spec keeps it, so its
// file loses nothing saved over: it is not what the reading left out, and the sheet is not read in
// part for it (Ruling 41). One that finds its edge is drawn, and said nothing of.
TEST(DrawingDocumentIO, ALostDimensionIsReported) {
    const auto dir = std::filesystem::temp_directory_path() / "hz_dwg_lost";
    std::filesystem::remove_all(dir);
    std::filesystem::create_directories(dir);
    const std::string boxPath = (dir / "box.hzpart").string();
    saveBox(boxPath);
    Document box;
    const hz::topo::Solid* solid = boxSolid(boxPath, box);
    ASSERT_NE(solid, nullptr);

    DrawingDocumentSpec spec;
    spec.partPath = boxPath;
    spec.views = DrawingDocumentIO::viewsOf(
        hz::model::DrawingGenerator::sheetLayout(*solid, spec.sheet, spec.titleBlock));
    const Drawing laid = DrawingDocumentIO::build(*solid, spec);
    std::string edge;  // Front's first edge seen along its length
    for (const auto& e : laid.views[0].edges) {
        if ((e.b - e.a).length() > 1e-6 && !e.sourceEdge.tag().empty()) {
            edge = e.sourceEdge.tag();
            break;
        }
    }
    ASSERT_FALSE(edge.empty());
    spec.views[0].dimensions.push_back({edge, hz::io::DrawingDimensionSpec::Kind::Length});
    spec.views[1].dimensions.push_back(
        {"box/no-such-edge", hz::io::DrawingDimensionSpec::Kind::Length});
    const std::string sheet = (dir / "box.hzdwg").string();
    ASSERT_TRUE(DrawingDocumentIO::save(sheet, spec));

    DrawingDocumentSpec read;
    Drawing drawing;
    std::string error;
    ASSERT_TRUE(DrawingDocumentIO::load(sheet, read, drawing, &error)) << error;
    EXPECT_EQ(read.notDrawn,
              std::vector<std::string>{"view 2: a length on an edge the part no longer has"});
    EXPECT_TRUE(read.leftOut.empty()) << "not read in part: its file keeps it";
    ASSERT_EQ(drawing.views[0].dimensions.size(), 1u) << "the one that finds its edge";
    EXPECT_TRUE(drawing.views[1].dimensions.empty());
    ASSERT_EQ(read.views[1].dimensions.size(), 1u) << "kept, should the part have it again";
    EXPECT_EQ(
        DrawingDocumentIO::notDrawnOf({"view 3: datum B", "view 1: a hole callout"}),
        (std::vector<std::string>{"view 3: datum B on an edge the part no longer has",
                                  "view 1: a hole callout on an edge the part no longer has"}));

    // An exact cylinder's outline at -x, measured at 1:1, then drawn at 2:1; then the cylinder is a
    // box, which has none.
    const std::string cylinderPath = (dir / "cylinder.hzpart").string();
    {
        Document part;
        part.setType(DocumentType::Part);
        auto cylinder = PrimitiveFeature::makeCylinder(50.0, 40.0);
        cylinder->restoreFeatureID("primitive_1");
        ASSERT_TRUE(cylinder->setParameter("segments", 45));
        part.featureTree().addFeature(std::move(cylinder));
        ASSERT_TRUE(part.rebuildModel()) << part.lastBuildMessage();
        ASSERT_NE(part.exactSolid(), nullptr);
        ASSERT_TRUE(NativeFormat::save(cylinderPath, part));
    }
    DrawingDocumentSpec atOne;
    atOne.partPath = cylinderPath;
    atOne.scale = 1.0;
    const std::string outlined = (dir / "cylinder.hzdwg").string();
    ASSERT_TRUE(DrawingDocumentIO::save(outlined, atOne));
    ASSERT_TRUE(DrawingDocumentIO::load(outlined, read, drawing, &error)) << error;
    EXPECT_TRUE(read.notDrawn.empty());
    ASSERT_EQ(drawing.views[0].kind, hz::model::StandardView::Front);
    std::string outline;
    for (const auto& e : drawing.views[0].edges) {
        if (e.kind == hz::model::ProjectedEdge::Kind::Silhouette && e.a.x < -49.0) {
            outline = e.sourceEdge.tag();
        }
    }
    ASSERT_EQ(outline.rfind("primitive_1/side/outline:", 0), 0u) << outline;
    DrawingDocumentSpec measured;
    measured.partPath = cylinderPath;
    measured.views = DrawingDocumentIO::viewsOf(drawing);
    measured.views[0].dimensions.push_back({outline, hz::io::DrawingDimensionSpec::Kind::Length});
    ASSERT_TRUE(DrawingDocumentIO::save(outlined, measured));
    ASSERT_TRUE(DrawingDocumentIO::load(outlined, read, drawing, &error)) << error;
    EXPECT_TRUE(read.notDrawn.empty()) << "found at the scale it was placed at";
    EXPECT_EQ(drawing.views[0].dimensions.size(), 1u);
    for (hz::io::DrawingViewSpec& v : measured.views) v.scale = 2.0;
    ASSERT_TRUE(DrawingDocumentIO::save(outlined, measured));
    ASSERT_TRUE(DrawingDocumentIO::load(outlined, read, drawing, &error)) << error;
    EXPECT_TRUE(read.notDrawn.empty()) << "and at any other";
    EXPECT_EQ(drawing.views[0].dimensions.size(), 1u);
    {
        Document part;
        part.setType(DocumentType::Part);
        auto box = PrimitiveFeature::makeBox(50.0, 40.0, 30.0);
        box->restoreFeatureID("primitive_1");
        part.featureTree().addFeature(std::move(box));
        ASSERT_TRUE(part.rebuildModel()) << part.lastBuildMessage();
        ASSERT_TRUE(NativeFormat::save(cylinderPath, part));
    }
    ASSERT_TRUE(DrawingDocumentIO::load(outlined, read, drawing, &error)) << error;
    EXPECT_EQ(read.notDrawn,
              std::vector<std::string>{"view 1: a length on an edge the part no longer has"});
    EXPECT_TRUE(read.leftOut.empty());
    EXPECT_TRUE(drawing.views[0].dimensions.empty());
    std::filesystem::remove_all(dir);
}

// A circle is one edge of many chords: a dimension names the circle, and is
// measured through its chords and drawn on all of it.
TEST(DrawingDocumentIOTest, ACircleIsDimensionedByItsOwnName) {
    Document part;
    part.setType(DocumentType::Part);
    part.featureTree().addFeature(PrimitiveFeature::makeCylinder(10.0, 30.0));
    ASSERT_TRUE(part.rebuildModel());
    std::string rim;
    for (const auto& e : part.solid()->edges()) {
        const std::string logical = hz::model::logicalEdge(e.topoId.tag());
        if (logical != e.topoId.tag()) {
            rim = logical;
            break;
        }
    }
    ASSERT_FALSE(rim.empty()) << "a rim of chords";

    DrawingDocumentSpec spec;
    spec.views = DrawingDocumentIO::viewsOf(
        hz::model::DrawingGenerator::sheetLayout(*part.solid(), spec.sheet, spec.titleBlock));
    spec.views[1].dimensions.push_back({rim, hz::io::DrawingDimensionSpec::Kind::Diameter});
    std::vector<std::string> lost;
    const Drawing built = DrawingDocumentIO::build(*part.solid(), spec, &lost);
    EXPECT_TRUE(lost.empty());
    ASSERT_EQ(built.views[1].radialDimensions.size(), 1u);
    EXPECT_NEAR(built.views[1].radialDimensions[0].value, 10.0, 1e-9);
    EXPECT_TRUE(built.views[1].radialDimensions[0].diameter);

    Document sheet;
    hz::io::DrawingExport::populate(sheet, built);
    bool drawn = false;
    for (const auto& e : sheet.draftDocument().entities()) {
        const auto* t = dynamic_cast<const hz::draft::DraftText*>(e.get());
        drawn = drawn || (t != nullptr && e->layer() == "Dimensions" &&
                          t->text().find("20.00") != std::string::npos);
    }
    EXPECT_TRUE(drawn) << "fitted to the whole circle";

    // A circle is not straight: stated as a length it is not drawn, but said.
    EXPECT_FALSE(hz::model::DrawingDimensioner::isStraight(*part.solid(), rim));
    spec.views[1].dimensions = {{rim, hz::io::DrawingDimensionSpec::Kind::Length}};
    lost.clear();
    const Drawing asLength = DrawingDocumentIO::build(*part.solid(), spec, &lost);
    EXPECT_TRUE(asLength.views[1].dimensions.empty()) << "not measured along one chord";
    EXPECT_EQ(lost.size(), 1u);
}

// Part format 33: a sheet of before it keeps its edges by names of when its part's Booleans were
// done on facets. Each is read as the part has the edge now: a hole's rim, and the plate's edges
// beside the hole, were cut in two there and are whole. One whose pieces are still several is not
// drawn, never on the other of them, and said; the sheet keeps it as it was, apart from what it
// draws, through a save by this version. It is so whether the part has been saved since or not.
TEST(DrawingDocumentIOTest, AnOldSheetsEdgesAreReadAsThePartHasThemNow) {
    const auto dir = std::filesystem::temp_directory_path() / "hz_dwg_former";
    std::filesystem::create_directories(dir);
    const std::string partPath = (dir / "plate.hzpart").string();
    Document plate;
    plate.setType(DocumentType::Part);
    auto block = PrimitiveFeature::makeBox(40.0, 20.0, 5.0);
    block->restoreFeatureID("plate");
    plate.featureTree().addFeature(std::move(block));
    auto hole = hz::doc::HoleFeature::make("plate/top", {10, 10, 5}, 6.0, 5.0);
    ASSERT_NE(hole, nullptr);
    hole->restoreFeatureID("hole_1");
    ASSERT_TRUE(hole->setParameter("extent", 1));  // through
    plate.featureTree().addFeature(std::move(hole));
    auto groove = PrimitiveFeature::makeBox(4.0, 30.0, 3.0);
    groove->restoreFeatureID("groove");
    ASSERT_TRUE(groove->setVector("basePoint", {18, -5, 3}));
    groove->setOperation(hz::doc::BodyOperation::Cut);
    plate.featureTree().addFeature(std::move(groove));

    // The top seen from above, as a sheet of then kept it: no "partFormat".
    const std::string rim = "edge:hole_1/wall|plate/bottom/piece:0";
    const std::string whole = "plate/edge:bottom/piece:1|left";
    const std::string split = "plate/edge:front|top/piece:1/piece:1";
    nlohmann::json view = {
        {"kind", "Top"},
        {"direction", {0, 0, -1}},
        {"up", {0, 1, 0}},
        {"scale", 1.0},
        {"dimensions",
         {{{"kind", "length"}, {"edge", whole}},
          {{"kind", "diameter"}, {"edge", rim}},
          {{"kind", "length"}, {"edge", split}}}},
        {"holeCallouts", {rim}},
        {"tolerances",
         {{{"edge", rim},
           {"characteristic", "position"},
           {"tolerance", 0.1},
           {"diameter", true},
           {"condition", "none"},
           {"datums", {"A"}}},
          {{"edge", split},
           {"characteristic", "straightness"},
           {"tolerance", 0.1},
           {"condition", "none"}}}},
        {"datums", {{{"edge", whole}, {"label", "A"}}, {{"edge", split}, {"label", "B"}}}}};
    const nlohmann::json sheet = {{"part", "plate.hzpart"}, {"version", 5}, {"views", {view}}};

    for (const int version : {31, 32, 35}) {
        SCOPED_TRACE(version);
        nlohmann::json root = nlohmann::json::parse(NativeFormat::documentToJson(plate, false));
        root["version"] = version;
        write(partPath, root.dump());
        const std::string dwg = (dir / "d.hzdwg").string();
        write(dwg, sheet.dump());

        DrawingDocumentSpec spec;
        std::string error;
        ASSERT_TRUE(DrawingDocumentIO::readSpec(dwg, spec, &error)) << error;
        ASSERT_EQ(spec.views.size(), 1u);
        EXPECT_TRUE(spec.leftOut.empty()) << spec.leftOut.front();
        EXPECT_EQ(spec.views[0].dimensions.size(), 0u) << "not told before the part is read";
        ASSERT_EQ(spec.views[0].former.count(NameAge::BeforeBooleans), 1u);
        EXPECT_EQ(spec.views[0].former.at(NameAge::BeforeBooleans).dimensions.size(), 3u);

        for (const bool saved : {false, true}) {  // by this version, and read again
            SCOPED_TRACE(saved ? "saved again" : "as it was");
            Drawing drawing;
            ASSERT_TRUE(DrawingDocumentIO::load(dwg, spec, drawing, &error)) << error;
            const auto& now = spec.views[0];
            std::string said;
            for (const auto& line : spec.notDrawn) said += line + "\n";
            ASSERT_EQ(now.dimensions.size(), 2u) << said;
            EXPECT_EQ(now.dimensions[0].edge, "plate/edge:bottom|left");
            EXPECT_EQ(now.dimensions[1].edge, "edge:hole_1/wall|plate/bottom");
            EXPECT_EQ(now.holeCallouts, std::vector<std::string>{"edge:hole_1/wall|plate/bottom"});
            ASSERT_EQ(now.tolerances.size(), 1u);
            EXPECT_EQ(now.tolerances[0].edge, "edge:hole_1/wall|plate/bottom");
            ASSERT_EQ(now.datums.size(), 1u);
            EXPECT_EQ(now.datums[0].label, "A");
            ASSERT_EQ(now.former.size(), 1u);
            const auto& former = now.former.at(NameAge::BeforeBooleans);
            ASSERT_EQ(former.dimensions.size(), 1u);
            EXPECT_EQ(former.dimensions[0].edge, split) << "kept as it was";
            EXPECT_EQ(former.tolerances.size(), 1u);
            EXPECT_EQ(former.datums.size(), 1u);
            EXPECT_TRUE(former.holeCallouts.empty());
            const std::string why = " on " + split +
                                    ", which is not carried over (the pieces are numbered anew): "
                                    "place it again";
            EXPECT_EQ(spec.notDrawn, (std::vector<std::string>{"view 1: a length" + why,
                                                               "view 1: a tolerance frame" + why,
                                                               "view 1: datum B" + why}));
            EXPECT_TRUE(spec.leftOut.empty());

            ASSERT_EQ(drawing.views.size(), 1u);
            const auto& drawn = drawing.views[0];
            ASSERT_EQ(drawn.dimensions.size(), 1u);
            EXPECT_NEAR(drawn.dimensions[0].value, 20.0, 1e-9);
            ASSERT_EQ(drawn.radialDimensions.size(), 1u);
            EXPECT_NEAR(drawn.radialDimensions[0].value, 3.0, 1e-9);
            EXPECT_EQ(drawn.holeCallouts.size(), 1u);
            EXPECT_EQ(drawn.tolerances.size(), 1u);
            EXPECT_EQ(drawn.datums.size(), 1u);

            ASSERT_TRUE(DrawingDocumentIO::save(dwg, spec));
            const auto file = readJson(dwg);
            EXPECT_EQ(file["partFormat"], 36);
            EXPECT_EQ(file["views"][0]["former"]["dimensions"].size(), 1u);
        }
    }
    std::filesystem::remove_all(dir);
}

// A sheet of part format 33 names edges as they were when fillets were made on facets, and may keep
// some of 32 it could not tell then: each is read as of when it was given, and what is not told is
// kept so, apart, by this version too.
TEST(DrawingDocumentIOTest, ASheetOfFormat33sNamesAreReadAsThePartHasThemNow) {
    const auto dir = std::filesystem::temp_directory_path() / "hz_dwg_former33";
    std::filesystem::remove_all(dir);
    std::filesystem::create_directories(dir);
    Document plate;
    plate.setType(DocumentType::Part);
    const auto box = [&plate](const std::string& id, double x, double y, double z,
                              const hz::math::Vec3& at, hz::doc::BodyOperation operation) {
        auto made = PrimitiveFeature::makeBox(x, y, z);
        made->restoreFeatureID(id);
        EXPECT_TRUE(made->setVector("basePoint", at));
        made->setOperation(operation);
        plate.featureTree().addFeature(std::move(made));
    };
    box("plate", 40.0, 20.0, 5.0, {0, 0, 0}, hz::doc::BodyOperation::NewBody);
    box("block", 10.0, 10.0, 5.0, {60, 0, 0}, hz::doc::BodyOperation::NewBody);
    auto round = std::make_unique<hz::doc::FilletFeature>(
        std::vector<hz::topo::TopologyID>{hz::topo::TopologyID::fromTag("plate/edge:front|right"),
                                          hz::topo::TopologyID::fromTag("block/edge:front|right")},
        1.0);
    round->restoreFeatureID("round");
    plate.featureTree().addFeature(std::move(round));
    box("groove", 4.0, 30.0, 3.0, {18, -5, 3}, hz::doc::BodyOperation::Cut);

    // The top seen from above: the second body's edge by its number, a piece a cut after the
    // fillet numbered, and what the sheet kept of 32.
    const std::string second = "edge:block/top|round/body:1/fillet/block/edge:front|right";
    const std::string now = "edge:block/top|round/fillet/block/edge:front|right";
    const std::string piece = "plate/edge:front|top/piece:1";
    const std::string older = "plate/edge:back|top/piece:0/piece:1";
    const std::string partPath = (dir / "plate.hzpart").string();
    nlohmann::json part = nlohmann::json::parse(NativeFormat::documentToJson(plate, false));
    part["version"] = 33;
    write(partPath, part.dump());
    const auto lengths = [](const std::vector<std::string>& edges) {
        nlohmann::json all = nlohmann::json::array();
        for (const auto& edge : edges) all.push_back({{"kind", "length"}, {"edge", edge}});
        return all;
    };
    const nlohmann::json view = {{"kind", "Top"},
                                 {"direction", {0, 0, -1}},
                                 {"up", {0, 1, 0}},
                                 {"scale", 1.0},
                                 {"dimensions", lengths({"plate/edge:bottom|left", piece})},
                                 {"holeCallouts", {second}},
                                 {"former", {{"dimensions", lengths({older})}}}};
    const std::string dwg = (dir / "d.hzdwg").string();
    write(dwg,
          nlohmann::json{
              {"part", "plate.hzpart"}, {"version", 5}, {"partFormat", 33}, {"views", {view}}}
              .dump());

    const std::string why =
        ", which is not carried over (the pieces are numbered anew): "
        "place it again";
    for (const bool saved : {false, true}) {  // by this version, and read again
        SCOPED_TRACE(saved ? "saved again" : "as it was");
        DrawingDocumentSpec spec;
        std::string error;
        ASSERT_TRUE(DrawingDocumentIO::readSpec(dwg, spec, &error)) << error;
        ASSERT_EQ(spec.views.size(), 1u);
        EXPECT_EQ(spec.views[0].dimensions.size(), saved ? 1u : 0u);
        ASSERT_EQ(spec.views[0].former.size(), 2u);
        EXPECT_EQ(spec.views[0].former.at(NameAge::BeforeBlends).dimensions.size(),
                  saved ? 1u : 2u);
        EXPECT_EQ(spec.views[0].former.at(NameAge::BeforeBooleans).dimensions.size(), 1u);
        Drawing drawing;
        ASSERT_TRUE(DrawingDocumentIO::load(dwg, spec, drawing, &error)) << error;
        const auto& read = spec.views[0];
        ASSERT_EQ(read.dimensions.size(), 1u);
        EXPECT_EQ(read.dimensions[0].edge, "plate/edge:bottom|left");
        EXPECT_EQ(read.holeCallouts, std::vector<std::string>{now});
        ASSERT_EQ(read.former.size(), 2u);
        EXPECT_EQ(read.former.at(NameAge::BeforeBlends).dimensions.at(0).edge, piece);
        EXPECT_EQ(read.former.at(NameAge::BeforeBooleans).dimensions.at(0).edge, older);
        EXPECT_EQ(std::count_if(spec.notDrawn.begin(), spec.notDrawn.end(),
                                [&why](const std::string& line) {
                                    return line.find(why) != std::string::npos;
                                }),
                  2);
        ASSERT_TRUE(DrawingDocumentIO::save(dwg, spec));
        const auto file = readJson(dwg);
        EXPECT_EQ(file["partFormat"], 36);
        EXPECT_EQ(file["views"][0]["former"]["dimensions"].size(), 1u);
        EXPECT_EQ(file["views"][0]["former33"]["dimensions"].size(), 1u);
    }
    std::filesystem::remove_all(dir);
}

// A sheet of part format 34 names edges as they were when shells and drafts were made on facets,
// and may keep some of 33 or of 32 still. Each is read as of when it was given, or kept so, apart.
TEST(DrawingDocumentIOTest, ASheetOfFormat34sNamesAreReadAsThePartHasThemNow) {
    const auto dir = std::filesystem::temp_directory_path() / "hz_dwg_former34";
    std::filesystem::remove_all(dir);
    std::filesystem::create_directories(dir);
    Document plate;
    plate.setType(DocumentType::Part);
    auto whole = PrimitiveFeature::makeBox(40.0, 20.0, 5.0);
    whole->restoreFeatureID("plate");
    plate.featureTree().addFeature(std::move(whole));
    auto draft = std::make_unique<hz::doc::DraftFeature>(hz::math::Vec3(0, 0, 1),
                                                         hz::math::Vec3(0, 0, 0), -0.05);
    draft->restoreFeatureID("draft");
    plate.featureTree().addFeature(std::move(draft));
    auto groove = PrimitiveFeature::makeBox(4.0, 30.0, 3.0);
    groove->restoreFeatureID("groove");
    ASSERT_TRUE(groove->setVector("basePoint", {18, -5, 3}));
    groove->setOperation(hz::doc::BodyOperation::Cut);
    plate.featureTree().addFeature(std::move(groove));
    nlohmann::json part = nlohmann::json::parse(NativeFormat::documentToJson(plate, false));
    part["version"] = 34;
    write((dir / "plate.hzpart").string(), part.dump());

    // Seen from above: an edge whole then as now, and what a cut after the draft numbered, as a
    // sheet of each format called it.
    const std::string kept = "plate/edge:bottom|left";
    const std::string piece = "plate/edge:front|top/piece:1";
    const auto length = [](const std::string& edge) {
        return nlohmann::json{{"kind", "length"}, {"edge", edge}};
    };
    const nlohmann::json view = {
        {"kind", "Top"},
        {"direction", {0, 0, -1}},
        {"up", {0, 1, 0}},
        {"scale", 1.0},
        {"dimensions", {length(kept), length(piece)}},
        {"former", {{"dimensions", nlohmann::json::array({length(piece)})}}},
        {"former33", {{"dimensions", nlohmann::json::array({length(piece)})}}}};
    const std::string dwg = (dir / "d.hzdwg").string();
    write(dwg,
          nlohmann::json{
              {"part", "plate.hzpart"}, {"version", 5}, {"partFormat", 34}, {"views", {view}}}
              .dump());
    const std::vector<NameAge> ages{NameAge::BeforeBooleans, NameAge::BeforeBlends,
                                    NameAge::BeforeShells};
    for (const bool saved : {false, true}) {  // by this version, and read again
        SCOPED_TRACE(saved ? "saved again" : "as it was");
        DrawingDocumentSpec spec;
        std::string error;
        ASSERT_TRUE(DrawingDocumentIO::readSpec(dwg, spec, &error)) << error;
        Drawing drawing;
        ASSERT_TRUE(DrawingDocumentIO::load(dwg, spec, drawing, &error)) << error;
        ASSERT_EQ(spec.views.size(), 1u);
        ASSERT_EQ(spec.views[0].dimensions.size(), 1u);
        EXPECT_EQ(spec.views[0].dimensions[0].edge, kept);
        ASSERT_EQ(spec.views[0].former.size(), ages.size());
        for (const NameAge age : ages) {
            ASSERT_EQ(spec.views[0].former.at(age).dimensions.size(), 1u);
            EXPECT_EQ(spec.views[0].former.at(age).dimensions[0].edge, piece);
        }
        ASSERT_TRUE(DrawingDocumentIO::save(dwg, spec));
        const auto file = readJson(dwg);
        EXPECT_EQ(file["partFormat"], 36);
        for (const char* former : {"former", "former33", "former34"}) {
            EXPECT_EQ(file["views"][0][former]["dimensions"].size(), 1u) << former;
        }
    }
    std::filesystem::remove_all(dir);
}

// A sheet of part format 35 names edges as they were when lofts and sweeps were made of facets. One
// that is several now is lost, and kept as it was given, apart.
TEST(DrawingDocumentIOTest, ASheetOfFormat35sNamesAreReadAsThePartHasThemNow) {
    const auto dir = std::filesystem::temp_directory_path() / "hz_dwg_former35";
    std::filesystem::remove_all(dir);
    std::filesystem::create_directories(dir);
    Document tower;
    tower.setType(DocumentType::Part);
    std::vector<std::shared_ptr<hz::doc::Sketch>> sections;
    for (const double half : {5.0, 4.0, 2.0}) {
        auto section = std::make_shared<hz::doc::Sketch>(hz::draft::SketchPlane(
            hz::math::Vec3(0, 0, 10.0 * static_cast<double>(sections.size())),
            hz::math::Vec3(0, 0, 1), hz::math::Vec3(1, 0, 0)));
        const std::vector<hz::math::Vec2> corners{
            {-half, -half}, {half, -half}, {half, half}, {-half, half}};
        for (std::size_t i = 0; i < corners.size(); ++i) {
            section->addEntity(std::make_shared<hz::draft::DraftLine>(
                corners[i], corners[(i + 1) % corners.size()]));
        }
        tower.addSketch(section);
        sections.push_back(std::move(section));
    }
    const auto side = [&](std::size_t i) {
        return "lofted:e" + std::to_string(sections.front()->entities().at(i)->id());
    };
    auto loft = std::make_unique<hz::doc::LoftFeature>(sections);
    loft->restoreFeatureID("loft");
    tower.featureTree().addFeature(std::move(loft));
    nlohmann::json part = nlohmann::json::parse(NativeFormat::documentToJson(tower, false));
    part["version"] = 35;
    write((dir / "tower.hzpart").string(), part.dump());

    // Seen from above: the edge round its foot, and one that went up all of it.
    const std::string foot = "loft/edge:cap_bottom|" + side(0);
    const std::string up = "loft/edge:" + side(0) + "|" + side(1);
    const auto length = [](const std::string& edge) {
        return nlohmann::json{{"kind", "length"}, {"edge", edge}};
    };
    const nlohmann::json view{{"kind", "Top"},
                              {"direction", {0, 0, -1}},
                              {"up", {0, 1, 0}},
                              {"scale", 1.0},
                              {"dimensions", {length(foot), length(up)}}};
    const std::string dwg = (dir / "d.hzdwg").string();
    write(dwg,
          nlohmann::json{
              {"part", "tower.hzpart"}, {"version", 5}, {"partFormat", 35}, {"views", {view}}}
              .dump());
    for (const bool saved : {false, true}) {  // by this version, and read again
        SCOPED_TRACE(saved ? "saved again" : "as it was");
        DrawingDocumentSpec spec;
        std::string error;
        ASSERT_TRUE(DrawingDocumentIO::readSpec(dwg, spec, &error)) << error;
        Drawing drawing;
        ASSERT_TRUE(DrawingDocumentIO::load(dwg, spec, drawing, &error)) << error;
        ASSERT_EQ(spec.views.size(), 1u);
        ASSERT_EQ(spec.views[0].dimensions.size(), 1u);
        EXPECT_EQ(spec.views[0].dimensions[0].edge, foot + "/level:0");
        ASSERT_EQ(spec.views[0].former.size(), 1u);
        ASSERT_EQ(spec.views[0].former.at(NameAge::BeforeLofts).dimensions.size(), 1u);
        EXPECT_EQ(spec.views[0].former.at(NameAge::BeforeLofts).dimensions[0].edge, up);
        ASSERT_TRUE(DrawingDocumentIO::save(dwg, spec));
        const auto file = readJson(dwg);
        EXPECT_EQ(file["partFormat"], 36);
        EXPECT_EQ(file["views"][0]["former35"]["dimensions"].size(), 1u);
    }
    std::filesystem::remove_all(dir);
}

// Annotations that are not a drawing are refused with a reason.
TEST(DrawingDocumentIOTest, AnnotationsThatAreNotADrawingAreRefused) {
    const auto dir = std::filesystem::temp_directory_path() / "hz_dwg_notes";
    std::filesystem::create_directories(dir);
    const std::string dwg = (dir / "d.hzdwg").string();
    write(dwg, R"({"part": "box.hzpart", "version": 3, "annotations": [1, 2]})");
    DrawingDocumentSpec spec;
    std::string error;
    EXPECT_FALSE(DrawingDocumentIO::readSpec(dwg, spec, &error));
    EXPECT_NE(error.find("annotations"), std::string::npos) << error;
    write(dwg, R"({"part": "box.hzpart", "version": 3, "annotations": null})");
    ASSERT_TRUE(DrawingDocumentIO::readSpec(dwg, spec, &error)) << error;
    EXPECT_EQ(spec.annotations, nullptr);
    std::filesystem::remove_all(dir);
}
