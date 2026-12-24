// Hole callouts on a drawing sheet: the hole's size as its feature says, how
// many the part has, drawn on a leader, saved with the sheet.

#include <gtest/gtest.h>

#include <cmath>
#include <filesystem>
#include <fstream>
#include <nlohmann/json.hpp>
#include <string>
#include <vector>

#include "horizon/document/Document.h"
#include "horizon/document/FeatureTree.h"
#include "horizon/drafting/DraftText.h"
#include "horizon/fileio/DrawingDocumentIO.h"
#include "horizon/fileio/DrawingExport.h"
#include "horizon/fileio/GeometricToleranceRenderer.h"
#include "horizon/modeling/DrawingView.h"
#include "horizon/modeling/Naming.h"

using hz::doc::Document;
using hz::io::DrawingDocumentIO;
using hz::io::DrawingDocumentSpec;
using hz::math::Vec3;

namespace {

/// A 60 x 20 x 10 plate with three counterbored holes through it, 20 apart:
/// one hole feature and a pattern of it.
struct Plate {
    Document part;
    std::string hole;
    std::string box;
    Plate() {
        part.setType(hz::doc::DocumentType::Part);
        auto block = hz::doc::PrimitiveFeature::makeBox(60, 20, 10);
        box = block->featureID();
        const std::string top = box + "/top";
        part.featureTree().addFeature(std::move(block));
        auto drill = hz::doc::HoleFeature::make(top, Vec3(10, 10, 99), 6.6, 10);
        EXPECT_TRUE(drill->setParameter("type", 1.0));    // counterbore
        EXPECT_TRUE(drill->setParameter("extent", 1.0));  // through all
        EXPECT_TRUE(drill->setParameter("boreDiameter", 11.0));
        EXPECT_TRUE(drill->setParameter("boreDepth", 6.4));
        hole = drill->featureID();
        part.featureTree().addFeature(std::move(drill));
        auto three = hz::doc::PatternFeature::makeLinear(Vec3(1, 0, 0), 20.0, 3);
        three->setTargets({hole});
        part.featureTree().addFeature(std::move(three));
        EXPECT_TRUE(part.rebuildModel()) << part.lastBuildMessage();
    }

    /// The first hole's rim at the top, as a callout names it.
    std::string rim() const {
        for (const auto& e : part.solid()->edges()) {
            const std::string name =
                hz::model::withoutPiece(hz::model::logicalEdge(e.topoId.tag()));
            if (name.rfind("edge:" + hole + "/bore|", 0) == 0) return name;
        }
        return {};
    }

    /// The standard sheet, with the top view's index.
    DrawingDocumentSpec sheet(std::size_t* top) const {
        DrawingDocumentSpec spec;
        spec.partPath = "plate.hzpart";
        spec.views = DrawingDocumentIO::viewsOf(
            hz::model::DrawingGenerator::sheetLayout(*part.solid(), spec.sheet, spec.titleBlock));
        for (std::size_t i = 0; i < spec.views.size(); ++i) {
            if (spec.views[i].kind == hz::model::StandardView::Top) *top = i;
        }
        return spec;
    }
};

std::vector<std::string> textsOn(const Document& sheet, const std::string& layer) {
    std::vector<std::string> texts;
    for (const auto& entity : sheet.draftDocument().entities()) {
        if (entity->layer() != layer) continue;
        if (const auto* t = dynamic_cast<const hz::draft::DraftText*>(entity.get())) {
            texts.push_back(t->text());
        }
    }
    return texts;
}

bool anyStarts(const std::vector<std::string>& texts, const std::string& start) {
    for (const auto& t : texts) {
        if (t.rfind(start, 0) == 0) return true;
    }
    return false;
}

}  // namespace

TEST(HoleCalloutsTest, ACalloutSaysTheHoleAndHowMany) {
    Plate plate;
    const std::string rim = plate.rim();
    ASSERT_FALSE(rim.empty());
    std::size_t top = 99;
    DrawingDocumentSpec spec = plate.sheet(&top);
    ASSERT_LT(top, spec.views.size());
    spec.views[top].holeCallouts.push_back(rim);

    const auto holes = DrawingDocumentIO::holesOf(plate.part);
    ASSERT_EQ(holes.size(), 1u);
    std::vector<std::string> lost;
    const auto drawing = DrawingDocumentIO::build(*plate.part.solid(), spec, &lost, &holes);
    EXPECT_TRUE(lost.empty());
    ASSERT_EQ(drawing.views[top].holeCallouts.size(), 1u);
    const auto& callout = drawing.views[top].holeCallouts[0];
    EXPECT_EQ(callout.count, 3) << "the hole and its pattern's two copies";
    EXPECT_EQ(callout.kind, hz::model::HoleCallout::Kind::Counterbore);
    EXPECT_EQ(callout.depth, hz::model::HoleCallout::Depth::Through);
    EXPECT_DOUBLE_EQ(callout.diameter, 6.6);
    EXPECT_DOUBLE_EQ(callout.boreDiameter, 11.0);

    Document sheet;
    hz::io::DrawingExport::populate(sheet, drawing);
    const auto texts = textsOn(sheet, "Dimensions");
    EXPECT_TRUE(anyStarts(texts,
                          "3\xC3\x97 \xE2\x8C\x80"
                          "6.6"))
        << ::testing::PrintToString(texts);
    EXPECT_TRUE(anyStarts(texts,
                          "CBORE \xE2\x8C\x80"
                          "11"))
        << ::testing::PrintToString(texts);
}

// Stage 5: a drilled plate's holes are whole cylinders, and its sheet is drawn from them
// (DrawingDocumentIO::cutForSheet). A callout, a diameter and a centre mark read those: the callout
// counts the hole and its copies, the drill's rim measures 6.6 across and the bore's 11, exactly
// (the facets' chords drew them 0.03 short), and from above each hole has its cross.
TEST(HoleCalloutsTest, AfterAnExactCut) {
    Plate plate;
    ASSERT_NE(plate.part.exactSolid(), nullptr) << plate.part.exactNote();
    const auto cut = DrawingDocumentIO::cutForSheet(*plate.part.exactSolid(), 1.0);
    ASSERT_NE(cut, nullptr);
    std::size_t top = 99;
    DrawingDocumentSpec spec = plate.sheet(&top);
    ASSERT_LT(top, spec.views.size());
    using Kind = hz::io::DrawingDimensionSpec::Kind;
    const std::string drill = "edge:" + plate.hole + "/wall|" + plate.box + "/bottom";
    spec.views[top].holeCallouts.push_back(plate.rim());
    spec.views[top].dimensions.push_back({plate.rim(), Kind::Diameter});
    spec.views[top].dimensions.push_back({drill, Kind::Diameter});

    const auto holes = DrawingDocumentIO::holesOf(plate.part);
    std::vector<std::string> lost;
    const auto drawing = DrawingDocumentIO::build(*cut, spec, &lost, &holes);
    EXPECT_TRUE(lost.empty()) << ::testing::PrintToString(lost);
    const auto& view = drawing.views[top];
    ASSERT_EQ(view.holeCallouts.size(), 1u);
    EXPECT_EQ(view.holeCallouts[0].count, 3);
    EXPECT_EQ(view.holeCallouts[0].kind, hz::model::HoleCallout::Kind::Counterbore);
    ASSERT_EQ(view.radialDimensions.size(), 2u);
    EXPECT_NEAR(2.0 * view.radialDimensions[0].value, 11.0, 1e-9);
    EXPECT_NEAR(2.0 * view.radialDimensions[1].value, 6.6, 1e-9);
    // A cross at each hole: a line along x and one along y through (10 + 20 k, 10).
    for (const double x : {10.0, 30.0, 50.0}) {
        SCOPED_TRACE(x);
        int across = 0;
        int along = 0;
        for (const auto& [a, b] : view.centreLines) {
            const hz::math::Vec2 middle = (a + b) * 0.5;
            if (std::abs(middle.x - x) > 1e-6) continue;
            across += std::abs(a.y - b.y) < 1e-9 ? 1 : 0;
            along += std::abs(a.x - b.x) < 1e-9 ? 1 : 0;
        }
        EXPECT_GE(across, 1);
        EXPECT_GE(along, 1);
    }
}

TEST(HoleCalloutsTest, ACalloutWhoseHoleIsGoneIsSaid) {
    Plate plate;
    std::size_t top = 99;
    DrawingDocumentSpec spec = plate.sheet(&top);
    spec.views[top].holeCallouts.push_back(plate.rim());
    std::vector<std::string> lost;
    // The part's holes not known (an assembly's sheet), or the hole gone.
    const auto drawing = DrawingDocumentIO::build(*plate.part.solid(), spec, &lost, nullptr);
    EXPECT_TRUE(drawing.views[top].holeCallouts.empty());
    ASSERT_EQ(lost.size(), 1u);
    EXPECT_NE(lost[0].find("hole callout"), std::string::npos);
}

TEST(HoleCalloutsTest, SavedAsVersion4OnlyWithCallouts) {
    Plate plate;
    std::size_t top = 99;
    DrawingDocumentSpec spec = plate.sheet(&top);
    const auto dir = std::filesystem::temp_directory_path();
    const std::string plain = (dir / "hz_test_callouts_none.hzdwg").string();
    const std::string called = (dir / "hz_test_callouts.hzdwg").string();
    ASSERT_TRUE(DrawingDocumentIO::save(plain, spec));
    spec.views[top].holeCallouts.push_back(plate.rim());
    ASSERT_TRUE(DrawingDocumentIO::save(called, spec));
    const auto versionOf = [](const std::string& path) {
        std::ifstream in(path);
        return nlohmann::json::parse(in).at("version").get<int>();
    };
    EXPECT_EQ(versionOf(plain), 3) << "still read by a version that reads 3";
    EXPECT_EQ(versionOf(called), 4);

    DrawingDocumentSpec back;
    std::string why;
    ASSERT_TRUE(DrawingDocumentIO::readSpec(called, back, &why)) << why;
    ASSERT_EQ(back.views.size(), spec.views.size());
    EXPECT_EQ(back.views[top].holeCallouts, spec.views[top].holeCallouts);
    std::filesystem::remove(plain);
    std::filesystem::remove(called);
}

TEST(HoleCalloutsTest, AnEdgeIsTheHoleThatNamesIt) {
    std::vector<hz::io::HoleNote> holes(2);
    holes[0].feature = "hole_1";
    holes[1].feature = "hole_11";
    EXPECT_EQ(DrawingDocumentIO::holeOfEdge(holes, "edge:hole_11/wall|primitive_1/top"), &holes[1]);
    EXPECT_EQ(DrawingDocumentIO::holeOfEdge(holes, "edge:hole_1/bore|primitive_1/top"), &holes[0]);
    EXPECT_EQ(DrawingDocumentIO::holeOfEdge(holes, "hole_1/edge:bore|boreFloor"), &holes[0]);
    EXPECT_EQ(DrawingDocumentIO::holeOfEdge(holes, "edge:primitive_1/top|xhole_1/wall"), nullptr);
    EXPECT_EQ(DrawingDocumentIO::holeOfEdge(holes, "edge:primitive_1/top|primitive_1/front"),
              nullptr);
}

// A frame on any edge of a hole the view calls out hangs under its callout:
// a hole's position is given under its size.
TEST(HoleCalloutsTest, AHolesFrameHangsUnderItsCallout) {
    Plate plate;
    const std::string rim = plate.rim();
    std::string wall;  // another edge of the same hole: its wall's far rim
    for (const auto& e : plate.part.solid()->edges()) {
        const std::string name = hz::model::withoutPiece(hz::model::logicalEdge(e.topoId.tag()));
        if (name.rfind("edge:" + plate.hole + "/wall|", 0) == 0) wall = name;
    }
    ASSERT_FALSE(wall.empty());
    ASSERT_NE(wall, rim);
    std::size_t top = 99;
    DrawingDocumentSpec spec = plate.sheet(&top);
    spec.views[top].holeCallouts.push_back(rim);
    hz::io::DrawingToleranceSpec frame;
    frame.edge = wall;
    frame.frame.characteristic = hz::model::GeometricCharacteristic::Position;
    frame.frame.tolerance = 0.2;
    frame.frame.diameterZone = true;
    frame.frame.datumRefs = {"A"};
    spec.views[top].tolerances.push_back(frame);

    const auto holes = DrawingDocumentIO::holesOf(plate.part);
    std::vector<std::string> lost;
    const auto drawing = DrawingDocumentIO::build(*plate.part.solid(), spec, &lost, &holes);
    EXPECT_TRUE(lost.empty()) << ::testing::PrintToString(lost);
    ASSERT_EQ(drawing.views[top].tolerances.size(), 1u);
    EXPECT_EQ(hz::model::withoutPiece(
                  hz::model::logicalEdge(drawing.views[top].tolerances[0].feature.tag())),
              rim);

    Document sheet;
    hz::io::DrawingExport::populate(sheet, drawing);
    const hz::draft::DraftText* size = nullptr;
    const hz::draft::DraftText* tolerance = nullptr;
    for (const auto& entity : sheet.draftDocument().entities()) {
        const auto* t = dynamic_cast<const hz::draft::DraftText*>(entity.get());
        if (t == nullptr) continue;
        if (t->text().rfind("3\xC3\x97", 0) == 0) size = t;
        if (t->text() ==
                "\xE2\x8C\x80"
                "0.2" &&
            entity->layer() == "Tolerances")
            tolerance = t;
    }
    ASSERT_NE(size, nullptr);
    ASSERT_NE(tolerance, nullptr);
    // In the frame's second cell, its first cell under the callout's text.
    constexpr double kCell = hz::io::GeometricToleranceRenderer::kFrameHeight;
    EXPECT_NEAR(tolerance->position().x, size->position().x + kCell + 1.0, 1e-9);
    EXPECT_LT(tolerance->position().y, size->position().y);
}
