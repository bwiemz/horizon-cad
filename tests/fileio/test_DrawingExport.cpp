#include <gtest/gtest.h>

#include <algorithm>
#include <clocale>
#include <cstdio>
#include <filesystem>
#include <string>
#include <vector>

#include "horizon/document/Document.h"
#include "horizon/drafting/DimensionStyle.h"
#include "horizon/drafting/DraftCircle.h"
#include "horizon/drafting/DraftDocument.h"
#include "horizon/drafting/DraftLine.h"
#include "horizon/drafting/DraftText.h"
#include "horizon/drafting/LineType.h"
#include "horizon/fileio/DrawingExport.h"
#include "horizon/fileio/DxfFormat.h"
#include "horizon/math/BoundingBox.h"
#include "horizon/modeling/DrawingBalloon.h"
#include "horizon/modeling/DrawingDimension.h"
#include "horizon/modeling/DrawingView.h"
#include "horizon/modeling/GeometricTolerance.h"
#include "horizon/modeling/PartsList.h"
#include "horizon/modeling/PrimitiveFactory.h"
#include "horizon/modeling/SectionView.h"
#include "horizon/topology/Solid.h"

using hz::doc::Document;
using hz::io::DrawingExport;
using hz::io::DxfFormat;
using hz::model::Drawing;
using hz::model::DrawingDimensioner;
using hz::model::DrawingGenerator;
using hz::model::FeatureControlFrame;
using hz::model::GeometricCharacteristic;
using hz::model::LinearDimension;
using hz::model::PrimitiveFactory;

namespace {
std::string tempPath(const std::string& name) {
    return (std::filesystem::temp_directory_path() / name).string();
}
}  // namespace

// A projected drawing exports to DXF and round-trips: visible edges land on a
// "Visible" layer, hidden edges on a "Hidden" layer.
TEST(DrawingExportTest, StandardViewsRoundTripThroughDxf) {
    auto box = PrimitiveFactory::makeBox(4.0, 3.0, 2.0);
    const std::string path = tempPath("hz_test_drawing_export.dxf");

    ASSERT_TRUE(DrawingExport::standardViewsToDxf(path, *box));

    Document loaded;
    ASSERT_TRUE(DxfFormat::load(path, loaded));

    const auto& entities = loaded.draftDocument().entities();
    ASSERT_FALSE(entities.empty());

    int visibleLines = 0;
    int hiddenLines = 0;
    for (const auto& e : entities) {
        if (e->layer() == "Visible") {
            ++visibleLines;
        } else if (e->layer() == "Hidden") {
            ++hiddenLines;
        }
    }
    // A box always has both visible near-face edges and hidden far-face edges.
    EXPECT_GT(visibleLines, 0);
    EXPECT_GT(hiddenLines, 0);

    std::remove(path.c_str());
}

// The multi-view layout offsets each view to its placement, so the exported
// geometry spans well beyond a single view's extent (views do not overlap).
TEST(DrawingExportTest, MultiViewLayoutIsPlacedOnSheet) {
    auto box = PrimitiveFactory::makeBox(2.0, 2.0, 2.0);
    auto drawing = DrawingGenerator::standardViews(*box, 10.0);
    const std::string path = tempPath("hz_test_drawing_export_layout.dxf");

    ASSERT_TRUE(DrawingExport::toDxf(path, drawing));

    Document loaded;
    ASSERT_TRUE(DxfFormat::load(path, loaded));
    const auto& entities = loaded.draftDocument().entities();
    ASSERT_FALSE(entities.empty());

    // Some geometry must sit in the right column / upper row (placed views),
    // proving the placement offsets were applied rather than all views stacking
    // at the origin. Box edge is 2 and the gap is 10, so placed views start
    // near x=12 or y=12.
    bool sawPlaced = false;
    for (const auto& e : entities) {
        const hz::math::BoundingBox bb = e->boundingBox();
        if (bb.max().x > 11.0 || bb.max().y > 11.0) {
            sawPlaced = true;
            break;
        }
    }
    EXPECT_TRUE(sawPlaced);

    std::remove(path.c_str());
}

// A drawing carrying dimensions exports them: after round-trip, entities land on
// the "Dimensions" layer (the DXF writer decomposes each dimension to lines/text).
TEST(DrawingExportTest, ExportsDimensionsOnDimensionLayer) {
    auto box = PrimitiveFactory::makeBox(4.0, 3.0, 2.0);
    Drawing drawing = DrawingGenerator::standardViews(*box);
    ASSERT_FALSE(drawing.views.empty());

    // Anchor a dimension to an edge of the front view.
    auto& front = drawing.views.front();
    ASSERT_FALSE(front.edges.empty());
    LinearDimension dim;
    ASSERT_TRUE(DrawingDimensioner::dimensionEdge(*box, front.edges.front().sourceEdge, dim));
    front.dimensions.push_back(dim);

    const std::string path = tempPath("hz_test_drawing_export_dims.dxf");
    ASSERT_TRUE(DrawingExport::toDxf(path, drawing));

    Document loaded;
    ASSERT_TRUE(DxfFormat::load(path, loaded));

    int dimensionEntities = 0;
    for (const auto& e : loaded.draftDocument().entities()) {
        if (e->layer() == "Dimensions") ++dimensionEntities;
    }
    EXPECT_GT(dimensionEntities, 0);

    std::remove(path.c_str());
}

// A drawing carrying GD&T frames/datums exports them as text on the "Tolerances"
// layer, anchored to the toleranced feature's projected edge.
TEST(DrawingExportTest, ExportsGdtOnToleranceLayer) {
    auto box = PrimitiveFactory::makeBox(4.0, 3.0, 2.0);
    Drawing drawing = DrawingGenerator::standardViews(*box);
    ASSERT_FALSE(drawing.views.empty());

    auto& front = drawing.views.front();
    ASSERT_FALSE(front.edges.empty());
    const auto edgeId = front.edges.front().sourceEdge;

    FeatureControlFrame frame;
    frame.characteristic = GeometricCharacteristic::Perpendicularity;
    frame.tolerance = 0.05;
    frame.datumRefs = {"A"};
    frame.feature = edgeId;
    front.tolerances.push_back(frame);

    hz::model::DatumFeature datum;
    datum.label = "A";
    datum.feature = edgeId;
    front.datums.push_back(datum);

    const std::string path = tempPath("hz_test_drawing_export_gdt.dxf");
    ASSERT_TRUE(DrawingExport::toDxf(path, drawing));

    Document loaded;
    ASSERT_TRUE(DxfFormat::load(path, loaded));

    int toleranceEntities = 0;
    for (const auto& e : loaded.draftDocument().entities()) {
        if (e->layer() == "Tolerances") ++toleranceEntities;
    }
    EXPECT_GE(toleranceEntities, 2);  // one frame + one datum symbol

    std::remove(path.c_str());
}

// A drawing carrying BOM balloons exports them on the "Balloons" layer (a circle
// and a number, at minimum, per balloon).
TEST(DrawingExportTest, ExportsBalloonsOnBalloonLayer) {
    auto box = PrimitiveFactory::makeBox(4.0, 3.0, 2.0);
    Drawing drawing = DrawingGenerator::standardViews(*box);
    ASSERT_FALSE(drawing.views.empty());

    auto& front = drawing.views.front();
    ASSERT_FALSE(front.edges.empty());

    hz::model::DrawingBalloon balloon;
    balloon.item = 3;
    balloon.feature = front.edges.front().sourceEdge;
    front.balloons.push_back(balloon);

    const std::string path = tempPath("hz_test_drawing_export_balloons.dxf");
    ASSERT_TRUE(DrawingExport::toDxf(path, drawing));

    Document loaded;
    ASSERT_TRUE(DxfFormat::load(path, loaded));

    int balloonEntities = 0;
    for (const auto& e : loaded.draftDocument().entities()) {
        if (e->layer() == "Balloons") ++balloonEntities;
    }
    EXPECT_GE(balloonEntities, 2);  // at least the circle and the number text

    std::remove(path.c_str());
}

// A section is captioned "SECTION A-A" and its cut drawn across its source
// as a chain line with arrows the way it looks; a detail is captioned with
// its scale and circled on its source. All on the ViewLabels layer.
TEST(DrawingExportTest, SectionsAndDetailsAreCaptionedAndMarked) {
    auto box = PrimitiveFactory::makeBox(100.0, 50.0, 20.0);
    hz::model::Sheet sheet;
    hz::model::TitleBlock tb;
    Drawing drawing = DrawingGenerator::sheetLayout(*box, sheet, tb);
    const hz::model::DrawingView front = drawing.views[0];  // a copy: views are added below
    const double frontScale = front.scale;

    hz::math::BoundingBox bounds;
    for (const auto& v : box->vertices()) bounds.expand(v.point);
    auto section = hz::model::SectionGenerator::sectionView(*box, bounds.center(),
                                                            hz::math::Vec3(1.0, 0.0, 0.0));
    section.role = hz::model::ViewRole::Section;
    section.label = "A";
    section.source = 0;
    section.scale = frontScale;
    section.placement = {30.0, 60.0};

    const hz::math::Vec2 centre{(front.boundsMin.x + front.boundsMax.x) / 2.0, front.boundsMin.y};
    auto detail = DrawingGenerator::detailView(front, centre, 10.0, 1.0);
    detail.role = hz::model::ViewRole::Detail;
    detail.label = "B";
    detail.source = 0;
    detail.detailCenter = centre;
    detail.detailRadius = 10.0;
    detail.scale = 2.0 * frontScale;
    detail.placement = {30.0, 150.0};
    drawing.views.push_back(section);
    drawing.views.push_back(detail);

    Document doc;
    DrawingExport::populate(doc, drawing, &sheet, &tb);
    ASSERT_NE(doc.layerManager().getLayer("ViewLabels"), nullptr);
    const auto& own = DrawingExport::layers();
    EXPECT_NE(std::find(own.begin(), own.end(), "ViewLabels"), own.end());

    std::vector<std::string> texts;
    int chains = 0;
    const hz::draft::DraftCircle* circle = nullptr;
    const hz::math::Vec2 frontLow = front.toSheet(front.boundsMin);
    const hz::math::Vec2 frontHigh = front.toSheet(front.boundsMax);
    for (const auto& e : doc.draftDocument().entities()) {
        if (e->layer() != "ViewLabels") continue;
        if (const auto* t = dynamic_cast<const hz::draft::DraftText*>(e.get())) {
            texts.push_back(t->text());
        } else if (const auto* c = dynamic_cast<const hz::draft::DraftCircle*>(e.get())) {
            circle = c;
        } else if (const auto* l = dynamic_cast<const hz::draft::DraftLine*>(e.get())) {
            if (l->lineType() != static_cast<int>(hz::draft::LineType::Center)) continue;
            ++chains;
            // Vertical, through the middle of Front, and past its top and bottom.
            EXPECT_NEAR(l->start().x, (frontLow.x + frontHigh.x) / 2.0, 1e-6);
            EXPECT_NEAR(l->end().x, l->start().x, 1e-9);
            EXPECT_LT(std::min(l->start().y, l->end().y), frontLow.y);
            EXPECT_GT(std::max(l->start().y, l->end().y), frontHigh.y);
        }
    }
    const auto has = [&](const std::string& s) {
        return std::find(texts.begin(), texts.end(), s) != texts.end();
    };
    EXPECT_TRUE(has("SECTION A-A")) << "at its source's scale, none stated";
    EXPECT_TRUE(has("DETAIL B (" + DrawingGenerator::scaleName(2.0 * frontScale) + ")"));
    EXPECT_EQ(std::count(texts.begin(), texts.end(), "A"), 2) << "a letter at each end of the cut";
    EXPECT_TRUE(has("B"));
    EXPECT_EQ(chains, 1);
    ASSERT_NE(circle, nullptr);
    const hz::math::Vec2 onSheet = front.toSheet(centre);
    EXPECT_NEAR(circle->center().x, onSheet.x, 1e-9);
    EXPECT_NEAR(circle->center().y, onSheet.y, 1e-9);
    EXPECT_NEAR(circle->radius(), 10.0 * frontScale, 1e-9);
}

// An auxiliary view is captioned "VIEW C", its scale stated only when it is
// not its source's, and an arrow on its source points at the edge it looks
// square to, from outside, its letter at its tail. All on the ViewLabels
// layer.
TEST(DrawingExportTest, AnAuxiliaryViewIsCaptionedAndItsArrowPointsAtItsEdge) {
    auto box = PrimitiveFactory::makeBox(100.0, 50.0, 20.0);
    hz::model::Sheet sheet;
    hz::model::TitleBlock tb;
    Drawing drawing = DrawingGenerator::sheetLayout(*box, sheet, tb);
    const hz::model::DrawingView front = drawing.views[0];  // a copy: views are added below
    ASSERT_EQ(front.kind, hz::model::StandardView::Front);
    const hz::math::Vec2 middle{(front.boundsMin.x + front.boundsMax.x) / 2.0,
                                (front.boundsMin.y + front.boundsMax.y) / 2.0};
    const auto auxiliaryOf = [&](const hz::math::Vec2& a, const hz::math::Vec2& b,
                                 const std::string& label, double scale, const hz::math::Vec2& at) {
        const auto camera = DrawingGenerator::auxiliaryProjection(front.projection, a, b, middle);
        EXPECT_TRUE(camera.has_value());
        auto view = DrawingGenerator::makeView(*box, *camera);
        view.role = hz::model::ViewRole::Auxiliary;
        view.label = label;
        view.source = 0;
        view.scale = scale;
        view.placement = at;
        drawing.views.push_back(view);
    };
    // Square to the front view's right edge, and to its top edge at twice its scale.
    auxiliaryOf({front.boundsMax.x, front.boundsMin.y}, {front.boundsMax.x, front.boundsMax.y}, "C",
                front.scale, {30.0, 60.0});
    auxiliaryOf({front.boundsMin.x, front.boundsMax.y}, {front.boundsMax.x, front.boundsMax.y}, "D",
                2.0 * front.scale, {30.0, 150.0});

    Document doc;
    DrawingExport::populate(doc, drawing, &sheet, &tb);
    std::vector<const hz::draft::DraftText*> texts;
    std::vector<const hz::draft::DraftLine*> lines;
    for (const auto& e : doc.draftDocument().entities()) {
        if (e->layer() != "ViewLabels") continue;
        if (const auto* t = dynamic_cast<const hz::draft::DraftText*>(e.get())) {
            texts.push_back(t);
        } else if (const auto* l = dynamic_cast<const hz::draft::DraftLine*>(e.get())) {
            lines.push_back(l);
        }
    }
    const auto named = [&](const std::string& s) -> const hz::draft::DraftText* {
        const auto it =
            std::find_if(texts.begin(), texts.end(), [&](const auto* t) { return t->text() == s; });
        return it == texts.end() ? nullptr : *it;
    };
    EXPECT_NE(named("VIEW C"), nullptr) << "at its source's scale, none stated";
    EXPECT_NE(named("VIEW D (" + DrawingGenerator::scaleName(2.0 * front.scale) + ")"), nullptr);
    EXPECT_EQ(lines.size(), 6u) << "two arrows, a shaft and two barbs each";

    // C's arrow: right of the front view's right edge, level with its
    // middle, pointing left at it; its letter beyond its tail.
    const hz::math::Vec2 edge = front.toSheet({front.boundsMax.x, middle.y});
    const hz::draft::DraftLine* shaft = nullptr;
    for (const auto* l : lines) {
        if (std::abs(l->start().y - l->end().y) < 1e-9 && std::abs(l->end().y - edge.y) < 1e-9 &&
            std::abs(l->end().x - l->start().x) > 5.0) {
            shaft = l;
        }
    }
    ASSERT_NE(shaft, nullptr);
    EXPECT_NEAR(shaft->end().x, edge.x + 2.0, 1e-9) << "its head, short of the edge";
    EXPECT_GT(shaft->start().x, shaft->end().x) << "pointing left, at the edge";
    const hz::draft::DraftText* letter = named("C");
    ASSERT_NE(letter, nullptr);
    EXPECT_GT(letter->position().x, shaft->start().x);
    EXPECT_NE(named("D"), nullptr);
}

// Centre lines are drawn on their own layer as chain lines, 2 mm past the
// outline on paper at any scale; a view told to leave them out has none.
TEST(DrawingExportTest, CentreLinesRunPastTheOutline) {
    auto cyl = PrimitiveFactory::makeCylinder(10.0, 30.0, 32);
    Drawing drawing;
    drawing.views.push_back(DrawingGenerator::makeView(*cyl, hz::model::StandardView::Top));
    drawing.views[0].scale = 0.5;
    Document doc;
    DrawingExport::populate(doc, drawing);
    const auto& own = DrawingExport::layers();
    EXPECT_NE(std::find(own.begin(), own.end(), "CentreLines"), own.end());
    int lines = 0;
    for (const auto& e : doc.draftDocument().entities()) {
        if (e->layer() != "CentreLines") continue;
        const auto* l = dynamic_cast<const hz::draft::DraftLine*>(e.get());
        ASSERT_NE(l, nullptr);
        ++lines;
        EXPECT_EQ(l->lineType(), static_cast<int>(hz::draft::LineType::Center));
        EXPECT_NEAR((l->end() - l->start()).length(), 20.0 * 0.5 + 4.0, 1e-9);
    }
    EXPECT_EQ(lines, 2);

    drawing.views[0].showCentreLines = false;
    Document without;
    DrawingExport::populate(without, drawing);
    for (const auto& e : without.draftDocument().entities()) EXPECT_NE(e->layer(), "CentreLines");
}

// A radius or a diameter is written as the sheet's linear dimensions are, in
// the dimension style's unit and precision, with a point (when a
// comma-decimal locale is installed, under it). printf's "%.2f" wrote
// millimetres whatever the style, and "R12,70" under de_DE.
TEST(DrawingExportTest, RadialDimensionsFollowTheDimensionStyle) {
    auto cyl = PrimitiveFactory::makeCylinder(12.7, 30.0, 32);
    Drawing drawing;
    drawing.views.push_back(DrawingGenerator::makeView(*cyl, hz::model::StandardView::Top));
    for (const auto& e : cyl->edges()) {
        hz::model::RadialDimension radius;
        hz::model::RadialDimension diameter;
        if (DrawingDimensioner::dimensionRadius(*cyl, e.topoId, false, radius) &&
            DrawingDimensioner::dimensionRadius(*cyl, e.topoId, true, diameter)) {
            drawing.views[0].radialDimensions = {radius, diameter};
            break;
        }
    }
    ASSERT_EQ(drawing.views[0].radialDimensions.size(), 2u);

    Document doc;
    hz::draft::DimensionStyle style = doc.draftDocument().dimensionStyle();
    style.unit = "in";
    style.precision = 3;
    style.showUnits = true;
    doc.draftDocument().setDimensionStyle(style);
    const char* previous = std::setlocale(LC_NUMERIC, nullptr);
    const std::string saved = previous ? previous : "C";
    for (const char* name : {"de_DE.UTF-8", "de_DE.utf8", "fr_FR.UTF-8", "ru_RU.UTF-8"}) {
        if (std::setlocale(LC_NUMERIC, name) != nullptr) break;
    }
    DrawingExport::populate(doc, drawing);
    std::setlocale(LC_NUMERIC, saved.c_str());

    std::vector<std::string> texts;
    for (const auto& e : doc.draftDocument().entities()) {
        const auto* text = dynamic_cast<const hz::draft::DraftText*>(e.get());
        if (text != nullptr && e->layer() == "Dimensions") texts.push_back(text->text());
    }
    ASSERT_EQ(texts.size(), 2u);
    EXPECT_EQ(texts[0], "R0.500\"");
    EXPECT_EQ(texts[1],
              "\xE2\x8C\x80"
              "1.000\"");
}

// A parts list sits on the title block, as wide as it: its header next to
// it, the items numbered upward; a name too long for its column is cut.
TEST(DrawingExportTest, APartsListSitsOnTheTitleBlock) {
    hz::model::Sheet sheet;
    hz::model::TitleBlock tb;
    hz::model::PartsList list;
    list.rows = {{1, "base", 1}, {2, std::string(200, 'x'), 4}};
    Document doc;
    DrawingExport::populate(doc, Drawing{}, &sheet, &tb, &list);
    const auto& own = DrawingExport::layers();
    EXPECT_NE(std::find(own.begin(), own.end(), "PartsList"), own.end());

    const double left = sheet.widthMm() - sheet.margin - tb.width;
    const double bottom = sheet.margin + tb.height;
    double top = -1e300;
    std::vector<std::pair<std::string, double>> texts;
    for (const auto& e : doc.draftDocument().entities()) {
        if (e->layer() != "PartsList") continue;
        const auto box = e->boundingBox();
        EXPECT_GE(box.min().x, left - 1e-9);
        EXPECT_GE(box.min().y, bottom - 1e-9) << "above the title block";
        top = std::max(top, box.max().y);
        if (const auto* t = dynamic_cast<const hz::draft::DraftText*>(e.get())) {
            texts.emplace_back(t->text(), t->position().y);
        }
    }
    EXPECT_NEAR(top, bottom + list.height(), 1e-9);
    const auto at = [&](const std::string& s) {
        for (const auto& [text, y] : texts) {
            if (text == s) return y;
        }
        ADD_FAILURE() << "no " << s;
        return 0.0;
    };
    EXPECT_LT(at("ITEM"), at("base")) << "the header next to the title block";
    EXPECT_LT(at("base"), at("4")) << "item 2 above item 1";
    const bool cut = std::any_of(texts.begin(), texts.end(), [](const auto& t) {
        return t.first.size() < 200 && t.first.size() > 3 &&
               t.first.compare(t.first.size() - 3, 3, "...") == 0;
    });
    EXPECT_TRUE(cut) << "the long name cut short";
}
