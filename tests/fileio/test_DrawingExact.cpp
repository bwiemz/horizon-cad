// Sheets of the exact part (stage 7, Task 11): a view's lines are the part's own curves, however
// large it is drawn, so an outline is where the round face turns from the viewer and a rim is a
// circle. Dimensions find their edges by name, and an outline by its face's (`<face>/outline:<k>`),
// whatever becomes of the scale or of the face's size. A sheet from before, that kept an outline by
// the number of a line between two facets, is read onto the outline that is there now.

#include <gtest/gtest.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <functional>
#include <iterator>
#include <map>
#include <memory>
#include <set>
#include <string>
#include <tuple>
#include <utility>
#include <vector>

#include "../TimeLimits.h"
#include "../modeling/ExactViewCases.h"
#include "BodyInFacets.h"
#include "StepTestText.h"
#include "horizon/document/AssemblyDocument.h"
#include "horizon/document/Document.h"
#include "horizon/document/FeatureTree.h"
#include "horizon/document/Sketch.h"
#include "horizon/drafting/DimensionStyle.h"
#include "horizon/drafting/DraftCircle.h"
#include "horizon/drafting/DraftLine.h"
#include "horizon/drafting/DraftLinearDimension.h"
#include "horizon/drafting/DraftText.h"
#include "horizon/drafting/SketchPlane.h"
#include "horizon/fileio/AssemblySheet.h"
#include "horizon/fileio/DrawingDocumentIO.h"
#include "horizon/fileio/DrawingExport.h"
#include "horizon/fileio/DxfFormat.h"
#include "horizon/fileio/NativeFormat.h"
#include "horizon/fileio/StepFormat.h"
#include "horizon/math/CharConv.h"
#include "horizon/math/Units.h"
#include "horizon/modeling/DrawingProjection.h"
#include "horizon/modeling/DrawingView.h"
#include "horizon/modeling/Naming.h"
#include "horizon/topology/ExactTolerance.h"
#include "horizon/topology/Solid.h"

using hz::doc::Document;
using hz::doc::PrimitiveFeature;
using hz::io::DrawingDocumentIO;
using hz::io::DrawingDocumentSpec;
using hz::io::DrawingViewSpec;
using hz::math::Vec2;
using hz::math::Vec3;
using hz::model::Drawing;
using hz::model::DrawingView;
using hz::model::ProjectedEdge;
using hz::model::StandardView;

namespace {

// What sheets called the lines they drew of cylinder() where it turns from the viewer: written down
// from what the code before this change drew at 1:1 and at 2:1. In the front view's left; in the
// right view's right, and in the isometric one's.
const std::string kLeftAtOne = "primitive_1/side/line:78/of:157/at:0";
const std::string kLeftAtTwo = "primitive_1/side/line:111/of:222/at:4";
const std::string kRightViewAtOne = "primitive_1/side/line:38/of:157/at:0";
const std::string kIsometricAtOne = "primitive_1/side/line:58/of:157/at:0";
/// Of a hole of radius 3, its side to the left in the front view.
const std::string kHoleSide = "hole_1/wall/line:19/of:38/at:0";
/// In the front view's right, where the cylinder has its seam.
const std::string kSeam = "primitive_1/side/seam:1";

/// A file in a folder of its own under the temporary one, gone with it.
class TempFolder {
public:
    explicit TempFolder(const std::string& name)
        : m_path(std::filesystem::temp_directory_path() / ("hz_drawing_exact_" + name)) {
        std::filesystem::remove_all(m_path);
        std::filesystem::create_directories(m_path);
    }
    ~TempFolder() {
        std::error_code ignored;
        std::filesystem::remove_all(m_path, ignored);
    }
    TempFolder(const TempFolder&) = delete;
    TempFolder& operator=(const TempFolder&) = delete;
    std::string file(const std::string& name) const { return (m_path / name).string(); }

private:
    std::filesystem::path m_path;
};

/// A cylinder primitive of radius 50 and height 40 standing on the origin along +z, which
/// a build that made it of facets had @p segments of round it (45: its outline at -x falls in the
/// middle of one).
std::unique_ptr<PrimitiveFeature> cylinder(int segments = 45) {
    auto feature = PrimitiveFeature::makeCylinder(50.0, 40.0);
    feature->restoreFeatureID("primitive_1");
    EXPECT_TRUE(feature->setParameter("segments", segments));
    return feature;
}

/// Adds to @p part an import over the middle of that cylinder, a body of its own.
void addStump(Document& part) {
    auto stump = hz::in_facets::importedFlat(Vec3(-3.5, -5.5, 50.0));
    ASSERT_NE(stump, nullptr);
    stump->restoreFeatureID("stump");
    part.featureTree().addFeature(std::move(stump));
}

/// A part of @p features, built, saved at @p path.
void savePart(const std::string& path, Document& part) {
    part.setType(hz::doc::DocumentType::Part);
    ASSERT_TRUE(part.rebuildModel()) << part.lastBuildMessage();
    ASSERT_TRUE(hz::io::NativeFormat::save(path, part));
}

/// Has the sheet at @p path say that its part was of format @p format when it was saved.
void setPartFormat(const std::string& path, int format) {
    std::string text;
    {
        std::ifstream in(path);
        text.assign(std::istreambuf_iterator<char>(in), {});
    }
    const std::string key = "\"partFormat\":";
    const std::size_t at = text.find(key);
    ASSERT_NE(at, std::string::npos);
    const std::size_t end = text.find_first_of(",}\n", at);
    text.replace(at, end - at, key + std::to_string(format));
    std::ofstream(path) << text;
}

/// The sheet @p spec describes, of the part at @p partPath, saved beside it and read back as a
/// drawing document is opened (DrawingDocumentIO::load).
Drawing loadSheet(const TempFolder& folder, const std::string& partPath, DrawingDocumentSpec spec) {
    spec.partPath = partPath;
    const std::string sheet = folder.file("sheet.hzdwg");
    EXPECT_TRUE(DrawingDocumentIO::save(sheet, spec));
    DrawingDocumentSpec read;
    Drawing drawing;
    std::string error;
    EXPECT_TRUE(DrawingDocumentIO::load(sheet, read, drawing, &error)) << error;
    return drawing;
}

/// What the sheet @p spec describes, of the part at @p partPath, says it did not draw when it is
/// opened (DrawingDocumentSpec::notDrawn).
std::vector<std::string> notDrawnOn(const TempFolder& folder, const std::string& partPath,
                                    DrawingDocumentSpec spec) {
    spec.partPath = partPath;
    const std::string sheet = folder.file("said.hzdwg");
    EXPECT_TRUE(DrawingDocumentIO::save(sheet, spec));
    DrawingDocumentSpec read;
    Drawing drawing;
    std::string error;
    EXPECT_TRUE(DrawingDocumentIO::load(sheet, read, drawing, &error)) << error;
    return read.notDrawn;
}

/// A sheet laid out anew, its four standard views at @p scale (0: the largest that fits).
DrawingDocumentSpec standardSheet(double scale) {
    DrawingDocumentSpec spec;
    spec.scale = scale;
    return spec;
}

const DrawingView& viewOf(const Drawing& drawing, StandardView kind) {
    for (const DrawingView& v : drawing.views) {
        if (v.role == hz::model::ViewRole::Projection && v.kind == kind) return v;
    }
    ADD_FAILURE() << "no view " << static_cast<int>(kind);
    return drawing.views.front();
}

/// The lines @p view shows of outlines, each a round face's.
std::vector<const ProjectedEdge*> outlinesOf(const DrawingView& view) {
    std::vector<const ProjectedEdge*> outlines;
    for (const ProjectedEdge& e : view.edges) {
        if (e.kind == ProjectedEdge::Kind::Silhouette) outlines.push_back(&e);
    }
    return outlines;
}

/// The name of the outline that @p view shows upright at @p x.
std::string outlineAt(const DrawingView& view, double x) {
    for (const ProjectedEdge* e : outlinesOf(view)) {
        if (std::abs(e->a.x - x) < 1e-9 && std::abs(e->b.x - x) < 1e-9) return e->sourceEdge.tag();
    }
    ADD_FAILURE() << "no outline at " << x;
    return {};
}

/// A length on @p edge.
hz::io::DrawingDimensionSpec lengthOn(const std::string& edge) {
    return {edge, hz::io::DrawingDimensionSpec::Kind::Length};
}

/// The view of @p kind among @p views.
DrawingViewSpec& specOf(std::vector<DrawingViewSpec>& views, StandardView kind) {
    const auto found = std::find_if(views.begin(), views.end(), [kind](const DrawingViewSpec& v) {
        return v.role == hz::model::ViewRole::Projection && v.kind == kind;
    });
    EXPECT_NE(found, views.end());
    return *found;
}

/// What of the texts on @p drawing's sheet is on the dimensions' layer.
std::vector<std::string> dimensionTexts(const Drawing& drawing, int precision) {
    Document sheet;
    hz::draft::DimensionStyle style = sheet.draftDocument().dimensionStyle();
    style.precision = precision;
    sheet.draftDocument().setDimensionStyle(style);
    hz::io::DrawingExport::populate(sheet, drawing);
    std::vector<std::string> texts;
    for (const auto& entity : sheet.draftDocument().entities()) {
        if (entity->layer() != "Dimensions") continue;
        if (const auto* text = dynamic_cast<const hz::draft::DraftText*>(entity.get())) {
            texts.push_back(text->text());
        } else if (const auto* length =
                       dynamic_cast<const hz::draft::DraftLinearDimension*>(entity.get())) {
            texts.push_back(length->displayText(style));
        }
    }
    return texts;
}

}  // namespace

// A cylinder of radius 50: each upright view has one line on each side, at x = +-50 to the last
// digit, and the top view one circle for the two rims, the other marked as under it. Drawn from
// facets the outline lay 0.12 mm inside, and from a copy cut for the sheet 0.01 mm.
TEST(DrawingExact, ACylindersOutlineIsWhereItTurnsFromTheViewer) {
    const TempFolder folder("silhouette");
    Document part;
    part.featureTree().addFeature(cylinder());
    savePart(folder.file("cylinder.hzpart"), part);
    ASSERT_NE(part.solid(), nullptr);

    const Drawing drawing = loadSheet(folder, folder.file("cylinder.hzpart"), standardSheet(1.0));
    ASSERT_EQ(drawing.views.size(), 4u);
    for (const StandardView kind : {StandardView::Front, StandardView::Right}) {
        SCOPED_TRACE(static_cast<int>(kind));
        const DrawingView& view = viewOf(drawing, kind);
        EXPECT_DOUBLE_EQ(view.scale, 1.0);
        ASSERT_EQ(outlinesOf(view).size(), 2u);
        EXPECT_NE(outlineAt(view, 50.0), outlineAt(view, -50.0));
        for (const ProjectedEdge* e : outlinesOf(view)) {
            EXPECT_EQ(e->curve, nullptr);
            EXPECT_NEAR(e->length(), 40.0, 1e-9);
        }
    }
    int circles = 0;
    for (const ProjectedEdge& e : viewOf(drawing, StandardView::Top).edges) {
        const auto round = e.round();
        ASSERT_TRUE(round && round->whole) << e.sourceEdge.tag();
        EXPECT_NEAR(round->radius, 50.0, 1e-9);
        EXPECT_NEAR(round->centre.length(), 0.0, 1e-9);
        if (!e.covered) ++circles;
    }
    EXPECT_EQ(circles, 1);
}

// A sheet's scale says how large its lines are drawn, and no more: at 200:1 a view has the lines it
// has at 1:1, the same to the last bit.
TEST(DrawingExact, AChangeOfScaleChangesNoLine) {
    const TempFolder folder("scale");
    Document part;
    part.featureTree().addFeature(cylinder());
    savePart(folder.file("cylinder.hzpart"), part);

    const Drawing atOne = loadSheet(folder, folder.file("cylinder.hzpart"), standardSheet(1.0));
    DrawingDocumentSpec spec;
    spec.views = DrawingDocumentIO::viewsOf(atOne);
    for (DrawingViewSpec& v : spec.views) v.scale = 200.0;
    const Drawing larger = loadSheet(folder, folder.file("cylinder.hzpart"), spec);
    ASSERT_EQ(larger.views.size(), atOne.views.size());
    for (std::size_t i = 0; i < atOne.views.size(); ++i) {
        SCOPED_TRACE(i);
        EXPECT_DOUBLE_EQ(larger.views[i].scale, 200.0);
        const auto& was = atOne.views[i].edges;
        const auto& is = larger.views[i].edges;
        ASSERT_EQ(is.size(), was.size());
        for (std::size_t k = 0; k < is.size(); ++k) {
            EXPECT_EQ(is[k].sourceEdge, was[k].sourceEdge);
            EXPECT_EQ(is[k].visibility, was[k].visibility);
            EXPECT_EQ((is[k].a - was[k].a).length() + (is[k].b - was[k].b).length(), 0.0);
            EXPECT_EQ(is[k].length(), was[k].length());
        }
    }
}

// A thin plate of forty holes: its top view is a rectangle and forty circles, and that is what its
// DXF has, not chords.
TEST(DrawingExact, ADxfOfAPlateHasItsHolesAsCircles) {
    const auto plate = hz::view_cases::plate(6.0);
    DrawingDocumentSpec spec;
    DrawingViewSpec top;
    top.kind = StandardView::Top;
    top.projection = hz::model::DrawingProjection::standardView(StandardView::Top);
    top.placement = {50.0, 50.0};
    spec.views.push_back(top);
    const Drawing drawing = DrawingDocumentIO::build(*plate, spec);

    const TempFolder folder("plate");
    ASSERT_TRUE(hz::io::DrawingExport::toDxf(folder.file("plate.dxf"), drawing));
    Document read;
    ASSERT_TRUE(hz::io::DxfFormat::load(folder.file("plate.dxf"), read));
    int circles = 0, lines = 0, others = 0;
    for (const auto& entity : read.draftDocument().entities()) {
        if (entity->layer() != "Visible") continue;
        if (const auto* circle = dynamic_cast<const hz::draft::DraftCircle*>(entity.get())) {
            EXPECT_NEAR(circle->radius(), 4.0, 1e-9);
            ++circles;
        } else if (dynamic_cast<const hz::draft::DraftLine*>(entity.get()) != nullptr) {
            ++lines;
        } else {
            ++others;
        }
    }
    EXPECT_EQ(circles, 40);
    EXPECT_EQ(lines, 4);
    EXPECT_EQ(others, 0);
}

// Stage 5: what a Boolean made is drawn from its exact faces. Two blocks joined side by side have
// one top, one front and one bottom: no view has a line where they met, and an edge of the two is
// one line, end to end, where the facets drew the join.
TEST(DrawingExact, AFlushFaceHasNoLine) {
    const TempFolder folder("flush");
    Document part;
    part.featureTree().addFeature(PrimitiveFeature::makeBox(30, 20, 10));
    auto beside = PrimitiveFeature::makeBox(30, 20, 10);
    ASSERT_TRUE(beside->setVector("basePoint", Vec3(30, 0, 0)));
    beside->setOperation(hz::doc::BodyOperation::Join);
    part.featureTree().addFeature(std::move(beside));
    savePart(folder.file("joined.hzpart"), part);
    ASSERT_NE(part.solid(), nullptr) << part.partNote();
    EXPECT_EQ(part.solid()->faceCount(), 6u);

    const Drawing drawing = loadSheet(folder, folder.file("joined.hzpart"), standardSheet(1.0));
    ASSERT_EQ(drawing.views.size(), 4u);
    for (const StandardView kind : {StandardView::Front, StandardView::Top}) {
        SCOPED_TRACE(static_cast<int>(kind));
        const DrawingView& view = viewOf(drawing, kind);
        double longest = 0.0;
        for (const ProjectedEdge& e : view.edges) {
            longest = std::max(longest, (e.b - e.a).length());
            const bool atTheJoin = std::abs(e.a.x - 30.0) < 1e-6 || std::abs(e.b.x - 30.0) < 1e-6;
            EXPECT_FALSE(atTheJoin) << e.sourceEdge.tag();
        }
        EXPECT_NEAR(longest, 60.0, 1e-9);
    }
    std::set<std::string> edges;
    for (const ProjectedEdge& e : viewOf(drawing, StandardView::Isometric).edges) {
        edges.insert(e.sourceEdge.tag());
    }
    EXPECT_EQ(edges.size(), 12u) << "a block's";
}

// An assembly's sheet is drawn from its components' exact parts: a cylinder's outlines are at its
// radius for each component, one in a subassembly and a mirrored one too.
TEST(DrawingExact, ComponentsAreDrawnExactly) {
    using hz::doc::AssemblyDocument;
    using hz::doc::ComponentInstance;
    const auto part = std::make_shared<Document>();
    part->setType(hz::doc::DocumentType::Part);
    part->featureTree().addFeature(cylinder());
    ASSERT_TRUE(part->rebuildModel()) << part->lastBuildMessage();
    const auto at = [](const std::shared_ptr<Document>& of, double x) {
        ComponentInstance c;
        c.name = "at" + std::to_string(static_cast<int>(x));
        c.resolvedPart = of;
        c.state = hz::doc::ComponentState::Resolved;
        c.transform = hz::math::Mat4::translation(Vec3(x, 0, 0));
        return c;
    };
    const auto inner = std::make_shared<AssemblyDocument>();
    inner->addComponent(at(part, 0.0));
    AssemblyDocument assembly;
    const std::uint64_t one = assembly.addComponent(at(part, 0.0));
    ComponentInstance mirrored = at(part, 200.0);
    mirrored.mirrored = true;
    const std::uint64_t image = assembly.addComponent(mirrored);
    ComponentInstance subassembly = at(nullptr, 400.0);
    subassembly.resolvedAssembly = inner;
    subassembly.assemblySolid =
        inner->drawingSolid([](const ComponentInstance& c) { return c.ownSolid(); });
    const std::uint64_t sub = assembly.addComponent(subassembly);

    hz::io::AssemblySheet sheet;
    EXPECT_TRUE(sheet.empty());
    for (const ComponentInstance& c : assembly.components()) {
        if (c.resolvedPart) {
            sheet.place(c, *c.resolvedPart);
        } else {
            EXPECT_TRUE(sheet.placeSubassembly(c));
        }
    }
    const auto bodies = sheet.bodies();
    ASSERT_EQ(bodies.size(), 3u) << "one of each component's";
    const auto front = hz::model::DrawingGenerator::makeView(
        hz::model::DrawnBodies({bodies[0].get(), bodies[1].get(), bodies[2].get()}),
        StandardView::Front);
    EXPECT_EQ(front.problem, "");
    for (const double centre : {0.0, 200.0, 400.0}) {
        SCOPED_TRACE(centre);
        EXPECT_NE(outlineAt(front, centre - 50.0), outlineAt(front, centre + 50.0));
    }
    // Named after its components.
    for (const std::uint64_t id : {one, image, sub}) {
        const std::string within =
            id == sub ? AssemblyDocument::namePrefix(inner->components().front().id) : "";
        const std::string rim =
            AssemblyDocument::namePrefix(id) + within + "primitive_1/edge:bottom|side";
        EXPECT_TRUE(std::any_of(front.edges.begin(), front.edges.end(), [&](const auto& e) {
            return hz::model::logicalEdge(e.sourceEdge.tag()) == rim;
        })) << id;
    }

    // A sheet of the assembly from before, with the height of the mirrored one and that of the one
    // in the subassembly on lines by their numbers: each is found where its component is.
    DrawingDocumentSpec spec;
    DrawingViewSpec view;
    view.kind = StandardView::Front;
    view.projection = hz::model::DrawingProjection::standardView(StandardView::Front);
    const std::string onImage = AssemblyDocument::namePrefix(image);
    const std::string onSub = AssemblyDocument::namePrefix(sub) +
                              AssemblyDocument::namePrefix(inner->components().front().id);
    view.dimensions = {lengthOn(onImage + kLeftAtOne), lengthOn(onSub + kLeftAtOne)};
    spec.views.push_back(view);
    DrawingDocumentIO::readFormerLines(
        spec, hz::model::DrawnBodies({bodies[0].get(), bodies[1].get(), bodies[2].get()}));
    // The mirror turns the cylinder's -x side to its right.
    EXPECT_EQ(spec.views[0].dimensions[0].edge, outlineAt(front, 250.0));
    EXPECT_EQ(spec.views[0].dimensions[1].edge, outlineAt(front, 350.0));
}

// A radius dimension on the rim reads the circle that it is.
TEST(DrawingExact, ARadiusDimensionIsExact) {
    const TempFolder folder("radius");
    Document part;
    part.featureTree().addFeature(cylinder());
    savePart(folder.file("cylinder.hzpart"), part);

    DrawingDocumentSpec spec;
    spec.views = DrawingDocumentIO::viewsOf(
        loadSheet(folder, folder.file("cylinder.hzpart"), standardSheet(1.0)));
    std::size_t top = 0;
    for (std::size_t i = 0; i < spec.views.size(); ++i) {
        if (spec.views[i].kind == StandardView::Top) top = i;
    }
    spec.views[top].dimensions.push_back(
        {"primitive_1/edge:side|top", hz::io::DrawingDimensionSpec::Kind::Radius});
    const Drawing drawing = loadSheet(folder, folder.file("cylinder.hzpart"), spec);
    ASSERT_EQ(drawing.views[top].radialDimensions.size(), 1u);
    EXPECT_NEAR(drawing.views[top].radialDimensions[0].value, 50.0, 1e-9);

    EXPECT_EQ(dimensionTexts(drawing, 3), std::vector<std::string>{"R50.000"});
}

// Ruling 17: a part of an import, a cylinder cut off on a slant (its side a trimmed curved face,
// which the bridge from exact faces refused), and a primitive cylinder beside it is drawn from
// its exact part: the import's faces cut as its own bridge cuts them, the primitive's from their
// exact fields, both within the tolerance. The front view's outlines of both lie within 0.01 mm
// on paper of their cylinders', at the scale the sheet chose.
TEST(DrawingExact, AnImportBesideAPrimitiveIsDrawnFromItsExactFaces) {
    const TempFolder folder("import");
    hz::io::StepReadOptions inMillimetres;
    inMillimetres.unknownLengthUnit = hz::math::LengthUnit::Millimetre;
    auto read = hz::io::StepFormat::fromString(hz::step_text::slantCylinder(10.0, 20.0, 0.3, 0.1),
                                               nullptr, nullptr, inMillimetres);
    ASSERT_EQ(read.size(), 1u) << hz::io::StepFormat::lastError();
    Document part;
    part.featureTree().addFeature(std::make_unique<hz::doc::ImportedBodyFeature>(
        std::shared_ptr<const hz::topo::Solid>(std::move(read.front())), "slant.step"));
    auto pin = PrimitiveFeature::makeCylinder(10.0, 20.0);
    ASSERT_TRUE(pin->setVector("basePoint", Vec3(40.0, 0.0, 0.0)));
    ASSERT_TRUE(pin->setParameter("segments", 45));
    part.featureTree().addFeature(std::move(pin));
    savePart(folder.file("mixed.hzpart"), part);
    ASSERT_NE(part.solid(), nullptr) << part.partNote();

    const auto started = std::chrono::steady_clock::now();
    const Drawing drawing = loadSheet(folder, folder.file("mixed.hzpart"), standardSheet(0.0));
    const double seconds =
        std::chrono::duration<double>(std::chrono::steady_clock::now() - started).count();
    ASSERT_EQ(drawing.views.size(), 4u);
    const DrawingView& front = viewOf(drawing, StandardView::Front);
    RecordProperty("sheetSeconds", std::to_string(seconds));
    RecordProperty("scale", std::to_string(front.scale));
    for (const double centre : {0.0, 40.0}) {
        SCOPED_TRACE(centre);
        EXPECT_NE(outlineAt(front, centre - 10.0), outlineAt(front, centre + 10.0));
    }
}

// A sheet from before kept a cylinder's height by the number of the line that was its outline, in a
// copy cut for the sheet's scale. Read now, it is on the outline that lies there, in each view, at
// either scale, and on the seam's side too; saved, it has that outline's name. An outline seen
// aslant is drawn shorter than it is, and says what it is.
TEST(DrawingExact, ADimensionOnANumberedLineIsReadOntoItsOutline) {
    const TempFolder folder("line");
    const std::string path = folder.file("cylinder.hzpart");
    Document part;
    part.featureTree().addFeature(cylinder());
    savePart(path, part);
    const Drawing plain = loadSheet(folder, path, standardSheet(1.0));

    struct Case {
        StandardView kind;
        std::string line;
        std::string now;
    };
    const DrawingView& front = viewOf(plain, StandardView::Front);
    const DrawingView& right = viewOf(plain, StandardView::Right);
    std::string aslant;
    for (const ProjectedEdge* e : outlinesOf(viewOf(plain, StandardView::Isometric))) {
        if (e->a.x > 0.0) aslant = e->sourceEdge.tag();
    }
    const std::vector<Case> cases{{StandardView::Front, kLeftAtOne, outlineAt(front, -50.0)},
                                  {StandardView::Front, kLeftAtTwo, outlineAt(front, -50.0)},
                                  {StandardView::Front, kSeam, outlineAt(front, 50.0)},
                                  {StandardView::Right, kRightViewAtOne, outlineAt(right, 50.0)},
                                  {StandardView::Isometric, kIsometricAtOne, aslant}};
    for (const Case& c : cases) {
        SCOPED_TRACE(c.line);
        DrawingDocumentSpec spec;
        spec.partPath = path;
        spec.views = DrawingDocumentIO::viewsOf(plain);
        specOf(spec.views, c.kind).dimensions.push_back(lengthOn(c.line));
        specOf(spec.views, c.kind).datums.push_back({c.line, "A"});
        const std::string sheet = folder.file("old.hzdwg");
        ASSERT_TRUE(DrawingDocumentIO::save(sheet, spec));
        for (const int partFormat : {36, 35}) {
            SCOPED_TRACE(partFormat);
            setPartFormat(sheet, partFormat);
            DrawingDocumentSpec read;
            Drawing drawing;
            std::string error;
            ASSERT_TRUE(DrawingDocumentIO::load(sheet, read, drawing, &error)) << error;
            EXPECT_EQ(read.notDrawn, std::vector<std::string>{});
            ASSERT_EQ(specOf(read.views, c.kind).dimensions.size(), 1u);
            EXPECT_EQ(specOf(read.views, c.kind).dimensions[0].edge, c.now)
                << "as it is saved next";
            EXPECT_EQ(specOf(read.views, c.kind).datums[0].edge, c.now);
            const DrawingView& view = viewOf(drawing, c.kind);
            ASSERT_EQ(view.dimensions.size(), 1u);
            EXPECT_NEAR(view.dimensions[0].value, 40.0, 1e-9);
            EXPECT_EQ(dimensionTexts(drawing, 3), std::vector<std::string>{"40.000"});
        }
    }
}

// So is what else is kept by such a line: a ball's datum, on a chord of its outline or on its seam,
// which ends at the poles; and a hole's callout, on the side of the hole.
TEST(DrawingExact, WhatElseIsOnANumberedLineIsReadOntoItsOutline) {
    const TempFolder folder("else");
    const std::string path = folder.file("ball.hzpart");
    Document part;
    auto ball = PrimitiveFeature::makeSphere(50.0);
    ball->restoreFeatureID("ball");
    part.featureTree().addFeature(std::move(ball));
    savePart(path, part);
    const auto openedWith = [&](const std::string& partPath, const DrawingViewSpec& view) {
        DrawingDocumentSpec spec;
        spec.partPath = partPath;
        spec.views.push_back(view);
        const std::string sheet = folder.file("old.hzdwg");
        EXPECT_TRUE(DrawingDocumentIO::save(sheet, spec));
        DrawingDocumentSpec read;
        Drawing drawing;
        std::string error;
        EXPECT_TRUE(DrawingDocumentIO::load(sheet, read, drawing, &error)) << error;
        EXPECT_EQ(read.notDrawn, std::vector<std::string>{});
        return read.views.at(0);
    };
    DrawingViewSpec front;
    front.projection = hz::model::DrawingProjection::standardView(StandardView::Front);
    for (const char* line : {"ball/band/line:12126/of:24727/at:0", "ball/band/seam:961"}) {
        SCOPED_TRACE(line);
        front.datums = {{line, "A"}};
        const DrawingViewSpec read = openedWith(path, front);
        ASSERT_EQ(read.datums.size(), 1u);
        EXPECT_EQ(read.datums[0].edge.rfind("ball/band/outline:", 0), 0u) << read.datums[0].edge;
    }

    // A hole of radius 3 through a plate 5 thick, seen from the front: its sides are 3 to the left
    // and to the right of its axis, x = 10.
    Document drilled;
    auto block = PrimitiveFeature::makeBox(40.0, 20.0, 5.0);
    block->restoreFeatureID("plate");
    drilled.featureTree().addFeature(std::move(block));
    auto hole = hz::doc::HoleFeature::make("plate/top", {10, 10, 5}, 6.0, 5.0);
    ASSERT_NE(hole, nullptr);
    hole->restoreFeatureID("hole_1");
    drilled.featureTree().addFeature(std::move(hole));
    const std::string platePath = folder.file("plate.hzpart");
    savePart(platePath, drilled);
    ASSERT_NE(drilled.solid(), nullptr) << drilled.partNote();
    front.datums.clear();
    front.holeCallouts = {kHoleSide};
    const DrawingViewSpec read = openedWith(platePath, front);
    ASSERT_EQ(read.holeCallouts.size(), 1u);
    EXPECT_EQ(read.holeCallouts[0].rfind("hole_1/wall/outline:", 0), 0u) << read.holeCallouts[0];
}

// Where the face has no outline in the view now, the dimension stays off and is said, with its
// face. It does too where the face's outlines there are not as long as each other: which of them
// it was on the number does not say, and the length would be another.
TEST(DrawingExact, ANumberedLineWithNoOutlineThereIsSaid) {
    const TempFolder folder("nowhere");
    const std::string path = folder.file("cylinder.hzpart");
    Document part;
    part.featureTree().addFeature(cylinder());
    savePart(path, part);
    const auto saidOf = [&folder](const std::string& of, StandardView kind) {
        const Drawing plain = loadSheet(folder, of, standardSheet(1.0));
        DrawingDocumentSpec spec;
        spec.views = DrawingDocumentIO::viewsOf(plain);
        specOf(spec.views, kind).dimensions.push_back(lengthOn(kLeftAtOne));
        const Drawing drawn = loadSheet(folder, of, spec);
        EXPECT_TRUE(viewOf(drawn, kind).dimensions.empty());
        return notDrawnOn(folder, of, spec);
    };
    const std::string nowhere =
        ": a length on an outline of primitive_1/side that is not there now: place it again";
    EXPECT_EQ(saidOf(path, StandardView::Top), std::vector<std::string>{"view 2" + nowhere});

    // Its top cut off on a slant: 40 high on its left, and 20 on its right.
    Document slanted;
    slanted.featureTree().addFeature(cylinder());
    auto wedge = PrimitiveFeature::makeBox(200.0, 200.0, 100.0);
    ASSERT_TRUE(wedge->setVector("basePoint", Vec3(-50.0, -100.0, 40.0)));
    ASSERT_TRUE(wedge->setVector("axisDirection", Vec3(20.0, 0.0, 100.0)));
    wedge->setOperation(hz::doc::BodyOperation::Cut);
    slanted.featureTree().addFeature(std::move(wedge));
    const std::string slantedPath = folder.file("slanted.hzpart");
    savePart(slantedPath, slanted);
    EXPECT_EQ(saidOf(slantedPath, StandardView::Front),
              std::vector<std::string>{"view 1" + nowhere});
}

// The number tells which side of its face a line was on: it says so of as many lines as there were,
// and the lines of an older one are taken to be 32, the second of them the seam. Where there cannot
// have been so many, the length is on one of the two, for they are the same.
TEST(DrawingExact, ANumberedLinesNumberTellsItsSide) {
    const TempFolder folder("side");
    const std::string path = folder.file("cylinder.hzpart");
    Document part;
    part.featureTree().addFeature(cylinder());
    savePart(path, part);
    const Drawing plain = loadSheet(folder, path, standardSheet(1.0));
    const DrawingView& front = viewOf(plain, StandardView::Front);
    const std::string left = outlineAt(front, -50.0);
    const std::string right = outlineAt(front, 50.0);
    const std::string side = "primitive_1/side";
    for (const auto& [line, now] :
         std::vector<std::pair<std::string, std::string>>{{"/line:3/of:157/at:0", right},
                                                          {"/line:60/of:157/at:0", left},
                                                          {"/line:150/of:157/at:0", right},
                                                          {"/seam:0", right},
                                                          {"/seam:1", right},
                                                          {"/seam:16", left},
                                                          {"/seam:31", right},
                                                          {"/seam:40", ""}}) {
        SCOPED_TRACE(line);
        DrawingDocumentSpec spec;
        spec.views = DrawingDocumentIO::viewsOf(plain);
        specOf(spec.views, StandardView::Front).dimensions.push_back(lengthOn(side + line));
        const Drawing drawing = loadSheet(folder, path, spec);
        const DrawingView& view = viewOf(drawing, StandardView::Front);
        ASSERT_EQ(view.dimensions.size(), 1u);
        EXPECT_NEAR(view.dimensions[0].value, 40.0, 1e-9);
        const std::string on = view.dimensions[0].edge.tag();
        EXPECT_TRUE(now.empty() ? on == left || on == right : on == now) << on;
    }
    // Of a face cut into another count of facets: it was of another size, or had something cut out
    // of it, and how long the line was is not known. Nor of what no sheet wrote.
    for (const char* line :
         {"/line:78/of:140/at:0", "/line:78/of:157/at:4", "/line:999/of:157/at:0",
          "/line:78/of:157/at:999999999999", "/line:78", "/line:78/of:157"}) {
        SCOPED_TRACE(line);
        DrawingDocumentSpec spec;
        spec.views = DrawingDocumentIO::viewsOf(plain);
        specOf(spec.views, StandardView::Front).dimensions.push_back(lengthOn(side + line));
        const Drawing drawing = loadSheet(folder, path, spec);
        EXPECT_TRUE(viewOf(drawing, StandardView::Front).dimensions.empty());
    }
}

// Something cut out of a round face makes some of the lines along it shorter than others: a length
// on one of them is not carried over, for which of them it was on is not to be told, and the face's
// outlines may be longer. A face that goes part of the way round, with nothing cut out of it, has
// lines of one length.
TEST(DrawingExact, ALengthOnAFaceWithSomethingCutOutOfItIsSaid) {
    const TempFolder folder("cut");
    const auto shaftCutBy = [&folder](const char* name, const Vec3& size, const Vec3& at) {
        Document part;
        auto shaft = PrimitiveFeature::makeCylinder(10.0, 40.0);
        shaft->restoreFeatureID("shaft");
        part.featureTree().addFeature(std::move(shaft));
        auto cut = PrimitiveFeature::makeBox(size.x, size.y, size.z);
        EXPECT_TRUE(cut->setVector("basePoint", at));
        cut->setOperation(hz::doc::BodyOperation::Cut);
        part.featureTree().addFeature(std::move(cut));
        const std::string path = folder.file(std::string(name) + ".hzpart");
        savePart(path, part);
        return path;
    };
    const auto lengthsOf = [&folder](const std::string& path, StandardView kind,
                                     const std::string& line) {
        const Drawing plain = loadSheet(folder, path, standardSheet(1.0));
        DrawingDocumentSpec spec;
        spec.views = DrawingDocumentIO::viewsOf(plain);
        specOf(spec.views, kind).dimensions.push_back(lengthOn(line));
        const Drawing drawing = loadSheet(folder, path, spec);
        std::vector<double> lengths;
        for (const auto& d : viewOf(drawing, kind).dimensions) lengths.push_back(d.value);
        return lengths;
    };
    // A keyway 20 long in the side of a shaft 40 long: this line was 10, at the end of it.
    const std::string keyed = shaftCutBy("keyed", Vec3(20, 4, 20), Vec3(6, -2, 10));
    EXPECT_EQ(lengthsOf(keyed, StandardView::Front, "shaft/side/line:45/of:94/at:0"),
              std::vector<double>{});
    // A quarter of it cut away from end to end: every line is as long as the shaft.
    const std::string quartered = shaftCutBy("quartered", Vec3(20, 20, 40), Vec3(0, 2, 0));
    const std::vector<double> whole =
        lengthsOf(quartered, StandardView::Front, "shaft/side/line:17/of:55/at:0");
    ASSERT_EQ(whole.size(), 1u);
    EXPECT_NEAR(whole[0], 40.0, 1e-9);
}

// A section is the part cut by its plane: the cylinder cut across at half its height is a circle,
// hatched across, each line of the hatch from rim to rim.
TEST(DrawingExact, ASectionIsCutFromTheExactFaces) {
    const TempFolder folder("section");
    Document part;
    part.featureTree().addFeature(cylinder());
    savePart(folder.file("cylinder.hzpart"), part);

    DrawingDocumentSpec spec;
    spec.views = DrawingDocumentIO::viewsOf(
        loadSheet(folder, folder.file("cylinder.hzpart"), standardSheet(1.0)));
    DrawingViewSpec section;
    section.role = hz::model::ViewRole::Section;
    section.label = "A";
    section.source = 0;
    section.projection.origin = Vec3(0, 0, 20);
    section.projection.dir = Vec3(0, 0, -1);
    section.projection.up = Vec3(0, 1, 0);
    section.placement = {300, 200};
    spec.views.push_back(section);

    const Drawing drawing = loadSheet(folder, folder.file("cylinder.hzpart"), spec);
    ASSERT_EQ(drawing.views.size(), 5u);
    const DrawingView& view = drawing.views[4];
    int cut = 0;
    for (const ProjectedEdge& e : view.edges) {
        if (!e.onCut) continue;
        const auto round = e.round();
        ASSERT_TRUE(round && round->whole);
        EXPECT_NEAR(round->radius, 50.0, 1e-9);
        ++cut;
    }
    EXPECT_EQ(cut, 1);
    EXPECT_GT(view.sectionHatch.size(), 20u);
    for (const auto& [a, b] : view.sectionHatch) {
        EXPECT_NEAR(a.length(), 50.0, 1e-9);
        EXPECT_NEAR(b.length(), 50.0, 1e-9);
    }
}

// A round body whose import could not be read exactly is in flat faces, and a sheet draws it by
// those: its rims by their chords, and of the lines between the flats only its two outlines, since
// they stand for one round side. A section across it is what the flats enclose.
TEST(DrawingExact, AnImportInFlatFacesIsDrawnWithoutTheLinesBetweenThem) {
    const TempFolder folder("flats");
    const std::string path = folder.file("flats.hzpart");
    Document part;
    auto cylinder = hz::in_facets::importedCylinder();
    ASSERT_NE(cylinder, nullptr);
    part.featureTree().addFeature(std::move(cylinder));
    savePart(path, part);
    ASSERT_NE(part.solid(), nullptr) << part.partNote();
    const auto flats = part.solid()->faceCount() - 2;

    DrawingDocumentSpec spec;
    spec.views = DrawingDocumentIO::viewsOf(loadSheet(folder, path, standardSheet(10.0)));
    DrawingViewSpec section;
    section.role = hz::model::ViewRole::Section;
    section.label = "A";
    section.source = 0;
    section.projection.origin = Vec3(0, 0, 1);
    section.projection.dir = Vec3(0, 0, -1);
    section.projection.up = Vec3(0, 1, 0);
    section.placement = {300, 200};
    section.scale = 10.0;
    spec.views.push_back(section);
    const Drawing drawing = loadSheet(folder, path, spec);
    ASSERT_EQ(drawing.views.size(), 5u);

    std::vector<double> upright;
    for (const ProjectedEdge& e : viewOf(drawing, StandardView::Front).edges) {
        EXPECT_EQ(e.curve, nullptr);
        if (std::abs(e.a.x - e.b.x) < 1e-9 && !e.covered) upright.push_back(e.a.x);
    }
    std::sort(upright.begin(), upright.end());
    ASSERT_EQ(upright.size(), 2u) << "its left and its right";
    EXPECT_NEAR(upright[0], -1.0, 5e-3);
    EXPECT_NEAR(upright[1], 1.0, 5e-3);
    std::size_t seen = 0;
    for (const ProjectedEdge& e : viewOf(drawing, StandardView::Top).edges) {
        if (e.visibility == ProjectedEdge::Visibility::Visible) ++seen;
        EXPECT_NEAR(e.a.length(), 1.0, 1e-9);
        EXPECT_NEAR(e.b.length(), 1.0, 1e-9);
    }
    EXPECT_EQ(seen, flats) << "its rim, a line to a flat";
    std::size_t cut = 0;
    for (const ProjectedEdge& e : drawing.views[4].edges) cut += e.onCut ? 1 : 0;
    EXPECT_EQ(cut, flats);
    EXPECT_GT(drawing.views[4].sectionHatch.size(), 2u);
    for (const auto& [a, b] : drawing.views[4].sectionHatch) {
        for (const Vec2& end : {a, b}) {
            EXPECT_GT(end.length(), 0.995);
            EXPECT_LT(end.length(), 1.0 + 1e-9);
        }
    }
}

// A dimension on a cylinder's outline, its height, is there at every scale, and after the cylinder
// is made taller and wider: it reads what the part is.
TEST(DrawingExact, ADimensionOnAnOutlineFollowsTheScaleAndTheSize) {
    const TempFolder folder("outline");
    const std::string path = folder.file("cylinder.hzpart");
    Document part;
    part.featureTree().addFeature(cylinder());
    savePart(path, part);

    const Drawing atOne = loadSheet(folder, path, standardSheet(1.0));
    const std::string outline = outlineAt(viewOf(atOne, StandardView::Front), -50.0);
    ASSERT_EQ(outline.rfind("primitive_1/side/outline:", 0), 0u) << outline;
    DrawingDocumentSpec spec;
    spec.views = DrawingDocumentIO::viewsOf(atOne);
    ASSERT_EQ(spec.views[0].kind, StandardView::Front);
    spec.views[0].dimensions.push_back(lengthOn(outline));
    const auto height = [&] {
        EXPECT_EQ(notDrawnOn(folder, path, spec), std::vector<std::string>{});
        const Drawing drawing = loadSheet(folder, path, spec);
        if (drawing.views[0].dimensions.size() != 1u) return 0.0;
        EXPECT_EQ(drawing.views[0].dimensions[0].edge.tag(), outline);
        return drawing.views[0].dimensions[0].value;
    };
    for (const double scale : {1.0, 2.0, 0.1, 7.3}) {
        SCOPED_TRACE(scale);
        for (DrawingViewSpec& v : spec.views) v.scale = scale;
        EXPECT_NEAR(height(), 40.0, 1e-9);
    }
    ASSERT_TRUE(part.featureTree().feature(0)->setParameter("height", 50.0));
    savePart(path, part);
    EXPECT_NEAR(height(), 50.0, 1e-9);
    ASSERT_TRUE(part.featureTree().feature(0)->setParameter("radius", 63.0));
    savePart(path, part);
    EXPECT_NEAR(height(), 50.0, 1e-9);
    EXPECT_EQ(outlineAt(viewOf(loadSheet(folder, path, spec), StandardView::Front), -63.0),
              outline);
}

// A length and a datum on a cylinder's right outline are lost, and said to be, once a cut takes
// that side off. They had moved to the left one, which had taken its number: 25 where it said 40.
TEST(DrawingExact, WhatIsOnAnOutlineThatIsCutOffDoesNotMoveToAnother) {
    const TempFolder folder("cut_off");
    const std::string path = folder.file("cylinder.hzpart");
    Document part;
    part.featureTree().addFeature(cylinder());
    const auto cut = [&part](const char* id, const Vec3& corner, const Vec3& size) {
        auto box = PrimitiveFeature::makeBox(size.x, size.y, size.z);
        box->restoreFeatureID(id);
        EXPECT_TRUE(box->setVector("basePoint", corner));
        box->setOperation(hz::doc::BodyOperation::Cut);
        part.featureTree().addFeature(std::move(box));
    };
    cut("cut_left", {-60, -60, 25}, {30, 120, 30});
    savePart(path, part);
    const Drawing plain = loadSheet(folder, path, standardSheet(1.0));
    const std::string right = outlineAt(viewOf(plain, StandardView::Front), 50.0);
    const std::string left = outlineAt(viewOf(plain, StandardView::Front), -50.0);
    DrawingDocumentSpec spec;
    spec.views = DrawingDocumentIO::viewsOf(plain);
    spec.views[0].dimensions = {lengthOn(right)};
    spec.views[0].datums = {{right, "A"}};
    EXPECT_EQ(notDrawnOn(folder, path, spec), std::vector<std::string>{});
    EXPECT_EQ(dimensionTexts(loadSheet(folder, path, spec), 3), std::vector<std::string>{"40.000"});

    cut("cut_right", {40, -60, -5}, {30, 120, 60});
    savePart(path, part);
    const Drawing drawing = loadSheet(folder, path, spec);
    EXPECT_EQ(outlineAt(viewOf(drawing, StandardView::Front), -50.0), left);
    EXPECT_TRUE(dimensionTexts(drawing, 3).empty());
    EXPECT_EQ(notDrawnOn(folder, path, spec).size(), 2u);
}

// An outline that the view does not show any more is said with its face: a ball has one round it, a
// cylinder two up its sides. A length is only of a straight one, and a radius of a round one.
TEST(DrawingExact, AnOutlineIsMeasuredAsWhatItIs) {
    using Kind = hz::io::DrawingDimensionSpec::Kind;
    const TempFolder folder("measured");
    const std::string path = folder.file("ball.hzpart");
    Document part;
    auto ball = PrimitiveFeature::makeSphere(50.0);
    ball->restoreFeatureID("ball");
    part.featureTree().addFeature(std::move(ball));
    savePart(path, part);
    const Drawing plain = loadSheet(folder, path, standardSheet(1.0));
    const auto outlines = outlinesOf(viewOf(plain, StandardView::Front));
    ASSERT_EQ(outlines.size(), 1u);
    const std::string outline = outlines.front()->sourceEdge.tag();

    DrawingDocumentSpec spec;
    spec.views = DrawingDocumentIO::viewsOf(plain);
    spec.views[0].dimensions = {{outline, Kind::Radius}, {outline, Kind::Diameter}};
    const Drawing drawing = loadSheet(folder, path, spec);
    ASSERT_EQ(drawing.views[0].radialDimensions.size(), 2u);
    EXPECT_NEAR(drawing.views[0].radialDimensions[0].value, 50.0, 1e-9);
    const std::vector<std::string> expected{"R50.000",
                                            "\xE2\x8C\x80"
                                            "100.000"};
    EXPECT_EQ(dimensionTexts(drawing, 3), expected);

    const std::string other = outline.substr(0, outline.rfind(':') + 1) + "7";
    spec.views[0].dimensions = {{outline, Kind::Length}, {other, Kind::Radius}};
    EXPECT_EQ(
        notDrawnOn(folder, path, spec),
        (std::vector<std::string>{
            "view 1: a length on an outline of ball/band that is not there now: place it again",
            "view 1: a radius on an outline of ball/band that is not there now: place it "
            "again"}));
}

// A detail is a piece of its view, its curves cut where its circle crosses them. A length on an
// edge or an outline of which it shows a part is that of the whole, not of what is shown.
TEST(DrawingExact, ADetailShowsAPieceOfItsViewAndMeasuresTheWhole) {
    const TempFolder folder("detail");
    Document part;
    part.featureTree().addFeature(cylinder());
    savePart(folder.file("cylinder.hzpart"), part);
    const Drawing atOne = loadSheet(folder, folder.file("cylinder.hzpart"), standardSheet(1.0));
    const std::string outline = outlineAt(viewOf(atOne, StandardView::Front), -50.0);

    DrawingDocumentSpec spec;
    spec.views = DrawingDocumentIO::viewsOf(atOne);
    DrawingViewSpec detail;
    detail.role = hz::model::ViewRole::Detail;
    detail.label = "B";
    detail.source = 0;
    detail.kind = spec.views[0].kind;
    detail.projection = spec.views[0].projection;
    detail.detailCenter = {-50.0, 20.0};  // on the front view's outline at -x
    detail.detailRadius = 5.0;
    detail.scale = 10.0;
    detail.placement = {300, 200};
    detail.dimensions.push_back(lengthOn(outline));
    spec.views.push_back(detail);
    const Drawing drawing = loadSheet(folder, folder.file("cylinder.hzpart"), spec);
    ASSERT_EQ(drawing.views.size(), 5u);
    const DrawingView& view = drawing.views[4];
    EXPECT_EQ(view.role, hz::model::ViewRole::Detail);
    ASSERT_EQ(view.edges.size(), 1u);
    EXPECT_NEAR(view.edges[0].length(), 10.0, 1e-9);
    ASSERT_EQ(view.dimensions.size(), 1u);
    EXPECT_NEAR(view.dimensions[0].value, 40.0, 1e-9);
    EXPECT_EQ(dimensionTexts(drawing, 3), std::vector<std::string>{"40.000"});
}

// A sheet's file may set its scale just under a million: drawn from facets a ball or a ring was
// then cut into gigabytes of them, or refused. It is drawn like any other.
TEST(DrawingExact, ASheetAtAMillionToOneIsDrawnLikeAnyOther) {
    for (const bool isRing : {true, false}) {
        SCOPED_TRACE(isRing ? "a torus" : "a sphere");
        TempFolder folder("million");
        Document part;
        part.featureTree().addFeature(isRing ? PrimitiveFeature::makeTorus(50.0, 10.0)
                                             : PrimitiveFeature::makeSphere(50.0));
        const std::string partPath = folder.file("part.hzpart");
        savePart(partPath, part);
        ASSERT_NE(part.solid(), nullptr) << part.partNote();
        const auto start = std::chrono::steady_clock::now();
        const Drawing drawing = loadSheet(folder, partPath, standardSheet(999999.0));
        const double seconds =
            std::chrono::duration<double>(std::chrono::steady_clock::now() - start).count();
        ASSERT_EQ(drawing.views.size(), 4u);
        for (const DrawingView& view : drawing.views) {
            EXPECT_DOUBLE_EQ(view.scale, 999999.0);
            EXPECT_EQ(view.problem, "");
            EXPECT_FALSE(view.edges.empty());
        }
#ifdef NDEBUG
        const double bound = 1.0;
#else
        const double bound = 10.0;
#endif
        if (HZ_TIME_LIMITS) {
            EXPECT_LT(seconds, bound * HZ_UNOPTIMIZED_SLOWDOWN);
        }
    }
}

// A sheet calls the part's edges what the part does: a length on a copy of a boss is there still
// after a chamfer elsewhere, and with an import beside, in flat faces.
TEST(DrawingExact, ALengthOnACopyOutlivesAChamferAndAnImportElsewhere) {
    const TempFolder folder("copies");
    Document part;
    part.setType(hz::doc::DocumentType::Part);
    const auto box = [&part](const std::string& id, const Vec3& size, const Vec3& at,
                             hz::doc::BodyOperation operation) {
        auto feature = PrimitiveFeature::makeBox(size.x, size.y, size.z);
        feature->restoreFeatureID(id);
        EXPECT_TRUE(feature->setVector("basePoint", at));
        feature->setOperation(operation);
        part.featureTree().addFeature(std::move(feature));
    };
    box("plate", Vec3(100, 30, 5), Vec3(0, 0, 0), hz::doc::BodyOperation::NewBody);
    box("boss", Vec3(12, 10, 10), Vec3(10, 10, 5), hz::doc::BodyOperation::Join);
    auto row = hz::doc::PatternFeature::makeLinear(Vec3(1, 0, 0), 30.0, 3);
    row->restoreFeatureID("row");
    row->setTargets({"boss"});
    part.featureTree().addFeature(std::move(row));
    const std::string path = folder.file("part.hzpart");
    savePart(path, part);
    ASSERT_NE(part.solid(), nullptr);

    DrawingDocumentSpec spec;
    spec.partPath = path;
    spec.views = DrawingDocumentIO::viewsOf(
        hz::model::DrawingGenerator::sheetLayout(*part.solid(), spec.sheet, spec.titleBlock));
    ASSERT_FALSE(spec.views.empty());
    // Every name the sheet has for an edge between two faces is one the part has.
    for (const DrawingView& view : loadSheet(folder, path, standardSheet(1.0)).views) {
        for (const ProjectedEdge& e : view.edges) {
            const std::string name = hz::model::logicalEdge(e.sourceEdge.tag());
            EXPECT_EQ(hz::model::findEdges(*part.solid(), name).size(), 1u) << name;
        }
    }
    const std::string copy = "boss/edge:front|top/row:2";
    spec.views.front().dimensions.push_back({copy, hz::io::DrawingDimensionSpec::Kind::Length});
    const auto lengthOfCopy = [&copy](const Drawing& drawing) {
        for (const auto& dimension : drawing.views.front().dimensions) {
            if (hz::model::logicalEdge(dimension.edge.tag()) == copy) return dimension.value;
        }
        return 0.0;
    };
    EXPECT_NEAR(lengthOfCopy(loadSheet(folder, path, spec)), 12.0, 1e-9);
    part.featureTree().addFeature(std::make_unique<hz::doc::ChamferFeature>(
        std::vector<hz::topo::TopologyID>{hz::topo::TopologyID::fromTag("plate/edge:left|top")},
        1.0));
    savePart(path, part);
    ASSERT_NE(part.solid(), nullptr);
    EXPECT_NEAR(lengthOfCopy(loadSheet(folder, path, spec)), 12.0, 1e-9);
    addStump(part);
    savePart(path, part);
    EXPECT_NEAR(lengthOfCopy(loadSheet(folder, path, spec)), 12.0, 1e-9);
}
