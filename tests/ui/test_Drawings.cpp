// Drawing sheets (Phase 148): a sheet made from the active part, or from a
// part chosen, shows the part's standard views on paper, seen from above,
// on its own locked layers. It saves as a .hzdwg and opens again, its title
// block and scale are set in forms, and it follows its part when the part
// changes on disk or is saved in its tab.
//
// Views added to it (Phase 149): a section cut through a view, a detail
// clicked on one, a view moved by clicks or removed with those taken from
// it, and all of them kept when the sheet is laid out at another scale.

#include <gtest/gtest.h>

#include <QAction>
#include <QFile>
#include <QLabel>
#include <QMessageBox>
#include <QRegularExpression>
#include <QStatusBar>
#include <QTabBar>
#include <QTemporaryDir>
#include <QTimer>
#include <algorithm>
#include <chrono>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <functional>
#include <nlohmann/json.hpp>
#include <optional>
#include <string>
#include <utility>

#include "UiTestSupport.h"
#include "horizon/document/AssemblyDocument.h"
#include "horizon/document/Document.h"
#include "horizon/document/DocumentManager.h"
#include "horizon/document/FeatureTree.h"
#include "horizon/document/UndoStack.h"
#include "horizon/drafting/DraftCircle.h"
#include "horizon/drafting/DraftDimension.h"
#include "horizon/drafting/DraftLine.h"
#include "horizon/drafting/DraftText.h"
#include "horizon/fileio/DrawingDocumentIO.h"
#include "horizon/fileio/NativeFormat.h"
#include "horizon/math/Mat4.h"
#include "horizon/modeling/DrawingProjection.h"
#include "horizon/modeling/DrawingView.h"
#include "horizon/modeling/PartsList.h"
#include "horizon/ui/MainWindow.h"
#include "horizon/ui/Tool.h"
#include "horizon/ui/ViewportWidget.h"

using hz::math::Vec3;
using hz::test::FilePicker;
using hz::test::FormAnswers;
using hz::test::FormFiller;
using hz::test::ToolDriver;
using hz::ui::MainWindow;

namespace {

void trigger(MainWindow& w, const char* name) {
    auto* action = w.findChild<QAction*>(QString::fromLatin1(name));
    ASSERT_NE(action, nullptr) << name;
    action->trigger();
}

bool waitUntil(const std::function<bool()>& done, int ms) {
    QElapsedTimer clock;
    clock.start();
    while (!done() && clock.elapsed() < ms) {
        QCoreApplication::processEvents(QEventLoop::AllEvents, 20);
    }
    return done();
}

QTabBar* tabBar(MainWindow& w) {
    return w.findChild<QTabBar*>(QStringLiteral("documentTabs"));
}

/// A 40 x 20 block @p depth deep, built and saved at @p path. Saved over
/// one already there, its time moves on, however coarse the clock.
void saveBlock(const QString& path, double depth) {
    const bool existed = QFile::exists(path);
    hz::doc::Document part;
    part.setType(hz::doc::DocumentType::Part);
    part.featureTree().addFeature(hz::doc::PrimitiveFeature::makeBox(40, 20, depth));
    ASSERT_TRUE(part.rebuildModel());
    ASSERT_TRUE(hz::io::NativeFormat::save(path.toStdString(), part));
    if (existed) {
        const std::filesystem::path file(path.toStdString());
        std::filesystem::last_write_time(
            file, std::filesystem::last_write_time(file) + std::chrono::seconds(2));
    }
}

/// What the title block says, one line per text.
QString titleBlockText(const hz::doc::Document& sheet) {
    QStringList lines;
    for (const auto& entity : sheet.draftDocument().entities()) {
        if (entity->layer() != "TitleBlock") continue;
        if (const auto* text = dynamic_cast<const hz::draft::DraftText*>(entity.get())) {
            lines << QString::fromStdString(text->text());
        }
    }
    return lines.join(QLatin1Char('\n'));
}

/// How many entities are on @p layer.
size_t countOn(const hz::doc::Document& sheet, const std::string& layer) {
    const auto& entities = sheet.draftDocument().entities();
    return static_cast<size_t>(std::count_if(entities.begin(), entities.end(),
                                             [&](const auto& e) { return e->layer() == layer; }));
}

/// The extent of what is on @p layer, along x (0) or y (1).
double extentOn(const hz::doc::Document& sheet, const std::string& layer, int axis) {
    double low = 1e300;
    double high = -1e300;
    for (const auto& entity : sheet.draftDocument().entities()) {
        if (entity->layer() != layer) continue;
        const auto box = entity->boundingBox();
        low = std::min(low, axis == 0 ? box.min().x : box.min().y);
        high = std::max(high, axis == 0 ? box.max().x : box.max().y);
    }
    return high > low ? high - low : 0.0;
}

/// Whether the view looks straight down at the paper.
bool seenFromAbove(MainWindow& w) {
    const auto& camera = w.findChild<hz::ui::ViewportWidget*>()->camera();
    const auto d = camera.eye() - camera.target();
    return std::abs(d.x) < 1e-9 && std::abs(d.y) < 1e-9 && d.z > 0.0;
}

/// Open the part at @p path and make a drawing of it: the sheet.
hz::doc::Document* drawingOfOpenPart(MainWindow& w, const QString& path) {
    if (!w.openPath(path)) return nullptr;
    hz::doc::Document* part = w.activeDocument();
    if (!waitUntil([&] { return !w.backgroundWorkRunning(); }, 10000)) return nullptr;
    w.findChild<QAction*>(QStringLiteral("action_new_drawing_from_part"))->trigger();
    return w.activeDocument() != part ? w.activeDocument() : nullptr;
}

}  // namespace

// The active part's drawing: a new, unsaved tab of its views on paper, seen
// from above, on the sheet's own layers, locked, and titled with the part.
TEST(DrawingsTest, ANewDrawingOfTheActivePartShowsItsSheet) {
    QTemporaryDir dir;
    const QString block = dir.filePath(QStringLiteral("block.hzpart"));
    saveBlock(block, 10);
    MainWindow w;
    const int tabsBefore = tabBar(w)->count();
    hz::doc::Document* sheet = drawingOfOpenPart(w, block);
    ASSERT_NE(sheet, nullptr);
    EXPECT_EQ(tabBar(w)->count(), tabsBefore + 2) << "the part's tab, and the sheet's";
    EXPECT_TRUE(tabBar(w)->tabText(tabBar(w)->currentIndex()).startsWith("Drawing of block"));
    EXPECT_EQ(sheet->type(), hz::doc::DocumentType::Drawing);
    EXPECT_TRUE(sheet->isDirty()) << "new, and not saved";
    EXPECT_GT(countOn(*sheet, "Visible"), 0u);
    EXPECT_GT(countOn(*sheet, "Border"), 0u);
    for (const char* layer : {"Visible", "Hidden", "Border", "TitleBlock"}) {
        const auto* props = sheet->layerManager().getLayer(layer);
        ASSERT_NE(props, nullptr) << layer;
        EXPECT_TRUE(props->locked) << layer;
    }
    EXPECT_TRUE(titleBlockText(*sheet).contains(QStringLiteral("block")));
    EXPECT_TRUE(titleBlockText(*sheet).contains(QStringLiteral("SCALE: ")));
    EXPECT_TRUE(seenFromAbove(w));
    const auto& camera = w.findChild<hz::ui::ViewportWidget*>()->camera();
    EXPECT_NEAR(camera.target().x, 420.0 / 2, 1e-6) << "the A3 paper in the middle";
    EXPECT_NEAR(camera.target().y, 297.0 / 2, 1e-6);
}

// The sheet commands work on a sheet, and say so elsewhere.
TEST(DrawingsTest, TheSheetCommandsSayTheyNeedASheet) {
    MainWindow w;
    trigger(w, "action_drawing_scale");
    EXPECT_TRUE(w.statusBar()->currentMessage().contains(QStringLiteral("drawing sheet")))
        << w.statusBar()->currentMessage().toStdString();
}

// Saved as a .hzdwg, closed, and opened again: the same sheet, drawn from
// its part, not modified; opened while open, its tab is shown.
TEST(DrawingsTest, ADrawingSavesAndOpensAgain) {
    QTemporaryDir dir;
    const QString block = dir.filePath(QStringLiteral("block.hzpart"));
    saveBlock(block, 10);
    MainWindow w;
    hz::doc::Document* sheet = drawingOfOpenPart(w, block);
    ASSERT_NE(sheet, nullptr);
    const size_t drawn = countOn(*sheet, "Visible");

    // Named when first saved; the name made a .hzdwg.
    const QString file = dir.filePath(QStringLiteral("block-sheet"));
    {
        FilePicker picker(file);
        trigger(w, "action_save");
    }
    const QString saved = file + QStringLiteral(".hzdwg");
    ASSERT_TRUE(QFile::exists(saved));
    EXPECT_FALSE(sheet->isDirty());
    hz::io::DrawingDocumentSpec spec;
    ASSERT_TRUE(hz::io::DrawingDocumentIO::readSpec(saved.toStdString(), spec));
    EXPECT_TRUE(hz::doc::DocumentManager::samePath(spec.partPath, block.toStdString()));

    emit tabBar(w)->tabCloseRequested(tabBar(w)->currentIndex());
    ASSERT_NE(w.activeDocument(), sheet) << "closed without asking";
    const int tabs = tabBar(w)->count();
    ASSERT_TRUE(w.openPath(saved));
    hz::doc::Document* again = w.activeDocument();
    EXPECT_EQ(tabBar(w)->count(), tabs + 1);
    EXPECT_EQ(tabBar(w)->tabText(tabBar(w)->currentIndex()), QStringLiteral("block-sheet.hzdwg"));
    EXPECT_EQ(countOn(*again, "Visible"), drawn);
    EXPECT_FALSE(again->isDirty());
    EXPECT_TRUE(seenFromAbove(w));

    ASSERT_TRUE(w.openPath(saved));
    EXPECT_EQ(w.activeDocument(), again) << "its tab shown, not a second";
    EXPECT_EQ(tabBar(w)->count(), tabs + 1);
}

// The title block's fields and paper, and the scale, are set in forms; each
// draws the sheet again, modified.
TEST(DrawingsTest, TheTitleBlockAndScaleAreSetInForms) {
    QTemporaryDir dir;
    const QString block = dir.filePath(QStringLiteral("block.hzpart"));
    saveBlock(block, 10);
    MainWindow w;
    hz::doc::Document* sheet = drawingOfOpenPart(w, block);
    ASSERT_NE(sheet, nullptr);
    sheet->setDirty(false);

    {
        FormFiller form(QStringLiteral("Title Block"), FormAnswers()
                                                           .text("title", "Bracket")
                                                           .text("partNumber", "HZ-042")
                                                           .choose("paper", "A4")
                                                           .choose("orientation", "Portrait"));
        trigger(w, "action_drawing_title_block");
        ASSERT_TRUE(form.seen());
    }
    EXPECT_TRUE(titleBlockText(*sheet).contains(QStringLiteral("Bracket")));
    EXPECT_TRUE(titleBlockText(*sheet).contains(QStringLiteral("PART: HZ-042")));
    EXPECT_FALSE(titleBlockText(*sheet).contains(QStringLiteral("block")));
    // A4 portrait, its border 10 mm in from the edges.
    EXPECT_NEAR(extentOn(*sheet, "Border", 0), 210.0 - 20.0, 1e-6);
    EXPECT_NEAR(extentOn(*sheet, "Border", 1), 297.0 - 20.0, 1e-6);
    EXPECT_NEAR(w.findChild<hz::ui::ViewportWidget*>()->camera().target().x, 210.0 / 2, 1e-6)
        << "the new paper in view";
    EXPECT_TRUE(sheet->isDirty());

    {
        FormFiller form(QStringLiteral("Drawing Scale"), FormAnswers().choose("scale", "1:1"));
        trigger(w, "action_drawing_scale");
        ASSERT_TRUE(form.seen());
    }
    EXPECT_TRUE(titleBlockText(*sheet).contains(QStringLiteral("SCALE: 1:1")));
    const double atOne = extentOn(*sheet, "Visible", 0);
    {
        FormFiller form(QStringLiteral("Drawing Scale"), FormAnswers().choose("scale", "2:1"));
        trigger(w, "action_drawing_scale");
        ASSERT_TRUE(form.seen());
    }
    EXPECT_TRUE(titleBlockText(*sheet).contains(QStringLiteral("SCALE: 2:1")));
    EXPECT_GT(extentOn(*sheet, "Visible", 0), 1.5 * atOne) << "drawn twice as large";
}

// A sheet of a part chosen follows the part: changed on disk by another
// program, and saved from its tab with an edit.
TEST(DrawingsTest, ADrawingFollowsItsPart) {
    QTemporaryDir dir;
    const QString block = dir.filePath(QStringLiteral("block.hzpart"));
    saveBlock(block, 10);
    MainWindow w;
    const int tabs = tabBar(w)->count();
    {
        FilePicker picker(block);  // no part is active: one is chosen
        trigger(w, "action_new_drawing_from_part");
    }
    ASSERT_EQ(tabBar(w)->count(), tabs + 1);
    hz::doc::Document* sheet = w.activeDocument();
    ASSERT_GT(countOn(*sheet, "Visible"), 0u);
    {
        FormFiller form(QStringLiteral("Drawing Scale"), FormAnswers().choose("scale", "1:1"));
        trigger(w, "action_drawing_scale");
        ASSERT_TRUE(form.seen());
    }
    const double tall10 = extentOn(*sheet, "Visible", 1);

    // Changed on disk.
    w.findChild<QTimer*>(QStringLiteral("partWatchTimer"))->setInterval(10);
    saveBlock(block, 30);
    ASSERT_TRUE(waitUntil([&] { return extentOn(*sheet, "Visible", 1) > tall10 + 20.0; }, 5000))
        << "drawn from the deeper part";
    const double tall30 = extentOn(*sheet, "Visible", 1);

    // Edited in its tab and saved.
    ASSERT_TRUE(w.openPath(block));
    hz::doc::Document* part = w.activeDocument();
    ASSERT_NE(part, sheet);
    ASSERT_TRUE(waitUntil([&] { return !w.backgroundWorkRunning(); }, 10000));
    ASSERT_TRUE(part->featureTree().feature(0)->setParameter("depth", 50.0));
    ASSERT_TRUE(part->rebuildModel());
    part->setDirty(true);
    trigger(w, "action_save");
    ASSERT_FALSE(part->isDirty());
    EXPECT_GT(extentOn(*sheet, "Visible", 1), tall30 + 20.0) << "drawn from the saved part";
}

// A sheet's own file changed by another program is read again: drawn from
// what it now says, and not modified. It was read as a part, and failed.
TEST(DrawingsTest, ASheetChangedOnDiskIsReadAgain) {
    QTemporaryDir dir;
    const QString block = dir.filePath(QStringLiteral("block.hzpart"));
    saveBlock(block, 10);
    hz::io::DrawingDocumentSpec spec;
    spec.partPath = block.toStdString();
    spec.titleBlock.title = "First";
    const std::string file = dir.filePath(QStringLiteral("block.hzdwg")).toStdString();
    ASSERT_TRUE(hz::io::DrawingDocumentIO::save(file, spec));

    MainWindow w;
    ASSERT_TRUE(w.openPath(QString::fromStdString(file)));
    hz::doc::Document* sheet = w.activeDocument();
    ASSERT_TRUE(titleBlockText(*sheet).contains(QStringLiteral("First")));

    w.findChild<QTimer*>(QStringLiteral("partWatchTimer"))->setInterval(10);
    spec.titleBlock.title = "Second";
    ASSERT_TRUE(hz::io::DrawingDocumentIO::save(file, spec));
    const std::filesystem::path path(file);
    std::filesystem::last_write_time(
        path, std::filesystem::last_write_time(path) + std::chrono::seconds(2));
    ASSERT_TRUE(
        waitUntil([&] { return titleBlockText(*sheet).contains(QStringLiteral("Second")); }, 5000));
    EXPECT_EQ(w.activeDocument(), sheet) << "the same tab, drawn again";
    EXPECT_FALSE(sheet->isDirty());
}

// A sheet plots on its own paper, at 1:1, as the export form opens: it is
// drawn to size. The form opened on A4, fitted.
TEST(DrawingsTest, ASheetPlotsOnItsPaperAtFullSize) {
    QTemporaryDir dir;
    const QString block = dir.filePath(QStringLiteral("block.hzpart"));
    saveBlock(block, 10);
    MainWindow w;
    ASSERT_NE(drawingOfOpenPart(w, block), nullptr);

    const QString svg = dir.filePath(QStringLiteral("sheet.svg"));
    FormFiller form(QStringLiteral("Export SVG"), FormAnswers());  // as it opens
    {
        FilePicker picker(svg);
        trigger(w, "export_svg");
    }
    ASSERT_TRUE(form.seen());
    QFile file(svg);
    ASSERT_TRUE(file.open(QIODevice::ReadOnly));
    const QString text = QString::fromUtf8(file.readAll());
    EXPECT_TRUE(text.contains(QStringLiteral("width=\"420mm\" height=\"297mm\""))) << "A3";

    // The border, 10 mm in from the paper's edges: drawn at 1:1.
    double low = 1e300;
    double high = -1e300;
    const QRegularExpression points(QStringLiteral("points=\"([^\"]*)\""));
    for (auto it = points.globalMatch(text); it.hasNext();) {
        for (const QString& pair :
             it.next().captured(1).split(QLatin1Char(' '), Qt::SkipEmptyParts)) {
            const double x = pair.section(QLatin1Char(','), 0, 0).toDouble();
            low = std::min(low, x);
            high = std::max(high, x);
        }
    }
    EXPECT_NEAR(low, 10.0, 1e-3);
    EXPECT_NEAR(high, 410.0, 1e-3);
}

// ---------------------------------------------------------------------------
// Views added to a sheet (Phase 149)
// ---------------------------------------------------------------------------

namespace {

/// Where the sheet of the part at @p path lays its views out: as the
/// workbench does, on an A3 sheet, at @p scale (0: the largest that fits).
hz::model::Drawing layoutOf(const QString& path, double scale = 0.0) {
    hz::doc::Document part;
    EXPECT_TRUE(hz::io::NativeFormat::load(path.toStdString(), part));
    EXPECT_TRUE(part.rebuildModel());
    return hz::model::DrawingGenerator::sheetLayout(*part.solid(), hz::model::Sheet{},
                                                    hz::model::TitleBlock{}, 10.0, nullptr, scale);
}

/// Save the active sheet (named @p path the first time) and read what it
/// says.
hz::io::DrawingDocumentSpec savedSpec(MainWindow& w, const QString& path) {
    if (w.activeDocument()->filePath().empty()) {
        FilePicker picker(path);
        trigger(w, "action_save");
    } else {
        trigger(w, "action_save");
    }
    hz::io::DrawingDocumentSpec spec;
    EXPECT_TRUE(hz::io::DrawingDocumentIO::readSpec(path.toStdString(), spec));
    return spec;
}

/// What is written on the ViewLabels layer.
QStringList labelTexts(const hz::doc::Document& sheet) {
    QStringList texts;
    for (const auto& entity : sheet.draftDocument().entities()) {
        if (entity->layer() != "ViewLabels") continue;
        if (const auto* text = dynamic_cast<const hz::draft::DraftText*>(entity.get())) {
            texts << QString::fromStdString(text->text());
        }
    }
    return texts;
}

bool selecting(MainWindow& w) {
    const auto* tool = w.findChild<hz::ui::ViewportWidget*>()->activeTool();
    return tool != nullptr && tool->name() == "Select";
}

/// A detail of the Front view of @p front, about its lower-left corner, 8 mm
/// across on the sheet, labelled @p label: clicked, then the form accepted.
void addDetailOfFront(MainWindow& w, const hz::model::DrawingView& front, const QString& label) {
    ToolDriver drive(w);
    trigger(w, "action_add_detail_view");
    FormFiller form(QStringLiteral("Add Detail View"), FormAnswers().text("label", label));
    const hz::math::Vec2 corner = front.placement;
    drive.click(corner);
    drive.click({corner.x + 8.0, corner.y});
    ASSERT_TRUE(waitUntil([&] { return form.seen(); }, 5000));
    ASSERT_TRUE(waitUntil([&] { return selecting(w); }, 5000)) << "back to Select";
}

}  // namespace

// The final review's A M4: a sheet whose part does not rebuild (a fillet on an edge the part has
// not) is not opened, and the window says why: the build's own message, not only "did not
// rebuild".
TEST(DrawingsTest, ASheetWhosePartDoesNotRebuildSaysWhy) {
    QTemporaryDir dir;
    const QString partFile = dir.filePath(QStringLiteral("failing.hzpart"));
    std::string why;
    {
        hz::doc::Document part;
        part.setType(hz::doc::DocumentType::Part);
        part.featureTree().addFeature(hz::doc::PrimitiveFeature::makeBox(4.0, 3.0, 2.0));
        part.featureTree().addFeature(std::make_unique<hz::doc::FilletFeature>(
            std::vector<hz::topo::TopologyID>{hz::topo::TopologyID::fromTag("nowhere")}, 0.5));
        ASSERT_FALSE(part.rebuildModel());
        why = part.lastBuildMessage();
        ASSERT_FALSE(why.empty());
        ASSERT_TRUE(hz::io::NativeFormat::save(partFile.toStdString(), part));
    }
    hz::io::DrawingDocumentSpec spec;
    spec.partPath = partFile.toStdString();
    const QString file = dir.filePath(QStringLiteral("failing.hzdwg"));
    ASSERT_TRUE(hz::io::DrawingDocumentIO::save(file.toStdString(), spec));

    MainWindow w;
    hz::test::DialogResponder error(QMessageBox::Ok, QStringLiteral("Error"));
    EXPECT_FALSE(w.openPath(file));
    error.waitForDialog(5000);
    ASSERT_TRUE(error.seen()) << "the sheet that does not open says so";
    EXPECT_TRUE(error.text().contains(QStringLiteral("Its part did not rebuild: ") +
                                      QString::fromStdString(why)))
        << error.text().toStdString();
}

// Stage 3 (Task 12, Ruling 41): a sheet whose dimension names an edge the part no longer has
// says so when it opens, whatever its file's age, in the report's own "Not drawn" lines. Its file
// keeps the dimension, to be drawn again should the part have its edge again, so saving over it
// loses nothing: the sheet is not read in part, its tab is not incomplete, and Save writes over
// its file asking nothing, the dimension kept. Read again when its file changes, it says so again.
// A sheet the reading left something out of (a dimension of a kind this version does not read) is
// read in part as before, and says both.
TEST(DrawingsTest, ASheetWhoseDimensionFindsNoEdgeSaysSoAndIsSavedOverItsFile) {
    QTemporaryDir dir;
    const QString block = dir.filePath(QStringLiteral("block.hzpart"));
    saveBlock(block, 10);
    hz::io::DrawingDocumentSpec spec;
    spec.partPath = block.toStdString();
    spec.views = hz::io::DrawingDocumentIO::viewsOf(layoutOf(block));
    ASSERT_FALSE(spec.views.empty());
    spec.views[0].dimensions.push_back(
        {"primitive_1/edge:no|such", hz::io::DrawingDimensionSpec::Kind::Length});
    const QString file = dir.filePath(QStringLiteral("block.hzdwg"));
    ASSERT_TRUE(hz::io::DrawingDocumentIO::save(file.toStdString(), spec));
    const QString line =
        QStringLiteral("Not drawn: view 1: a length on an edge the part no longer has");

    MainWindow w;
    hz::test::DialogResponder report(QMessageBox::Ok, QStringLiteral("Not Everything Was Read"));
    ASSERT_TRUE(w.openPath(file));
    report.waitForDialog(5000);
    ASSERT_TRUE(report.seen()) << "the dimension not drawn is reported";
    EXPECT_TRUE(report.detailedText().contains(line)) << report.detailedText().toStdString();
    EXPECT_FALSE(report.detailedText().contains(QStringLiteral("Left out:")))
        << report.detailedText().toStdString();
    EXPECT_TRUE(report.informativeText().contains(QStringLiteral("saving keeps")))
        << report.informativeText().toStdString();
    hz::doc::Document* sheet = w.activeDocument();
    EXPECT_FALSE(sheet->readInPart()) << "its file keeps what is not drawn";
    EXPECT_FALSE(
        tabBar(w)->tabText(tabBar(w)->currentIndex()).contains(QStringLiteral("(incomplete)")))
        << tabBar(w)->tabText(tabBar(w)->currentIndex()).toStdString();
    EXPECT_FALSE(sheet->isDirty());

    // Saved over its file, asking nothing, and the dimension kept there.
    sheet->setDirty(true);
    {
        hz::test::ModalCloser closer;
        trigger(w, "action_save");
        EXPECT_TRUE(closer.dismissed().isEmpty()) << closer.dismissed().join(", ").toStdString();
    }
    EXPECT_FALSE(sheet->isDirty()) << "saved";
    EXPECT_EQ(sheet->filePath(), file.toStdString());
    hz::io::DrawingDocumentSpec saved;
    ASSERT_TRUE(hz::io::DrawingDocumentIO::readSpec(file.toStdString(), saved));
    ASSERT_FALSE(saved.views.empty());
    ASSERT_EQ(saved.views[0].dimensions.size(), 1u) << "kept";
    EXPECT_EQ(saved.views[0].dimensions[0].edge, "primitive_1/edge:no|such");

    // Read again when its file changes on disk: said again, and still not read in part.
    w.findChild<QTimer*>(QStringLiteral("partWatchTimer"))->setInterval(10);
    saved.titleBlock.title = "Again";
    hz::test::DialogResponder again(QMessageBox::Ok, QStringLiteral("Not Everything Was Read"));
    ASSERT_TRUE(hz::io::DrawingDocumentIO::save(file.toStdString(), saved));
    const std::filesystem::path changed(file.toStdString());
    std::filesystem::last_write_time(
        changed, std::filesystem::last_write_time(changed) + std::chrono::seconds(2));
    again.waitForDialog(5000);
    ASSERT_TRUE(again.seen()) << "read again, and said again";
    EXPECT_TRUE(again.detailedText().contains(line)) << again.detailedText().toStdString();
    EXPECT_TRUE(titleBlockText(*sheet).contains(QStringLiteral("Again")));
    EXPECT_FALSE(sheet->readInPart());

    // A dimension of a kind this version does not read is left out: read in part, as before.
    nlohmann::json root =
        nlohmann::json::parse(hz::io::DrawingDocumentIO::serialise(file.toStdString(), saved));
    root["views"][0]["dimensions"].push_back({{"edge", "e"}, {"kind", "wingspan"}});
    const QString unread = dir.filePath(QStringLiteral("unread.hzdwg"));
    std::ofstream(unread.toStdString()) << root.dump();
    hz::test::DialogResponder both(QMessageBox::Ok, QStringLiteral("Not Everything Was Read"));
    ASSERT_TRUE(w.openPath(unread));
    both.waitForDialog(5000);
    ASSERT_TRUE(both.seen());
    EXPECT_TRUE(both.detailedText().contains(line)) << both.detailedText().toStdString();
    EXPECT_TRUE(both.detailedText().contains(QStringLiteral("Left out: view 1, dimension 2: ")))
        << both.detailedText().toStdString();
    EXPECT_TRUE(w.activeDocument()->readInPart());
}

// A section cut through the Front view: captioned, hatched, its cut marked
// on Front, saved and opened again; a cut that misses the part is refused.
TEST(DrawingsTest, ASectionIsCutThroughAView) {
    QTemporaryDir dir;
    const QString block = dir.filePath(QStringLiteral("block.hzpart"));
    saveBlock(block, 10);
    MainWindow w;
    hz::doc::Document* sheet = drawingOfOpenPart(w, block);
    ASSERT_NE(sheet, nullptr);

    {
        FormFiller form(QStringLiteral("Add Section View"), FormAnswers()
                                                                .choose("view", "1: Front")
                                                                .choose("cut", "Vertical")
                                                                .number("offset", 0.0)
                                                                .text("label", "A"));
        trigger(w, "action_add_section_view");
        ASSERT_TRUE(form.seen());
    }
    EXPECT_TRUE(labelTexts(*sheet).contains(QStringLiteral("SECTION A-A")));
    EXPECT_EQ(labelTexts(*sheet).count(QStringLiteral("A")), 2)
        << "a letter at each end of the cut";
    EXPECT_GT(countOn(*sheet, "Section"), 0u);
    EXPECT_GT(countOn(*sheet, "Hatch"), 0u);
    EXPECT_TRUE(sheet->isDirty());

    const QString file = dir.filePath(QStringLiteral("block.hzdwg"));
    const auto spec = savedSpec(w, file);
    ASSERT_EQ(spec.views.size(), 5u) << "the four standard views, and the section";
    EXPECT_EQ(spec.views[4].role, hz::model::ViewRole::Section);
    EXPECT_EQ(spec.views[4].source, 0);
    EXPECT_EQ(spec.views[4].label, "A");

    const size_t labels = countOn(*sheet, "ViewLabels");
    {
        FormFiller form(QStringLiteral("Add Section View"),
                        FormAnswers().choose("view", "1: Front").number("offset", 500.0));
        trigger(w, "action_add_section_view");
        ASSERT_TRUE(form.seen());
    }
    EXPECT_TRUE(w.statusBar()->currentMessage().contains(QStringLiteral("misses")))
        << w.statusBar()->currentMessage().toStdString();
    EXPECT_EQ(countOn(*sheet, "ViewLabels"), labels) << "nothing added";

    // A letter the sheet has, in either case, would caption a second A-A.
    {
        FormFiller form(QStringLiteral("Add Section View"),
                        FormAnswers().choose("view", "1: Front").text("label", "a"));
        trigger(w, "action_add_section_view");
        ASSERT_TRUE(form.seen());
    }
    EXPECT_TRUE(w.statusBar()->currentMessage().contains(QStringLiteral("labelled a already")))
        << w.statusBar()->currentMessage().toStdString();
    EXPECT_TRUE(w.statusBar()->currentMessage().contains(QStringLiteral("B is free")))
        << w.statusBar()->currentMessage().toStdString();
    EXPECT_EQ(countOn(*sheet, "ViewLabels"), labels) << "nothing added";

    emit tabBar(w)->tabCloseRequested(tabBar(w)->currentIndex());
    ASSERT_TRUE(w.openPath(file));
    EXPECT_TRUE(labelTexts(*w.activeDocument()).contains(QStringLiteral("SECTION A-A")));
}

// A detail: its centre clicked on a view (a click off every view is refused),
// then its radius; the form takes the scale, twice the view's by default.
TEST(DrawingsTest, ADetailIsClickedOnAView) {
    QTemporaryDir dir;
    const QString block = dir.filePath(QStringLiteral("block.hzpart"));
    saveBlock(block, 10);
    const hz::model::Drawing layout = layoutOf(block);
    const hz::model::DrawingView& front = layout.views[0];
    MainWindow w;
    hz::doc::Document* sheet = drawingOfOpenPart(w, block);
    ASSERT_NE(sheet, nullptr);

    {
        ToolDriver drive(w);
        trigger(w, "action_add_detail_view");
        drive.click({front.placement.x - 5.0, front.placement.y - 5.0});  // off every view
        EXPECT_FALSE(selecting(w)) << "still waiting for a centre on a view";
    }
    addDetailOfFront(w, front, QStringLiteral("B"));

    double twice = 10.0;
    for (const double s : hz::model::DrawingGenerator::standardScales()) {
        if (s >= 2.0 * front.scale - 1e-9) twice = s;
    }
    const QString caption =
        QStringLiteral("DETAIL B (%1)")
            .arg(QString::fromStdString(hz::model::DrawingGenerator::scaleName(twice)));
    EXPECT_TRUE(labelTexts(*sheet).contains(caption))
        << labelTexts(*sheet).join(", ").toStdString();
    const hz::draft::DraftCircle* circle = nullptr;
    for (const auto& entity : sheet->draftDocument().entities()) {
        if (entity->layer() != "ViewLabels") continue;
        if (const auto* c = dynamic_cast<const hz::draft::DraftCircle*>(entity.get())) circle = c;
    }
    ASSERT_NE(circle, nullptr) << "circled on Front";
    EXPECT_NEAR(circle->center().x, front.placement.x, 1.0);
    EXPECT_NEAR(circle->center().y, front.placement.y, 1.0);
    EXPECT_NEAR(circle->radius(), 8.0, 1.0);

    const auto spec = savedSpec(w, dir.filePath(QStringLiteral("block.hzdwg")));
    ASSERT_EQ(spec.views.size(), 5u);
    EXPECT_EQ(spec.views[4].role, hz::model::ViewRole::Detail);
    EXPECT_EQ(spec.views[4].source, 0);
    EXPECT_DOUBLE_EQ(spec.views[4].scale, twice);
}

// An auxiliary view: an edge clicked, one of a front, top or side view (a
// click on the isometric view is refused, and the tool waits), then the form
// for its label. Square to the front view's top edge, from above, it looks
// down as the top view does; it is captioned, its arrow lettered on the
// front view, and it is saved and read again with the sheet.
TEST(DrawingsTest, AnAuxiliaryViewIsTakenFromAClickedEdge) {
    QTemporaryDir dir;
    const QString block = dir.filePath(QStringLiteral("block.hzpart"));
    saveBlock(block, 10);
    const hz::model::Drawing layout = layoutOf(block);
    const hz::model::DrawingView& front = layout.views[0];
    const hz::model::DrawingView& iso = layout.views[3];
    ASSERT_EQ(front.kind, hz::model::StandardView::Front);
    ASSERT_EQ(iso.kind, hz::model::StandardView::Isometric);
    ASSERT_FALSE(iso.edges.empty());
    MainWindow w;
    hz::doc::Document* sheet = drawingOfOpenPart(w, block);
    ASSERT_NE(sheet, nullptr);

    {
        ToolDriver drive(w);
        trigger(w, "action_add_auxiliary_view");
        FormFiller form(QStringLiteral("Add Auxiliary View"), FormAnswers().text("label", "C"));
        const auto& slant = iso.edges.front();
        drive.click(iso.toSheet({(slant.a.x + slant.b.x) / 2.0, (slant.a.y + slant.b.y) / 2.0}));
        EXPECT_FALSE(selecting(w)) << "still waiting for an edge of a front, top or side view";
        EXPECT_FALSE(form.seen());
        drive.click(
            front.toSheet({(front.boundsMin.x + front.boundsMax.x) / 2.0, front.boundsMax.y}));
        ASSERT_TRUE(waitUntil([&] { return form.seen(); }, 5000));
        ASSERT_TRUE(waitUntil([&] { return selecting(w); }, 5000)) << "back to Select";
    }
    EXPECT_TRUE(labelTexts(*sheet).contains(QStringLiteral("VIEW C")))
        << labelTexts(*sheet).join(", ").toStdString();
    EXPECT_EQ(labelTexts(*sheet).count(QStringLiteral("C")), 1) << "the arrow's letter";

    const QString file = dir.filePath(QStringLiteral("block.hzdwg"));
    const auto spec = savedSpec(w, file);
    ASSERT_EQ(spec.views.size(), 5u);
    EXPECT_EQ(spec.views[4].role, hz::model::ViewRole::Auxiliary);
    EXPECT_EQ(spec.views[4].source, 0);
    EXPECT_EQ(spec.views[4].label, "C");
    const auto top = hz::model::DrawingProjection::standardView(hz::model::StandardView::Top);
    EXPECT_NEAR(spec.views[4].projection.dir.normalized().dot(top.dir), 1.0, 1e-9);

    emit tabBar(w)->tabCloseRequested(tabBar(w)->currentIndex());
    ASSERT_TRUE(w.openPath(file));
    EXPECT_TRUE(labelTexts(*w.activeDocument()).contains(QStringLiteral("VIEW C")));
}

// A view clicked, then where the clicked point goes: it moves by as much.
TEST(DrawingsTest, AViewIsMovedByClicks) {
    QTemporaryDir dir;
    const QString block = dir.filePath(QStringLiteral("block.hzpart"));
    saveBlock(block, 10);
    const hz::model::Drawing layout = layoutOf(block);
    const hz::model::DrawingView& iso = layout.views[3];
    MainWindow w;
    ASSERT_NE(drawingOfOpenPart(w, block), nullptr);

    ToolDriver drive(w);
    trigger(w, "action_move_view");
    const hz::math::Vec2 at{iso.placement.x + iso.sheetWidth() / 2.0,
                            iso.placement.y + iso.sheetHeight() / 2.0};
    drive.click(at);
    drive.click({at.x - 20.0, at.y - 15.0});
    ASSERT_TRUE(waitUntil([&] { return selecting(w); }, 5000)) << "back to Select";

    const auto spec = savedSpec(w, dir.filePath(QStringLiteral("block.hzdwg")));
    ASSERT_EQ(spec.views.size(), 4u);
    // A click lands on a pixel, and may snap: within a millimetre.
    EXPECT_NEAR(spec.views[3].placement.x, iso.placement.x - 20.0, 1.0);
    EXPECT_NEAR(spec.views[3].placement.y, iso.placement.y - 15.0, 1.0);
    EXPECT_NEAR(spec.views[0].placement.x, layout.views[0].placement.x, 1e-9) << "the rest stay";
}

// A view removed takes the views taken from it with it, and says so.
TEST(DrawingsTest, ARemovedViewTakesItsDetailWithIt) {
    QTemporaryDir dir;
    const QString block = dir.filePath(QStringLiteral("block.hzpart"));
    saveBlock(block, 10);
    const hz::model::Drawing layout = layoutOf(block);
    MainWindow w;
    hz::doc::Document* sheet = drawingOfOpenPart(w, block);
    ASSERT_NE(sheet, nullptr);
    addDetailOfFront(w, layout.views[0], QStringLiteral("B"));
    ASSERT_FALSE(labelTexts(*sheet).isEmpty());

    {
        FormFiller form(QStringLiteral("Remove View"), FormAnswers().choose("view", "1: Front"));
        trigger(w, "action_remove_view");
        ASSERT_TRUE(form.seen());
    }
    EXPECT_TRUE(w.statusBar()->currentMessage().contains(QStringLiteral("went with it")))
        << w.statusBar()->currentMessage().toStdString();
    EXPECT_TRUE(labelTexts(*sheet).isEmpty()) << "the detail, its caption and its circle gone";
    const auto spec = savedSpec(w, dir.filePath(QStringLiteral("block.hzdwg")));
    ASSERT_EQ(spec.views.size(), 3u);
    for (const auto& v : spec.views) EXPECT_EQ(v.role, hz::model::ViewRole::Projection);
    EXPECT_NE(spec.views[0].kind, hz::model::StandardView::Front);

    // Undone, the view and its detail are back; saved, the file says so.
    trigger(w, "action_undo");
    EXPECT_FALSE(labelTexts(*sheet).isEmpty()) << "the detail drawn again";
    EXPECT_TRUE(sheet->isDirty()) << "saved without them";
    const auto back = savedSpec(w, dir.filePath(QStringLiteral("block.hzdwg")));
    ASSERT_EQ(back.views.size(), 5u);
    EXPECT_EQ(back.views[0].kind, hz::model::StandardView::Front);
    EXPECT_EQ(back.views[4].role, hz::model::ViewRole::Detail);
}

// The Scale form lays the standard views out again and keeps the section
// and the detail: the section at the new scale, the detail as many times
// its view's (at a standard scale), each placed where there is room.
TEST(DrawingsTest, TheScaleFormKeepsSectionsAndDetails) {
    QTemporaryDir dir;
    const QString block = dir.filePath(QStringLiteral("block.hzpart"));
    saveBlock(block, 10);
    const hz::model::Drawing layout = layoutOf(block);
    MainWindow w;
    hz::doc::Document* sheet = drawingOfOpenPart(w, block);
    ASSERT_NE(sheet, nullptr);
    {
        FormFiller form(QStringLiteral("Add Section View"),
                        FormAnswers().choose("view", "1: Front").text("label", "A"));
        trigger(w, "action_add_section_view");
        ASSERT_TRUE(form.seen());
    }
    addDetailOfFront(w, layout.views[0], QStringLiteral("B"));
    const QString file = dir.filePath(QStringLiteral("block.hzdwg"));
    const auto before = savedSpec(w, file);
    ASSERT_EQ(before.views.size(), 6u);
    const double ratio = before.views[5].scale / before.views[0].scale;

    {
        FormFiller form(QStringLiteral("Drawing Scale"), FormAnswers().choose("scale", "1:1"));
        trigger(w, "action_drawing_scale");
        ASSERT_TRUE(form.seen());
    }
    const auto after = savedSpec(w, file);
    ASSERT_EQ(after.views.size(), 6u);
    EXPECT_DOUBLE_EQ(after.views[0].scale, 1.0);
    EXPECT_EQ(after.views[4].role, hz::model::ViewRole::Section);
    EXPECT_DOUBLE_EQ(after.views[4].scale, 1.0);
    EXPECT_EQ(after.views[4].source, 0);
    EXPECT_EQ(after.views[5].role, hz::model::ViewRole::Detail);
    // As many times its view's as before, or the standard scale above that.
    double atLeast = 10.0;
    for (const double s : hz::model::DrawingGenerator::standardScales()) {
        if (s >= ratio * 1.0 - 1e-9) atLeast = s;
    }
    EXPECT_DOUBLE_EQ(after.views[5].scale, atLeast);
    EXPECT_EQ(after.views[5].source, 0);
    EXPECT_TRUE(labelTexts(*sheet).contains(QStringLiteral("SECTION A-A")));
    EXPECT_FALSE(w.statusBar()->currentMessage().contains(QStringLiteral("no room")));
}

// ---------------------------------------------------------------------------
// Dimensions and centre lines (Phase 149, part 2)
// ---------------------------------------------------------------------------

namespace {

/// A cylinder 20 across and 30 tall, built and saved at @p path.
void saveCylinder(const QString& path) {
    hz::doc::Document part;
    part.setType(hz::doc::DocumentType::Part);
    part.featureTree().addFeature(hz::doc::PrimitiveFeature::makeCylinder(10, 30));
    ASSERT_TRUE(part.rebuildModel());
    ASSERT_TRUE(hz::io::NativeFormat::save(path.toStdString(), part));
}

/// The block at @p path made @p depth deep as another program would: its
/// feature, and so its edges' names, kept; its time moved on.
void deepenOnDisk(const QString& path, double depth) {
    hz::doc::Document part;
    ASSERT_TRUE(hz::io::NativeFormat::load(path.toStdString(), part));
    ASSERT_TRUE(part.featureTree().feature(0)->setParameter("depth", depth));
    ASSERT_TRUE(part.rebuildModel());
    ASSERT_TRUE(hz::io::NativeFormat::save(path.toStdString(), part));
    const std::filesystem::path file(path.toStdString());
    std::filesystem::last_write_time(
        file, std::filesystem::last_write_time(file) + std::chrono::seconds(2));
}

/// The dimensions drawn on @p sheet, as they read.
QStringList dimensionTexts(const hz::doc::Document& sheet) {
    QStringList texts;
    const auto& style = sheet.draftDocument().dimensionStyle();
    for (const auto& entity : sheet.draftDocument().entities()) {
        if (entity->layer() != "Dimensions") continue;
        if (const auto* d = dynamic_cast<const hz::draft::DraftDimension*>(entity.get())) {
            texts << QString::fromStdString(d->displayText(style));
        } else if (const auto* t = dynamic_cast<const hz::draft::DraftText*>(entity.get())) {
            texts << QString::fromStdString(t->text());
        }
    }
    return texts;
}

}  // namespace

// A circle seen round is no line to look square to: the click is refused
// and the tool waits for another; seen edge-on, as a line, the same circle
// is taken, and the view looks along the cylinder's axis.
TEST(DrawingsTest, AnAuxiliaryViewIsNotTakenFromACurveDrawnRound) {
    QTemporaryDir dir;
    const QString cylinder = dir.filePath(QStringLiteral("cylinder.hzpart"));
    saveCylinder(cylinder);
    const hz::model::Drawing layout = layoutOf(cylinder);
    // A point on the rim where a view draws it round, and one where a view
    // draws it as a line: the top view, and the front view.
    std::optional<hz::math::Vec2> onRound;
    std::optional<hz::math::Vec2> onLine;
    for (const auto& view : layout.views) {
        if (view.kind == hz::model::StandardView::Isometric) continue;
        for (const auto& e : view.edges) {
            const bool level = std::abs(e.a.y - e.b.y) < 1e-6 && std::abs(e.a.x - e.b.x) > 1e-3;
            const hz::math::Vec2 at = view.toSheet({(e.a.x + e.b.x) / 2.0, (e.a.y + e.b.y) / 2.0});
            if (view.kind == hz::model::StandardView::Top && !onRound &&
                std::abs(e.a.x - e.b.x) > 1e-6 && std::abs(e.a.y - e.b.y) > 1e-6) {
                onRound = at;  // a chord of the circle, neither level nor upright
            }
            // The top rim, edge-on: the chord of it at the view's middle, clear
            // of the silhouettes at its ends.
            const double middle = (view.boundsMin.x + view.boundsMax.x) / 2.0;
            if (view.kind == hz::model::StandardView::Front && level &&
                std::abs(e.a.y - view.boundsMax.y) < 1e-6 && std::min(e.a.x, e.b.x) <= middle &&
                std::max(e.a.x, e.b.x) >= middle) {
                onLine = view.toSheet({middle, e.a.y});
            }
        }
    }
    ASSERT_TRUE(onRound.has_value());
    ASSERT_TRUE(onLine.has_value());
    MainWindow w;
    hz::doc::Document* sheet = drawingOfOpenPart(w, cylinder);
    ASSERT_NE(sheet, nullptr);

    {
        ToolDriver drive(w);
        trigger(w, "action_add_auxiliary_view");
        FormFiller form(QStringLiteral("Add Auxiliary View"), FormAnswers());
        drive.click(*onRound);
        EXPECT_FALSE(selecting(w)) << "still waiting for an edge drawn as a line";
        EXPECT_FALSE(form.seen());
        const auto* prompt = w.findChild<QLabel*>(QStringLiteral("statusPrompt"));
        ASSERT_NE(prompt, nullptr);
        EXPECT_TRUE(waitUntil(
            [&] { return prompt->text().contains(QStringLiteral("not drawn as a straight")); },
            5000))
            << prompt->text().toStdString();
        drive.click(*onLine);
        ASSERT_TRUE(waitUntil([&] { return form.seen(); }, 5000));
        ASSERT_TRUE(waitUntil([&] { return selecting(w); }, 5000)) << "back to Select";
    }
    const auto spec = savedSpec(w, dir.filePath(QStringLiteral("cylinder.hzdwg")));
    ASSERT_EQ(spec.views.size(), 5u);
    EXPECT_EQ(spec.views[4].role, hz::model::ViewRole::Auxiliary);
    EXPECT_EQ(spec.views[4].label, "A");
    EXPECT_NEAR(std::abs(spec.views[4].projection.dir.normalized().z), 1.0, 1e-9)
        << "along the cylinder's axis";
}

// An edge clicked is dimensioned, stated at 1:1 and measured from the part:
// when the part changes on disk the dimension changes with it. The tool
// stays for the next edge; one dimensioned already says so; Remove
// Dimension takes it off.
TEST(DrawingsTest, ADimensionIsPickedOnAnEdgeAndFollowsThePart) {
    QTemporaryDir dir;
    const QString block = dir.filePath(QStringLiteral("block.hzpart"));
    saveBlock(block, 10);
    const hz::model::Drawing layout = layoutOf(block);
    const hz::model::DrawingView& front = layout.views[0];
    MainWindow w;
    hz::doc::Document* sheet = drawingOfOpenPart(w, block);
    ASSERT_NE(sheet, nullptr);
    const auto& style = sheet->draftDocument().dimensionStyle();

    // Front's left side: the block's depth, 10.
    const hz::math::Vec2 side{front.placement.x, front.placement.y + front.sheetHeight() / 2.0};
    ToolDriver drive(w);
    trigger(w, "action_add_drawing_dimension");
    drive.click(side);
    ASSERT_TRUE(waitUntil([&] { return !dimensionTexts(*sheet).isEmpty(); }, 5000));
    EXPECT_EQ(dimensionTexts(*sheet),
              QStringList{QString::fromStdString(style.formatLength(10.0))});
    EXPECT_FALSE(selecting(w)) << "the tool stays for the next edge";

    drive.click(side);
    ASSERT_TRUE(waitUntil(
        [&] {
            return w.statusBar()->currentMessage().contains(QStringLiteral("dimensioned already"));
        },
        5000));
    EXPECT_EQ(dimensionTexts(*sheet).size(), 1);

    // The part made deeper on disk: the dimension says so.
    w.findChild<QTimer*>(QStringLiteral("partWatchTimer"))->setInterval(10);
    deepenOnDisk(block, 30);
    ASSERT_TRUE(waitUntil(
        [&] {
            return dimensionTexts(*sheet) ==
                   QStringList{QString::fromStdString(style.formatLength(30.0))};
        },
        5000))
        << dimensionTexts(*sheet).join(", ").toStdString() << " / "
        << w.statusBar()->currentMessage().toStdString();

    // Laid out again at another scale, it is kept.
    {
        FormFiller form(QStringLiteral("Drawing Scale"), FormAnswers().choose("scale", "1:1"));
        trigger(w, "action_drawing_scale");
        ASSERT_TRUE(form.seen());
    }
    EXPECT_EQ(dimensionTexts(*sheet).size(), 1);

    // Taken off by a click on its edge, where it now is.
    const hz::model::DrawingView now = layoutOf(block, 1.0).views[0];
    trigger(w, "action_remove_drawing_dimension");
    drive.click({now.placement.x, now.placement.y + now.sheetHeight() / 2.0});
    ASSERT_TRUE(waitUntil([&] { return dimensionTexts(*sheet).isEmpty(); }, 5000));
}

// An edge clicked on the isometric view, which sees all of them aslant, is given the length it has
// in the part, and not the shorter one drawn there.
TEST(DrawingsTest, AnEdgeSeenAslantIsGivenItsOwnLength) {
    QTemporaryDir dir;
    const QString block = dir.filePath(QStringLiteral("block.hzpart"));
    saveBlock(block, 10);
    const hz::model::Drawing layout = layoutOf(block);
    const hz::model::DrawingView& isometric = layout.views[3];
    ASSERT_EQ(isometric.kind, hz::model::StandardView::Isometric);
    // An upright edge: the block's depth, 10.
    const auto upright = std::find_if(
        isometric.edges.begin(), isometric.edges.end(), [](const hz::model::ProjectedEdge& e) {
            return e.visibility == hz::model::ProjectedEdge::Visibility::Visible && !e.covered &&
                   std::abs(e.a.x - e.b.x) < 1e-9;
        });
    ASSERT_NE(upright, isometric.edges.end());
    ASSERT_NEAR(upright->length(), 10.0 * std::sqrt(2.0 / 3.0), 1e-9);
    MainWindow w;
    hz::doc::Document* sheet = drawingOfOpenPart(w, block);
    ASSERT_NE(sheet, nullptr);
    ToolDriver drive(w);
    trigger(w, "action_add_drawing_dimension");
    drive.click(isometric.toSheet((upright->a + upright->b) * 0.5));
    ASSERT_TRUE(waitUntil([&] { return !dimensionTexts(*sheet).isEmpty(); }, 5000));
    const auto& style = sheet->draftDocument().dimensionStyle();
    EXPECT_EQ(dimensionTexts(*sheet),
              QStringList{QString::fromStdString(style.formatLength(10.0))});
}

// A circle clicked is dimensioned by its diameter; a cylinder's centre lines
// are drawn (a cross on its end, its axis on its sides), and View Properties
// leaves a view's out.
TEST(DrawingsTest, ACylindersDiameterAndCentreLines) {
    QTemporaryDir dir;
    const QString cylinder = dir.filePath(QStringLiteral("pin.hzpart"));
    saveCylinder(cylinder);
    const hz::model::Drawing layout = layoutOf(cylinder);
    const hz::model::DrawingView& top = layout.views[1];
    MainWindow w;
    hz::doc::Document* sheet = drawingOfOpenPart(w, cylinder);
    ASSERT_NE(sheet, nullptr);
    EXPECT_EQ(countOn(*sheet, "CentreLines"), 4u)
        << "a cross on Top, an axis on Front and on Right, none on the isometric";

    // The rim, seen from above: a point on its circle.
    const hz::math::Vec2 centre =
        top.toSheet(hz::model::DrawingProjection::toView(top.projection, {0, 0, 0}));
    ToolDriver drive(w);
    trigger(w, "action_add_drawing_dimension");
    drive.click({centre.x + 10.0 * top.scale, centre.y});
    ASSERT_TRUE(waitUntil([&] { return !dimensionTexts(*sheet).isEmpty(); }, 5000));
    ASSERT_EQ(dimensionTexts(*sheet).size(), 1);
    EXPECT_TRUE(dimensionTexts(*sheet)[0].startsWith(QString::fromUtf8("\xE2\x8C\x80")))
        << dimensionTexts(*sheet)[0].toStdString();
    EXPECT_TRUE(dimensionTexts(*sheet)[0].contains(QStringLiteral("20")));
    trigger(w, "tool_select");

    {
        FormFiller form(QStringLiteral("View Properties"),
                        FormAnswers().choose("view", "2: Top").choose("centreLines", "Left out"));
        trigger(w, "action_view_properties");
        ASSERT_TRUE(form.seen());
    }
    EXPECT_EQ(countOn(*sheet, "CentreLines"), 2u) << "Top's cross left out";
    EXPECT_EQ(countOn(*sheet, "Hidden"), 1u)
        << "the far half of the lower rim, on the isometric; elsewhere it is behind another line";
    {
        FormFiller form(QStringLiteral("View Properties"),
                        FormAnswers().choose("view", "4: Isometric").choose("hidden", "Left out"));
        trigger(w, "action_view_properties");
        ASSERT_TRUE(form.seen());
    }
    EXPECT_EQ(countOn(*sheet, "Hidden"), 0u);
    EXPECT_EQ(countOn(*sheet, "CentreLines"), 2u) << "the isometric's own switch, not Top's";
}

// ---------------------------------------------------------------------------
// Assembly drawings (Phase 150, part 2)
// ---------------------------------------------------------------------------

// An assembly's drawing: its components drawn together, a balloon on each
// part, and a parts list on the title block counting them; saved and opened
// again; drawn again when one of its parts changes on disk.
TEST(DrawingsTest, AnAssemblysDrawingHasBalloonsAndAPartsList) {
    QTemporaryDir dir;
    saveBlock(dir.filePath(QStringLiteral("block.hzpart")), 10);
    saveCylinder(dir.filePath(QStringLiteral("pin.hzpart")));
    hz::doc::AssemblyDocument bench;
    for (const auto& [part, at] :
         {std::pair{"block.hzpart", Vec3(0, 0, 0)}, std::pair{"block.hzpart", Vec3(60, 0, 0)},
          std::pair{"pin.hzpart", Vec3(20, 40, 0)}}) {
        hz::doc::ComponentInstance c;
        c.partPath = part;
        c.transform = hz::math::Mat4::translation(at);
        bench.addComponent(c);
    }
    const QString asmPath = dir.filePath(QStringLiteral("bench.hzasm"));
    ASSERT_TRUE(hz::io::NativeFormat::saveAssembly(asmPath.toStdString(), bench));

    MainWindow w;
    ASSERT_TRUE(w.openPath(asmPath));
    ASSERT_NE(w.activeAssembly(), nullptr);
    ASSERT_TRUE(waitUntil([&] { return !w.backgroundWorkRunning(); }, 10000));
    trigger(w, "action_new_drawing_from_part");
    ASSERT_EQ(w.activeAssembly(), nullptr) << "the sheet's tab";
    hz::doc::Document* sheet = w.activeDocument();
    EXPECT_TRUE(tabBar(w)->tabText(tabBar(w)->currentIndex()).startsWith("Drawing of bench"));
    EXPECT_GT(countOn(*sheet, "Visible"), 0u);

    // The parts list: a line for each part, counted.
    QStringList listed;
    for (const auto& e : sheet->draftDocument().entities()) {
        if (e->layer() != "PartsList") continue;
        if (const auto* t = dynamic_cast<const hz::draft::DraftText*>(e.get())) {
            listed << QString::fromStdString(t->text());
        }
    }
    for (const char* expected : {"ITEM", "PART", "QTY", "block", "pin", "2", "1"}) {
        EXPECT_TRUE(listed.contains(QString::fromLatin1(expected)))
            << expected << " in " << listed.join(", ").toStdString();
    }
    // The views keep clear of it: laid out above the title block and the list.
    const hz::model::Sheet paper;
    const double listTop = paper.margin + hz::model::TitleBlock{}.height +
                           hz::model::PartsList::kRowHeight * 3.0;  // header, block, pin
    for (const auto& e : sheet->draftDocument().entities()) {
        if (e->layer() == "Visible") {
            EXPECT_GT(e->boundingBox().min().y, listTop);
        }
    }

    // A balloon for each part, numbered as the list is.
    QStringList balloons;
    int circles = 0;
    for (const auto& e : sheet->draftDocument().entities()) {
        if (e->layer() != "Balloons") continue;
        if (const auto* t = dynamic_cast<const hz::draft::DraftText*>(e.get())) {
            balloons << QString::fromStdString(t->text());
        }
        circles += dynamic_cast<const hz::draft::DraftCircle*>(e.get()) != nullptr ? 1 : 0;
    }
    EXPECT_EQ(circles, 2);
    EXPECT_TRUE(balloons.contains(QStringLiteral("1")));
    EXPECT_TRUE(balloons.contains(QStringLiteral("2")));

    // Saved and opened again, drawn from the assembly again.
    const QString file = dir.filePath(QStringLiteral("bench.hzdwg"));
    {
        FilePicker picker(file);
        trigger(w, "action_save");
    }
    ASSERT_TRUE(QFile::exists(file));
    emit tabBar(w)->tabCloseRequested(tabBar(w)->currentIndex());
    ASSERT_TRUE(w.openPath(file));
    sheet = w.activeDocument();
    EXPECT_EQ(countOn(*sheet, "Balloons"), static_cast<size_t>(3 * circles));

    // A part changed on disk: the sheet drawn again from it.
    const auto drawnAt = sheet->draftDocument().revision();
    w.findChild<QTimer*>(QStringLiteral("partWatchTimer"))->setInterval(10);
    deepenOnDisk(dir.filePath(QStringLiteral("block.hzpart")), 30);
    EXPECT_TRUE(waitUntil([&] { return sheet->draftDocument().revision() != drawnAt; }, 5000));
    EXPECT_EQ(countOn(*sheet, "Balloons"), static_cast<size_t>(3 * circles));
}

// Each change to a sheet is one step on its undo stack, as a change to a part
// is: Edit ▸ Undo takes it back and Redo makes it again. Undone back to where
// it was saved, the sheet is not modified.
TEST(DrawingsTest, EachChangeToASheetIsUndoneAndRedone) {
    QTemporaryDir dir;
    const QString block = dir.filePath(QStringLiteral("block.hzpart"));
    saveBlock(block, 10);
    MainWindow w;
    hz::doc::Document* sheet = drawingOfOpenPart(w, block);
    ASSERT_NE(sheet, nullptr);
    sheet->setDirty(false);  // as if saved
    const QString titleWas = titleBlockText(*sheet);
    const double borderWas = extentOn(*sheet, "Border", 0);
    const double viewsWas = extentOn(*sheet, "Visible", 0);

    {
        FormFiller form(QStringLiteral("Title Block"), FormAnswers()
                                                           .text("title", "Bracket")
                                                           .choose("paper", "A4")
                                                           .choose("orientation", "Portrait"));
        trigger(w, "action_drawing_title_block");
        ASSERT_TRUE(form.seen());
    }
    {
        FormFiller form(QStringLiteral("Drawing Scale"), FormAnswers().choose("scale", "2:1"));
        trigger(w, "action_drawing_scale");
        ASSERT_TRUE(form.seen());
    }
    ASSERT_EQ(sheet->undoStack().undoCount(), 2u);
    const QString titled = titleBlockText(*sheet);
    const double atTwo = extentOn(*sheet, "Visible", 0);
    EXPECT_TRUE(sheet->isDirty());

    trigger(w, "action_undo");  // the scale
    EXPECT_FALSE(titleBlockText(*sheet).contains(QStringLiteral("SCALE: 2:1")));
    EXPECT_LT(extentOn(*sheet, "Visible", 0), atTwo);
    EXPECT_TRUE(titleBlockText(*sheet).contains(QStringLiteral("Bracket")));
    EXPECT_TRUE(sheet->isDirty());

    trigger(w, "action_undo");  // the title block and the paper
    EXPECT_EQ(titleBlockText(*sheet), titleWas);
    EXPECT_NEAR(extentOn(*sheet, "Border", 0), borderWas, 1e-6) << "A3 landscape again";
    EXPECT_NEAR(extentOn(*sheet, "Visible", 0), viewsWas, 1e-6);
    EXPECT_FALSE(sheet->isDirty()) << "back where it was saved";

    trigger(w, "action_redo");
    trigger(w, "action_redo");
    EXPECT_EQ(titleBlockText(*sheet), titled);
    EXPECT_NEAR(extentOn(*sheet, "Visible", 0), atTwo, 1e-6);
    EXPECT_NEAR(extentOn(*sheet, "Border", 0), 210.0 - 20.0, 1e-6) << "A4 portrait again";
    EXPECT_TRUE(sheet->isDirty());
}

// What was drawn by hand inside a view moves with it, and a move undone takes
// it back: just what moved, not what lay where the view went.
TEST(DrawingsTest, AMovedViewTakesItsNotesBackWhenUndone) {
    QTemporaryDir dir;
    const QString block = dir.filePath(QStringLiteral("block.hzpart"));
    saveBlock(block, 10);
    const hz::model::Drawing layout = layoutOf(block);
    const hz::model::DrawingView& iso = layout.views[3];
    MainWindow w;
    hz::doc::Document* sheet = drawingOfOpenPart(w, block);
    ASSERT_NE(sheet, nullptr);
    const hz::math::Vec2 at{iso.placement.x + iso.sheetWidth() / 2.0,
                            iso.placement.y + iso.sheetHeight() / 2.0};
    const hz::math::Vec2 to{at.x - 20.0, at.y - 15.0};
    // A note in the view, and one where the view's centre goes, outside it.
    auto inView = std::make_shared<hz::draft::DraftLine>(hz::math::Vec2(at.x - 1.0, at.y),
                                                         hz::math::Vec2(at.x + 1.0, at.y));
    auto there = std::make_shared<hz::draft::DraftLine>(hz::math::Vec2(to.x - 1.0, to.y - 30.0),
                                                        hz::math::Vec2(to.x + 1.0, to.y - 30.0));
    sheet->addEntity(inView);
    sheet->addEntity(there);

    ToolDriver drive(w);
    trigger(w, "action_move_view");
    drive.click(at);
    drive.click(to);
    ASSERT_TRUE(waitUntil([&] { return selecting(w); }, 5000)) << "back to Select";
    const hz::math::Vec2 moved = inView->start();
    ASSERT_GT(std::abs(moved.x - (at.x - 1.0)), 10.0) << "the note went with the view";
    EXPECT_NEAR(there->start().x, to.x - 1.0, 1e-9) << "what was outside it stayed";

    trigger(w, "action_undo");
    EXPECT_NEAR(inView->start().x, at.x - 1.0, 1e-9);
    EXPECT_NEAR(inView->start().y, at.y, 1e-9);
    EXPECT_NEAR(there->start().x, to.x - 1.0, 1e-9) << "not taken along by the undo";
    EXPECT_NEAR(there->start().y, to.y - 30.0, 1e-9);

    trigger(w, "action_redo");
    EXPECT_NEAR(inView->start().x, moved.x, 1e-9);
    EXPECT_NEAR(there->start().x, to.x - 1.0, 1e-9);
}

// A form accepted as it was changes nothing: no step, and the sheet is not
// modified.
TEST(DrawingsTest, AFormAcceptedUnchangedIsNoStep) {
    QTemporaryDir dir;
    const QString block = dir.filePath(QStringLiteral("block.hzpart"));
    saveBlock(block, 10);
    MainWindow w;
    hz::doc::Document* sheet = drawingOfOpenPart(w, block);
    ASSERT_NE(sheet, nullptr);
    sheet->setDirty(false);
    {
        FormFiller form(QStringLiteral("Title Block"), FormAnswers());
        trigger(w, "action_drawing_title_block");
        ASSERT_TRUE(form.seen());
    }
    EXPECT_EQ(sheet->undoStack().undoCount(), 0u);
    EXPECT_FALSE(sheet->isDirty());
}

// An undo when the part cannot be read still takes its step: the sheet's
// notes go back at once, and the redo, once the part is back, brings them
// forward once.
TEST(DrawingsTest, AnUndoWhileThePartCannotBeReadStillTakesItsStep) {
    QTemporaryDir dir;
    const QString block = dir.filePath(QStringLiteral("block.hzpart"));
    saveBlock(block, 10);
    const hz::model::Drawing layout = layoutOf(block);
    const hz::model::DrawingView& iso = layout.views[3];
    MainWindow w;
    hz::doc::Document* sheet = drawingOfOpenPart(w, block);
    ASSERT_NE(sheet, nullptr);
    // The part's tab closed: the sheet is drawn from its file.
    QTabBar* tabs = tabBar(w);
    for (int i = 0; i < tabs->count(); ++i) {
        if (tabs->tabText(i).startsWith(QStringLiteral("block.hzpart"))) {
            emit tabs->tabCloseRequested(i);
            break;
        }
    }
    ASSERT_EQ(w.activeDocument(), sheet);
    const hz::math::Vec2 at{iso.placement.x + iso.sheetWidth() / 2.0,
                            iso.placement.y + iso.sheetHeight() / 2.0};
    auto note = std::make_shared<hz::draft::DraftLine>(hz::math::Vec2(at.x - 1.0, at.y),
                                                       hz::math::Vec2(at.x + 1.0, at.y));
    sheet->addEntity(note);
    ToolDriver drive(w);
    trigger(w, "action_move_view");
    drive.click(at);
    drive.click({at.x - 20.0, at.y - 15.0});
    ASSERT_TRUE(waitUntil([&] { return selecting(w); }, 5000));
    const hz::math::Vec2 moved = note->start();
    ASSERT_GT(std::abs(moved.x - (at.x - 1.0)), 10.0);

    // The part's file gone, and the sheet asked to read it again.
    ASSERT_TRUE(QFile::remove(block));
    trigger(w, "action_update_drawing");
    trigger(w, "action_undo");
    EXPECT_NEAR(note->start().x, at.x - 1.0, 1e-9) << "back, though the views were not drawn";
    EXPECT_NEAR(note->start().y, at.y, 1e-9);

    saveBlock(block, 10);
    trigger(w, "action_redo");
    EXPECT_NEAR(note->start().x, moved.x, 1e-9) << "forward once, not twice";
    EXPECT_NEAR(note->start().y, moved.y, 1e-9);
}

// A sheet read again from its file draws its views afresh, and a note in a
// view moves with it again. An undo made while the part could not be read
// leaves the views behind their notes, until they are next drawn; read
// again after it, with no change to the part to draw them, the next view
// moved left its notes where they were.
TEST(DrawingsTest, ASheetReadAgainAfterAnUndoWithoutItsPartMovesNotesWithViews) {
    QTemporaryDir dir;
    const QString block = dir.filePath(QStringLiteral("block.hzpart"));
    saveBlock(block, 10);
    const hz::model::Drawing layout = layoutOf(block);
    const hz::model::DrawingView& iso = layout.views[3];
    MainWindow w;
    hz::doc::Document* sheet = drawingOfOpenPart(w, block);
    ASSERT_NE(sheet, nullptr);
    QTabBar* tabs = tabBar(w);
    for (int i = 0; i < tabs->count(); ++i) {
        if (tabs->tabText(i).startsWith(QStringLiteral("block.hzpart"))) {
            emit tabs->tabCloseRequested(i);
            break;
        }
    }
    ASSERT_EQ(w.activeDocument(), sheet);
    const QString sheetFile = dir.filePath(QStringLiteral("block.hzdwg"));
    hz::io::DrawingDocumentSpec spec = savedSpec(w, sheetFile);
    ASSERT_FALSE(sheet->isDirty());
    w.findChild<QTimer*>(QStringLiteral("partWatchTimer"))->setInterval(10);

    // A view moved, and the move undone while the part cannot be read.
    const hz::math::Vec2 at{iso.placement.x + iso.sheetWidth() / 2.0,
                            iso.placement.y + iso.sheetHeight() / 2.0};
    ToolDriver drive(w);
    trigger(w, "action_move_view");
    drive.click(at);
    drive.click({at.x - 20.0, at.y - 15.0});
    ASSERT_TRUE(waitUntil([&] { return selecting(w); }, 5000));
    const std::filesystem::path partPath(block.toStdString());
    const auto partTime = std::filesystem::last_write_time(partPath);
    ASSERT_TRUE(QFile::remove(block));
    trigger(w, "action_update_drawing");
    trigger(w, "action_undo");

    // The part back as it was, with the time it had (as a copy put back
    // keeps it): nothing tells the sheet the part changed, so nothing draws
    // it again. Then the sheet's file changed by another program: read
    // again, drawn from what it says.
    saveBlock(block, 10);
    std::filesystem::last_write_time(partPath, partTime);
    ASSERT_FALSE(sheet->isDirty());
    spec.titleBlock.title = "Read again";
    ASSERT_TRUE(hz::io::DrawingDocumentIO::save(sheetFile.toStdString(), spec));
    const std::filesystem::path path(sheetFile.toStdString());
    std::filesystem::last_write_time(
        path, std::filesystem::last_write_time(path) + std::chrono::seconds(2));
    ASSERT_TRUE(waitUntil(
        [&] { return titleBlockText(*sheet).contains(QStringLiteral("Read again")); }, 5000));

    // A note in the view, and the view moved: the note goes with it.
    auto note = std::make_shared<hz::draft::DraftLine>(hz::math::Vec2(at.x - 1.0, at.y),
                                                       hz::math::Vec2(at.x + 1.0, at.y));
    sheet->addEntity(note);
    trigger(w, "action_move_view");
    drive.click(at);
    drive.click({at.x - 20.0, at.y - 15.0});
    ASSERT_TRUE(waitUntil([&] { return selecting(w); }, 5000));
    EXPECT_GT(std::abs(note->start().x - (at.x - 1.0)), 10.0) << "the note moved with its view";
}

namespace {

/// A 60 x 20 x 10 plate with three counterbored holes through it, 20 apart
/// (one Hole and a pattern of it), saved at @p path.
void saveHoledPlate(const QString& path) {
    hz::doc::Document part;
    part.setType(hz::doc::DocumentType::Part);
    auto box = hz::doc::PrimitiveFeature::makeBox(60, 20, 10);
    const std::string top = box->featureID() + "/top";
    part.featureTree().addFeature(std::move(box));
    auto drill = hz::doc::HoleFeature::make(top, Vec3(10, 10, 99), 6.6, 10);
    ASSERT_TRUE(drill->setParameter("type", 1.0));    // counterbore
    ASSERT_TRUE(drill->setParameter("extent", 1.0));  // through all
    ASSERT_TRUE(drill->setParameter("boreDiameter", 11.0));
    ASSERT_TRUE(drill->setParameter("boreDepth", 6.4));
    const std::string hole = drill->featureID();
    part.featureTree().addFeature(std::move(drill));
    auto three = hz::doc::PatternFeature::makeLinear(Vec3(1, 0, 0), 20.0, 3);
    three->setTargets({hole});
    part.featureTree().addFeature(std::move(three));
    ASSERT_TRUE(part.rebuildModel()) << part.lastBuildMessage();
    ASSERT_TRUE(hz::io::NativeFormat::save(path.toStdString(), part));
}

}  // namespace

// A hole's edge clicked: the hole called out with its size, its counterbore
// and how many the part has, as one undo step; Remove Dimension on it takes
// the callout away.
TEST(DrawingsTest, AHoleIsCalledOutWithItsSizeAndCount) {
    QTemporaryDir dir;
    const QString plate = dir.filePath(QStringLiteral("plate.hzpart"));
    saveHoledPlate(plate);
    const hz::model::Drawing layout = layoutOf(plate);
    // A point on the first hole's counterbore rim, and on a copy's, in the
    // top view.
    std::optional<hz::math::Vec2> onRim;
    std::optional<hz::math::Vec2> onCopy;
    for (const auto& view : layout.views) {
        if (view.kind != hz::model::StandardView::Top) continue;
        for (const auto& e : view.edges) {
            const std::string name = hz::model::logicalEdge(e.sourceEdge.tag());
            if (e.visibility != hz::model::ProjectedEdge::Visibility::Visible ||
                name.find("/bore") == std::string::npos || name.find('|') == std::string::npos ||
                name.find("Floor") != std::string::npos) {
                continue;
            }
            const auto at = view.toSheet({(e.a.x + e.b.x) / 2.0, (e.a.y + e.b.y) / 2.0});
            if (name.find("pattern") == std::string::npos) {
                if (!onRim) onRim = at;
            } else if (!onCopy) {
                onCopy = at;
            }
        }
    }
    ASSERT_TRUE(onRim.has_value());
    ASSERT_TRUE(onCopy.has_value());

    MainWindow w;
    hz::doc::Document* sheet = drawingOfOpenPart(w, plate);
    ASSERT_NE(sheet, nullptr);
    const std::size_t steps = sheet->undoStack().undoCount();
    ToolDriver drive(w);
    trigger(w, "action_add_hole_callout");
    drive.click(*onRim);
    const auto calledOut = [&] {
        const QStringList texts = dimensionTexts(*sheet);
        return texts.filter(QStringLiteral("CBORE")).size() == 1;
    };
    ASSERT_TRUE(waitUntil(calledOut, 5000))
        << w.statusBar()->currentMessage().toStdString() << " / "
        << dimensionTexts(*sheet).join(", ").toStdString();
    const QStringList texts = dimensionTexts(*sheet);
    EXPECT_EQ(texts.filter(QStringLiteral("3× ⌀6.6")).size(), 1) << texts.join(", ").toStdString();
    EXPECT_EQ(sheet->undoStack().undoCount(), steps + 1);

    trigger(w, "action_undo");
    EXPECT_TRUE(dimensionTexts(*sheet).filter(QStringLiteral("CBORE")).isEmpty());
    trigger(w, "action_redo");
    EXPECT_TRUE(calledOut());

    // Called out already, from a copy's rim too: said, nothing added.
    drive.click(*onCopy);
    ASSERT_TRUE(waitUntil(
        [&] { return w.statusBar()->currentMessage().contains(QStringLiteral("already")); }, 5000));
    EXPECT_EQ(dimensionTexts(*sheet).filter(QStringLiteral("CBORE")).size(), 1);
    drive.key(Qt::Key_Escape);

    // Laid out again at another scale, the views keep their callouts.
    {
        FormFiller form(QStringLiteral("Drawing Scale"), FormAnswers().choose("scale", "1:1"));
        trigger(w, "action_drawing_scale");
        ASSERT_TRUE(form.seen());
    }
    EXPECT_TRUE(titleBlockText(*sheet).contains(QStringLiteral("SCALE: 1:1")));
    EXPECT_TRUE(calledOut()) << dimensionTexts(*sheet).join(", ").toStdString();

    // Removed from any edge of the hole: here a copy's.
    trigger(w, "action_remove_drawing_dimension");
    drive.click(*onCopy);
    ASSERT_TRUE(waitUntil(
        [&] { return dimensionTexts(*sheet).filter(QStringLiteral("CBORE")).isEmpty(); }, 5000));
}

namespace {

QStringList toleranceTexts(const hz::doc::Document& sheet) {
    QStringList texts;
    for (const auto& entity : sheet.draftDocument().entities()) {
        if (entity->layer() != "Tolerances") continue;
        if (const auto* t = dynamic_cast<const hz::draft::DraftText*>(entity.get())) {
            texts << QString::fromStdString(t->text());
        }
    }
    return texts;
}

}  // namespace

TEST(DrawingsTest, AHolesPositionIsTolerancedToADatum) {
    QTemporaryDir dir;
    const QString plate = dir.filePath(QStringLiteral("plate.hzpart"));
    saveHoledPlate(plate);
    const hz::model::Drawing layout = layoutOf(plate);
    // In the top view: a point on the first hole's counterbore rim, and the
    // middle of the plate's longest side.
    std::optional<hz::math::Vec2> onRim;
    std::optional<hz::math::Vec2> onSide;
    double longest = 0.0;
    for (const auto& view : layout.views) {
        if (view.kind != hz::model::StandardView::Top) continue;
        for (const auto& e : view.edges) {
            if (e.visibility != hz::model::ProjectedEdge::Visibility::Visible) continue;
            const std::string name = hz::model::logicalEdge(e.sourceEdge.tag());
            const auto at = view.toSheet({(e.a.x + e.b.x) / 2.0, (e.a.y + e.b.y) / 2.0});
            if (name.find("hole") == std::string::npos) {
                const double length = std::hypot(e.b.x - e.a.x, e.b.y - e.a.y);
                if (length > longest) {
                    longest = length;
                    onSide = at;
                }
            } else if (!onRim && name.find("/bore") != std::string::npos &&
                       name.find('|') != std::string::npos &&
                       name.find("Floor") == std::string::npos &&
                       name.find("pattern") == std::string::npos) {
                onRim = at;
            }
        }
    }
    ASSERT_TRUE(onRim.has_value());
    ASSERT_TRUE(onSide.has_value());

    MainWindow w;
    hz::doc::Document* sheet = drawingOfOpenPart(w, plate);
    ASSERT_NE(sheet, nullptr);
    const std::size_t steps = sheet->undoStack().undoCount();
    ToolDriver drive(w);
    const auto positionForm = [] {
        return FormAnswers()
            .choose("characteristic", "Position")
            .number("tolerance", 0.2)
            .chooseContaining("zone", "cylinder")
            .chooseContaining("condition", "MMC")
            .choose("primary", "A");
    };

    // A position refers to a datum: with none on the sheet, said at once.
    {
        FormFiller form(
            QStringLiteral("Add Geometric Tolerance"),
            FormAnswers().choose("characteristic", "Position").number("tolerance", 0.2));
        trigger(w, "action_add_tolerance");
        ASSERT_TRUE(form.seen());
    }
    EXPECT_TRUE(w.statusBar()->currentMessage().contains(QStringLiteral("needs a datum")))
        << w.statusBar()->currentMessage().toStdString();
    EXPECT_EQ(sheet->undoStack().undoCount(), steps);

    // Datum A, the letter offered, on the plate's side.
    {
        FormFiller form(QStringLiteral("Add Datum Feature"), FormAnswers());
        trigger(w, "action_add_datum");
        ASSERT_TRUE(form.seen());
    }
    drive.click(*onSide);
    ASSERT_TRUE(
        waitUntil([&] { return toleranceTexts(*sheet).contains(QStringLiteral("A")); }, 5000))
        << w.statusBar()->currentMessage().toStdString();
    drive.key(Qt::Key_Escape);
    EXPECT_EQ(sheet->undoStack().undoCount(), steps + 1);

    // The hole's position, at MMC, to A: under the hole's size, in a frame.
    {
        FormFiller form(QStringLiteral("Add Geometric Tolerance"), positionForm());
        trigger(w, "action_add_tolerance");
        ASSERT_TRUE(form.seen());
    }
    drive.click(*onRim);
    const QString zone = QStringLiteral("⌀") + QStringLiteral("0.2");
    const auto framed = [&] { return toleranceTexts(*sheet).contains(zone); };
    ASSERT_TRUE(waitUntil(framed, 5000)) << w.statusBar()->currentMessage().toStdString() << " / "
                                         << toleranceTexts(*sheet).join(", ").toStdString();
    EXPECT_TRUE(toleranceTexts(*sheet).contains(QStringLiteral("M")));
    EXPECT_EQ(toleranceTexts(*sheet).count(QStringLiteral("A")), 2) << "the datum and the frame's";
    EXPECT_EQ(sheet->undoStack().undoCount(), steps + 2);

    // The same frame again on the same hole: said, nothing added.
    drive.click(*onRim);
    ASSERT_TRUE(waitUntil(
        [&] { return w.statusBar()->currentMessage().contains(QStringLiteral("already")); }, 5000));
    EXPECT_EQ(sheet->undoStack().undoCount(), steps + 2);
    drive.key(Qt::Key_Escape);

    trigger(w, "action_undo");
    EXPECT_FALSE(framed());
    trigger(w, "action_redo");
    EXPECT_TRUE(framed());

    // Its datum removed: said, as the frame still refers to it.
    trigger(w, "action_remove_drawing_dimension");
    drive.click(*onSide);
    ASSERT_TRUE(
        waitUntil([&] { return toleranceTexts(*sheet).count(QStringLiteral("A")) == 1; }, 5000));
    EXPECT_TRUE(w.statusBar()->currentMessage().contains(QStringLiteral("datum A")))
        << w.statusBar()->currentMessage().toStdString();
    drive.key(Qt::Key_Escape);
    trigger(w, "action_undo");
    EXPECT_EQ(toleranceTexts(*sheet).count(QStringLiteral("A")), 2);

    // Laid out again at another scale, the views keep their frames and datums.
    {
        FormFiller form(QStringLiteral("Drawing Scale"), FormAnswers().choose("scale", "1:1"));
        trigger(w, "action_drawing_scale");
        ASSERT_TRUE(form.seen());
    }
    EXPECT_TRUE(framed()) << toleranceTexts(*sheet).join(", ").toStdString();
    EXPECT_EQ(toleranceTexts(*sheet).count(QStringLiteral("A")), 2);
}

// ---------------------------------------------------------------------------
// Drawings from the exact part (stage 3)
// ---------------------------------------------------------------------------

namespace {

/// The x of each straight upright line on @p sheet's Visible layer @p length long: a cylinder's
/// outlines seen from the front and from the side, sorted.
std::vector<double> uprights(const hz::doc::Document& sheet, double length) {
    std::vector<double> xs;
    for (const auto& entity : sheet.draftDocument().entities()) {
        if (entity->layer() != "Visible") continue;
        const auto* line = dynamic_cast<const hz::draft::DraftLine*>(entity.get());
        if (line == nullptr) continue;
        const auto a = line->start();
        const auto b = line->end();
        if (std::abs(a.x - b.x) < 1e-9 && std::abs(std::abs(a.y - b.y) - length) < 1e-6) {
            xs.push_back(a.x);
        }
    }
    std::sort(xs.begin(), xs.end());
    return xs;
}

}  // namespace

// A sheet of an exact part is drawn from its exact faces, cut for the scale it is drawn at, and
// cut again when that changes: a cylinder of radius 50 and height 40, its faceted part 45 sides
// round (whose front outline at -x lies 0.12 mm inside), has both outlines of its front and side
// views within 0.01 mm on paper of 100 mm apart at 1:1, and of 200 mm at 2:1, where the copy
// cut for 1:1 left the side view's 0.02 mm inside each.
TEST(DrawingsTest, AnExactPartsSheetIsCutForTheScaleItIsDrawnAt) {
    QTemporaryDir dir;
    const QString path = dir.filePath(QStringLiteral("drum.hzpart"));
    {
        hz::doc::Document part;
        part.setType(hz::doc::DocumentType::Part);
        auto drum = hz::doc::PrimitiveFeature::makeCylinder(50, 40);
        ASSERT_TRUE(drum->setParameter("segments", 45));
        part.featureTree().addFeature(std::move(drum));
        ASSERT_TRUE(part.rebuildModel());
        ASSERT_NE(part.exactSolid(), nullptr);
        ASSERT_TRUE(hz::io::NativeFormat::save(path.toStdString(), part));
    }
    MainWindow w;
    hz::doc::Document* sheet = drawingOfOpenPart(w, path);
    ASSERT_NE(sheet, nullptr);
    for (const char* scale : {"1:1", "2:1"}) {
        SCOPED_TRACE(scale);
        {
            FormFiller form(QStringLiteral("Drawing Scale"), FormAnswers().choose("scale", scale));
            trigger(w, "action_drawing_scale");
            ASSERT_TRUE(form.seen());
        }
        const double s = std::string(scale) == "1:1" ? 1.0 : 2.0;
        const std::vector<double> xs = uprights(*sheet, 40.0 * s);
        ASSERT_EQ(xs.size(), 4u) << "an outline each side, in the front view and the side view";
        for (const std::size_t first : {0u, 2u}) {
            const double apart = xs[first + 1] - xs[first];
            EXPECT_LE(apart, 100.0 * s + 1e-9);
            EXPECT_GE(apart, 100.0 * s - 2.0 * 0.01) << "within 0.01 mm on paper each side";
        }
    }
}

// Part format 33: a sheet of before it, of a part or of an assembly, keeps its edges by names of
// when Booleans were done on facets. The window reads each as the part has the edge now and draws
// it there; one it cannot tell is said when the sheet opens, and kept in its file apart from the
// others, not drawn on another edge.
TEST(DrawingsTest, AnOldSheetIsReadAsItsPartsHaveTheirEdgesNow) {
    QTemporaryDir dir;
    ASSERT_TRUE(dir.isValid());
    const auto writeOld = [&dir](const char* name, nlohmann::json root) {
        std::ofstream(dir.filePath(QString::fromLatin1(name)).toStdString()) << root.dump();
    };
    // A plate drilled through and grooved across its top, saved as format 32.
    hz::doc::Document plate;
    plate.setType(hz::doc::DocumentType::Part);
    auto block = hz::doc::PrimitiveFeature::makeBox(40, 20, 5);
    block->restoreFeatureID("plate");
    plate.featureTree().addFeature(std::move(block));
    auto hole = hz::doc::HoleFeature::make("plate/top", Vec3(10, 10, 5), 6, 5);
    hole->restoreFeatureID("hole_1");
    ASSERT_TRUE(hole->setParameter("extent", 1.0));  // through all
    plate.featureTree().addFeature(std::move(hole));
    auto groove = hz::doc::PrimitiveFeature::makeBox(4, 30, 3);
    groove->restoreFeatureID("groove");
    ASSERT_TRUE(groove->setVector("basePoint", Vec3(18, -5, 3)));
    groove->setOperation(hz::doc::BodyOperation::Cut);
    plate.featureTree().addFeature(std::move(groove));
    nlohmann::json part = nlohmann::json::parse(hz::io::NativeFormat::documentToJson(plate, false));
    part["version"] = 32;
    writeOld("plate.hzpart", part);
    hz::doc::AssemblyDocument bench;
    hz::doc::ComponentInstance placed;
    placed.partPath = "plate.hzpart";
    const std::string prefix = hz::doc::AssemblyDocument::namePrefix(bench.addComponent(placed));
    placed.transform = hz::math::Mat4::translation(Vec3(60, 0, 0));
    bench.addComponent(placed);
    const QString benchPath = dir.filePath(QStringLiteral("bench.hzasm"));
    nlohmann::json assembly =
        nlohmann::json::parse(hz::io::NativeFormat::assemblyToJson(bench, benchPath.toStdString()));
    assembly["version"] = 32;
    writeOld("bench.hzasm", assembly);

    for (const bool ofAssembly : {false, true}) {
        SCOPED_TRACE(ofAssembly ? "of an assembly" : "of a part");
        const std::string at = ofAssembly ? prefix : std::string();
        const std::string split = at + "plate/edge:front|top/piece:1/piece:1";
        writeOld(
            "old.hzdwg",
            {{"part", ofAssembly ? "bench.hzasm" : "plate.hzpart"},
             {"version", 5},
             {"views",
              {{{"kind", "Top"},
                {"direction", {0, 0, -1}},
                {"up", {0, 1, 0}},
                {"placement", {50, 100}},
                {"dimensions",
                 {{{"kind", "length"}, {"edge", at + "plate/edge:bottom/piece:1|left"}},
                  {{"kind", "diameter"}, {"edge", at + "edge:hole_1/wall|plate/bottom/piece:0"}},
                  {{"kind", "length"}, {"edge", split}}}}}}}});
        const QString file = dir.filePath(QStringLiteral("old.hzdwg"));
        MainWindow w;
        hz::test::DialogResponder report(QMessageBox::Ok, QStringLiteral("Not Everything Was Read"),
                                         30'000);
        ASSERT_TRUE(w.openPath(file));
        report.waitForDialog(30'000);
        ASSERT_TRUE(report.seen()) << "what cannot be told is said";
        EXPECT_TRUE(report.detailedText().contains(QString::fromStdString(
            "view 1: a length on " + split +
            ", which is not carried over (the pieces are numbered anew): place it again")))
            << report.detailedText().toStdString();
        EXPECT_EQ(report.detailedText().count(QStringLiteral("view 1")), 1)
            << report.detailedText().toStdString();

        // The length and the diameter, drawn; the sheet saved, by the names they have now.
        w.activeDocument()->setDirty(true);
        const auto spec = savedSpec(w, file);
        ASSERT_EQ(spec.views.size(), 1u);
        ASSERT_EQ(spec.views[0].dimensions.size(), 2u);
        EXPECT_EQ(spec.views[0].dimensions[0].edge, at + "plate/edge:bottom|left");
        EXPECT_EQ(spec.views[0].dimensions[1].edge, at + "edge:hole_1/wall|plate/bottom");
        ASSERT_EQ(spec.views[0].former.count(hz::doc::NameAge::BeforeBooleans), 1u);
        const auto& former = spec.views[0].former.at(hz::doc::NameAge::BeforeBooleans);
        ASSERT_EQ(former.dimensions.size(), 1u);
        EXPECT_EQ(former.dimensions[0].edge, split);
        QStringList figures;
        for (const auto& entity : w.activeDocument()->draftDocument().entities()) {
            if (const auto* d = dynamic_cast<const hz::draft::DraftDimension*>(entity.get())) {
                figures << QString::number(d->computedValue());
            } else if (const auto* t = dynamic_cast<const hz::draft::DraftText*>(entity.get())) {
                figures << QString::fromStdString(t->text());
            }
        }
        EXPECT_FALSE(figures.filter(QStringLiteral("20")).isEmpty())
            << figures.join(", ").toStdString();
        EXPECT_FALSE(
            figures.filter(QRegularExpression(QStringLiteral("^\\D*6(\\.0*)?$"))).isEmpty())
            << figures.join(", ").toStdString();
    }
}
