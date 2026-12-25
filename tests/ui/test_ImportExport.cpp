// File ▸ Import and File ▸ Export (Phase 107): STEP, STL, glTF and DXF are
// reachable from the window, and a file that is not read whole says so.

#include <gtest/gtest.h>

#include <QAction>
#include <QCoreApplication>
#include <QDir>
#include <QElapsedTimer>
#include <QFile>
#include <QFileInfo>
#include <QMessageBox>
#include <QStatusBar>
#include <QTabBar>
#include <QTemporaryDir>
#include <QToolButton>
#include <QTreeWidget>
#include <fstream>
#include <memory>
#include <nlohmann/json.hpp>
#include <string>
#include <utility>
#include <vector>

#include "UiTestSupport.h"
#include "horizon/document/Document.h"
#include "horizon/document/FeatureTree.h"
#include "horizon/document/Sketch.h"
#include "horizon/document/UndoStack.h"
#include "horizon/drafting/BlockDefinition.h"
#include "horizon/drafting/DraftBlockRef.h"
#include "horizon/drafting/DraftLine.h"
#include "horizon/drafting/Layer.h"
#include "horizon/fileio/DxfFormat.h"
#include "horizon/fileio/NativeFormat.h"
#include "horizon/fileio/StepFormat.h"
#include "horizon/modeling/MassProperties.h"
#include "horizon/modeling/Naming.h"
#include "horizon/modeling/PrimitiveFactory.h"
#include "horizon/topology/Solid.h"
#include "horizon/topology/TopologyID.h"
#include "horizon/ui/DwgImport.h"
#include "horizon/ui/MainWindow.h"
#include "horizon/ui/ViewportWidget.h"

using hz::math::Vec2;
using hz::test::DialogResponder;
using hz::test::FilePicker;
using hz::test::FormAnswers;
using hz::test::FormFiller;
using hz::test::PartWindow;
using hz::ui::MainWindow;

namespace {

QAction* action(MainWindow& w, const char* name) {
    auto* found = w.findChild<QAction*>(QString::fromLatin1(name));
    EXPECT_NE(found, nullptr) << name;
    return found;
}

QAction* menuAction(MainWindow& w, const QString& text) {
    for (QAction* a : w.findChildren<QAction*>()) {
        if (a->text() == text) return a;
    }
    ADD_FAILURE() << "no menu item " << text.toStdString();
    return nullptr;
}

double partVolume(const hz::doc::Document& doc) {
    return doc.solid() ? hz::model::MassPropertiesCalculator::compute(*doc.solid()).volume : 0.0;
}

/// A 2 x 3 x 4 box made with the Box command.
void makeBox(MainWindow& w) {
    FormFiller filler(QStringLiteral("Box"), FormAnswers()
                                                 .number(QStringLiteral("size0"), 2.0)
                                                 .number(QStringLiteral("size1"), 3.0)
                                                 .number(QStringLiteral("size2"), 4.0));
    action(w, "action_box")->trigger();
    ASSERT_TRUE(filler.seen());
    ASSERT_NEAR(partVolume(*w.activeDocument()), 24.0, 1e-9);
}

}  // namespace

TEST(ImportExportTest, APartExportsAsStepStlAndGltf) {
    QTemporaryDir dir;
    ASSERT_TRUE(dir.isValid());
    PartWindow w;
    makeBox(w);

    for (const auto& [name, file] :
         {std::pair{"export_step", "part.step"}, std::pair{"export_stl", "part.stl"},
          std::pair{"export_gltf", "part.glb"}}) {
        const QString path = dir.filePath(QString::fromLatin1(file));
        {
            FilePicker picker(path);
            action(w, name)->trigger();
        }
        EXPECT_TRUE(QFileInfo::exists(path)) << file;
        EXPECT_GT(QFileInfo(path).size(), 84) << file;
    }

    // And what was written as STEP reads back as the same body.
    const auto solids =
        hz::io::StepFormat::load(dir.filePath(QStringLiteral("part.step")).toStdString());
    ASSERT_EQ(solids.size(), 1u);
    EXPECT_NEAR(hz::model::MassPropertiesCalculator::compute(*solids[0]).volume, 24.0, 1e-9);
}

TEST(ImportExportTest, ImportingStepMakesAPartOfItsBodies) {
    QTemporaryDir dir;
    ASSERT_TRUE(dir.isValid());
    const QString path = dir.filePath(QStringLiteral("bracket.step"));
    auto box = hz::model::PrimitiveFactory::makeBox(3, 4, 5);
    ASSERT_TRUE(hz::io::StepFormat::save(path.toStdString(), {box.get()}));

    MainWindow w;
    {
        FilePicker picker(path);
        action(w, "import_step")->trigger();
    }
    hz::doc::Document& doc = *w.activeDocument();
    ASSERT_EQ(doc.featureTree().featureCount(), 1u);
    EXPECT_NE(dynamic_cast<const hz::doc::ImportedBodyFeature*>(doc.featureTree().feature(0)),
              nullptr);
    EXPECT_NEAR(partVolume(doc), 60.0, 1e-9);
    EXPECT_TRUE(doc.isDirty()) << "an imported part has not been saved anywhere";
}

TEST(ImportExportTest, ImportingDxfAddsToTheDrawingInOneUndoableStep) {
    QTemporaryDir dir;
    ASSERT_TRUE(dir.isValid());
    const QString path = dir.filePath(QStringLiteral("plan.dxf"));
    {
        hz::doc::Document source;
        source.draftDocument().addEntity(
            std::make_shared<hz::draft::DraftLine>(Vec2(0, 0), Vec2(5, 0)));
        source.draftDocument().addEntity(
            std::make_shared<hz::draft::DraftLine>(Vec2(5, 0), Vec2(5, 5)));
        std::string error;
        ASSERT_TRUE(hz::io::DxfFormat::save(path.toStdString(), source, &error)) << error;
    }

    MainWindow w;
    hz::doc::Document& doc = *w.activeDocument();
    doc.draftDocument().addEntity(std::make_shared<hz::draft::DraftLine>(Vec2(0, 0), Vec2(-1, 0)));
    {
        FilePicker picker(path);
        action(w, "import_dxf")->trigger();
    }
    EXPECT_EQ(doc.draftDocument().entities().size(), 3u);
    action(w, "action_undo")->trigger();
    EXPECT_EQ(doc.draftDocument().entities().size(), 1u) << "one step takes the import away";
}

TEST(ImportExportTest, UndoingADxfImportTakesItsLayersAndBlocksToo) {
    QTemporaryDir dir;
    ASSERT_TRUE(dir.isValid());
    const QString path = dir.filePath(QStringLiteral("bolts.dxf"));
    {
        hz::doc::Document source;
        hz::draft::LayerProperties dims;
        dims.name = "Dimensions";
        source.layerManager().addLayer(dims);
        auto bolt = std::make_shared<hz::draft::BlockDefinition>();
        bolt->name = "Bolt";
        bolt->entities.push_back(std::make_shared<hz::draft::DraftLine>(Vec2(0, 0), Vec2(1, 0)));
        source.draftDocument().blockTable().addBlock(bolt);
        source.draftDocument().addEntity(
            std::make_shared<hz::draft::DraftBlockRef>(bolt, Vec2(5, 5)));
        auto line = std::make_shared<hz::draft::DraftLine>(Vec2(0, 0), Vec2(2, 0));
        line->setLayer("Dimensions");
        source.draftDocument().addEntity(line);
        std::string error;
        ASSERT_TRUE(hz::io::DxfFormat::save(path.toStdString(), source, &error)) << error;
    }

    MainWindow w;
    hz::doc::Document& doc = *w.activeDocument();
    {
        FilePicker picker(path);
        action(w, "import_dxf")->trigger();
    }
    ASSERT_NE(doc.layerManager().getLayer("Dimensions"), nullptr);
    ASSERT_NE(doc.draftDocument().blockTable().findBlock("Bolt"), nullptr);

    action(w, "action_undo")->trigger();
    EXPECT_TRUE(doc.draftDocument().entities().empty());
    EXPECT_EQ(doc.layerManager().getLayer("Dimensions"), nullptr) << "the import's layer goes too";
    EXPECT_EQ(doc.draftDocument().blockTable().findBlock("Bolt"), nullptr) << "and its block";
}

TEST(ImportExportTest, OpeningAFileWithDamagedItemsSaysWhatWasLeftOut) {
    QTemporaryDir dir;
    ASSERT_TRUE(dir.isValid());
    const QString path = dir.filePath(QStringLiteral("damaged.hcad"));
    {
        std::ofstream out(path.toStdString());
        out << R"({"version": 16, "type": "hcad", "entities": [
            {"type": "line", "id": 1, "start": {"x": 0, "y": 0}, "end": {"x": 1, "y": 0}},
            {"type": "line", "id": 2, "start": {"x": 0, "y": 0}}]})";
    }

    MainWindow w;
    DialogResponder report(QMessageBox::Ok, QStringLiteral("Not Everything Was Read"));
    {
        FilePicker picker(path);
        menuAction(w, QStringLiteral("&Open..."))->trigger();
    }
    report.waitForDialog(5000);
    ASSERT_TRUE(report.seen()) << "the omission is reported";
    EXPECT_TRUE(report.text().contains(QStringLiteral("1 item was left out")))
        << report.text().toStdString();
    EXPECT_EQ(w.activeDocument()->draftDocument().entities().size(), 1u);
}

TEST(ImportExportTest, AnInchDrawingIsScaledAndSaysSoWithoutAWarning) {
    QTemporaryDir dir;
    ASSERT_TRUE(dir.isValid());
    const QString path = dir.filePath(QStringLiteral("inches.dxf"));
    {
        std::ofstream out(path.toStdString());
        out << "0\nSECTION\n2\nHEADER\n9\n$INSUNITS\n70\n1\n0\nENDSEC\n"
               "0\nSECTION\n2\nENTITIES\n0\nLINE\n8\n0\n10\n0\n20\n0\n11\n1\n21\n0\n"
               "0\nENDSEC\n0\nEOF\n";
    }

    MainWindow w;
    DialogResponder warning(QMessageBox::Ok, QStringLiteral("Not Everything Was Read"));
    {
        FilePicker picker(path);
        action(w, "import_dxf")->trigger();
    }
    EXPECT_FALSE(warning.seen()) << "nothing was lost, so nothing to warn about";
    EXPECT_TRUE(w.statusBar()->currentMessage().contains(QStringLiteral("scaled by 25.4")))
        << w.statusBar()->currentMessage().toStdString();

    const auto& entities = w.activeDocument()->draftDocument().entities();
    ASSERT_EQ(entities.size(), 1u);
    const auto* line = dynamic_cast<const hz::draft::DraftLine*>(entities[0].get());
    ASSERT_NE(line, nullptr);
    EXPECT_NEAR((line->end() - line->start()).length(), 25.4, 1e-9);
}

TEST(ImportExportTest, AStepFileInMetresComesInAsMillimetresAndSaysSo) {
    QTemporaryDir dir;
    ASSERT_TRUE(dir.isValid());
    const QString path = dir.filePath(QStringLiteral("metres.step"));
    {
        auto box = hz::model::PrimitiveFactory::makeBox(1, 2, 3);
        std::string text = hz::io::StepFormat::toString({box.get()});
        const std::string mm = "SI_UNIT(.MILLI.,.METRE.)";
        const size_t at = text.find(mm);
        ASSERT_NE(at, std::string::npos);
        text.replace(at, mm.size(), "SI_UNIT($,.METRE.)");
        std::ofstream out(path.toStdString(), std::ios::binary);
        out << text;
    }

    MainWindow w;
    DialogResponder warning(QMessageBox::Ok, QStringLiteral("Not Everything Was Read"));
    {
        FilePicker picker(path);
        action(w, "import_step")->trigger();
    }
    EXPECT_FALSE(warning.seen()) << "nothing was lost, so nothing to warn about";
    EXPECT_TRUE(w.statusBar()->currentMessage().contains(QStringLiteral("metres")))
        << w.statusBar()->currentMessage().toStdString();
    EXPECT_NEAR(partVolume(*w.activeDocument()), 6.0e9, 6.0e9 * 1e-9);
}

// -- Plotting (Phase 127) ------------------------------------------------------

namespace {

hz::test::FormAnswers plotAnswers(const char* scale) {
    return hz::test::FormAnswers()
        .choose(QStringLiteral("paper"), QStringLiteral("A4"))
        .choose(QStringLiteral("orientation"), QStringLiteral("Landscape"))
        .choose(QStringLiteral("scale"), QString::fromLatin1(scale))
        .choose(QStringLiteral("colours"), QStringLiteral("As drawn"));
}

void drawALine(MainWindow& w) {
    w.activeDocument()->draftDocument().addEntity(
        std::make_shared<hz::draft::DraftLine>(hz::math::Vec2(0, 0), hz::math::Vec2(100, 40)));
}

QByteArray contents(const QString& path) {
    QFile file(path);
    return file.open(QIODevice::ReadOnly) ? file.readAll() : QByteArray();
}

}  // namespace

// A drawing plots to PDF and to SVG from the Export menu.
TEST(ImportExportTest, ADrawingPlotsToPdfAndSvg) {
    QTemporaryDir dir;
    ASSERT_TRUE(dir.isValid());
    MainWindow w;
    drawALine(w);
    for (const char* format : {"pdf", "svg"}) {
        const QString path = dir.filePath(QStringLiteral("plot.") + QString::fromLatin1(format));
        hz::test::FormFiller form(QStringLiteral("Export ") + QString::fromLatin1(format).toUpper(),
                                  plotAnswers("Fit to paper"));
        {
            FilePicker picker(path);
            w.findChild<QAction*>(QStringLiteral("export_") + QString::fromLatin1(format))
                ->trigger();
        }
        ASSERT_TRUE(form.seen()) << format;
        const QByteArray bytes = contents(path);
        if (QString::fromLatin1(format) == QStringLiteral("pdf")) {
            EXPECT_TRUE(bytes.startsWith("%PDF-")) << "a PDF";
        } else {
            EXPECT_TRUE(bytes.contains("<svg ")) << "an SVG";
            EXPECT_TRUE(bytes.contains("<polyline ")) << "with the line";
        }
    }
}

// At a scale the drawing does not fit on the paper, the user is told before
// anything is cut off; Cancel writes nothing.
TEST(ImportExportTest, APlotThatDoesNotFitIsSaidFirst) {
    QTemporaryDir dir;
    ASSERT_TRUE(dir.isValid());
    MainWindow w;
    drawALine(w);
    const QString path = dir.filePath(QStringLiteral("big.svg"));
    hz::test::FormFiller form(QStringLiteral("Export SVG"), plotAnswers("10:1"));
    DialogResponder cancel(QMessageBox::Cancel, QStringLiteral("Export SVG"), 5000);
    w.findChild<QAction*>(QStringLiteral("export_svg"))->trigger();
    ASSERT_TRUE(form.seen());
    EXPECT_TRUE(cancel.seen()) << "the drawing is 1000 mm across at 10:1";
    EXPECT_TRUE(cancel.text().contains(QStringLiteral("cut off"))) << cancel.text().toStdString();
    EXPECT_FALSE(QFileInfo::exists(path));
}

// A part whose curved face cannot yet go out as designed (a sphere in
// facets, closed all round: one named by position, as a part saved before
// persistent naming builds it) is exported as its facets, and the user is
// told which and why; one that can (a box has none to tell; a sphere
// primitive is exact, stage 3, and goes out on its sphere) says nothing.
TEST(ImportExportTest, StepExportSaysWhatWentOutAsFacets) {
    QTemporaryDir dir;
    ASSERT_TRUE(dir.isValid());
    const auto sphere = [](MainWindow& window) {
        FormFiller filler(QStringLiteral("Sphere"),
                          FormAnswers().number(QStringLiteral("size0"), 5.0));
        action(window, "action_sphere")->trigger();
        ASSERT_TRUE(filler.seen());
    };
    PartWindow w;
    sphere(w);
    {
        hz::doc::Document& part = *w.activeDocument();
        ASSERT_NE(part.exactSolid(), nullptr) << part.exactNote();
        part.featureTree().feature(0)->setNaming(hz::model::NamingScheme::Positional);
        part.featureTree().markChanged();
        ASSERT_TRUE(part.rebuildModel()) << part.lastBuildMessage();
        ASSERT_EQ(part.exactSolid(), nullptr) << "built in facets, as master built it";
    }
    {
        DialogResponder told(QMessageBox::Ok, QStringLiteral("Export STEP"));
        FilePicker picker(dir.filePath(QStringLiteral("ball.step")));
        action(w, "export_step")->trigger();
        ASSERT_TRUE(told.seen());
        EXPECT_TRUE(told.text().contains(QStringLiteral("facets"))) << told.text().toStdString();
    }

    PartWindow plain;
    makeBox(plain);
    DialogResponder told(QMessageBox::Ok, QStringLiteral("Export STEP"), 1000);
    {
        FilePicker picker(dir.filePath(QStringLiteral("box.step")));
        action(plain, "export_step")->trigger();
    }
    EXPECT_FALSE(told.seen()) << "nothing to say";
    EXPECT_TRUE(QFileInfo::exists(dir.filePath(QStringLiteral("box.step"))));

    PartWindow exact;
    sphere(exact);
    ASSERT_NE(exact.activeDocument()->exactSolid(), nullptr) << exact.activeDocument()->exactNote();
    DialogResponder toldOfTheSphere(QMessageBox::Ok, QStringLiteral("Export STEP"), 1000);
    {
        FilePicker picker(dir.filePath(QStringLiteral("sphere.step")));
        action(exact, "export_step")->trigger();
    }
    EXPECT_FALSE(toldOfTheSphere.seen()) << "on its sphere: nothing to say";
    QFile written(dir.filePath(QStringLiteral("sphere.step")));
    ASSERT_TRUE(written.open(QIODevice::ReadOnly));
    EXPECT_TRUE(written.readAll().contains("SPHERICAL_SURFACE"));
}

// A STEP file that does not say which unit its lengths are in is not read as
// millimetres: its user is asked, and it is read in the unit chosen, or not
// at all.
TEST(ImportExportTest, AStepFileWithoutItsUnitIsReadInTheOneChosen) {
    QTemporaryDir dir;
    ASSERT_TRUE(dir.isValid());
    const QString path = dir.filePath(QStringLiteral("bracket.step"));
    {
        auto box = hz::model::PrimitiveFactory::makeBox(3, 4, 5);
        std::string text = hz::io::StepFormat::toString({box.get()});
        const std::string unit = "(LENGTH_UNIT() NAMED_UNIT(*) SI_UNIT(.MILLI.,.METRE.))";
        const auto at = text.find(unit);
        ASSERT_NE(at, std::string::npos);
        text.replace(at, unit.size(), "(NAMED_UNIT(*)SI_UNIT($,.SECOND.))");
        std::ofstream(path.toStdString()) << text;
    }

    MainWindow w;
    const std::size_t before = w.findChild<QTabBar*>(QStringLiteral("documentTabs"))->count();
    {
        FormFiller unit(QStringLiteral("Length Unit Not Given"), FormAnswers().reject());
        FilePicker picker(path);
        action(w, "import_step")->trigger();
        EXPECT_TRUE(unit.seen()) << "asked, not guessed";
    }
    EXPECT_EQ(
        static_cast<std::size_t>(w.findChild<QTabBar*>(QStringLiteral("documentTabs"))->count()),
        before)
        << "not read at all";
    EXPECT_TRUE(w.statusBar()->currentMessage().contains(QStringLiteral("not imported")))
        << w.statusBar()->currentMessage().toStdString();

    {
        FormFiller unit(
            QStringLiteral("Length Unit Not Given"),
            FormAnswers().choose(QStringLiteral("unit"), QStringLiteral("Inches (in)")));
        FilePicker picker(path);
        action(w, "import_step")->trigger();
        EXPECT_TRUE(unit.seen());
    }
    const hz::doc::Document& doc = *w.activeDocument();
    ASSERT_EQ(doc.featureTree().featureCount(), 1u);
    EXPECT_NEAR(partVolume(doc), 60.0 * 25.4 * 25.4 * 25.4, 1e-6) << "in inches";
}

namespace {

/// A drawing with one good line and one this version cannot read, at @p path.
void writeDamaged(const QString& path) {
    std::ofstream out(path.toStdString());
    out << R"({"version": 16, "type": "hcad", "entities": [
        {"type": "line", "id": 1, "start": {"x": 0, "y": 0}, "end": {"x": 1, "y": 0}},
        {"type": "line", "id": 2, "start": {"x": 0, "y": 0}}]})";
}

/// Open @p path through File > Open, answering the report of what it left
/// out; that report's words.
QString openReadInPart(MainWindow& w, const QString& path) {
    // A migrated part's report waits for its first build, on a worker (Task 12).
    DialogResponder report(QMessageBox::Ok, QStringLiteral("Not Everything Was Read"), 30'000);
    {
        FilePicker picker(path);
        menuAction(w, QStringLiteral("&Open..."))->trigger();
    }
    report.waitForDialog(30'000);
    EXPECT_TRUE(report.seen()) << "the omission is reported";
    return report.informativeText();
}

QString activeTabText(MainWindow& w) {
    auto* tabs = w.findChild<QTabBar*>(QStringLiteral("documentTabs"));
    return tabs ? tabs->tabText(tabs->currentIndex()) : QString();
}

}  // namespace

// A file read in part is not saved over: what it left out is still in it.
// Save asks where, as for a new document, and there the document is whole.
TEST(ImportExportTest, AFileReadInPartIsNotSavedOverIt) {
    QTemporaryDir dir;
    ASSERT_TRUE(dir.isValid());
    const QString path = dir.filePath(QStringLiteral("damaged.hcad"));
    writeDamaged(path);
    const QByteArray before = contents(path);

    MainWindow w;
    const QString said = openReadInPart(w, path);
    EXPECT_TRUE(said.contains(QStringLiteral("not saved over"))) << said.toStdString();
    EXPECT_TRUE(w.activeDocument()->readInPart());
    EXPECT_TRUE(activeTabText(w).contains(QStringLiteral("(incomplete)")))
        << activeTabText(w).toStdString();
    EXPECT_FALSE(w.activeDocument()->isDirty()) << "closing it asks nothing: the file is as it was";

    const QString copy = dir.filePath(QStringLiteral("copy.hcad"));
    {
        FilePicker picker(copy);
        action(w, "action_save")->trigger();
    }
    EXPECT_EQ(contents(path), before) << "the file read in part is as it was";
    EXPECT_TRUE(QFileInfo::exists(copy));
    EXPECT_EQ(w.activeDocument()->filePath(), copy.toStdString());
    EXPECT_FALSE(w.activeDocument()->readInPart()) << "the copy has all the document holds";
    EXPECT_FALSE(activeTabText(w).contains(QStringLiteral("(incomplete)")));

    // Saved there, it is saved there from now on, asking nothing.
    hz::test::ModalCloser closer;
    drawALine(w);
    w.activeDocument()->setDirty(true);
    action(w, "action_save")->trigger();
    EXPECT_TRUE(closer.dismissed().isEmpty()) << closer.dismissed().join(", ").toStdString();
    EXPECT_FALSE(w.activeDocument()->isDirty());
}

// Chosen as where to save it, the file it was read from is asked about
// first: Cancel keeps it, Replace writes over it, knowing what that loses.
TEST(ImportExportTest, SavingOverTheFileItWasReadFromAsksFirst) {
    QTemporaryDir dir;
    ASSERT_TRUE(dir.isValid());
    const QString path = dir.filePath(QStringLiteral("damaged.hcad"));
    writeDamaged(path);
    const QByteArray before = contents(path);

    MainWindow w;
    openReadInPart(w, path);
    const QString title = QStringLiteral("Replace the File It Was Read From?");
    {
        DialogResponder exists(QMessageBox::Yes);  // the file dialog's own question
        DialogResponder keep(QMessageBox::Cancel, title);
        FilePicker picker(path);
        action(w, "action_save")->trigger();
        EXPECT_TRUE(keep.seen());
        EXPECT_EQ(keep.defaultButton(), QMessageBox::Cancel);
    }
    EXPECT_EQ(contents(path), before);
    EXPECT_TRUE(w.activeDocument()->readInPart());
    EXPECT_EQ(w.activeDocument()->filePath(), path.toStdString());

    {
        DialogResponder exists(QMessageBox::Yes);
        DialogResponder replace(QStringLiteral("Replace"), title);
        FilePicker picker(path);
        action(w, "action_save")->trigger();
        EXPECT_TRUE(replace.seen());
    }
    EXPECT_NE(contents(path), before) << "replaced, as asked";
    EXPECT_FALSE(w.activeDocument()->readInPart());
}

namespace {

/// A square of side 10, as a sketch of a part.
std::shared_ptr<hz::doc::Sketch> squareSketch() {
    auto sketch = std::make_shared<hz::doc::Sketch>();
    const Vec2 corners[] = {{0, 0}, {10, 0}, {10, 10}, {0, 10}};
    for (int i = 0; i < 4; ++i) {
        sketch->addEntity(std::make_shared<hz::draft::DraftLine>(corners[i], corners[(i + 1) % 4]));
    }
    return sketch;
}

/// @p part written at @p path as a file of format @p version holds it.
void writeAsFormat(const hz::doc::Document& part, const QString& path, int version) {
    nlohmann::json root = nlohmann::json::parse(
        hz::io::NativeFormat::documentToJson(part, /*includeTessellation=*/false));
    root["version"] = version;
    std::ofstream(path.toStdString()) << root.dump();
}

/// A part of format 18 (before persistent naming) at @p path: a square extruded, and a fillet on
/// its edge named by position, `<extrude>/edge7`, which its migration to format 33 cannot carry
/// over.
void writeOldPartWithAPositionalReference(const QString& path) {
    hz::doc::Document part;
    part.setType(hz::doc::DocumentType::Part);
    auto sketch = squareSketch();
    part.addSketch(sketch);
    auto extrude = std::make_unique<hz::doc::ExtrudeFeature>(sketch, hz::math::Vec3(0, 0, 1), 5.0);
    extrude->setNaming(hz::model::NamingScheme::Positional);
    const std::string edge7 = extrude->featureID() + "/edge7";
    part.featureTree().addFeature(std::move(extrude));
    auto fillet = std::make_unique<hz::doc::FilletFeature>(
        std::vector<hz::topo::TopologyID>{hz::topo::TopologyID::fromTag(edge7)}, 1.0);
    fillet->setNaming(hz::model::NamingScheme::Positional);
    part.featureTree().addFeature(std::move(fillet));
    writeAsFormat(part, path, 18);
}

/// A part of format @p version at @p path, its features Stable: a square extruded, and, with
/// @p filleted, a fillet on an edge named as such an extrusion names one,
/// `<extrude>/edge:cap_top|side:e0`, which its sketch has no entity to make; with @p copies, a
/// pattern of that many of the square between them. Of format 31, its
/// migration carries the name over as it is (a Stable name means what it meant), and its first
/// build, its first exact one, fails on it: a reference found gone only when the part is built.
void writeSquarePart(const QString& path, int version, bool filleted, int copies = 1) {
    hz::doc::Document part;
    part.setType(hz::doc::DocumentType::Part);
    auto sketch = squareSketch();
    part.addSketch(sketch);
    auto extrude = std::make_unique<hz::doc::ExtrudeFeature>(sketch, hz::math::Vec3(0, 0, 1), 5.0);
    const std::string gone = extrude->featureID() + "/edge:cap_top|side:e0";
    part.featureTree().addFeature(std::move(extrude));
    if (copies > 1) {
        // Copies of it in a row, 15 apart: a slower build, which a Cancel can stop.
        part.featureTree().addFeature(
            hz::doc::PatternFeature::makeLinear(hz::math::Vec3(1, 0, 0), 15.0, copies));
    }
    if (filleted) {
        part.featureTree().addFeature(std::make_unique<hz::doc::FilletFeature>(
            std::vector<hz::topo::TopologyID>{hz::topo::TopologyID::fromTag(gone)}, 1.0));
    }
    writeAsFormat(part, path, version);
}

int formatOf(const QString& path) {
    return nlohmann::json::parse(contents(path).toStdString()).at("version").get<int>();
}

/// Run the event loop until nothing runs on a worker, and what it posted is done.
void settle(MainWindow& w) {
    QElapsedTimer waited;
    waited.start();
    while (w.backgroundWorkRunning() && waited.elapsed() < 30'000) {
        QCoreApplication::processEvents(QEventLoop::AllEvents, 20);
    }
    for (int i = 0; i < 10; ++i) QCoreApplication::processEvents(QEventLoop::AllEvents, 5);
}

/// Owner amendment A2 for the migrated part at @p path, whose report says @p said of what it
/// lost: it is read in part, and the loss never stops it being written. Save asks where, as for
/// any document read in part, and writes a new file; the file it was read from is written over
/// only once that is confirmed, and Cancel (the default) writes nothing.
void expectSavedWhereChosen(const QString& path, const QString& said) {
    SCOPED_TRACE(path.toStdString());
    const QByteArray before = contents(path);
    {
        MainWindow w;
        DialogResponder report(QMessageBox::Ok, QStringLiteral("Not Everything Was Read"), 30'000);
        {
            FilePicker picker(path);
            menuAction(w, QStringLiteral("&Open..."))->trigger();
        }
        report.waitForDialog(30'000);
        ASSERT_TRUE(report.seen()) << "the lost reference is reported";
        EXPECT_TRUE(report.detailedText().contains(said)) << report.detailedText().toStdString();
        ASSERT_TRUE(w.activeDocument()->readInPart());

        const QString copy = QFileInfo(path).absolutePath() + QStringLiteral("/") +
                             QFileInfo(path).completeBaseName() + QStringLiteral("-copy.hzpart");
        {
            FilePicker picker(copy);
            action(w, "action_save")->trigger();
        }
        EXPECT_EQ(contents(path), before) << "the file it was read from is as it was";
        ASSERT_TRUE(QFileInfo::exists(copy)) << "written as a new file";
        EXPECT_EQ(formatOf(copy), 34);
        EXPECT_EQ(w.activeDocument()->filePath(), copy.toStdString());
        EXPECT_FALSE(w.activeDocument()->readInPart());
    }

    MainWindow w;
    openReadInPart(w, path);
    ASSERT_TRUE(w.activeDocument()->readInPart());
    const QString title = QStringLiteral("Replace the File It Was Read From?");
    {
        DialogResponder exists(QMessageBox::Yes);  // the file dialog's own question
        DialogResponder keep(QMessageBox::Cancel, title);
        FilePicker picker(path);
        action(w, "action_save")->trigger();
        EXPECT_TRUE(keep.seen());
        EXPECT_EQ(keep.defaultButton(), QMessageBox::Cancel);
    }
    EXPECT_EQ(contents(path), before) << "Cancel writes nothing";
    EXPECT_TRUE(w.activeDocument()->readInPart());
    {
        DialogResponder exists(QMessageBox::Yes);
        DialogResponder replace(QStringLiteral("Replace"), title);
        FilePicker picker(path);
        action(w, "action_save")->trigger();
        EXPECT_TRUE(replace.seen());
    }
    EXPECT_NE(contents(path), before) << "replaced, as confirmed";
    EXPECT_EQ(formatOf(path), 34);
    EXPECT_FALSE(w.activeDocument()->readInPart());
}

}  // namespace

// Owner amendment A2: a part migrated to format 33 that lost a reference on the way is read in
// part, and a lost reference never stops it being written: one its migration dropped (Task 11),
// and one its first exact build found gone (Task 12).
TEST(ImportExport, AMigratedPartWithALostReferenceCanStillBeSaved) {
    QTemporaryDir dir;
    ASSERT_TRUE(dir.isValid());
    const QString dropped = dir.filePath(QStringLiteral("old.hzpart"));
    writeOldPartWithAPositionalReference(dropped);
    expectSavedWhereChosen(dropped, QStringLiteral("is not carried over"));

    const QString unbuilt = dir.filePath(QStringLiteral("unbuilt.hzpart"));
    writeSquarePart(unbuilt, 31, /*filleted=*/true);
    expectSavedWhereChosen(unbuilt, QStringLiteral("after the exact rebuild"));
}

// The final review's A M1: a part migrated to format 33 whose report holds only what is round now
// (a cylinder drawn with six sides before) lost nothing. Its report says what happened, and does
// not say that something was left out of the document; the part is not read in part.
TEST(ImportExport, AMigratedPartThatIsOnlyRoundNowDoesNotSaySomethingWasLeftOut) {
    QTemporaryDir dir;
    ASSERT_TRUE(dir.isValid());
    const QString path = dir.filePath(QStringLiteral("six.hzpart"));
    hz::doc::Document part;
    part.setType(hz::doc::DocumentType::Part);
    auto cylinder = hz::doc::PrimitiveFeature::makeCylinder(2.0, 5.0);
    ASSERT_TRUE(cylinder->setParameter("segments", 6));
    part.featureTree().addFeature(std::move(cylinder));
    writeAsFormat(part, path, 31);

    MainWindow w;
    DialogResponder report(QMessageBox::Ok, QStringLiteral("Not Everything Was Read"), 30'000);
    {
        FilePicker picker(path);
        menuAction(w, QStringLiteral("&Open..."))->trigger();
    }
    report.waitForDialog(30'000);
    ASSERT_TRUE(report.seen()) << "what is round now is said";
    EXPECT_TRUE(report.detailedText().contains(
        QStringLiteral("Approximated: feature 1 (Cylinder): drawn as a 6-sided prism before; "
                       "round now")))
        << report.detailedText().toStdString();
    EXPECT_FALSE(report.informativeText().contains(QStringLiteral("left out")))
        << report.informativeText().toStdString();
    EXPECT_TRUE(report.informativeText().contains(QStringLiteral("as it is now")))
        << report.informativeText().toStdString();
    EXPECT_FALSE(w.activeDocument()->readInPart());
    EXPECT_FALSE(activeTabText(w).contains(QStringLiteral("(incomplete)")))
        << activeTabText(w).toStdString();
}

// A part of an older format, or of 33 with a fillet, whose first build fails (a fillet on an edge
// its migration kept, which its exact build does not have) is read in part: the failure is left out
// of it, "after the exact rebuild: <why>", once, and said in the report of what its reading left
// out when that build is done, on a worker or here; its tab says it is incomplete. One whose first
// build succeeds says nothing, and a part of today's format that fails is not read in part: its
// build fails as any does.
TEST(ImportExport, AMigratedPartThatNoLongerBuildsIsReported) {
    QTemporaryDir dir;
    ASSERT_TRUE(dir.isValid());
    const QString oldest = dir.filePath(QStringLiteral("old.hzpart"));
    writeSquarePart(oldest, 31, /*filleted=*/true);
    const QString last = dir.filePath(QStringLiteral("last.hzpart"));
    writeSquarePart(last, 33, /*filleted=*/true);

    for (const auto& [path, mode] : {std::pair{oldest, MainWindow::RebuildMode::Auto},
                                     std::pair{oldest, MainWindow::RebuildMode::Never},
                                     std::pair{last, MainWindow::RebuildMode::Auto}}) {
        SCOPED_TRACE(path.toStdString());
        SCOPED_TRACE(mode == MainWindow::RebuildMode::Auto ? "built on a worker" : "built here");
        MainWindow w;
        w.setRebuildMode(mode);
        DialogResponder report(QMessageBox::Ok, QStringLiteral("Not Everything Was Read"), 30'000);
        {
            FilePicker picker(path);
            menuAction(w, QStringLiteral("&Open..."))->trigger();
        }
        report.waitForDialog(30'000);
        ASSERT_TRUE(report.seen()) << "the failed build is reported";
        hz::doc::Document& part = *w.activeDocument();
        EXPECT_GE(part.failedFeatureIndex(), 0) << "built before it was said";
        const std::string failure = "after the exact rebuild: " + part.lastBuildMessage();
        EXPECT_EQ(part.leftOut(), std::vector<std::string>{failure});
        EXPECT_NE(failure.find("Fillet"), std::string::npos) << failure;
        EXPECT_TRUE(report.detailedText().contains(QStringLiteral("Left out: ") +
                                                   QString::fromStdString(failure)))
            << report.detailedText().toStdString();
        EXPECT_TRUE(report.informativeText().contains(QStringLiteral("not saved over")))
            << report.informativeText().toStdString();
        EXPECT_TRUE(part.readInPart());
        EXPECT_TRUE(activeTabText(w).contains(QStringLiteral("(incomplete)")))
            << activeTabText(w).toStdString();

        // Built again, it says nothing more: its first exact build is the one said.
        part.featureTree().markChanged();
        EXPECT_FALSE(part.rebuildModel());
        EXPECT_EQ(part.leftOut(), std::vector<std::string>{failure});
    }

    // One whose first build succeeds: nothing is said, and it is read whole.
    const QString builds = dir.filePath(QStringLiteral("builds.hzpart"));
    writeSquarePart(builds, 31, /*filleted=*/false);
    const QString later = dir.filePath(QStringLiteral("later.hzpart"));
    writeSquarePart(later, 32, /*filleted=*/false);
    // A part of today's format, failing as the old ones do: not migrated, its failure no loss.
    const QString current = dir.filePath(QStringLiteral("current.hzpart"));
    writeSquarePart(current, 34, /*filleted=*/true);
    for (const QString& file : {builds, later, current}) {
        SCOPED_TRACE(file.toStdString());
        MainWindow w;
        {
            FilePicker picker(file);
            menuAction(w, QStringLiteral("&Open..."))->trigger();
        }
        // Built on a worker: anything it says, it says after the Open.
        hz::test::ModalCloser closer;
        settle(w);
        EXPECT_TRUE(closer.dismissed().isEmpty()) << closer.dismissed().join(", ").toStdString();
        const hz::doc::Document& part = *w.activeDocument();
        EXPECT_GE(part.builds(), 1u) << "built";
        EXPECT_EQ(part.failedFeatureIndex() >= 0, file == current) << part.lastBuildMessage();
        EXPECT_FALSE(part.readInPart());
        EXPECT_FALSE(activeTabText(w).contains(QStringLiteral("(incomplete)")));
    }
}

// Saved while its first build still runs on a worker, a migrated part is built first: what that
// build fails on is left out of it before where it is written is decided, so the file it was read
// from is not written over unasked (owner amendment A2); Save asks where, and the report comes
// once the worker's build is in.
TEST(ImportExport, AMigratedPartSavedWhileItsFirstBuildRunsIsBuiltFirst) {
    QTemporaryDir dir;
    ASSERT_TRUE(dir.isValid());
    const QString path = dir.filePath(QStringLiteral("old.hzpart"));
    writeSquarePart(path, 31, /*filleted=*/true);
    const QByteArray before = contents(path);

    MainWindow w;  // read here, and built on a worker: its build time is not known
    {
        FilePicker picker(path);
        menuAction(w, QStringLiteral("&Open..."))->trigger();
    }
    ASSERT_TRUE(w.rebuildRunning());
    ASSERT_TRUE(w.activeDocument()->firstBuildPending()) << "its build still to come";
    const QString copy = dir.filePath(QStringLiteral("copy.hzpart"));
    DialogResponder report(QMessageBox::Ok, QStringLiteral("Not Everything Was Read"), 30'000);
    {
        FilePicker picker(copy);
        action(w, "action_save")->trigger();
    }
    EXPECT_EQ(contents(path), before) << "not written over unasked";
    EXPECT_TRUE(QFileInfo::exists(copy)) << "Save asked where";
    report.waitForDialog(30'000);
    EXPECT_TRUE(report.seen());
    EXPECT_TRUE(report.detailedText().contains(QStringLiteral("after the exact rebuild")))
        << report.detailedText().toStdString();
    settle(w);
}

// The final review's A M9: Save builds a migrated part's first build here when it is still to come,
// and one running on a worker meanwhile is cancelled and waited for first, so that its result is
// never applied after the build Save made (it was, while Save As's file dialog ran its events):
// the part is built once, and its solid is the one that build made. The worker's job is there
// when Save starts (no event is handled between the check and Save), so its result, done or not,
// is one that would otherwise be applied after.
TEST(ImportExport, AFirstBuildOnAWorkerIsNotAppliedAfterTheOneSaveMade) {
    QTemporaryDir dir;
    ASSERT_TRUE(dir.isValid());
    const QString path = dir.filePath(QStringLiteral("old.hzpart"));
    writeSquarePart(path, 31, /*filleted=*/true, /*copies=*/24);

    MainWindow w;  // read here, and built on a worker: its build time is not known
    {
        FilePicker picker(path);
        menuAction(w, QStringLiteral("&Open..."))->trigger();
    }
    ASSERT_TRUE(w.rebuildRunning());
    hz::doc::Document& part = *w.activeDocument();
    ASSERT_TRUE(part.firstBuildPending()) << "its build still to come";
    ASSERT_EQ(part.builds(), 0u);
    const QString copy = dir.filePath(QStringLiteral("copy.hzpart"));
    DialogResponder report(QMessageBox::Ok, QStringLiteral("Not Everything Was Read"), 30'000);
    {
        FilePicker picker(copy);
        action(w, "action_save")->trigger();
    }
    EXPECT_FALSE(w.rebuildRunning()) << "the worker's build was stopped, not left to finish";
    EXPECT_EQ(part.builds(), 1u) << "built by Save";
    const hz::topo::Solid* saved = part.solid();
    report.waitForDialog(30'000);
    settle(w);
    EXPECT_EQ(part.builds(), 1u) << "no build applied after Save's";
    EXPECT_EQ(part.solid(), saved);
    EXPECT_TRUE(report.seen());
    // And shown, as the worker's build would have been (Ruling 54: it was not, the viewport left
    // empty and the failed fillet unmarked until a tab switch or an edit): the part drawn, and the
    // feature that failed marked in the tree.
    auto* view = w.findChild<hz::ui::ViewportWidget*>();
    ASSERT_NE(view, nullptr);
    EXPECT_FALSE(view->sceneGraph().collectVisibleMeshNodes().empty()) << "the part is drawn";
    ASSERT_GE(part.failedFeatureIndex(), 0) << "its fillet fails on the edge it names";
    auto* panel = w.findChild<QWidget*>(QStringLiteral("FeatureTreePanel"));
    ASSERT_NE(panel, nullptr);
    auto* tree = panel->findChild<QTreeWidget*>();
    ASSERT_NE(tree, nullptr);
    ASSERT_GT(tree->topLevelItemCount(), part.failedFeatureIndex());
    EXPECT_EQ(tree->topLevelItem(part.failedFeatureIndex())->text(1), QStringLiteral("FAILED"))
        << "the feature that failed is marked";
}

// Save As while a migrated part's first build is still to come builds it first, before it asks
// anything: the part, which that build finds read in part, is saved as a new file, and the file it
// was read from, chosen, is asked about; Cancel (the default) writes nothing, and the part stays
// read in part, so a later Save still asks (owner amendment A2). It built the part only once it
// had decided where to write it, as the file it was read from, and a Cancel of the second "Save
// As a New File" this opened put back what the part had left out before the build: read whole,
// it was written over its file at the next Save (review of Task 12, finding 1). Its build on a
// worker is cancelled first, so that it cannot be applied while the file dialog is open.
TEST(ImportExport, AMigratedPartSavedAsBeforeItsFirstBuildIsBuiltFirst) {
    QTemporaryDir dir;
    ASSERT_TRUE(dir.isValid());
    const QString path = dir.filePath(QStringLiteral("old.hzpart"));
    writeSquarePart(path, 31, /*filleted=*/true, /*copies=*/24);
    const QByteArray before = contents(path);

    MainWindow w;  // read here, and built on a worker: its build time is not known
    {
        FilePicker picker(path);
        menuAction(w, QStringLiteral("&Open..."))->trigger();
    }
    ASSERT_TRUE(w.rebuildRunning());
    w.findChild<QToolButton*>(QStringLiteral("cancelRebuild"))->click();
    settle(w);
    hz::doc::Document& part = *w.activeDocument();
    // Under load the worker can finish before Cancel is clicked, and its build is applied.
    if (!part.firstBuildPending()) GTEST_SKIP() << "the first build ended before Cancel";
    ASSERT_FALSE(part.readInPart()) << "nothing left out until it is built";

    DialogResponder report(QMessageBox::Ok, QStringLiteral("Not Everything Was Read"), 30'000);
    const QString title = QStringLiteral("Replace the File It Was Read From?");
    {
        DialogResponder exists(QMessageBox::Yes);  // the file dialog's own question
        DialogResponder keep(QMessageBox::Cancel, title);
        FilePicker picker(path);
        menuAction(w, QStringLiteral("Save &As..."))->trigger();
        EXPECT_TRUE(keep.seen()) << "the file it was read from is asked about";
        EXPECT_EQ(keep.defaultButton(), QMessageBox::Cancel);
    }
    EXPECT_EQ(contents(path), before) << "Cancel writes nothing";
    EXPECT_FALSE(part.firstBuildPending()) << "built before anything was asked";
    EXPECT_EQ(part.filePath(), path.toStdString());
    ASSERT_EQ(part.leftOut().size(), 1u);
    EXPECT_EQ(part.leftOut()[0].rfind("after the exact rebuild: ", 0), 0u) << part.leftOut()[0];
    EXPECT_TRUE(part.readInPart());
    report.waitForDialog(30'000);
    EXPECT_TRUE(report.seen());
    settle(w);
    EXPECT_TRUE(activeTabText(w).contains(QStringLiteral("(incomplete)")))
        << activeTabText(w).toStdString();

    // Saved again, it still asks where.
    const QString copy = dir.filePath(QStringLiteral("copy.hzpart"));
    {
        FilePicker picker(copy);
        action(w, "action_save")->trigger();
    }
    EXPECT_EQ(contents(path), before) << "not written over unasked";
    EXPECT_TRUE(QFileInfo::exists(copy));
}

// A DXF read in part is not written over by an export either: exporting it
// as a DXF to the file it came from asks first.
TEST(ImportExportTest, ExportingOverTheDxfItWasReadFromAsksFirst) {
    QTemporaryDir dir;
    ASSERT_TRUE(dir.isValid());
    const QString path = dir.filePath(QStringLiteral("plan.dxf"));
    {
        std::ofstream out(path.toStdString());
        out << "0\nSECTION\n2\nENTITIES\n"
               "0\nLINE\n8\n0\n10\n0\n20\n0\n11\n1\n21\n1\n"
               "0\n3DFACE\n8\n0\n"
               "0\nENDSEC\n0\nEOF\n";
    }
    const QByteArray before = contents(path);

    MainWindow w;
    openReadInPart(w, path);
    ASSERT_TRUE(w.activeDocument()->readInPart());
    {
        DialogResponder exists(QMessageBox::Yes);
        DialogResponder keep(QMessageBox::Cancel,
                             QStringLiteral("Replace the File It Was Read From?"));
        FilePicker picker(path);
        action(w, "export_dxf")->trigger();
        EXPECT_TRUE(keep.seen());
    }
    EXPECT_EQ(contents(path), before) << "the 3DFACE is still in it";
}

#ifdef HZ_DWG2DXF

// DWG, read through the dwg2dxf this build ships (DwgImport), from a drawing
// AutoCAD made: one line.
namespace {

/// The tests' dwg2dxf, and back to looking for it after.
class ShippedConverter {
public:
    ShippedConverter() { hz::ui::DwgImport::setConverter(QStringLiteral(HZ_DWG2DXF)); }
    ~ShippedConverter() { hz::ui::DwgImport::setConverter({}); }
    ShippedConverter(const ShippedConverter&) = delete;
    ShippedConverter& operator=(const ShippedConverter&) = delete;
};

QString autocadLine(const QTemporaryDir& dir) {
    const QString path = dir.filePath(QStringLiteral("line.dwg"));
    EXPECT_TRUE(QFile::copy(
        QDir(QStringLiteral(HZ_DWG_FIXTURES_DIR)).filePath(QStringLiteral("line_2018.dwg")), path));
    return path;
}

/// Process events until @p done, for at most @p ms.
template <typename Done>
bool waitFor(Done done, int ms = 20000) {
    QElapsedTimer clock;
    clock.start();
    while (!done() && clock.elapsed() < ms) {
        QCoreApplication::processEvents(QEventLoop::AllEvents, 20);
    }
    return done();
}

}  // namespace

TEST(ImportExportTest, ADwgOpensAsADrawingReadOnAWorker) {
    const ShippedConverter converter;
    QTemporaryDir dir;
    ASSERT_TRUE(dir.isValid());
    const QString path = autocadLine(dir);

    MainWindow w;
    ASSERT_TRUE(w.openPath(path));
    EXPECT_TRUE(w.backgroundWorkRunning()) << "another program reads it, however small";
    ASSERT_TRUE(waitFor([&] { return !w.backgroundWorkRunning(); }));
    const hz::doc::Document& doc = *w.activeDocument();
    EXPECT_EQ(doc.type(), hz::doc::DocumentType::Drawing);
    EXPECT_EQ(doc.draftDocument().entities().size(), 1u);
    EXPECT_EQ(doc.filePath(), path.toStdString());
    EXPECT_FALSE(doc.isDirty());
}

TEST(ImportExportTest, SavingADrawingReadFromADwgAsksWhereAndLeavesTheDwgBe) {
    const ShippedConverter converter;
    QTemporaryDir dir;
    ASSERT_TRUE(dir.isValid());
    const QString path = autocadLine(dir);
    const QByteArray before = contents(path);

    MainWindow w;
    w.setRebuildMode(MainWindow::RebuildMode::Never);
    ASSERT_TRUE(w.openPath(path));
    hz::doc::Document& doc = *w.activeDocument();
    doc.setDirty(true);
    const QString saved = dir.filePath(QStringLiteral("line.dxf"));
    {
        FilePicker picker(saved);
        action(w, "action_save")->trigger();
    }
    EXPECT_EQ(contents(path), before) << "the DWG is as it was";
    EXPECT_TRUE(QFileInfo::exists(saved));
    EXPECT_EQ(doc.filePath(), saved.toStdString());
    EXPECT_FALSE(doc.isDirty());
}

TEST(ImportExportTest, ADrawingIsNotSavedUnderADwgsName) {
    const ShippedConverter converter;
    QTemporaryDir dir;
    ASSERT_TRUE(dir.isValid());
    const QString path = autocadLine(dir);

    MainWindow w;
    w.setRebuildMode(MainWindow::RebuildMode::Never);
    ASSERT_TRUE(w.openPath(path));
    const QString asDwg = dir.filePath(QStringLiteral("copy.dwg"));
    {
        FilePicker picker(asDwg);
        DialogResponder refused(QMessageBox::Ok);
        action(w, "action_save")->trigger();
        EXPECT_TRUE(refused.seen());
        EXPECT_TRUE(refused.text().contains(QStringLiteral("does not write")))
            << refused.text().toStdString();
    }
    EXPECT_FALSE(QFileInfo::exists(asDwg)) << "nothing AutoCAD could not open goes by a DWG's name";
    EXPECT_EQ(w.activeDocument()->filePath(), path.toStdString());
}

TEST(ImportExportTest, ImportingADwgAddsToTheDrawingInOneUndoableStep) {
    const ShippedConverter converter;
    QTemporaryDir dir;
    ASSERT_TRUE(dir.isValid());
    const QString path = autocadLine(dir);

    MainWindow w;
    hz::doc::Document& doc = *w.activeDocument();
    doc.draftDocument().addEntity(std::make_shared<hz::draft::DraftLine>(Vec2(0, 0), Vec2(-1, 0)));
    {
        FilePicker picker(path);
        action(w, "import_dwg")->trigger();
    }
    EXPECT_TRUE(w.backgroundWorkRunning()) << "read on a worker: the window stays free";
    ASSERT_TRUE(waitFor([&] { return !w.backgroundWorkRunning(); }));
    EXPECT_EQ(doc.draftDocument().entities().size(), 2u);
    action(w, "action_undo")->trigger();
    EXPECT_EQ(doc.draftDocument().entities().size(), 1u) << "one step takes the import away";
}

TEST(ImportExportTest, ADwgImportGoesIntoTheDrawingItWasAskedFor) {
    const ShippedConverter converter;
    QTemporaryDir dir;
    ASSERT_TRUE(dir.isValid());
    const QString path = autocadLine(dir);

    MainWindow w;
    hz::doc::Document* asked = w.activeDocument();
    {
        FilePicker picker(path);
        action(w, "import_dwg")->trigger();
    }
    // Another drawing made active before it is read: the import is shown
    // only once the window gets back to its events.
    action(w, "action_new")->trigger();
    hz::doc::Document* other = w.activeDocument();
    ASSERT_NE(other, asked);
    ASSERT_TRUE(waitFor([&] { return !w.backgroundWorkRunning(); }));
    EXPECT_EQ(asked->draftDocument().entities().size(), 1u);
    EXPECT_TRUE(other->draftDocument().entities().empty());
}

TEST(ImportExportTest, NothingIsExportedUnderADwgsName) {
    QTemporaryDir dir;
    ASSERT_TRUE(dir.isValid());
    MainWindow w;
    w.activeDocument()->draftDocument().addEntity(
        std::make_shared<hz::draft::DraftLine>(Vec2(0, 0), Vec2(5, 0)));
    const QString asDwg = dir.filePath(QStringLiteral("plan.dwg"));
    {
        FilePicker picker(asDwg);
        DialogResponder refused(QMessageBox::Ok);
        action(w, "export_dxf")->trigger();
        EXPECT_TRUE(refused.seen());
        EXPECT_TRUE(refused.text().contains(QStringLiteral("does not write DWG")))
            << refused.text().toStdString();
    }
    EXPECT_FALSE(QFileInfo::exists(asDwg)) << "a DXF by a DWG's name would open nowhere";
}

#endif  // HZ_DWG2DXF
