// Workbenches (Phase 146): the assembly commands, moved out of MainWindow,
// work through WorkbenchHost alone, as do the drawing sheets (Phase 148),
// the commands that add a feature to a part, and the 2D drafting commands.
// Here they run against a stand-in host with no window at all, which is what
// the interface is for.

#include <gtest/gtest.h>

#include <QApplication>
#include <QComboBox>
#include <QDialog>
#include <QDoubleSpinBox>
#include <QFile>
#include <QLineEdit>
#include <QListWidget>
#include <QMouseEvent>
#include <QTemporaryDir>
#include <QTimer>
#include <algorithm>
#include <cmath>
#include <functional>
#include <memory>
#include <optional>
#include <string>
#include <utility>
#include <vector>

#include "horizon/constraint/Constraint.h"
#include "horizon/constraint/ConstraintSystem.h"
#include "horizon/document/AssemblyDocument.h"
#include "horizon/document/Commands.h"
#include "horizon/document/Document.h"
#include "horizon/document/DocumentManager.h"
#include "horizon/document/FeatureTree.h"
#include "horizon/document/ModelCommands.h"
#include "horizon/document/Sketch.h"
#include "horizon/document/UndoStack.h"
#include "horizon/drafting/DraftLine.h"
#include "horizon/drafting/DraftPolyline.h"
#include "horizon/drafting/DraftRectangle.h"
#include "horizon/drafting/DraftText.h"
#include "horizon/drafting/Layer.h"
#include "horizon/fileio/DrawingDocumentIO.h"
#include "horizon/fileio/NativeFormat.h"
#include "horizon/math/BoundingBox.h"
#include "horizon/math/Constants.h"
#include "horizon/modeling/DrawingProjection.h"
#include "horizon/modeling/DrawingView.h"
#include "horizon/modeling/MassProperties.h"
#include "horizon/modeling/Naming.h"
#include "horizon/topology/Solid.h"
#include "horizon/ui/AssemblyTreePanel.h"
#include "horizon/ui/AssemblyWorkbench.h"
#include "horizon/ui/DraftingCommands.h"
#include "horizon/ui/DrawingWorkbench.h"
#include "horizon/ui/PartCommands.h"
#include "horizon/ui/Tool.h"
#include "horizon/ui/ViewportWidget.h"
#include "horizon/ui/WorkbenchHost.h"

using hz::math::Vec3;

namespace {

/// A host with what the commands ask for and nothing else: documents, a
/// view, and a status bar that keeps what it was told.
class StandInHost : public hz::ui::WorkbenchHost {
public:
    StandInHost() {
        m_documents.setPartLoader([](const std::string& path, hz::doc::Document& doc) {
            return hz::io::NativeFormat::load(path, doc);
        });
        m_documents.setMeshLoader(
            [](const std::string& path) { return hz::io::NativeFormat::loadPartMesh(path); });
    }

    std::shared_ptr<hz::doc::AssemblyDocument> assembly;
    hz::doc::Document backing;
    /// The tabs the workbenches added, the last of them shown.
    std::vector<std::pair<std::shared_ptr<hz::doc::Document>, QString>> tabs;
    std::vector<QString> statuses;
    std::vector<std::string> fileErrors;
    std::vector<std::string> leftOut;
    std::unique_ptr<hz::ui::Tool> tool;  ///< the last a workbench ran
    int toolsEnded = 0;
    int rebuilds = 0;
    int selectionChanges = 0;
    std::vector<QString> added;               ///< the features added, by their commands
    std::shared_ptr<hz::doc::Sketch> chosen;  ///< as the sketch list has it
    int sketchesFinished = 0;

    QWidget* dialogParent() override { return &m_viewport; }
    hz::doc::Document* currentDocument() override {
        return tabs.empty() ? &backing : tabs.back().first.get();
    }
    std::shared_ptr<hz::doc::AssemblyDocument> currentAssembly() override { return assembly; }
    std::vector<std::shared_ptr<hz::doc::AssemblyDocument>> openAssemblies() override {
        if (!assembly) return {};
        return {assembly};
    }
    hz::doc::DocumentManager& documents() override { return m_documents; }
    hz::ui::ViewportWidget& viewport() override { return m_viewport; }
    void showStatus(const QString& message, int /*timeoutMs*/) override {
        statuses.push_back(message);
    }
    QString currentStatus() override { return statuses.empty() ? QString() : statuses.back(); }
    void setPrompt(const QString& /*text*/) override {}
    void rebuildScene() override { ++rebuilds; }
    void refreshModifiedIndicators() override {}
    void selectionChanged() override { ++selectionChanges; }
    bool openPath(const QString& /*fileName*/) override { return false; }
    void addTab(std::shared_ptr<hz::doc::Document> document, const QString& title) override {
        tabs.emplace_back(std::move(document), title);
    }
    void addTabBehind(std::shared_ptr<hz::doc::Document> document, const QString& title) override {
        tabs.emplace_back(std::move(document), title);
    }
    void runTool(std::unique_ptr<hz::ui::Tool> given) override { tool = std::move(given); }
    void endTool() override { ++toolsEnded; }
    void reportFileError(const QString& /*summary*/, const std::string& path,
                         const std::string& reason) override {
        fileErrors.push_back(path + ": " + reason);
    }
    void reportLeftOut(const QString& fileName, const std::vector<std::string>& items) override {
        for (const std::string& item : items)
            leftOut.push_back(fileName.toStdString() + ": " + item);
    }
    void showImportReport(const QString& /*fileName*/, const hz::io::ImportReport& /*report*/,
                          bool /*notSavedOver*/) override {}
    bool mayReplaceSource(const QString& /*fileName*/) override { return true; }
    QString currentTitle() override { return {}; }
    void refreshPanels() override {}
    void rebuildModel() override {}
    bool onWorker(bool /*large*/) override { return false; }
    bool addFeature(std::unique_ptr<hz::doc::Feature> feature, const QString& verb,
                    const std::shared_ptr<hz::doc::Sketch>& wrapperSketch) override {
        hz::doc::Document& part = *currentDocument();
        part.undoStack().push(
            std::make_unique<hz::doc::AddFeatureCommand>(part, std::move(feature), wrapperSketch));
        added.push_back(verb);
        return part.rebuildModel();
    }
    std::shared_ptr<hz::doc::Sketch> chosenSketch() override { return chosen; }
    void finishSketch() override {
        ++sketchesFinished;
        hz::doc::Document& part = *currentDocument();
        if (part.editedSketch()) chosen = part.editedSketch();
        part.editSketch(nullptr);
    }
    void backgroundWorkChanged() override {}

private:
    hz::doc::DocumentManager m_documents;
    hz::ui::ViewportWidget m_viewport;
};

/// A 10 mm cube saved at @p path; its top face's name.
std::string saveCube(const QString& path) {
    hz::doc::Document part;
    part.setType(hz::doc::DocumentType::Part);
    part.featureTree().addFeature(hz::doc::PrimitiveFeature::makeBox(10, 10, 10));
    EXPECT_TRUE(part.rebuildModel());
    EXPECT_TRUE(hz::io::NativeFormat::save(path.toStdString(), part));
    for (const auto& f : part.solid()->faces()) {
        const std::string& tag = f.topoId.tag();
        if (tag.size() >= 4 && tag.compare(tag.size() - 4, 4, "/top") == 0) return tag;
    }
    ADD_FAILURE() << "no top face";
    return {};
}

/// A 40 x 20 x 10 block whose edge along X at the top of its +Y side is
/// chamfered 4 mm, saved at @p path: its right view shows the chamfer
/// edge-on, as a 45 degree line.
void saveChamferedBlock(const QString& path) {
    hz::doc::Document part;
    part.setType(hz::doc::DocumentType::Part);
    part.featureTree().addFeature(hz::doc::PrimitiveFeature::makeBox(40, 20, 10));
    ASSERT_TRUE(part.rebuildModel());
    double maxY = -1e9;
    double maxZ = -1e9;
    for (const auto& v : part.solid()->vertices()) {
        maxY = std::max(maxY, v.point.y);
        maxZ = std::max(maxZ, v.point.z);
    }
    std::optional<hz::topo::TopologyID> ridge;
    for (const auto& e : part.solid()->edges()) {
        if (!e.alive || e.halfEdge == nullptr || e.halfEdge->twin == nullptr) continue;
        const hz::math::Vec3 a = e.halfEdge->origin->point;
        const hz::math::Vec3 b = e.halfEdge->twin->origin->point;
        if (std::abs(a.y - maxY) < 1e-9 && std::abs(b.y - maxY) < 1e-9 &&
            std::abs(a.z - maxZ) < 1e-9 && std::abs(b.z - maxZ) < 1e-9) {
            ridge = e.topoId;
        }
    }
    ASSERT_TRUE(ridge.has_value());
    part.featureTree().addFeature(
        std::make_unique<hz::doc::ChamferFeature>(std::vector<hz::topo::TopologyID>{*ridge}, 4.0));
    ASSERT_TRUE(part.rebuildModel());
    ASSERT_TRUE(hz::io::NativeFormat::save(path.toStdString(), part));
}

/// Run @p command, answering the form titled @p title it opens: filled in
/// by @p fill, then OK. False when no such form opened in ten seconds.
bool answering(const QString& title, const std::function<void(QDialog&)>& fill,
               const std::function<void()>& command) {
    bool answered = false;
    QTimer answer;
    QObject::connect(&answer, &QTimer::timeout, [&] {
        auto* form = qobject_cast<QDialog*>(QApplication::activeModalWidget());
        if (form == nullptr || form->windowTitle() != title) return;
        answer.stop();
        fill(*form);
        answered = true;
        form->accept();
    });
    answer.start(5);
    QTimer::singleShot(10'000, &answer, [] {
        if (auto* form = qobject_cast<QDialog*>(QApplication::activeModalWidget())) form->reject();
    });
    command();
    return answered;
}

/// Set the length (or number) named @p name in @p form.
void setField(QDialog& form, const char* name, double value) {
    auto* spin = form.findChild<QDoubleSpinBox*>(QString::fromLatin1(name));
    ASSERT_NE(spin, nullptr) << name;
    spin->setValue(value);
}

}  // namespace

// Without an assembly, a command says so where the host shows messages.
TEST(WorkbenchesTest, AnAssemblyCommandWithoutAnAssemblySaysSo) {
    StandInHost host;
    hz::ui::AssemblyTreePanel tree;
    hz::ui::AssemblyWorkbench workbench(host, tree);
    workbench.onBillOfMaterials();
    ASSERT_FALSE(host.statuses.empty());
    EXPECT_TRUE(host.statuses.back().contains(QStringLiteral("only available in an assembly")));
    EXPECT_FALSE(workbench.busy());
}

// An assembly placed by its mates, and a part changed on disk shown anew,
// with no window: a lid sits on its base when opened, and moves up when the
// base grows.
TEST(WorkbenchesTest, TheWorkbenchPlacesAndRefreshesThroughItsHost) {
    QTemporaryDir dir;
    const QString cube = dir.filePath(QStringLiteral("cube.hzpart"));
    const std::string top = saveCube(cube);
    const std::string bottom = top.substr(0, top.size() - 3) + "bottom";

    StandInHost host;
    host.assembly = std::make_shared<hz::doc::AssemblyDocument>();
    hz::doc::ComponentInstance base;
    base.partPath = cube.toStdString();
    const uint64_t baseId = host.assembly->addComponent(base);
    hz::doc::ComponentInstance lid;
    lid.partPath = cube.toStdString();
    const uint64_t lidId = host.assembly->addComponent(lid);
    hz::doc::Mate on;
    on.type = hz::doc::MateType::Coincident;
    on.a = {baseId, hz::topo::TopologyID::fromTag(top)};
    on.b = {lidId, hz::topo::TopologyID::fromTag(bottom)};
    host.assembly->addMate(on);

    hz::ui::AssemblyTreePanel tree;
    hz::ui::AssemblyWorkbench workbench(host, tree);
    EXPECT_TRUE(workbench.placeOnOpen(*host.assembly)) << "the lid moved onto the base";
    const auto height = [&] {
        return host.assembly->component(lidId)->transform.transformPoint(Vec3()).z;
    };
    EXPECT_NEAR(height(), 10.0, 1e-6);

    // The cube made taller in its file (its features, and so its names, kept).
    {
        hz::doc::Document part;
        ASSERT_TRUE(hz::io::NativeFormat::load(cube.toStdString(), part));
        ASSERT_TRUE(part.featureTree().feature(0)->setParameter("depth", 25.0));
        ASSERT_TRUE(part.rebuildModel());
        ASSERT_TRUE(hz::io::NativeFormat::save(cube.toStdString(), part));
    }
    workbench.refreshComponentsOf(cube.toStdString());
    EXPECT_NEAR(height(), 25.0, 1e-6) << "the mates solved again on the new part";
    EXPECT_TRUE(host.assembly->isDirty());
    EXPECT_GE(host.rebuilds, 1) << "the host rebuilt its scene";
}

// A sheet opened and drawn from its part, and drawn again when the part
// changes, with no window: its own layers locked and as they were set, what
// was drawn on it by hand kept, and it no more modified than it was.
TEST(WorkbenchesTest, TheDrawingWorkbenchDrawsASheetThroughItsHost) {
    QTemporaryDir dir;
    const QString cube = dir.filePath(QStringLiteral("cube.hzpart"));
    saveCube(cube);
    hz::io::DrawingDocumentSpec spec;
    spec.partPath = cube.toStdString();
    spec.scale = 1.0;  // so that a larger part draws larger
    const std::string sheetPath = dir.filePath(QStringLiteral("cube.hzdwg")).toStdString();
    ASSERT_TRUE(hz::io::DrawingDocumentIO::save(sheetPath, spec));

    StandInHost host;
    hz::ui::DrawingWorkbench workbench(host);
    ASSERT_TRUE(workbench.open(QString::fromStdString(sheetPath)));
    ASSERT_EQ(host.tabs.size(), 1u);
    EXPECT_EQ(host.tabs.back().second, QStringLiteral("cube.hzdwg"));
    hz::doc::Document& sheet = *host.tabs.back().first;
    EXPECT_TRUE(workbench.isSheet(&sheet));
    EXPECT_FALSE(workbench.isSheet(&host.backing));
    EXPECT_EQ(sheet.filePath(), sheetPath);
    EXPECT_FALSE(sheet.isDirty());
    ASSERT_NE(sheet.layerManager().getLayer("Visible"), nullptr);
    EXPECT_TRUE(sheet.layerManager().getLayer("Visible")->locked);

    // The height of what the views draw.
    const auto drawnHeight = [&] {
        double low = 1e300;
        double high = -1e300;
        for (const auto& entity : sheet.draftDocument().entities()) {
            if (entity->layer() != "Visible") continue;
            const auto box = entity->boundingBox();
            low = std::min(low, box.min().y);
            high = std::max(high, box.max().y);
        }
        return high - low;
    };
    const double before = drawnHeight();
    ASSERT_GT(before, 10.0);

    // Set by the user: a line drawn by hand, and the hidden edges not shown.
    auto line = std::make_shared<hz::draft::DraftLine>(hz::math::Vec2(0, 0), hz::math::Vec2(5, 5));
    line->setLayer("0");
    sheet.draftDocument().addEntity(line);
    sheet.layerManager().getLayer("Hidden")->visible = false;
    sheet.setDirty(false);

    // The cube made taller in its file.
    {
        hz::doc::Document part;
        ASSERT_TRUE(hz::io::NativeFormat::load(cube.toStdString(), part));
        ASSERT_TRUE(part.featureTree().feature(0)->setParameter("depth", 25.0));
        ASSERT_TRUE(part.rebuildModel());
        ASSERT_TRUE(hz::io::NativeFormat::save(cube.toStdString(), part));
    }
    workbench.refreshDrawingsOf(cube.toStdString());
    EXPECT_GT(drawnHeight(), before + 10.0) << "drawn from the taller part";
    const auto& entities = sheet.draftDocument().entities();
    EXPECT_NE(std::find(entities.begin(), entities.end(), line), entities.end()) << "kept";
    EXPECT_FALSE(sheet.layerManager().getLayer("Hidden")->visible) << "as the user set it";
    EXPECT_TRUE(sheet.layerManager().getLayer("Hidden")->locked);
    EXPECT_FALSE(sheet.isDirty()) << "the part changed, not the sheet";
    EXPECT_TRUE(host.fileErrors.empty());
}

// A sheet whose part is gone does not open, and says why.
TEST(WorkbenchesTest, ASheetWithoutItsPartSaysWhy) {
    QTemporaryDir dir;
    hz::io::DrawingDocumentSpec spec;
    spec.partPath = dir.filePath(QStringLiteral("gone.hzpart")).toStdString();
    const std::string sheetPath = dir.filePath(QStringLiteral("gone.hzdwg")).toStdString();
    ASSERT_TRUE(hz::io::DrawingDocumentIO::save(sheetPath, spec));

    StandInHost host;
    hz::ui::DrawingWorkbench workbench(host);
    EXPECT_FALSE(workbench.open(QString::fromStdString(sheetPath)));
    EXPECT_TRUE(host.tabs.empty());
    ASSERT_EQ(host.fileErrors.size(), 1u);
    EXPECT_NE(host.fileErrors[0].find("part"), std::string::npos) << host.fileErrors[0];
}

// A sheet read in part says what it left out, and is kept from being saved
// over its file (the window's Save asks where instead).
TEST(WorkbenchesTest, ASheetReadInPartSaysSoAndIsMarked) {
    QTemporaryDir dir;
    saveCube(dir.filePath(QStringLiteral("cube.hzpart")));
    const QString sheet = dir.filePath(QStringLiteral("sheet.hzdwg"));
    {
        QFile out(sheet);
        ASSERT_TRUE(out.open(QIODevice::WriteOnly));
        out.write(R"({"format": "hzdwg", "version": 3, "part": "cube.hzpart",
                      "views": [{"kind": "Front"}, "not a view"]})");
    }
    StandInHost host;
    hz::ui::DrawingWorkbench workbench(host);
    ASSERT_TRUE(workbench.open(sheet));
    ASSERT_EQ(host.tabs.size(), 1u);
    EXPECT_TRUE(host.tabs[0].first->readInPart());
    ASSERT_EQ(host.leftOut.size(), 1u);
    EXPECT_EQ(host.leftOut[0], "sheet.hzdwg: view 2: it is not a view");
}

// A version 1 sheet (its part and gap alone) is drawn as version 1 laid it
// out, and saved so: opened again, it is the same. Saved without its views,
// it opened again laid out anew.
TEST(WorkbenchesTest, AVersionOneSheetKeepsItsLayoutWhenSaved) {
    QTemporaryDir dir;
    saveCube(dir.filePath(QStringLiteral("cube.hzpart")));
    const QString v1 = dir.filePath(QStringLiteral("v1.hzdwg"));
    {
        QFile out(v1);
        ASSERT_TRUE(out.open(QIODevice::WriteOnly));
        out.write(R"({"format": "hzdwg", "version": 1, "part": "cube.hzpart", "gap": 15})");
    }
    StandInHost host;
    hz::ui::DrawingWorkbench workbench(host);
    ASSERT_TRUE(workbench.open(v1));
    ASSERT_EQ(host.tabs.size(), 1u);
    const auto visibleBox = [](const hz::doc::Document& sheet) {
        hz::math::BoundingBox box;
        for (const auto& entity : sheet.draftDocument().entities()) {
            if (entity->layer() == "Visible") box.expand(entity->boundingBox());
        }
        return box;
    };
    const hz::math::BoundingBox drawn = visibleBox(*host.tabs[0].first);
    ASSERT_TRUE(drawn.isValid());

    const std::string v2 = dir.filePath(QStringLiteral("v2.hzdwg")).toStdString();
    std::string error;
    ASSERT_TRUE(workbench.save(*host.tabs[0].first, v2, &error)) << error;
    hz::io::DrawingDocumentSpec spec;
    ASSERT_TRUE(hz::io::DrawingDocumentIO::readSpec(v2, spec));
    EXPECT_EQ(spec.views.size(), 4u) << "its views, as laid out";

    ASSERT_TRUE(workbench.open(QString::fromStdString(v2)));
    ASSERT_EQ(host.tabs.size(), 2u);
    const hz::math::BoundingBox again = visibleBox(*host.tabs[1].first);
    EXPECT_NEAR(again.min().x, drawn.min().x, 1e-9);
    EXPECT_NEAR(again.min().y, drawn.min().y, 1e-9);
    EXPECT_NEAR(again.max().x, drawn.max().x, 1e-9);
    EXPECT_NEAR(again.max().y, drawn.max().y, 1e-9);
}

// A closed sheet forgotten while another's form is open (a reading on a
// worker ends in the form's events and draws the part's sheets again) leaves
// the form's sheet as it was: the form kept a pointer into the list of
// sheets, and forgetting one shifted the rest under it.
TEST(WorkbenchesTest, ASheetForgottenWhileAFormIsOpenLeavesTheOthers) {
    QTemporaryDir dir;
    const QString cube = dir.filePath(QStringLiteral("cube.hzpart"));
    saveCube(cube);
    hz::io::DrawingDocumentSpec spec;
    spec.partPath = cube.toStdString();
    const std::string first = dir.filePath(QStringLiteral("first.hzdwg")).toStdString();
    const std::string second = dir.filePath(QStringLiteral("second.hzdwg")).toStdString();
    ASSERT_TRUE(hz::io::DrawingDocumentIO::save(first, spec));
    ASSERT_TRUE(hz::io::DrawingDocumentIO::save(second, spec));

    StandInHost host;
    hz::ui::DrawingWorkbench workbench(host);
    ASSERT_TRUE(workbench.open(QString::fromStdString(first)));
    ASSERT_TRUE(workbench.open(QString::fromStdString(second)));
    // The first sheet's tab closed: the workbench still lists it.
    host.documents().closeDocument(host.tabs.front().first);
    host.tabs.erase(host.tabs.begin());
    hz::doc::Document& shown = *host.tabs.back().first;

    // While the Scale form is open, the part's sheets are drawn again (the
    // closed one forgotten), then 2:1 is chosen.
    bool answered = false;
    QTimer answer;
    QObject::connect(&answer, &QTimer::timeout, [&] {
        auto* form = qobject_cast<QDialog*>(QApplication::activeModalWidget());
        if (form == nullptr || form->windowTitle() != QStringLiteral("Drawing Scale")) return;
        answer.stop();
        workbench.refreshDrawingsOf(cube.toStdString());
        auto* scale = form->findChild<QComboBox*>(QStringLiteral("scale"));
        ASSERT_NE(scale, nullptr);
        scale->setCurrentIndex(scale->findText(QStringLiteral("2:1")));
        answered = true;
        form->accept();
    });
    answer.start(5);
    QTimer::singleShot(10'000, [&] {
        if (auto* form = qobject_cast<QDialog*>(QApplication::activeModalWidget())) form->reject();
    });
    workbench.onScale();
    ASSERT_TRUE(answered);
    EXPECT_TRUE(shown.isDirty()) << "drawn at the scale chosen";
    bool atTwo = false;
    for (const auto& entity : shown.draftDocument().entities()) {
        if (const auto* text = dynamic_cast<const hz::draft::DraftText*>(entity.get())) {
            atTwo = atTwo || text->text() == "SCALE: 2:1";
        }
    }
    EXPECT_TRUE(atTwo);
}

// Move View's clicks through its tool, with no window: a click off every
// view is refused and says why; the last click is handed over when its
// button comes up, not before, and the tool is ended after it, not in it.
TEST(WorkbenchesTest, AViewIsMovedByTheToolsClicks) {
    QTemporaryDir dir;
    const QString cube = dir.filePath(QStringLiteral("cube.hzpart"));
    saveCube(cube);
    hz::io::DrawingDocumentSpec spec;
    spec.partPath = cube.toStdString();
    const std::string sheetPath = dir.filePath(QStringLiteral("cube.hzdwg")).toStdString();
    ASSERT_TRUE(hz::io::DrawingDocumentIO::save(sheetPath, spec));
    StandInHost host;
    hz::ui::DrawingWorkbench workbench(host);
    ASSERT_TRUE(workbench.open(QString::fromStdString(sheetPath)));
    hz::doc::Document& sheet = *host.tabs.back().first;

    workbench.onMoveView();
    ASSERT_NE(host.tool, nullptr);
    hz::ui::Tool& tool = *host.tool;
    const auto button = [&](QEvent::Type type, const hz::math::Vec2& at) {
        QMouseEvent event(type, QPointF(0, 0), QPointF(0, 0), Qt::LeftButton,
                          type == QEvent::MouseButtonPress ? Qt::LeftButton : Qt::NoButton,
                          Qt::NoModifier);
        return type == QEvent::MouseButtonPress ? tool.mousePressEvent(&event, at)
                                                : tool.mouseReleaseEvent(&event, at);
    };
    const auto clickAt = [&](const hz::math::Vec2& at) {
        button(QEvent::MouseButtonPress, at);
        button(QEvent::MouseButtonRelease, at);
    };

    clickAt({1.0, 1.0});  // the sheet's corner: no view there
    EXPECT_NE(tool.promptText().find("Not on a view"), std::string::npos) << tool.promptText();

    // The sheet's layout, as the workbench drew it: the Isometric view's middle.
    hz::doc::Document part;
    ASSERT_TRUE(hz::io::NativeFormat::load(cube.toStdString(), part));
    ASSERT_TRUE(part.rebuildModel());
    const auto layout = hz::model::DrawingGenerator::sheetLayout(*part.solid(), spec.sheet,
                                                                 spec.titleBlock, spec.gap);
    const auto& iso = layout.views[3];
    const hz::math::Vec2 middle{iso.placement.x + iso.sheetWidth() / 2.0,
                                iso.placement.y + iso.sheetHeight() / 2.0};
    clickAt(middle);
    EXPECT_EQ(tool.promptText().find("Not on a view"), std::string::npos);
    button(QEvent::MouseButtonPress, {middle.x - 30.0, middle.y});
    QCoreApplication::processEvents();
    EXPECT_FALSE(sheet.isDirty()) << "not moved while the button is down";
    button(QEvent::MouseButtonRelease, {middle.x - 30.0, middle.y});
    EXPECT_EQ(host.toolsEnded, 0) << "not ended inside its own event";
    QCoreApplication::processEvents();
    EXPECT_EQ(host.toolsEnded, 1);
    EXPECT_TRUE(sheet.isDirty()) << "moved";

    const std::string moved = dir.filePath(QStringLiteral("moved.hzdwg")).toStdString();
    std::string error;
    ASSERT_TRUE(workbench.save(sheet, moved, &error)) << error;
    hz::io::DrawingDocumentSpec read;
    ASSERT_TRUE(hz::io::DrawingDocumentIO::readSpec(moved, read));
    ASSERT_EQ(read.views.size(), 4u);
    EXPECT_NEAR(read.views[3].placement.x, iso.placement.x - 30.0, 1e-9);
    EXPECT_NEAR(read.views[3].placement.y, iso.placement.y, 1e-9);
}

// ---------------------------------------------------------------------------
// What is drawn on a sheet by hand (Phase 150)
// ---------------------------------------------------------------------------

namespace {

/// A note on @p sheet at @p at, on layer @p layer: what it now holds.
std::shared_ptr<hz::draft::DraftText> note(hz::doc::Document& sheet, const hz::math::Vec2& at,
                                           const std::string& text, const std::string& layer) {
    auto t = std::make_shared<hz::draft::DraftText>(at, text, 3.5);
    t->setLayer(layer);
    sheet.draftDocument().addEntity(t);
    return t;
}

/// The notes on @p sheet saying @p text.
std::vector<const hz::draft::DraftText*> notesSaying(const hz::doc::Document& sheet,
                                                     const std::string& text) {
    std::vector<const hz::draft::DraftText*> found;
    for (const auto& e : sheet.draftDocument().entities()) {
        const auto* t = dynamic_cast<const hz::draft::DraftText*>(e.get());
        if (t != nullptr && t->text() == text) found.push_back(t);
    }
    return found;
}

/// The cube's sheet laid out as the workbench lays it (automatic, A3).
hz::model::Drawing cubeLayout(const QString& cube) {
    hz::doc::Document part;
    EXPECT_TRUE(hz::io::NativeFormat::load(cube.toStdString(), part));
    EXPECT_TRUE(part.rebuildModel());
    const hz::io::DrawingDocumentSpec spec;
    return hz::model::DrawingGenerator::sheetLayout(*part.solid(), spec.sheet, spec.titleBlock,
                                                    spec.gap);
}

hz::math::Vec2 centreOf(const hz::model::DrawingView& v) {
    return {v.placement.x + v.sheetWidth() / 2.0, v.placement.y + v.sheetHeight() / 2.0};
}

}  // namespace

// What is drawn on a sheet by hand is saved with it: its entities, their
// layers and the dimension style; opened again, it is where it was. Read
// again, the file's replace what is there, and nothing is left to undo.
TEST(WorkbenchesTest, WhatIsDrawnByHandIsSavedWithTheSheet) {
    QTemporaryDir dir;
    const QString cube = dir.filePath(QStringLiteral("cube.hzpart"));
    saveCube(cube);
    hz::io::DrawingDocumentSpec spec;
    spec.partPath = cube.toStdString();
    const std::string sheetPath = dir.filePath(QStringLiteral("cube.hzdwg")).toStdString();
    ASSERT_TRUE(hz::io::DrawingDocumentIO::save(sheetPath, spec));

    StandInHost host;
    hz::ui::DrawingWorkbench workbench(host);
    ASSERT_TRUE(workbench.open(QString::fromStdString(sheetPath)));
    hz::doc::Document& sheet = *host.tabs.back().first;
    hz::draft::LayerProperties notes;
    notes.name = "Notes";
    notes.color = 0xFFFF0000;
    sheet.layerManager().addLayer(notes);
    note(sheet, {50.0, 30.0}, "DEBURR ALL EDGES", "Notes");
    // Layer "0" as the user set it: a document starts with one of its own.
    sheet.layerManager().getLayer("0")->color = 0xFF00FF00;
    sheet.layerManager().getLayer("0")->locked = true;
    auto style = sheet.draftDocument().dimensionStyle();
    style.textHeight = 5.0;
    sheet.draftDocument().setDimensionStyle(style);
    std::string error;
    ASSERT_TRUE(workbench.save(sheet, sheetPath, &error)) << error;

    hz::io::DrawingDocumentSpec read;
    ASSERT_TRUE(hz::io::DrawingDocumentIO::readSpec(sheetPath, read, &error)) << error;
    ASSERT_NE(read.annotations, nullptr);
    EXPECT_EQ(read.annotations->draftDocument().entities().size(), 1u) << "the note, not the views";

    StandInHost again;
    hz::ui::DrawingWorkbench reopened(again);
    ASSERT_TRUE(reopened.open(QString::fromStdString(sheetPath)));
    hz::doc::Document& back = *again.tabs.back().first;
    const auto found = notesSaying(back, "DEBURR ALL EDGES");
    ASSERT_EQ(found.size(), 1u);
    EXPECT_NEAR(found[0]->position().x, 50.0, 1e-9);
    EXPECT_NEAR(found[0]->position().y, 30.0, 1e-9);
    ASSERT_NE(back.layerManager().getLayer("Notes"), nullptr);
    EXPECT_EQ(back.layerManager().getLayer("Notes")->color, 0xFFFF0000u);
    EXPECT_DOUBLE_EQ(back.draftDocument().dimensionStyle().textHeight, 5.0);
    ASSERT_NE(back.layerManager().getLayer("0"), nullptr);
    EXPECT_EQ(back.layerManager().getLayer("0")->color, 0xFF00FF00u) << "as set, not as new";
    EXPECT_TRUE(back.layerManager().getLayer("0")->locked);
    EXPECT_FALSE(back.isDirty());

    // Another note, then the file read again: the file's alone.
    note(back, {80.0, 30.0}, "NOT KEPT", "Notes");
    reopened.readAgain(back);
    EXPECT_TRUE(notesSaying(back, "NOT KEPT").empty());
    EXPECT_EQ(notesSaying(back, "DEBURR ALL EDGES").size(), 1u);
    EXPECT_FALSE(back.undoStack().canUndo());
}

// A note drawn in a view moves with it: when the view is moved, and when
// the part grows and the sheet is laid out again; one drawn outside every
// view stays where it is.
TEST(WorkbenchesTest, WhatIsDrawnInAViewMovesWithIt) {
    QTemporaryDir dir;
    const QString cube = dir.filePath(QStringLiteral("cube.hzpart"));
    saveCube(cube);
    hz::io::DrawingDocumentSpec spec;
    spec.partPath = cube.toStdString();
    const std::string sheetPath = dir.filePath(QStringLiteral("cube.hzdwg")).toStdString();
    ASSERT_TRUE(hz::io::DrawingDocumentIO::save(sheetPath, spec));
    StandInHost host;
    hz::ui::DrawingWorkbench workbench(host);
    ASSERT_TRUE(workbench.open(QString::fromStdString(sheetPath)));
    hz::doc::Document& sheet = *host.tabs.back().first;

    const auto layout = cubeLayout(cube);
    const hz::model::DrawingView& front = layout.views[0];
    const hz::math::Vec2 inFront = centreOf(front);
    auto inside = note(sheet, inFront, "IN FRONT", "0");
    auto outside = note(sheet, {15.0, 15.0}, "IN THE CORNER", "0");

    // The part grows: the sheet is laid out again, Front with it.
    {
        hz::doc::Document part;
        ASSERT_TRUE(hz::io::NativeFormat::load(cube.toStdString(), part));
        ASSERT_TRUE(part.featureTree().feature(0)->setParameter("depth", 25.0));
        ASSERT_TRUE(part.rebuildModel());
        ASSERT_TRUE(hz::io::NativeFormat::save(cube.toStdString(), part));
    }
    workbench.refreshDrawingsOf(cube.toStdString());
    const hz::math::Vec2 moved = centreOf(cubeLayout(cube).views[0]);
    ASSERT_GT(std::hypot(moved.x - inFront.x, moved.y - inFront.y), 1.0) << "Front moved";
    EXPECT_NEAR(inside->position().x, moved.x, 1e-9) << "at Front's centre still";
    EXPECT_NEAR(inside->position().y, moved.y, 1e-9);
    EXPECT_NEAR(outside->position().x, 15.0, 1e-12) << "on no view: where it was";
    EXPECT_NEAR(outside->position().y, 15.0, 1e-12);

    // Front moved by clicks: the note with it.
    workbench.onMoveView();
    ASSERT_NE(host.tool, nullptr);
    const auto button = [&](QEvent::Type type, const hz::math::Vec2& at) {
        QMouseEvent event(type, QPointF(0, 0), QPointF(0, 0), Qt::LeftButton,
                          type == QEvent::MouseButtonPress ? Qt::LeftButton : Qt::NoButton,
                          Qt::NoModifier);
        if (type == QEvent::MouseButtonPress) {
            host.tool->mousePressEvent(&event, at);
        } else {
            host.tool->mouseReleaseEvent(&event, at);
        }
    };
    for (const hz::math::Vec2& at : {moved, hz::math::Vec2{moved.x + 12.0, moved.y - 7.0}}) {
        button(QEvent::MouseButtonPress, at);
        button(QEvent::MouseButtonRelease, at);
    }
    QCoreApplication::processEvents();
    EXPECT_NEAR(inside->position().x, moved.x + 12.0, 1e-9);
    EXPECT_NEAR(inside->position().y, moved.y - 7.0, 1e-9);
    EXPECT_NEAR(outside->position().x, 15.0, 1e-12);
}

// A note saved in a view is where the view is when the sheet is opened
// again, though the part changed in between and the view moved.
TEST(WorkbenchesTest, ANoteFollowsItsViewAcrossAChangeWhileTheSheetWasClosed) {
    QTemporaryDir dir;
    const QString cube = dir.filePath(QStringLiteral("cube.hzpart"));
    saveCube(cube);
    hz::io::DrawingDocumentSpec spec;
    spec.partPath = cube.toStdString();
    const std::string sheetPath = dir.filePath(QStringLiteral("cube.hzdwg")).toStdString();
    ASSERT_TRUE(hz::io::DrawingDocumentIO::save(sheetPath, spec));
    const hz::math::Vec2 before = centreOf(cubeLayout(cube).views[0]);
    {
        StandInHost host;
        hz::ui::DrawingWorkbench workbench(host);
        ASSERT_TRUE(workbench.open(QString::fromStdString(sheetPath)));
        hz::doc::Document& sheet = *host.tabs.back().first;
        note(sheet, before, "IN FRONT", "0");
        std::string error;
        ASSERT_TRUE(workbench.save(sheet, sheetPath, &error)) << error;
    }
    // Closed; the part grows.
    {
        hz::doc::Document part;
        ASSERT_TRUE(hz::io::NativeFormat::load(cube.toStdString(), part));
        ASSERT_TRUE(part.featureTree().feature(0)->setParameter("depth", 25.0));
        ASSERT_TRUE(part.rebuildModel());
        ASSERT_TRUE(hz::io::NativeFormat::save(cube.toStdString(), part));
    }
    const hz::math::Vec2 after = centreOf(cubeLayout(cube).views[0]);
    ASSERT_GT(std::hypot(after.x - before.x, after.y - before.y), 1.0) << "Front moved";

    StandInHost host;
    hz::ui::DrawingWorkbench workbench(host);
    ASSERT_TRUE(workbench.open(QString::fromStdString(sheetPath)));
    const auto found = notesSaying(*host.tabs.back().first, "IN FRONT");
    ASSERT_EQ(found.size(), 1u);
    EXPECT_NEAR(found[0]->position().x, after.x, 1e-9) << "at Front's centre, where it is now";
    EXPECT_NEAR(found[0]->position().y, after.y, 1e-9);
}

// A sheet keeps what it was drawn from: an edit draws it again from that,
// without reading its part again (an assembly's parts were all read, and
// rebuilt, on every edit). It is read again when the part changes.
TEST(WorkbenchesTest, ASheetKeepsWhatItWasDrawnFromUntilItChanges) {
    QTemporaryDir dir;
    const QString cube = dir.filePath(QStringLiteral("cube.hzpart"));
    saveCube(cube);
    hz::io::DrawingDocumentSpec spec;
    spec.partPath = cube.toStdString();
    const std::string sheetPath = dir.filePath(QStringLiteral("cube.hzdwg")).toStdString();
    ASSERT_TRUE(hz::io::DrawingDocumentIO::save(sheetPath, spec));
    StandInHost host;
    hz::ui::DrawingWorkbench workbench(host);
    ASSERT_TRUE(workbench.open(QString::fromStdString(sheetPath)));
    hz::doc::Document& sheet = *host.tabs.back().first;
    const hz::math::Vec2 front = centreOf(cubeLayout(cube).views[0]);

    // The part's file gone: a view still moves, drawn from what the sheet keeps.
    ASSERT_TRUE(QFile::remove(cube));
    workbench.onMoveView();
    ASSERT_NE(host.tool, nullptr);
    for (const hz::math::Vec2& at : {front, hz::math::Vec2{front.x + 5.0, front.y}}) {
        QMouseEvent press(QEvent::MouseButtonPress, QPointF(0, 0), QPointF(0, 0), Qt::LeftButton,
                          Qt::LeftButton, Qt::NoModifier);
        host.tool->mousePressEvent(&press, at);
        QMouseEvent release(QEvent::MouseButtonRelease, QPointF(0, 0), QPointF(0, 0),
                            Qt::LeftButton, Qt::NoButton, Qt::NoModifier);
        host.tool->mouseReleaseEvent(&release, at);
    }
    QCoreApplication::processEvents();
    EXPECT_TRUE(sheet.isDirty()) << "moved, and drawn again";
    EXPECT_TRUE(host.fileErrors.empty());

    // Its part changed (here: gone): read again, and said.
    workbench.refreshDrawingsOf(cube.toStdString());
    ASSERT_FALSE(host.statuses.empty());
    EXPECT_TRUE(host.statuses.back().contains(QStringLiteral("could not be drawn again")))
        << host.statuses.back().toStdString();
}

// A part's commands through a stand-in host (the window's part commands,
// moved out of it): what one needs and the part has not got is said where the
// host shows messages, and nothing is added.
TEST(WorkbenchesTest, APartCommandSaysWhatThePartLacks) {
    StandInHost host;
    host.backing.setType(hz::doc::DocumentType::Part);
    hz::ui::PartCommands commands(host);

    commands.onFillet();
    EXPECT_TRUE(host.currentStatus().contains(QStringLiteral("works on a body")))
        << host.currentStatus().toStdString();
    commands.onBooleanUnion();
    EXPECT_TRUE(host.currentStatus().contains(QStringLiteral("fewer than two")))
        << host.currentStatus().toStdString();
    commands.onLoft();
    EXPECT_TRUE(host.currentStatus().contains(QStringLiteral("two or more sketches")))
        << host.currentStatus().toStdString();

    // In an assembly's tab, not at all: no form is shown.
    host.assembly = std::make_shared<hz::doc::AssemblyDocument>();
    commands.onPrimitiveBox();
    EXPECT_TRUE(host.currentStatus().contains(QStringLiteral("works on a part")))
        << host.currentStatus().toStdString();
    EXPECT_TRUE(host.added.empty());
    EXPECT_EQ(host.backing.featureTree().featureCount(), 0u);
}

// A box as its form says: its sizes, and where it stands.
TEST(WorkbenchesTest, ABoxIsAddedAsItsFormSays) {
    StandInHost host;
    host.backing.setType(hz::doc::DocumentType::Part);
    hz::ui::PartCommands commands(host);
    ASSERT_TRUE(answering(
        QStringLiteral("Box"),
        [](QDialog& form) {
            setField(form, "size0", 20.0);
            setField(form, "size1", 10.0);
            setField(form, "size2", 5.0);
            setField(form, "atZ", 3.0);
        },
        [&] { commands.onPrimitiveBox(); }));

    ASSERT_EQ(host.added, std::vector<QString>{QStringLiteral("Box")});
    const hz::topo::Solid* box = host.backing.solid();
    ASSERT_NE(box, nullptr);
    const auto measured = hz::model::MassPropertiesCalculator::compute(*box);
    EXPECT_NEAR(measured.volume, 1000.0, 1e-6);
    EXPECT_NEAR(measured.centerOfMass.z, 5.5, 1e-6) << "standing at z = 3, 5 deep";
}

// Extrude takes the sketch being edited, and finishes it (not a sketch made
// of the drawing), as far as its form says.
TEST(WorkbenchesTest, AnExtrudeTakesTheSketchEditedAndFinishesIt) {
    StandInHost host;
    hz::doc::Document& part = host.backing;
    part.setType(hz::doc::DocumentType::Part);
    auto sketch = std::make_shared<hz::doc::Sketch>();
    const std::vector<hz::math::Vec2> corners = {{0, 0}, {20, 0}, {20, 10}, {0, 10}};
    for (size_t i = 0; i < corners.size(); ++i) {
        sketch->addEntity(
            std::make_shared<hz::draft::DraftLine>(corners[i], corners[(i + 1) % corners.size()]));
    }
    part.undoStack().push(std::make_unique<hz::doc::AddSketchCommand>(part, sketch));
    part.editSketch(sketch);

    hz::ui::PartCommands commands(host);
    ASSERT_TRUE(answering(
        QStringLiteral("Extrude"), [](QDialog& form) { setField(form, "size", 5.0); },
        [&] { commands.onExtrudeSketch(); }));

    EXPECT_EQ(host.sketchesFinished, 1);
    EXPECT_EQ(part.editedSketch(), nullptr);
    EXPECT_EQ(host.chosen, sketch) << "the sketch finished is the one chosen";
    ASSERT_EQ(host.added, std::vector<QString>{QStringLiteral("Extrude")});
    EXPECT_EQ(part.sketches().size(), 1u) << "no sketch made of the drawing";
    ASSERT_NE(part.solid(), nullptr);
    EXPECT_NEAR(hz::model::MassPropertiesCalculator::compute(*part.solid()).volume, 1000.0, 1e-6);
}

// The drawing extruded is copied into the sketch made of it. The sketch
// shared the drawing's lines: a Move in the drawing after changed the
// extrude's profile, with no rebuild, and a grip edit did not. Extruded again
// unchanged, the drawing takes that sketch again.
TEST(WorkbenchesTest, ASketchMadeOfTheDrawingIsACopyOfIt) {
    StandInHost host;
    hz::doc::Document& part = host.backing;
    part.setType(hz::doc::DocumentType::Part);
    const std::vector<hz::math::Vec2> corners = {{0, 0}, {20, 0}, {20, 10}, {0, 10}};
    std::vector<uint64_t> lines;
    for (size_t i = 0; i < corners.size(); ++i) {
        auto line =
            std::make_shared<hz::draft::DraftLine>(corners[i], corners[(i + 1) % corners.size()]);
        lines.push_back(line->id());
        part.draftDocument().addEntity(line);
    }
    hz::ui::PartCommands commands(host);
    const auto extrude = [&] {
        return answering(
            QStringLiteral("Extrude"), [](QDialog& form) { setField(form, "size", 5.0); },
            [&] { commands.onExtrudeSketch(); });
    };
    ASSERT_TRUE(extrude());
    ASSERT_EQ(part.sketches().size(), 1u);
    const auto profile = part.sketches().front();
    ASSERT_EQ(profile->entities().size(), 4u);
    for (const auto& entity : profile->entities()) {
        EXPECT_EQ(part.draftDocument().findEntity(entity->id()), nullptr) << "a copy";
    }

    part.undoStack().push(std::make_unique<hz::doc::MoveEntityCommand>(
        part.draftDocument(), lines, hz::math::Vec2(0, 3), part.constraintSystem()));
    const auto* first = dynamic_cast<const hz::draft::DraftLine*>(profile->entities()[0].get());
    ASSERT_NE(first, nullptr);
    EXPECT_DOUBLE_EQ(first->start().y, 0.0) << "the profile as it was extruded";
    part.undoStack().undo();

    ASSERT_TRUE(extrude());
    EXPECT_EQ(part.sketches().size(), 1u) << "the drawing as it was: the same sketch";
    EXPECT_EQ(host.added.size(), 2u);
}

// A feature checked in a pattern's form and taken away for good while the
// form is open (a build that finished withdrew it) is looked for again when
// the form closes: the pattern is not added. The form's list held the
// feature, freed by then, and read its ID.
TEST(WorkbenchesTest, APatternOfAFeatureGoneWhileItsFormIsOpenIsNotAdded) {
    StandInHost host;
    hz::doc::Document& part = host.backing;
    part.setType(hz::doc::DocumentType::Part);
    part.featureTree().addFeature(hz::doc::PrimitiveFeature::makeBox(10, 10, 10));
    part.undoStack().push(std::make_unique<hz::doc::AddFeatureCommand>(
        part, hz::doc::PrimitiveFeature::makeBox(5, 5, 20), nullptr));
    ASSERT_TRUE(part.rebuildModel());

    hz::ui::PartCommands commands(host);
    ASSERT_TRUE(answering(
        QStringLiteral("Linear Pattern"),
        [&part](QDialog& form) {
            auto* list = form.findChild<QListWidget*>(QStringLiteral("features"));
            ASSERT_NE(list, nullptr);
            ASSERT_EQ(list->count(), 2);
            list->item(1)->setCheckState(Qt::Checked);
            // The second box undone, and a step after it: gone for good.
            part.undoStack().undo();
            part.undoStack().push(std::make_unique<hz::doc::AddEntityCommand>(
                part.draftDocument(), std::make_shared<hz::draft::DraftLine>(
                                          hz::math::Vec2(0, 0), hz::math::Vec2(1, 0))));
        },
        [&] { commands.onLinearPattern(); }));
    EXPECT_TRUE(host.added.empty()) << "not added";
    EXPECT_EQ(part.featureTree().featureCount(), 1u);
    EXPECT_TRUE(host.currentStatus().contains(QStringLiteral("gone")))
        << host.currentStatus().toStdString();
}

// Extrude again with the sketch chosen in the list, not edited: it is taken
// as it is, and the extrude cuts it through the first.
TEST(WorkbenchesTest, AnExtrudeTakesTheSketchChosen) {
    StandInHost host;
    hz::doc::Document& part = host.backing;
    part.setType(hz::doc::DocumentType::Part);
    part.featureTree().addFeature(hz::doc::PrimitiveFeature::makeBox(20, 20, 20));
    ASSERT_TRUE(part.rebuildModel());
    auto hole = std::make_shared<hz::doc::Sketch>();
    const std::vector<hz::math::Vec2> corners = {{5, 5}, {15, 5}, {15, 15}, {5, 15}};
    for (size_t i = 0; i < corners.size(); ++i) {
        hole->addEntity(
            std::make_shared<hz::draft::DraftLine>(corners[i], corners[(i + 1) % corners.size()]));
    }
    part.undoStack().push(std::make_unique<hz::doc::AddSketchCommand>(part, hole));
    part.editSketch(nullptr);
    host.chosen = hole;

    hz::ui::PartCommands commands(host);
    ASSERT_TRUE(answering(
        QStringLiteral("Extrude"),
        [](QDialog& form) {
            auto* goes = form.findChild<QComboBox*>(QStringLiteral("extent"));
            ASSERT_NE(goes, nullptr);
            goes->setCurrentIndex(2);  // through all
            auto* result = form.findChild<QComboBox*>(QStringLiteral("bodyOperation"));
            ASSERT_NE(result, nullptr);
            result->setCurrentIndex(
                result->findData(static_cast<int>(hz::doc::BodyOperation::Cut)));
            ASSERT_GE(result->currentIndex(), 0);
        },
        [&] { commands.onExtrudeSketch(); }));

    EXPECT_EQ(host.sketchesFinished, 0);
    ASSERT_EQ(host.added, std::vector<QString>{QStringLiteral("Extrude")});
    ASSERT_NE(part.solid(), nullptr);
    EXPECT_NEAR(hz::model::MassPropertiesCalculator::compute(*part.solid()).volume,
                20.0 * 20 * 20 - 10.0 * 10 * 20, 1e-6);
}

// ---------------------------------------------------------------------------
// The 2D drafting commands, on the selection
// ---------------------------------------------------------------------------

namespace {

/// The lines drawn and selected by drawThree: two on the current layer, and
/// one on a locked layer.
struct ThreeLines {
    uint64_t a = 0;
    uint64_t b = 0;
    uint64_t locked = 0;
};

ThreeLines drawThree(StandInHost& host) {
    hz::doc::Document& document = *host.currentDocument();
    hz::draft::LayerProperties lockedLayer;
    lockedLayer.name = "Locked";
    lockedLayer.locked = true;
    document.layerManager().addLayer(lockedLayer);
    using hz::math::Vec2;
    const auto a = std::make_shared<hz::draft::DraftLine>(Vec2(0, 0), Vec2(1, 0));
    const auto b = std::make_shared<hz::draft::DraftLine>(Vec2(0, 1), Vec2(1, 1));
    const auto c = std::make_shared<hz::draft::DraftLine>(Vec2(0, 2), Vec2(1, 2));
    c->setLayer("Locked");
    auto& sel = host.viewport().selectionManager();
    for (const auto& line : {a, b, c}) {
        document.activeDrawing().addEntity(line);
        sel.select(line->id());
    }
    return {a->id(), b->id(), c->id()};
}

std::size_t entityCount(StandInHost& host) {
    return host.currentDocument()->activeDrawing().entities().size();
}

}  // namespace

// Duplicate, Group and Ungroup, Cut and Paste through the host alone: what
// is on a locked layer is left as it is, and what a command makes is what is
// selected after it.
TEST(WorkbenchesTest, TheDraftingCommandsWorkOnTheSelectionThroughTheirHost) {
    StandInHost host;
    hz::ui::DraftingCommands drafting(host);
    const ThreeLines lines = drawThree(host);
    auto& sel = host.viewport().selectionManager();
    hz::doc::Document& document = *host.currentDocument();

    drafting.onDuplicate();
    EXPECT_EQ(entityCount(host), 5u) << "the two on an unlocked layer, copied";
    EXPECT_EQ(sel.selectedIds().size(), 2u) << "the copies selected";
    EXPECT_FALSE(sel.isSelected(lines.a));
    EXPECT_EQ(host.selectionChanges, 1);
    document.undoStack().undo();
    EXPECT_EQ(entityCount(host), 3u);

    for (const uint64_t id : {lines.a, lines.b, lines.locked}) sel.select(id);
    const auto groupOf = [&document](uint64_t id) {
        return document.activeDrawing().findEntity(id)->groupId();
    };
    drafting.onGroupEntities();
    EXPECT_NE(groupOf(lines.a), 0u);
    EXPECT_EQ(groupOf(lines.a), groupOf(lines.b));
    EXPECT_EQ(groupOf(lines.locked), 0u) << "a locked layer's line is left out";
    drafting.onUngroupEntities();
    EXPECT_EQ(groupOf(lines.a), 0u);

    drafting.onCut();
    EXPECT_EQ(entityCount(host), 1u) << "the locked layer's line stays";
    EXPECT_TRUE(sel.selectedIds().empty());
    EXPECT_TRUE(drafting.clipboard().hasContent());
    drafting.onPaste();
    ASSERT_NE(host.tool, nullptr);
    EXPECT_EQ(host.tool->name(), "Paste");
}

// A polar array of a rectangle keeps its shape in every copy: a copy turned
// off the axes is a closed polyline through the turned corners, and the one
// turned half round is still a rectangle. Each was a box across two of the
// turned corners.
TEST(WorkbenchesTest, APolarArrayKeepsARectanglesShape) {
    using hz::math::Vec2;
    StandInHost host;
    hz::ui::DraftingCommands drafting(host);
    hz::doc::Document& document = *host.currentDocument();
    const auto rect = std::make_shared<hz::draft::DraftRectangle>(Vec2(2, 0), Vec2(6, 2));
    document.activeDrawing().addEntity(rect);
    host.viewport().selectionManager().select(rect->id());

    // As the form has it: six round the origin.
    ASSERT_TRUE(answering(
        "Polar Array", [](QDialog&) {}, [&] { drafting.onPolarArray(); }));
    const auto& entities = document.activeDrawing().entities();
    ASSERT_EQ(entities.size(), 6u);
    const auto corners = rect->corners();
    for (size_t i = 1; i < 6; ++i) {
        SCOPED_TRACE(i);
        const double angle = static_cast<double>(i) * hz::math::kPi / 3.0;
        const auto turned = [angle](const Vec2& p) {
            return Vec2(p.x * std::cos(angle) - p.y * std::sin(angle),
                        p.x * std::sin(angle) + p.y * std::cos(angle));
        };
        if (i == 3) {
            const auto* half = dynamic_cast<const hz::draft::DraftRectangle*>(entities[i].get());
            ASSERT_NE(half, nullptr) << "half round, a rectangle";
            EXPECT_LT(half->corners()[0].distanceTo(Vec2(-6, -2)), 1e-9);
            EXPECT_LT(half->corners()[2].distanceTo(Vec2(-2, 0)), 1e-9);
            continue;
        }
        const auto* poly = dynamic_cast<const hz::draft::DraftPolyline*>(entities[i].get());
        ASSERT_NE(poly, nullptr);
        EXPECT_TRUE(poly->closed());
        ASSERT_EQ(poly->points().size(), 4u);
        for (size_t k = 0; k < 4; ++k) {
            EXPECT_LT(poly->points()[k].distanceTo(turned(corners[k])), 1e-9) << k;
        }
    }
}

// Arrays, a block made and exploded, a block inserted, and the dimension
// style, each through its form and the host alone.
TEST(WorkbenchesTest, TheDraftingFormsWorkThroughTheirHost) {
    StandInHost host;
    hz::ui::DraftingCommands drafting(host);
    const ThreeLines lines = drawThree(host);
    auto& sel = host.viewport().selectionManager();
    hz::doc::Document& document = *host.currentDocument();

    // Three by three, as the form has it: each unlocked line eight more times.
    ASSERT_TRUE(answering(
        "Rectangular Array", [](QDialog&) {}, [&] { drafting.onRectangularArray(); }));
    EXPECT_EQ(entityCount(host), 3u + 16u);
    EXPECT_EQ(sel.selectedIds().size(), 16u);
    document.undoStack().undo();
    sel.clearSelection();
    sel.select(lines.a);
    ASSERT_TRUE(answering(
        "Polar Array", [](QDialog&) {}, [&] { drafting.onPolarArray(); }));
    EXPECT_EQ(entityCount(host), 3u + 5u) << "six round, the line among them";
    document.undoStack().undo();

    // A block of two lines, where they were; exploded, they are back.
    sel.clearSelection();
    sel.select(lines.a);
    sel.select(lines.b);
    ASSERT_TRUE(answering(
        "Create Block",
        [](QDialog& form) {
            auto* name = form.findChild<QLineEdit*>(QStringLiteral("blockName"));
            ASSERT_NE(name, nullptr);
            name->setText(QStringLiteral("Pair"));
        },
        [&] { drafting.onCreateBlock(); }));
    EXPECT_EQ(entityCount(host), 2u) << "the locked layer's line, and the block";
    ASSERT_EQ(sel.selectedIds().size(), 1u) << "the block selected";
    drafting.onExplode();
    EXPECT_EQ(entityCount(host), 3u);
    EXPECT_EQ(sel.selectedIds().size(), 2u) << "what it held selected";

    ASSERT_TRUE(answering(
        "Insert Block", [](QDialog&) {}, [&] { drafting.onInsertBlock(); }));
    ASSERT_NE(host.tool, nullptr);
    EXPECT_EQ(host.tool->name(), "Insert Block");

    // The text height doubled, as one step to undo.
    const double was = document.activeDrawing().dimensionStyle().textHeight;
    ASSERT_TRUE(answering(
        "Dimension Style", [was](QDialog& form) { setField(form, "textHeight", was * 2.0); },
        [&] { drafting.onDimensionStyle(); }));
    EXPECT_DOUBLE_EQ(document.activeDrawing().dimensionStyle().textHeight, was * 2.0);
    document.undoStack().undo();
    EXPECT_DOUBLE_EQ(document.activeDrawing().dimensionStyle().textHeight, was);
}

// Explode takes a polyline and a rectangle apart into their sides, each a
// line with the outline's layer and colour, as AutoCAD's EXPLODE does; a
// corner given twice makes no side, and an open polyline has no closing
// one. One step undoes it all, and the sides are what is selected.
TEST(WorkbenchesTest, ExplodeTakesOutlinesApartIntoTheirSides) {
    using hz::math::Vec2;
    StandInHost host;
    hz::ui::DraftingCommands drafting(host);
    hz::doc::Document& document = *host.currentDocument();
    auto& drawing = document.activeDrawing();
    hz::draft::LayerProperties walls;
    walls.name = "Walls";
    document.layerManager().addLayer(walls);
    auto open = std::make_shared<hz::draft::DraftPolyline>(
        std::vector<Vec2>{{0, 0}, {5, 0}, {5, 0}, {5, 5}}, false);
    open->setLayer("Walls");
    open->setColor(0xFFFF0000);
    auto rect = std::make_shared<hz::draft::DraftRectangle>(Vec2(10, 0), Vec2(14, 3));
    auto loose = std::make_shared<hz::draft::DraftLine>(Vec2(0, 9), Vec2(1, 9));
    drawing.addEntity(open);
    drawing.addEntity(rect);
    drawing.addEntity(loose);
    // A vertex of the polyline held where it is: the constraint goes with
    // the polyline, as Delete takes it, not left holding nothing.
    document.activeConstraints().addConstraint(std::make_shared<hz::cstr::FixedConstraint>(
        hz::cstr::GeometryRef{open->id(), hz::cstr::FeatureType::Point, 0}, Vec2(0, 0)));
    auto& sel = host.viewport().selectionManager();
    sel.select(open->id());
    sel.select(rect->id());

    drafting.onExplode();
    std::vector<const hz::draft::DraftLine*> lines;
    for (const auto& entity : drawing.entities()) {
        if (const auto* line = dynamic_cast<const hz::draft::DraftLine*>(entity.get())) {
            lines.push_back(line);
        }
        EXPECT_EQ(dynamic_cast<const hz::draft::DraftPolyline*>(entity.get()), nullptr);
        EXPECT_EQ(dynamic_cast<const hz::draft::DraftRectangle*>(entity.get()), nullptr);
    }
    ASSERT_EQ(lines.size(), 1u + 2u + 4u) << "the line, the polyline's two sides, the four";
    size_t onWalls = 0;
    for (const auto* line : lines) {
        if (line->layer() == "Walls") {
            ++onWalls;
            EXPECT_EQ(line->color(), 0xFFFF0000u);
        }
    }
    EXPECT_EQ(onWalls, 2u);
    EXPECT_EQ(sel.selectedIds().size(), 6u) << "the sides, selected";
    EXPECT_TRUE(document.activeConstraints().constraintsForEntity(open->id()).empty())
        << "the outline's constraint went with it";
    EXPECT_EQ(document.activeConstraints().constraints().size(), 0u);

    document.undoStack().undo();
    EXPECT_EQ(drawing.entities().size(), 3u) << "one step";
    EXPECT_EQ(document.activeConstraints().constraints().size(), 1u) << "and its constraint back";
}

// Sections and details added by value (the AI assistant's way), not by forms
// and clicks: each one step, labelled with the next free letter, and every
// refusal (no such view, a view that cannot be cut or detailed, a cut that
// misses, a centre off the view, a scale no larger, a letter taken) leaving
// the sheet as it was, laid out by itself.
TEST(WorkbenchesTest, SectionsAndDetailsAreAddedByValue) {
    QTemporaryDir dir;
    const QString cube = dir.filePath(QStringLiteral("cube.hzpart"));
    saveCube(cube);
    hz::io::DrawingDocumentSpec spec;
    spec.partPath = cube.toStdString();
    spec.scale = 2.0;
    const std::string sheetPath = dir.filePath(QStringLiteral("cube.hzdwg")).toStdString();
    ASSERT_TRUE(hz::io::DrawingDocumentIO::save(sheetPath, spec));
    StandInHost host;
    hz::ui::DrawingWorkbench workbench(host);
    ASSERT_TRUE(workbench.open(QString::fromStdString(sheetPath)));
    hz::doc::Document& sheet = *host.tabs.back().first;
    const hz::model::Drawing* drawn = workbench.drawnViews(&sheet);
    ASSERT_NE(drawn, nullptr);
    ASSERT_EQ(drawn->views.size(), 4u);
    std::size_t front = 99;
    std::size_t iso = 99;
    for (std::size_t i = 0; i < drawn->views.size(); ++i) {
        if (drawn->views[i].kind == hz::model::StandardView::Front) front = i;
        if (drawn->views[i].kind == hz::model::StandardView::Isometric) iso = i;
    }
    ASSERT_LT(front, 4u);
    ASSERT_LT(iso, 4u);
    const hz::model::DrawingView frontView = drawn->views[front];

    bool fits = false;
    std::string error;
    std::size_t added = 0;
    std::string given;
    const auto unchanged = [&] {
        EXPECT_EQ(sheet.undoStack().undoCount(), 0u) << "no step";
        EXPECT_TRUE(workbench.specOf(&sheet)->views.empty()) << "still laid out by itself";
        EXPECT_EQ(workbench.drawnViews(&sheet)->views.size(), 4u);
    };

    EXPECT_FALSE(workbench.addSectionView(host.backing, 0, true, 0.0, false, "", &fits, &error));
    EXPECT_NE(error.find("not a drawing sheet"), std::string::npos) << error;
    EXPECT_FALSE(workbench.addSectionView(sheet, 9, true, 0.0, false, "", &fits, &error));
    EXPECT_NE(error.find("no view 9"), std::string::npos) << error;
    EXPECT_FALSE(workbench.addSectionView(sheet, iso, true, 0.0, false, "", &fits, &error));
    EXPECT_NE(error.find("front, top or side"), std::string::npos) << error;
    EXPECT_FALSE(workbench.addSectionView(sheet, front, true, 500.0, false, "", &fits, &error));
    EXPECT_NE(error.find("misses"), std::string::npos) << error;
    unchanged();

    // Where each cut is, and which way it is seen: through the point the
    // offset puts it at from the view's middle, along the view's right for a
    // vertical cut and its up for a horizontal one.
    const auto [right, up] = hz::model::DrawingProjection::axes(frontView.projection);
    const hz::math::Vec3 middleOnPart =
        frontView.projection.origin +
        right * ((frontView.boundsMin.x + frontView.boundsMax.x) / 2.0) +
        up * ((frontView.boundsMin.y + frontView.boundsMax.y) / 2.0);
    const auto expectNear = [](const hz::math::Vec3& got, const hz::math::Vec3& want,
                               const char* what) {
        EXPECT_NEAR(got.x, want.x, 1e-9) << what;
        EXPECT_NEAR(got.y, want.y, 1e-9) << what;
        EXPECT_NEAR(got.z, want.z, 1e-9) << what;
    };

    ASSERT_TRUE(workbench.addSectionView(sheet, front, true, -1.5, false, "", &fits, &error, &added,
                                         &given))
        << error;
    EXPECT_EQ(given, "A");
    ASSERT_EQ(added, 4u);
    ASSERT_EQ(workbench.drawnViews(&sheet)->views.size(), 5u);
    const hz::model::DrawingView& section = workbench.drawnViews(&sheet)->views[4];
    EXPECT_EQ(section.role, hz::model::ViewRole::Section);
    EXPECT_EQ(section.source, static_cast<int>(front));
    EXPECT_EQ(section.label, "A");
    EXPECT_FALSE(section.sectionLoops.empty()) << "the cut faces, hatched";
    EXPECT_EQ(sheet.undoStack().undoCount(), 1u);
    const hz::model::ViewProjection cutA = workbench.specOf(&sheet)->views[4].projection;
    expectNear(cutA.origin, middleOnPart + right * -1.5, "a vertical cut, 1.5 mm to the left");
    expectNear(cutA.dir, right * -1.0, "seen looking left");

    EXPECT_FALSE(workbench.addSectionView(sheet, front, false, 0.0, true, "A", &fits, &error));
    EXPECT_NE(error.find("labelled A already"), std::string::npos) << error;
    EXPECT_FALSE(workbench.addSectionView(sheet, front, false, 0.0, true, "a", &fits, &error));
    EXPECT_NE(error.find("labelled a already"), std::string::npos) << "a-a reads as A-A";
    EXPECT_EQ(sheet.undoStack().undoCount(), 1u);
    ASSERT_TRUE(
        workbench.addSectionView(sheet, front, false, 2.0, true, "", &fits, &error, &added, &given))
        << error;
    EXPECT_EQ(given, "B");
    EXPECT_EQ(added, 5u);
    const hz::model::ViewProjection cutB = workbench.specOf(&sheet)->views[5].projection;
    expectNear(cutB.origin, middleOnPart + up * 2.0, "a horizontal cut, 2 mm up");
    expectNear(cutB.dir, up, "seen looking up");

    // Details of the front view, drawn at 2:1 on the sheet: 20 mm across.
    const hz::math::Vec2 middle{frontView.placement.x + frontView.sheetWidth() / 2.0,
                                frontView.placement.y + frontView.sheetHeight() / 2.0};
    EXPECT_FALSE(workbench.addDetailView(sheet, front, {frontView.placement.x - 20.0, middle.y},
                                         3.0, 0.0, "", &fits, &error));
    EXPECT_NE(error.find("does not reach view"), std::string::npos) << error;
    // Off the lower-left corner by 5 mm each way, with a circle of 6 on the
    // sheet: within 6 along each axis, but 7.07 from the corner.
    EXPECT_FALSE(workbench.addDetailView(sheet, front,
                                         {frontView.placement.x - 5.0, frontView.placement.y - 5.0},
                                         3.0, 0.0, "", &fits, &error));
    EXPECT_NE(error.find("does not reach view"), std::string::npos) << "measured from the corner";
    EXPECT_FALSE(workbench.addDetailView(sheet, front, middle, 2e6, 0.0, "", &fits, &error));
    EXPECT_NE(error.find("larger than any part"), std::string::npos) << error;
    EXPECT_FALSE(workbench.addDetailView(sheet, front, middle, 3.0, 1.0, "", &fits, &error));
    EXPECT_NE(error.find("larger than its view"), std::string::npos) << error;
    EXPECT_FALSE(workbench.addDetailView(sheet, front, middle, 3.0, 3.0, "", &fits, &error))
        << "3:1 is not a standard scale";
    EXPECT_NE(error.find("5:1, 10:1"), std::string::npos) << error;
    EXPECT_FALSE(workbench.addDetailView(sheet, front, middle, 0.0, 0.0, "", &fits, &error));
    EXPECT_NE(error.find("needs a radius"), std::string::npos) << error;
    EXPECT_FALSE(workbench.addDetailView(sheet, 4, middle, 3.0, 0.0, "", &fits, &error));
    EXPECT_NE(error.find("is a section or a detail"), std::string::npos) << error;
    // The cube's sides are 5 mm from its middle: a circle of 3 holds nothing.
    EXPECT_FALSE(workbench.addDetailView(sheet, front, middle, 3.0, 0.0, "", &fits, &error));
    EXPECT_NE(error.find("holds nothing"), std::string::npos) << error;
    EXPECT_EQ(sheet.undoStack().undoCount(), 2u);

    // About the left side's midpoint as list_view_edges rounds it, a hair
    // off the view: its circle reaches the view, and holds that side.
    ASSERT_TRUE(workbench.addDetailView(sheet, front, {frontView.placement.x - 0.04, middle.y}, 3.0,
                                        0.0, "", &fits, &error, &added, &given))
        << error;
    EXPECT_EQ(given, "C");
    EXPECT_EQ(added, 6u);
    double twice = 0.0;  // the smallest standard scale at least twice the view's
    for (const double s : hz::model::DrawingGenerator::standardScales()) {
        if (s >= 2.0 * frontView.scale - 1e-9 && (twice == 0.0 || s < twice)) twice = s;
    }
    const hz::model::DrawingView& detail = workbench.drawnViews(&sheet)->views[6];
    EXPECT_EQ(detail.role, hz::model::ViewRole::Detail);
    EXPECT_DOUBLE_EQ(detail.scale, twice);
    EXPECT_FALSE(detail.edges.empty());
    EXPECT_EQ(sheet.undoStack().undoCount(), 3u);

    for (int i = 0; i < 3; ++i) sheet.undoStack().undo();
    EXPECT_EQ(workbench.drawnViews(&sheet)->views.size(), 4u) << "each was one step";
}

// An auxiliary view square to the chamfer of a block, seen edge-on in its
// right view: it looks across the right view, down onto the chamfer from
// outside, folded out about its edge, so the chamfer's end edge, slanted
// there, is drawn at its true length (4 mm on each leg, 5.66 along the
// slant). Each refusal says why and adds no step.
TEST(WorkbenchesTest, AnAuxiliaryViewIsAddedByValue) {
    QTemporaryDir dir;
    const QString block = dir.filePath(QStringLiteral("block.hzpart"));
    saveChamferedBlock(block);
    hz::io::DrawingDocumentSpec spec;
    spec.partPath = block.toStdString();
    spec.scale = 1.0;
    const std::string sheetPath = dir.filePath(QStringLiteral("block.hzdwg")).toStdString();
    ASSERT_TRUE(hz::io::DrawingDocumentIO::save(sheetPath, spec));
    StandInHost host;
    hz::ui::DrawingWorkbench workbench(host);
    ASSERT_TRUE(workbench.open(QString::fromStdString(sheetPath)));
    hz::doc::Document& sheet = *host.tabs.back().first;
    const hz::model::Drawing* drawn = workbench.drawnViews(&sheet);
    ASSERT_NE(drawn, nullptr);
    ASSERT_EQ(drawn->views.size(), 4u);
    std::size_t right = 99;
    std::size_t iso = 99;
    for (std::size_t i = 0; i < drawn->views.size(); ++i) {
        if (drawn->views[i].kind == hz::model::StandardView::Right) right = i;
        if (drawn->views[i].kind == hz::model::StandardView::Isometric) iso = i;
    }
    ASSERT_LT(right, 4u);
    ASSERT_LT(iso, 4u);
    const hz::model::DrawingView rightView = drawn->views[right];
    // The chamfer's end edge: the one line the right view draws slanted.
    std::string slanted;
    std::string upright;  // and an edge it draws straight up
    for (const auto& e : rightView.edges) {
        const double dx = std::abs(e.b.x - e.a.x);
        const double dy = std::abs(e.b.y - e.a.y);
        const std::string name =
            hz::model::withoutPiece(hz::model::logicalEdge(e.sourceEdge.tag()));
        if (dx > 0.5 && dy > 0.5) slanted = name;
        if (dx < 1e-9 && dy > 0.5 && upright.empty()) upright = name;
    }
    ASSERT_FALSE(slanted.empty());
    ASSERT_FALSE(upright.empty());

    bool fits = false;
    std::string error;
    std::size_t added = 0;
    std::string given;
    EXPECT_FALSE(workbench.addAuxiliaryView(host.backing, 0, slanted, false, "", &fits, &error));
    EXPECT_NE(error.find("not a drawing sheet"), std::string::npos) << error;
    EXPECT_FALSE(workbench.addAuxiliaryView(sheet, 9, slanted, false, "", &fits, &error));
    EXPECT_NE(error.find("no view 9"), std::string::npos) << error;
    EXPECT_FALSE(workbench.addAuxiliaryView(sheet, iso, slanted, false, "", &fits, &error));
    EXPECT_NE(error.find("front, top or side"), std::string::npos) << error;
    EXPECT_FALSE(
        workbench.addAuxiliaryView(sheet, right, "box_1/no-such-edge", false, "", &fits, &error));
    EXPECT_NE(error.find("shows no edge named"), std::string::npos) << error;
    EXPECT_EQ(sheet.undoStack().undoCount(), 0u) << "no step";
    EXPECT_TRUE(workbench.specOf(&sheet)->views.empty()) << "still laid out by itself";

    ASSERT_TRUE(
        workbench.addAuxiliaryView(sheet, right, slanted, false, "", &fits, &error, &added, &given))
        << error;
    EXPECT_EQ(given, "A");
    ASSERT_EQ(added, 4u);
    EXPECT_EQ(sheet.undoStack().undoCount(), 1u);
    ASSERT_EQ(workbench.drawnViews(&sheet)->views.size(), 5u);
    const hz::model::DrawingView& seen = workbench.drawnViews(&sheet)->views[4];
    EXPECT_EQ(seen.role, hz::model::ViewRole::Auxiliary);
    EXPECT_EQ(seen.source, static_cast<int>(right));
    EXPECT_EQ(seen.label, "A");
    EXPECT_DOUBLE_EQ(seen.scale, rightView.scale);
    // Down onto the chamfer, from outside: along -(0, 1, 1).
    const hz::math::Vec3 looking = seen.projection.dir.normalized();
    EXPECT_NEAR(looking.x, 0.0, 1e-9);
    EXPECT_NEAR(looking.y, -std::sqrt(0.5), 1e-9);
    EXPECT_NEAR(looking.z, -std::sqrt(0.5), 1e-9);
    // The slanted edge at its true length, which the right view shows too:
    // it lies in that view's plane. The chamfer face, 4 mm deep in the right
    // view, is 5.66 across in this one.
    // Folded out about it, it runs the same way on the paper as in the right
    // view.
    const auto directionIn = [&slanted](const hz::model::DrawingView& view) {
        hz::math::Vec2 run{0.0, 0.0};
        for (const auto& e : view.edges) {
            if (hz::model::withoutPiece(hz::model::logicalEdge(e.sourceEdge.tag())) != slanted ||
                e.visibility != hz::model::ProjectedEdge::Visibility::Visible) {
                continue;
            }
            // Each run pointed the same way before it is added.
            hz::math::Vec2 d{e.b.x - e.a.x, e.b.y - e.a.y};
            if (d.x < 0.0) d = {-d.x, -d.y};
            run = {run.x + d.x, run.y + d.y};
        }
        return run;
    };
    const hz::math::Vec2 run = directionIn(seen);
    EXPECT_NEAR(std::hypot(run.x, run.y), 4.0 * std::sqrt(2.0), 1e-6);
    const hz::math::Vec2 there = directionIn(rightView);
    EXPECT_NEAR(run.x * there.y - run.y * there.x, 0.0, 1e-6) << "along it on the paper";
    // The whole block seen so is 40 long and (20 + 10) / sqrt 2 across, and
    // turned 45 degrees on the paper with the edge: (40 + 21.21) / sqrt 2
    // each way.
    const double turned = (40.0 + 30.0 / std::sqrt(2.0)) / std::sqrt(2.0);
    EXPECT_NEAR(seen.width(), turned, 1e-6);
    EXPECT_NEAR(seen.height(), turned, 1e-6);
    // Saved as format 6.
    EXPECT_EQ(workbench.specOf(&sheet)->views[4].role, hz::model::ViewRole::Auxiliary);

    // The same letter again is refused; flipped, the view looks the other way.
    EXPECT_FALSE(workbench.addAuxiliaryView(sheet, right, slanted, true, "a", &fits, &error));
    EXPECT_NE(error.find("labelled a already"), std::string::npos) << error;
    EXPECT_EQ(sheet.undoStack().undoCount(), 1u);
    ASSERT_TRUE(
        workbench.addAuxiliaryView(sheet, right, slanted, true, "", &fits, &error, &added, &given))
        << error;
    EXPECT_EQ(given, "B");
    EXPECT_EQ(added, 5u);
    const hz::math::Vec3 back = workbench.specOf(&sheet)->views[5].projection.dir.normalized();
    EXPECT_NEAR(back.dot(looking), -1.0, 1e-9);
    // Square to an upright edge of the right view: looking across it, level.
    ASSERT_TRUE(
        workbench.addAuxiliaryView(sheet, right, upright, false, "", &fits, &error, &added, &given))
        << error;
    EXPECT_NEAR(workbench.specOf(&sheet)->views[6].projection.dir.normalized().z, 0.0, 1e-9);
    // Not from an auxiliary view: it is not a front, top or side view.
    EXPECT_FALSE(workbench.addAuxiliaryView(sheet, 4, slanted, false, "", &fits, &error));
    EXPECT_NE(error.find("front, top or side"), std::string::npos) << error;
    EXPECT_EQ(sheet.undoStack().undoCount(), 3u);

    // Removing the right view takes the views taken from it with it.
    int taken = 0;
    ASSERT_TRUE(workbench.removeView(sheet, right, &taken, &error)) << error;
    EXPECT_EQ(taken, 3);
    sheet.undoStack().undo();
    EXPECT_EQ(workbench.drawnViews(&sheet)->views.size(), 7u);
    for (int i = 0; i < 3; ++i) sheet.undoStack().undo();
    EXPECT_EQ(workbench.drawnViews(&sheet)->views.size(), 4u) << "each was one step";
}

// A sheet holds at most the views its reader takes: one more would be saved
// but never open again.
TEST(WorkbenchesTest, AFullSheetTakesNoMoreViews) {
    QTemporaryDir dir;
    const QString cube = dir.filePath(QStringLiteral("cube.hzpart"));
    saveCube(cube);
    hz::doc::Document part;
    ASSERT_TRUE(hz::io::NativeFormat::load(cube.toStdString(), part));
    ASSERT_TRUE(part.rebuildModel());
    hz::io::DrawingDocumentSpec spec;
    spec.partPath = cube.toStdString();
    spec.scale = 1.0;
    const auto standard =
        hz::io::DrawingDocumentIO::viewsOf(hz::model::DrawingGenerator::sheetLayout(
            *part.solid(), spec.sheet, spec.titleBlock, spec.gap, nullptr, spec.scale));
    ASSERT_FALSE(standard.empty());
    spec.version = 3;
    spec.views.assign(hz::io::DrawingDocumentIO::kMaxViews, standard.front());
    const std::string sheetPath = dir.filePath(QStringLiteral("full.hzdwg")).toStdString();
    ASSERT_TRUE(hz::io::DrawingDocumentIO::save(sheetPath, spec));

    StandInHost host;
    hz::ui::DrawingWorkbench workbench(host);
    ASSERT_TRUE(workbench.open(QString::fromStdString(sheetPath)));
    hz::doc::Document& sheet = *host.tabs.back().first;
    ASSERT_EQ(workbench.drawnViews(&sheet)->views.size(), hz::io::DrawingDocumentIO::kMaxViews);
    bool fits = false;
    std::string error;
    EXPECT_FALSE(workbench.addSectionView(sheet, 0, true, 0.0, false, "", &fits, &error));
    EXPECT_NE(error.find("at most 256 views"), std::string::npos) << error;
    EXPECT_EQ(sheet.undoStack().undoCount(), 0u);
    EXPECT_EQ(workbench.drawnViews(&sheet)->views.size(), hz::io::DrawingDocumentIO::kMaxViews);
}

// A note written on a sheet by value (the AI assistant's way): text on layer
// "0", as one drawn by hand, one undo step; kept when the sheet is drawn
// again and when it is saved and opened; removed by its number, but never
// one of the sheet's own texts, which come and go with its views.
TEST(WorkbenchesTest, NotesAreWrittenOnASheetAndRemoved) {
    QTemporaryDir dir;
    const QString cube = dir.filePath(QStringLiteral("cube.hzpart"));
    saveCube(cube);
    hz::io::DrawingDocumentSpec spec;
    spec.partPath = cube.toStdString();
    spec.scale = 2.0;
    const std::string sheetPath = dir.filePath(QStringLiteral("cube.hzdwg")).toStdString();
    ASSERT_TRUE(hz::io::DrawingDocumentIO::save(sheetPath, spec));
    StandInHost host;
    hz::ui::DrawingWorkbench workbench(host);
    ASSERT_TRUE(workbench.open(QString::fromStdString(sheetPath)));
    hz::doc::Document& sheet = *host.tabs.back().first;
    const auto noteOf = [&sheet](std::uint64_t id) -> const hz::draft::DraftText* {
        for (const auto& e : sheet.draftDocument().entities()) {
            if (e->id() == id) return dynamic_cast<const hz::draft::DraftText*>(e.get());
        }
        return nullptr;
    };

    std::string error;
    std::uint64_t id = 0;
    const std::string words = "NOTES:\n1. BREAK SHARP EDGES.";
    EXPECT_FALSE(workbench.addNote(host.backing, {20, 30}, words, 3.5, "left", &error));
    EXPECT_NE(error.find("not a drawing sheet"), std::string::npos) << error;
    EXPECT_FALSE(workbench.addNote(sheet, {20, 30}, "  \n", 3.5, "left", &error));
    EXPECT_FALSE(workbench.addNote(sheet, {20, 30}, words, 0.5, "left", &error));
    EXPECT_FALSE(workbench.addNote(sheet, {20, 30}, words, 3.5, "justified", &error));
    sheet.layerManager().getLayer("0")->locked = true;
    EXPECT_FALSE(workbench.addNote(sheet, {20, 30}, words, 3.5, "left", &error));
    EXPECT_NE(error.find("locked"), std::string::npos) << error;
    sheet.layerManager().getLayer("0")->locked = false;
    EXPECT_EQ(sheet.undoStack().undoCount(), 0u) << "nothing refused took a step";

    ASSERT_TRUE(workbench.addNote(sheet, {20, 30}, words, 3.5, "left", &error, &id)) << error;
    EXPECT_EQ(sheet.undoStack().undoCount(), 1u);
    const hz::draft::DraftText* note = noteOf(id);
    ASSERT_NE(note, nullptr);
    EXPECT_EQ(note->text(), words);
    EXPECT_EQ(note->layer(), "0");
    EXPECT_DOUBLE_EQ(note->textHeight(), 3.5);
    EXPECT_EQ(note->alignment(), hz::draft::TextAlignment::Left);
    EXPECT_DOUBLE_EQ(note->position().x, 20.0);
    EXPECT_DOUBLE_EQ(note->position().y, 30.0);
    EXPECT_TRUE(sheet.isDirty());

    // Drawn again at another scale: the note is the user's, and stays.
    bool fits = true;
    ASSERT_TRUE(workbench.setScale(sheet, 1.0, &fits, &error)) << error;
    ASSERT_NE(noteOf(id), nullptr) << "kept when the sheet is drawn again";

    // The sheet's own texts are not notes.
    std::uint64_t own = 0;
    for (const auto& e : sheet.draftDocument().entities()) {
        if (e->layer() == "TitleBlock" && dynamic_cast<const hz::draft::DraftText*>(e.get())) {
            own = e->id();
        }
    }
    ASSERT_NE(own, 0u) << "the title block's text";
    const auto steps = sheet.undoStack().undoCount();
    EXPECT_FALSE(workbench.removeNote(sheet, own, &error));
    EXPECT_NE(error.find("not a note written on the sheet"), std::string::npos) << error;
    EXPECT_FALSE(workbench.removeNote(sheet, 999999999, &error));
    EXPECT_NE(error.find("no note"), std::string::npos) << error;
    EXPECT_EQ(sheet.undoStack().undoCount(), steps);

    // Saved, and there when the sheet is opened again.
    ASSERT_TRUE(workbench.save(sheet, sheetPath, &error)) << error;
    {
        StandInHost other;
        hz::ui::DrawingWorkbench again(other);
        ASSERT_TRUE(again.open(QString::fromStdString(sheetPath)));
        bool found = false;
        for (const auto& e : other.tabs.back().first->draftDocument().entities()) {
            const auto* text = dynamic_cast<const hz::draft::DraftText*>(e.get());
            found = found || (text != nullptr && text->text() == words && e->layer() == "0");
        }
        EXPECT_TRUE(found) << "saved with the sheet";
    }

    ASSERT_TRUE(workbench.removeNote(sheet, id, &error)) << error;
    EXPECT_EQ(noteOf(id), nullptr);
    EXPECT_EQ(sheet.undoStack().undoCount(), steps + 1);
    sheet.undoStack().undo();
    EXPECT_NE(noteOf(id), nullptr) << "one step, undone";
}

// A note written inside a view moves with it, and back with an undo, as a
// note drawn by hand does: one note, its number kept, wherever the steps go.
// An add undone and redone is the same note. A note on a layer the user hid
// or locked is not removed.
TEST(WorkbenchesTest, ANoteInAViewMovesWithItAndKeepsItsNumber) {
    QTemporaryDir dir;
    const QString cube = dir.filePath(QStringLiteral("cube.hzpart"));
    saveCube(cube);
    hz::io::DrawingDocumentSpec spec;
    spec.partPath = cube.toStdString();
    spec.scale = 2.0;
    const std::string sheetPath = dir.filePath(QStringLiteral("cube.hzdwg")).toStdString();
    ASSERT_TRUE(hz::io::DrawingDocumentIO::save(sheetPath, spec));
    StandInHost host;
    hz::ui::DrawingWorkbench workbench(host);
    ASSERT_TRUE(workbench.open(QString::fromStdString(sheetPath)));
    hz::doc::Document& sheet = *host.tabs.back().first;
    std::size_t front = 99;
    const auto& views = workbench.drawnViews(&sheet)->views;
    for (std::size_t i = 0; i < views.size(); ++i) {
        if (views[i].kind == hz::model::StandardView::Front) front = i;
    }
    ASSERT_LT(front, views.size());
    const hz::math::Vec2 inside{views[front].placement.x + views[front].sheetWidth() / 2.0,
                                views[front].placement.y + views[front].sheetHeight() / 2.0};
    const std::string words = "SEE NOTE 1";
    const auto copies = [&sheet, &words] {
        int n = 0;
        for (const auto& e : sheet.draftDocument().entities()) {
            const auto* t = dynamic_cast<const hz::draft::DraftText*>(e.get());
            n += (t != nullptr && t->text() == words) ? 1 : 0;
        }
        return n;
    };
    const auto at = [&sheet](std::uint64_t id) {
        for (const auto& e : sheet.draftDocument().entities()) {
            if (e->id() != id) continue;
            if (const auto* t = dynamic_cast<const hz::draft::DraftText*>(e.get())) {
                return t->position();
            }
        }
        return hz::math::Vec2{-1e9, -1e9};
    };

    std::string error;
    std::uint64_t id = 0;
    ASSERT_TRUE(workbench.addNote(sheet, inside, words, 3.5, "center", &error, &id)) << error;
    sheet.undoStack().undo();
    EXPECT_EQ(copies(), 0);
    sheet.undoStack().redo();
    ASSERT_EQ(copies(), 1);
    EXPECT_DOUBLE_EQ(at(id).x, inside.x) << "the same note, its number kept";

    ASSERT_TRUE(workbench.moveView(sheet, front, {10.0, 5.0}, &error)) << error;
    EXPECT_EQ(copies(), 1);
    EXPECT_NEAR(at(id).x, inside.x + 10.0, 1e-9) << "moved with its view";
    EXPECT_NEAR(at(id).y, inside.y + 5.0, 1e-9);
    sheet.undoStack().undo();
    EXPECT_EQ(copies(), 1);
    EXPECT_NEAR(at(id).x, inside.x, 1e-9) << "and back with the undo";
    EXPECT_NEAR(at(id).y, inside.y, 1e-9);
    sheet.undoStack().redo();
    EXPECT_EQ(copies(), 1);
    EXPECT_NEAR(at(id).x, inside.x + 10.0, 1e-9);

    // Not on a layer the user hid or locked.
    sheet.layerManager().getLayer("0")->visible = false;
    EXPECT_FALSE(workbench.removeNote(sheet, id, &error));
    EXPECT_NE(error.find("locked or hidden"), std::string::npos) << error;
    sheet.layerManager().getLayer("0")->visible = true;
    sheet.layerManager().getLayer("0")->locked = true;
    EXPECT_FALSE(workbench.removeNote(sheet, id, &error));
    sheet.layerManager().getLayer("0")->locked = false;
    EXPECT_EQ(copies(), 1);
    ASSERT_TRUE(workbench.removeNote(sheet, id, &error)) << error;
    EXPECT_EQ(copies(), 0);
}
