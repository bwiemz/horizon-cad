#include "horizon/ui/MainWindow.h"

#include <spdlog/spdlog.h>

#include <QAbstractButton>
#include <QAction>
#include <QActionGroup>
#include <QApplication>
#include <QCloseEvent>
#include <QComboBox>
#include <QDialog>
#include <QDialogButtonBox>
#include <QDir>
#include <QDoubleSpinBox>
#include <QElapsedTimer>
#include <QFileDialog>
#include <QFileInfo>
#include <QFormLayout>
#include <QHeaderView>
#include <QInputDialog>
#include <QKeySequence>
#include <QLabel>
#include <QListWidget>
#include <QLocale>
#include <QMenu>
#include <QMenuBar>
#include <QMessageBox>
#include <QProgressBar>
#include <QPushButton>
#include <QSettings>
#include <QSignalBlocker>
#include <QStandardPaths>
#include <QStatusBar>
#include <QSysInfo>
#include <QTabBar>
#include <QTableWidget>
#include <QTimer>
#include <QToolBar>
#include <QToolButton>
#include <QVBoxLayout>
#include <algorithm>
#include <atomic>
#include <cmath>
#include <cstddef>
#include <filesystem>
#include <functional>
#include <iterator>
#include <map>
#include <numbers>
#include <optional>
#include <set>
#include <string>
#include <utility>

#include "horizon/Revision.h"
#include "horizon/Version.h"
#include "horizon/ai/CadTools.h"
#include "horizon/document/BillOfMaterials.h"
#include "horizon/document/Commands.h"
#include "horizon/document/ModelCommands.h"
#include "horizon/document/UndoStack.h"
#include "horizon/fileio/BomExport.h"
#include "horizon/fileio/DrawingDocumentIO.h"
#include "horizon/fileio/DxfFormat.h"
#include "horizon/fileio/GltfExport.h"
#include "horizon/fileio/NativeFormat.h"
#include "horizon/fileio/StepAssemblyFiles.h"
#include "horizon/fileio/StepFormat.h"
#include "horizon/fileio/StlExport.h"
#include "horizon/fileio/SvgExport.h"
#include "horizon/geometry/curves/NurbsCurve.h"
#include "horizon/geometry/surfaces/Surface.h"
#include "horizon/math/BoundingBox.h"
#include "horizon/math/Expression.h"
#include "horizon/math/Mat4.h"
#include "horizon/math/MathUtils.h"
#include "horizon/math/Quantity.h"
#include "horizon/modeling/AssemblySolver.h"
#include "horizon/modeling/BooleanOp.h"
#include "horizon/modeling/DrawingView.h"
#include "horizon/modeling/EdgeProjection.h"
#include "horizon/modeling/FacePlane.h"
#include "horizon/modeling/MassProperties.h"
#include "horizon/modeling/MateGeometry.h"
#include "horizon/modeling/Naming.h"
#include "horizon/modeling/Pattern.h"
#include "horizon/modeling/Sheet.h"
#include "horizon/modeling/SolidTessellator.h"
#include "horizon/modeling/TitleBlock.h"
#include "horizon/render/SceneGraph.h"
#include "horizon/topology/ExactTolerance.h"
#include "horizon/topology/Solid.h"
#include "horizon/ui/AiAssistantPanel.h"
#include "horizon/ui/AiSheetTools.h"
#include "horizon/ui/AngularDimensionTool.h"
#include "horizon/ui/Application.h"
#include "horizon/ui/ArcTool.h"
#include "horizon/ui/AssemblyTreePanel.h"
#include "horizon/ui/AssemblyWorkbench.h"
#include "horizon/ui/BreakTool.h"
#include "horizon/ui/ChainDimensionTool.h"
#include "horizon/ui/ChamferTool.h"
#include "horizon/ui/CircleTool.h"
#include "horizon/ui/CommandPalette.h"
#include "horizon/ui/ConfigurationsDialog.h"
#include "horizon/ui/ConstraintTool.h"
#include "horizon/ui/CrashReport.h"
#include "horizon/ui/DraftingCommands.h"
#include "horizon/ui/DrawingWorkbench.h"
#include "horizon/ui/DwgImport.h"
#include "horizon/ui/EllipseTool.h"
#include "horizon/ui/ExtendTool.h"
#include "horizon/ui/FeatureForm.h"
#include "horizon/ui/FeatureTreePanel.h"
#include "horizon/ui/FilletTool.h"
#include "horizon/ui/HatchTool.h"
#include "horizon/ui/HelpWindow.h"
#include "horizon/ui/IconGenerator.h"
#include "horizon/ui/LayerPanel.h"
#include "horizon/ui/LeaderTool.h"
#include "horizon/ui/LineTool.h"
#include "horizon/ui/LinearDimensionTool.h"
#include "horizon/ui/LocaleManager.h"
#include "horizon/ui/MatchPropertiesTool.h"
#include "horizon/ui/MeasureAngleTool.h"
#include "horizon/ui/MeasureAreaTool.h"
#include "horizon/ui/MeasureDistanceTool.h"
#include "horizon/ui/MirrorTool.h"
#include "horizon/ui/ModelPicks.h"
#include "horizon/ui/MoveTool.h"
#include "horizon/ui/OffsetTool.h"
#include "horizon/ui/PartCommands.h"
#include "horizon/ui/PasteTool.h"
#include "horizon/ui/PdfExport.h"
#include "horizon/ui/PolygonTool.h"
#include "horizon/ui/PolylineEditTool.h"
#include "horizon/ui/PolylineTool.h"
#include "horizon/ui/PreferencesDialog.h"
#include "horizon/ui/PropertyPanel.h"
#include "horizon/ui/QuantitySpinBox.h"
#include "horizon/ui/RadialDimensionTool.h"
#include "horizon/ui/RecentFiles.h"
#include "horizon/ui/RecoveryManager.h"
#include "horizon/ui/RectangleTool.h"
#include "horizon/ui/RibbonBar.h"
#include "horizon/ui/RotateTool.h"
#include "horizon/ui/ScaleTool.h"
#include "horizon/ui/SelectTool.h"
#include "horizon/ui/SplineTool.h"
#include "horizon/ui/StretchTool.h"
#include "horizon/ui/TextTool.h"
#include "horizon/ui/Tool.h"
#include "horizon/ui/ToolManager.h"
#include "horizon/ui/TrimTool.h"
#include "horizon/ui/TypedUnits.h"
#include "horizon/ui/VariablesDialog.h"
#include "horizon/ui/ViewportWidget.h"

namespace hz::ui {

namespace {
/// saveState() layout version: bump it when docks or toolbars change, so an
/// old saved layout is ignored instead of misplacing them.
constexpr int kWindowStateVersion = 1;
}  // namespace

namespace {

/// How often the files open or placed are looked at for changes on disk.
constexpr int kPartWatchMs = 2000;

/// A tab's close button named for its tab, as a screen reader says it
/// (Phase 166): "Close Part 1". Qt gives it none. Whichever side the style
/// puts it on.
void nameCloseButton(QTabBar& bar, int index) {
    for (const auto side : {QTabBar::LeftSide, QTabBar::RightSide}) {
        if (QWidget* button = bar.tabButton(index, side)) {
            button->setAccessibleName(MainWindow::tr("Close %1").arg(bar.tabText(index)));
        }
    }
}

/// Whether every body of @p part is an import (ImportedBodyFeature), its features that make no
/// body (datums) aside: its exact counterpart's faces are as its files gave them, not built.
bool madeOfImportsAlone(const doc::Document& part) {
    const doc::FeatureTree& tree = part.featureTree();
    const int rollback = tree.rollbackIndex();
    bool any = false;
    for (std::size_t i = 0; i < tree.featureCount(); ++i) {
        if (rollback >= 0 && static_cast<int>(i) > rollback) break;
        const doc::Feature* feature = tree.feature(i);
        if (feature == nullptr || feature->isSuppressed()) continue;
        if (dynamic_cast<const doc::DatumFeature*>(feature) != nullptr) continue;
        if (dynamic_cast<const doc::ImportedBodyFeature*>(feature) == nullptr) return false;
        any = true;
    }
    return any;
}

/// Mass Properties' word for an ideal that could not be measured: with why, where that is known.
QString notWorkedOut(const model::IdealMassProperties& ideal) {
    const std::string& why = ideal.properties.problem;
    return why.empty()
               ? MainWindow::tr("It could not be worked out.")
               : MainWindow::tr("It could not be worked out: %1.").arg(QString::fromStdString(why));
}

}  // namespace

// ---------------------------------------------------------------------------
// Construction / destruction
// ---------------------------------------------------------------------------

MainWindow::MainWindow(QWidget* parent)
    : QMainWindow(parent), m_toolManager(std::make_unique<ToolManager>()) {
    // "[*]" is where Qt shows the modified marker; see updateWindowTitle().
    setWindowTitle("Horizon CAD[*]");
    resize(1280, 800);

    // Wire the document manager to the native file format.
    m_docManager.setPartLoader([this](const std::string& path, doc::Document& doc) {
        m_lastLoadError.clear();
        m_lastLoadReport = {};
        return io::NativeFormat::load(path, doc, &m_lastLoadError, &m_lastLoadReport);
    });
    m_docManager.setMeshLoader(
        [](const std::string& path) { return io::NativeFormat::loadPartMesh(path); });
    m_docManager.setAssemblyLoader([this](const std::string& path, doc::AssemblyDocument& doc) {
        m_lastLoadError.clear();
        m_lastLoadReport = {};
        return io::NativeFormat::loadAssembly(path, doc, &m_lastLoadError, &m_lastLoadReport);
    });

    // Autosave snapshots go to a per-session directory; a crash leaves them
    // for offerRecovery() on the next start.
    m_recovery = std::make_unique<RecoveryManager>(
        QStandardPaths::writableLocation(QStandardPaths::AppLocalDataLocation) + "/recovery");
    m_autosaveTimer = new QTimer(this);
    m_autosaveTimer->setObjectName(QStringLiteral("autosaveTimer"));
    connect(m_autosaveTimer, &QTimer::timeout, this, &MainWindow::autosave);
    // A part changed on disk, by another program, reaches the assemblies
    // that place it (Phase 144).
    m_partWatch = new QTimer(this);
    m_partWatch->setObjectName(QStringLiteral("partWatchTimer"));
    connect(m_partWatch, &QTimer::timeout, this, &MainWindow::pollPartFiles);
    m_partWatch->start(kPartWatchMs);

    // Central area: document tab bar above the shared viewport.
    m_viewport = new ViewportWidget(this);
    m_tabBar = new QTabBar(this);
    m_tabBar->setObjectName(QStringLiteral("documentTabs"));
    m_tabBar->setTabsClosable(true);
    m_tabBar->setMovable(false);
    m_tabBar->setExpanding(false);
    m_tabBar->setDocumentMode(true);

    auto* central = new QWidget(this);
    auto* centralLayout = new QVBoxLayout(central);
    centralLayout->setContentsMargins(0, 0, 0, 0);
    centralLayout->setSpacing(0);
    centralLayout->addWidget(m_tabBar);
    centralLayout->addWidget(m_viewport, 1);
    setCentralWidget(central);

    // Initial empty drawing document. The tab-bar signals are connected
    // AFTER the panels exist (below) — addTab would otherwise fire
    // currentChanged into slots that touch not-yet-created widgets.
    m_docManager.setNewDocumentUnit(Preferences::current().newDocumentUnit());
    m_document = m_docManager.newDocument(doc::DocumentType::Drawing);
    watchDocument(m_document);
    m_tabs.push_back(DocTab{m_document, nullptr, tr("Drawing 1"), m_nextRecoveryKey++});
    nameCloseButton(*m_tabBar, m_tabBar->addTab(tr("Drawing 1")));
    m_viewport->setDocument(m_document.get());

    // Dock panels (must exist before createMenus, which adds toggleViewAction).
    // Each dock is named: restoreState() finds them by name.
    m_propertyPanel = new PropertyPanel(this, this);
    m_propertyPanel->setObjectName(QStringLiteral("PropertyPanel"));
    addDockWidget(Qt::RightDockWidgetArea, m_propertyPanel);

    m_layerPanel = new LayerPanel(this, this);
    m_layerPanel->setObjectName(QStringLiteral("LayerPanel"));
    addDockWidget(Qt::RightDockWidgetArea, m_layerPanel);

    tabifyDockWidget(m_propertyPanel, m_layerPanel);

    // The AI assistant, in a tab beside them: it builds and changes the
    // active part or drawing through its undo stack, and the window shows
    // what changed.
    m_aiPanel = new AiAssistantPanel(this);
    addDockWidget(Qt::RightDockWidgetArea, m_aiPanel);
    tabifyDockWidget(m_layerPanel, m_aiPanel);
    m_aiPanel->setHost(
        {[this] {
             if (DocTab* tab = activeTab()) tab->modelStale = false;
             showBuildResult();
         },
         [this] {
             m_layerPanel->refresh();
             onSelectionChanged();
             m_viewport->update();
         },
         [this] { onUndo(); }, [this] { return assistantSelection(); },
         [this] {
             // As an Assembly menu command leaves it: the scene,
             // and with it the assembly tree.
             rebuildScene();
             updateWindowTitle();
         },
         [this] { m_viewport->cancelComponentDrag(); },
         [this](const ai::DrawingRequest& request) { return makeDrawingForAssistant(request); },
         [this](std::shared_ptr<doc::Document> sheet) {
             // Held weakly: a weak_ptr is made from the shared one, not moved.
             return sheetToolHooks(*m_drawings, sheet);
         }});
    m_aiPanel->setDocument(m_document, tr("Drawing 1"));
    m_propertyPanel->raise();

    // Feature tree panel (left dock)
    m_featureTreePanel = new FeatureTreePanel(this);
    addDockWidget(Qt::LeftDockWidgetArea, m_featureTreePanel);
    // An assembly's components and mates, in a tab beside the feature tree.
    m_assemblyTreePanel = new AssemblyTreePanel(this);
    addDockWidget(Qt::LeftDockWidgetArea, m_assemblyTreePanel);
    tabifyDockWidget(m_featureTreePanel, m_assemblyTreePanel);
    m_featureTreePanel->raise();
    // The assembly commands, which wire the tree to themselves (Phase 146).
    m_assemblies = std::make_unique<AssemblyWorkbench>(static_cast<WorkbenchHost&>(*this),
                                                       *m_assemblyTreePanel);
    // A component dragged in the view, its mates solved as it moves (158).
    m_viewport->setComponentDragger(m_assemblies.get());
    // Drawing sheets made from parts (Phase 148).
    m_drawings = std::make_unique<DrawingWorkbench>(static_cast<WorkbenchHost&>(*this));
    m_exchange = std::make_unique<ExchangeCommands>(static_cast<WorkbenchHost&>(*this),
                                                    *m_assemblies, *m_drawings);
    // The commands that add a feature to the part.
    m_part = std::make_unique<PartCommands>(static_cast<WorkbenchHost&>(*this));
    m_drafting = std::make_unique<DraftingCommands>(static_cast<WorkbenchHost&>(*this));

    connect(m_featureTreePanel, &FeatureTreePanel::featureDoubleClicked, this,
            &MainWindow::onFeatureDoubleClicked);
    connect(m_featureTreePanel, &FeatureTreePanel::featureDeleteRequested, this,
            &MainWindow::onFeatureDeleteRequested);
    connect(m_featureTreePanel, &FeatureTreePanel::featureSuppressRequested, this,
            &MainWindow::onFeatureSuppressRequested);
    connect(m_featureTreePanel, &FeatureTreePanel::featureReordered, this,
            &MainWindow::onFeatureReordered);
    connect(m_featureTreePanel, &FeatureTreePanel::configurationChosen, this,
            &MainWindow::onConfigurationChosen);
    connect(m_featureTreePanel, &FeatureTreePanel::rollbackChanged, this,
            &MainWindow::onRollbackChanged);
    connect(m_featureTreePanel, &FeatureTreePanel::createBoxRequested, m_part.get(),
            &PartCommands::onPrimitiveBox);
    connect(m_featureTreePanel, &FeatureTreePanel::openFileRequested, this,
            &MainWindow::onOpenFile);
    connect(m_featureTreePanel, &FeatureTreePanel::sketchEditRequested, this, [this](uint64_t id) {
        if (auto sketch = m_document->findSketch(id)) editSketch(sketch);
    });
    connect(m_featureTreePanel, &FeatureTreePanel::sketchSelected, this,
            [this](uint64_t id) { m_profileSketchId = id; });

    // Build UI chrome.
    createMenus();
    createRibbonBar();
    completeMenusFromRibbon();
    createStatusBar();
    registerTools();

    // Global command palette (Ctrl+K) — a searchable launcher for every command.
    auto* paletteAct = new QAction(tr("Command Palette…"), this);
    paletteAct->setShortcut(QKeySequence(Qt::CTRL | Qt::Key_K));
    paletteAct->setShortcutContext(Qt::ApplicationShortcut);
    connect(paletteAct, &QAction::triggered, this, &MainWindow::onCommandPalette);
    addAction(paletteAct);

    // Tab switching (connected only now that all panels and the status bar
    // exist — the slots refresh them).
    connect(m_tabBar, &QTabBar::currentChanged, this, &MainWindow::onTabChanged);
    connect(m_tabBar, &QTabBar::tabCloseRequested, this, &MainWindow::onTabCloseRequested);

    // Wire up the status bar coordinate display.
    connect(m_viewport, &ViewportWidget::mouseMoved, this, &MainWindow::onMouseMoved);
    connect(m_viewport, &ViewportWidget::typedInputChanged, this, &MainWindow::updateStatusBar);

    // Wire up selection changes to property panel.
    connect(m_viewport, &ViewportWidget::selectionChanged, this, &MainWindow::onSelectionChanged);

    // A document the system asks to open (on macOS, from the Finder or the
    // Dock) opens in a tab, as one named on the command line does.
    if (auto* application = qobject_cast<Application*>(QCoreApplication::instance())) {
        connect(application, &Application::fileOpenRequested, this,
                [this](const QString& file) { openFiles({file}); });
    }

    // Start with the Select tool active.
    onSelectTool();

    applyPreferences(Preferences::current());
    restoreWindowLayout();
}

MainWindow::~MainWindow() {
    // Stop work on workers before anything it could report to is gone.
    m_rebuildJob.reset();
    m_exchange.reset();
    m_viewport->setComponentDragger(nullptr);
    m_assemblies.reset();
    m_openTask.reset();
    m_reloadTask.reset();
    m_massTask.reset();
}

nlohmann::json MainWindow::assistantSelection() const {
    // As the assistant's tools name them: a face by its logical id and whole
    // name, an edge by its logical id (list_faces, list_edges).
    nlohmann::json faces = nlohmann::json::array();
    nlohmann::json edges = nlohmann::json::array();
    // An assembly's components, each with what was clicked on it as
    // list_component_geometry names it ("face:...", "edge:...").
    nlohmann::json components = nlohmann::json::array();
    for (const auto& pick : m_viewport->modelSelection()) {
        if (pick.owner != 0 && m_assembly && m_assembly->component(pick.owner)) {
            nlohmann::json picked = {{"component", pick.owner}};
            if (!pick.tag.empty()) {
                picked["geometry"] = pick.edge ? "edge:" + model::wholeEdgeName(pick.tag)
                                               : "face:" + model::logicalFace(pick.tag);
            }
            if (std::find(components.begin(), components.end(), picked) == components.end()) {
                components.push_back(std::move(picked));
            }
            continue;
        }
        if (pick.owner != 0 || pick.tag.empty()) continue;  // a component, or a whole body
        if (pick.edge) {
            const std::string id = model::logicalEdge(pick.tag);
            if (std::find(edges.begin(), edges.end(), id) == edges.end()) edges.push_back(id);
        } else {
            const std::string id = model::logicalFace(pick.tag);
            const nlohmann::json face = {{"id", id}, {"name", model::wholeFaceName(id)}};
            if (std::find(faces.begin(), faces.end(), face) == faces.end()) faces.push_back(face);
        }
    }
    nlohmann::json entities = nlohmann::json::array();
    for (const uint64_t id : m_viewport->selectionManager().selectedIds()) entities.push_back(id);
    nlohmann::json out = {{"faces", std::move(faces)}, {"edges", std::move(edges)}};
    if (m_assembly) out["components"] = std::move(components);
    // Entities are of the drawing the window edits: a sketch's when one is.
    out[m_document->editedSketch() ? "sketch_entities" : "drawing_entities"] = std::move(entities);
    return out;
}

void MainWindow::showAssistant() {
    m_aiPanel->show();
    m_aiPanel->raise();
    m_aiPanel->focusInput();
}

void MainWindow::onCommandPalette() {
    // Gather every leaf command from the menu bar (the menus mirror the ribbon
    // and cover all commands). Recurse into submenus; skip separators.
    QList<QAction*> commands;
    std::function<void(QMenu*)> collect = [&](QMenu* menu) {
        for (QAction* act : menu->actions()) {
            if (act->isSeparator()) continue;
            if (act->menu()) {
                collect(act->menu());
            } else {
                commands.push_back(act);
            }
        }
    };
    for (QAction* top : menuBar()->actions()) {
        if (top->menu()) collect(top->menu());
    }

    CommandPalette palette(commands, this);
    palette.move(x() + (width() - palette.width()) / 2, y() + 120);
    palette.exec();
}

// ---------------------------------------------------------------------------
// Menu bar
// ---------------------------------------------------------------------------

void MainWindow::createMenus() {
    // ---- File ----
    QMenu* fileMenu = menuBar()->addMenu(tr("&File"));

    QAction* newAction = fileMenu->addAction(tr("&New Drawing"), this, &MainWindow::onNewFile);
    newAction->setShortcut(QKeySequence::New);

    fileMenu->addAction(tr("New &Part"), this, &MainWindow::onNewPart)
        ->setObjectName(QStringLiteral("action_new_part"));
    fileMenu->addAction(tr("New Asse&mbly"), this, &MainWindow::onNewAssembly)
        ->setObjectName(QStringLiteral("action_new_assembly"));

    fileMenu->addSeparator();

    QAction* openAction = fileMenu->addAction(tr("&Open..."), this, &MainWindow::onOpenFile);
    openAction->setShortcut(QKeySequence::Open);

    m_recentMenu = fileMenu->addMenu(tr("Open &Recent"));
    m_recentMenu->setObjectName(QStringLiteral("recentFilesMenu"));
    connect(m_recentMenu, &QMenu::aboutToShow, this, &MainWindow::rebuildRecentMenu);
    m_sampleMenu = fileMenu->addMenu(tr("Open Samp&le"));
    m_sampleMenu->setObjectName(QStringLiteral("sampleMenu"));
    connect(m_sampleMenu, &QMenu::aboutToShow, this, &MainWindow::rebuildSampleMenu);
    rebuildRecentMenu();

    QAction* saveAction = fileMenu->addAction(tr("&Save"), this, &MainWindow::onSaveFile);
    saveAction->setShortcut(QKeySequence::Save);

    QAction* saveAsAction = fileMenu->addAction(tr("Save &As..."), this, &MainWindow::onSaveFileAs);
    saveAsAction->setShortcut(QKeySequence::SaveAs);

    fileMenu->addSeparator();

    QMenu* importMenu = fileMenu->addMenu(tr("&Import"));
    importMenu
        ->addAction(tr("&STEP as a New Part..."), this, [this] { m_exchange->onImportStep(); })
        ->setObjectName(QStringLiteral("import_step"));
    importMenu
        ->addAction(tr("STEP as an &Assembly..."), this,
                    [this] { m_exchange->onImportStepAssembly(); })
        ->setObjectName(QStringLiteral("import_step_assembly"));
    importMenu
        ->addAction(tr("&DXF into This Drawing..."), this, [this] { m_exchange->onImportDxf(); })
        ->setObjectName(QStringLiteral("import_dxf"));
    importMenu
        ->addAction(tr("D&WG into This Drawing..."), this, [this] { m_exchange->onImportDwg(); })
        ->setObjectName(QStringLiteral("import_dwg"));

    QMenu* exportMenu = fileMenu->addMenu(tr("&Export"));
    QAction* exportStep =
        exportMenu->addAction(tr("&STEP..."), this, [this] { m_exchange->onExportStep(); });
    QAction* exportStl =
        exportMenu->addAction(tr("S&TL..."), this, [this] { m_exchange->onExportStl(); });
    QAction* export3mf =
        exportMenu->addAction(tr("&3MF..."), this, [this] { m_exchange->onExport3mf(); });
    QAction* exportGltf =
        exportMenu->addAction(tr("&glTF..."), this, [this] { m_exchange->onExportGltf(); });
    QAction* exportDxf =
        exportMenu->addAction(tr("&DXF..."), this, [this] { m_exchange->onExportDxf(); });
    QAction* exportPdf =
        exportMenu->addAction(tr("&PDF..."), this, [this] { m_exchange->onExportPlot(true); });
    QAction* exportSvg =
        exportMenu->addAction(tr("S&VG..."), this, [this] { m_exchange->onExportPlot(false); });
    QAction* exportFlat = exportMenu->addAction(tr("&Flat Pattern (DXF)..."), this,
                                                [this] { m_exchange->onExportFlatPattern(); });
    exportFlat->setObjectName(QStringLiteral("export_flat_pattern"));
    exportPdf->setObjectName(QStringLiteral("export_pdf"));
    exportSvg->setObjectName(QStringLiteral("export_svg"));
    exportStep->setObjectName(QStringLiteral("export_step"));
    exportStl->setObjectName(QStringLiteral("export_stl"));
    export3mf->setObjectName(QStringLiteral("export_3mf"));
    exportGltf->setObjectName(QStringLiteral("export_gltf"));
    exportDxf->setObjectName(QStringLiteral("export_dxf"));
    // Offer what the active document has: a part's body, or a drawing.
    connect(exportMenu, &QMenu::aboutToShow, this, [=, this] {
        const bool hasBody = !m_assembly && m_document->exactOrFacetedSolid() != nullptr;
        for (QAction* a : {exportStep, exportStl, export3mf, exportGltf}) a->setEnabled(hasBody);
        // An assembly goes out as a STEP assembly (Phase 153).
        if (m_assembly && !m_assembly->components().empty()) exportStep->setEnabled(true);
        const bool hasDrawing = !m_assembly && !m_document->draftDocument().entities().empty();
        for (QAction* a : {exportDxf, exportPdf, exportSvg}) a->setEnabled(hasDrawing);
    });

    fileMenu->addSeparator();

    QAction* exitAction = fileMenu->addAction(tr("E&xit"), this, &QWidget::close);
    exitAction->setShortcut(QKeySequence::Quit);

    // ---- Edit ----
    QMenu* editMenu = menuBar()->addMenu(tr("&Edit"));

    QAction* undoAction = editMenu->addAction(tr("&Undo"), this, &MainWindow::onUndo);
    undoAction->setShortcut(QKeySequence::Undo);

    QAction* redoAction = editMenu->addAction(tr("&Redo"), this, &MainWindow::onRedo);
    redoAction->setShortcut(QKeySequence::Redo);

    editMenu->addSeparator();

    QAction* selectAllAction =
        editMenu->addAction(tr("Select &All"), m_drafting.get(), &DraftingCommands::onSelectAll);
    selectAllAction->setShortcut(QKeySequence::SelectAll);
    selectAllAction->setObjectName(QStringLiteral("action_select_all"));

    QAction* duplicateAction =
        editMenu->addAction(tr("&Duplicate"), m_drafting.get(), &DraftingCommands::onDuplicate);
    duplicateAction->setShortcut(QKeySequence(Qt::CTRL | Qt::Key_D));

    editMenu->addSeparator();

    QAction* copyAction =
        editMenu->addAction(tr("&Copy"), m_drafting.get(), &DraftingCommands::onCopy);
    copyAction->setShortcut(QKeySequence::Copy);

    QAction* cutAction =
        editMenu->addAction(tr("Cu&t"), m_drafting.get(), &DraftingCommands::onCut);
    cutAction->setShortcut(QKeySequence::Cut);

    QAction* pasteAction =
        editMenu->addAction(tr("&Paste"), m_drafting.get(), &DraftingCommands::onPaste);
    pasteAction->setShortcut(QKeySequence::Paste);

    editMenu->addSeparator();

    QAction* groupAction =
        editMenu->addAction(tr("&Group"), m_drafting.get(), &DraftingCommands::onGroupEntities);
    groupAction->setShortcut(QKeySequence(Qt::CTRL | Qt::Key_G));

    QAction* ungroupAction =
        editMenu->addAction(tr("U&ngroup"), m_drafting.get(), &DraftingCommands::onUngroupEntities);
    ungroupAction->setShortcut(QKeySequence(Qt::CTRL | Qt::SHIFT | Qt::Key_G));

    editMenu->addSeparator();
    editMenu->addAction(tr("P&urge Unused"), m_drafting.get(), &DraftingCommands::onPurge)
        ->setObjectName(QStringLiteral("action_purge"));
    editMenu
        ->addAction(tr("D&elete Duplicates"), m_drafting.get(),
                    &DraftingCommands::onDeleteDuplicates)
        ->setObjectName(QStringLiteral("action_delete_duplicates"));

    editMenu->addSeparator();
    editMenu->addAction(tr("Document &Units..."), this, &MainWindow::onDocumentUnits)
        ->setObjectName(QStringLiteral("action_document_units"));
    editMenu->addAction(tr("&Variables..."), this, &MainWindow::onVariables)
        ->setObjectName(QStringLiteral("action_variables"));
    editMenu->addAction(tr("C&onfigurations..."), this, &MainWindow::onConfigurations)
        ->setObjectName(QStringLiteral("action_configurations"));
    QAction* prefsAction =
        editMenu->addAction(tr("Pre&ferences..."), this, &MainWindow::onPreferences);
    prefsAction->setObjectName(QStringLiteral("action_preferences"));
    prefsAction->setShortcut(QKeySequence(Qt::CTRL | Qt::Key_Comma));
    prefsAction->setMenuRole(QAction::PreferencesRole);

    // ---- View ----
    QMenu* viewMenu = menuBar()->addMenu(tr("&View"));
    m_viewMenu = viewMenu;

    viewMenu->addAction(tr("&Front"), this, &MainWindow::onViewFront);
    viewMenu->addAction(tr("&Top"), this, &MainWindow::onViewTop);
    viewMenu->addAction(tr("&Right"), this, &MainWindow::onViewRight);
    viewMenu->addAction(tr("&Back"), this, [this] {
        m_viewport->camera().setBackView();
        m_viewport->update();
    });
    viewMenu->addAction(tr("B&ottom"), this, [this] {
        m_viewport->camera().setBottomView();
        m_viewport->update();
    });
    viewMenu->addAction(tr("&Left"), this, [this] {
        m_viewport->camera().setLeftView();
        m_viewport->update();
    });
    viewMenu->addAction(tr("&Isometric"), this, &MainWindow::onViewIsometric);
    viewMenu->addSeparator();
    // The ribbon's Fit All, with its shortcut, takes this place
    // (completeMenusFromRibbon): one action, not two.
    m_viewFitAllPlaceholder = viewMenu->addSeparator();
    // Zooms by command, as well as by the wheel: to what is selected, and in
    // and out a step at a time about the middle of the view.
    auto* zoomSelection =
        viewMenu->addAction(tr("Zoom to &Selection"), this, &MainWindow::onZoomToSelection);
    zoomSelection->setObjectName(QStringLiteral("action_zoom_selection"));
    zoomSelection->setShortcut(QKeySequence(Qt::SHIFT | Qt::Key_F));
    auto* zoomIn = viewMenu->addAction(tr("Zoom &In"), this, [this] {
        m_viewport->camera().zoom(1.0 / 1.25);
        m_viewport->update();
    });
    zoomIn->setObjectName(QStringLiteral("action_zoom_in"));
    zoomIn->setShortcut(QKeySequence::ZoomIn);
    auto* zoomOut = viewMenu->addAction(tr("Zoom O&ut"), this, [this] {
        m_viewport->camera().zoom(1.25);
        m_viewport->update();
    });
    zoomOut->setObjectName(QStringLiteral("action_zoom_out"));
    zoomOut->setShortcut(QKeySequence::ZoomOut);
    viewMenu->addSeparator();
    auto* ortho = viewMenu->addAction(tr("&Orthographic"));
    ortho->setObjectName(QStringLiteral("action_view_ortho"));
    ortho->setCheckable(true);
    connect(ortho, &QAction::toggled, this, [this](bool on) { m_viewport->setOrthographic(on); });
    QMenu* display = viewMenu->addMenu(tr("&Display"));
    auto* displayGroup = new QActionGroup(this);
    const auto displayAction = [&](const QString& text, const char* name,
                                   render::DisplayMode mode) {
        QAction* action = display->addAction(text);
        action->setObjectName(QString::fromLatin1(name));
        action->setCheckable(true);
        action->setChecked(mode == render::DisplayMode::ShadedWithEdges);
        displayGroup->addAction(action);
        connect(action, &QAction::triggered, this,
                [this, mode] { m_viewport->setDisplayMode(mode); });
    };
    displayAction(tr("&Shaded"), "action_display_shaded", render::DisplayMode::Shaded);
    displayAction(tr("Shaded with &Edges"), "action_display_edges",
                  render::DisplayMode::ShadedWithEdges);
    displayAction(tr("&Wireframe"), "action_display_wireframe", render::DisplayMode::Wireframe);
    auto* section = viewMenu->addAction(tr("&Section Plane..."), this, &MainWindow::onSectionPlane);
    section->setObjectName(QStringLiteral("action_section"));
    auto* noSection = viewMenu->addAction(tr("&No Section"), this,
                                          [this] { m_viewport->setSectionPlane(std::nullopt); });
    noSection->setObjectName(QStringLiteral("action_section_off"));
    viewMenu->addSeparator();
    viewMenu->addAction(m_featureTreePanel->toggleViewAction());
    viewMenu->addAction(m_assemblyTreePanel->toggleViewAction());
    viewMenu->addAction(m_propertyPanel->toggleViewAction());
    viewMenu->addAction(m_layerPanel->toggleViewAction());
    viewMenu->addAction(m_aiPanel->toggleViewAction());

    // ---- Model ----
    QMenu* modelMenu = menuBar()->addMenu(tr("&Model"));
    m_modelMenu = modelMenu;
    QMenu* newSketchMenu = modelMenu->addMenu(tr("New &Sketch"));
    const auto sketchAction = [](QMenu* menu, const QString& text, const char* name, auto slot) {
        QAction* action = menu->addAction(text);
        action->setObjectName(QString::fromLatin1(name));
        QObject::connect(action, &QAction::triggered, slot);
        return action;
    };
    sketchAction(newSketchMenu, tr("On the &XY Plane"), "action_sketch_xy",
                 [this] { onNewSketchOnPlane(0); });
    sketchAction(newSketchMenu, tr("On the X&Z Plane"), "action_sketch_xz",
                 [this] { onNewSketchOnPlane(1); });
    sketchAction(newSketchMenu, tr("On the &YZ Plane"), "action_sketch_yz",
                 [this] { onNewSketchOnPlane(2); });
    newSketchMenu->addSeparator();
    sketchAction(newSketchMenu, tr("On a &Face..."), "action_sketch_face",
                 [this] { onNewSketchOnFace(); });
    sketchAction(newSketchMenu, tr("On a &Datum Plane..."), "action_sketch_datum",
                 [this] { onNewSketchOnDatum(); });
    sketchAction(modelMenu, tr("&Edit Sketch..."), "action_sketch_edit",
                 [this] { onEditSketch(); });
    m_finishSketchAction = sketchAction(modelMenu, tr("&Finish Sketch"), "action_sketch_finish",
                                        [this] { onFinishSketch(); });
    m_finishSketchAction->setEnabled(false);
    m_projectEdgesAction = sketchAction(modelMenu, tr("&Project Edges..."), "action_project_edges",
                                        [this] { onProjectEdges(); });
    m_projectEdgesAction->setEnabled(false);
    m_constructionAction = sketchAction(modelMenu, tr("&Construction"), "action_construction",
                                        [this] { onToggleConstruction(); });
    m_constructionAction->setEnabled(false);
    modelMenu->addSeparator();
    sketchAction(modelMenu, tr("&Loft..."), "action_loft", [this] { m_part->onLoft(); });
    sketchAction(modelMenu, tr("S&weep..."), "action_sweep", [this] { m_part->onSweep(); });
    QMenu* datumMenu = modelMenu->addMenu(tr("&Datum"));
    sketchAction(datumMenu, tr("&Plane..."), "action_datum_plane",
                 [this] { m_part->onDatumPlane(); });
    sketchAction(datumMenu, tr("&Axis..."), "action_datum_axis", [this] { m_part->onDatumAxis(); });
    sketchAction(datumMenu, tr("P&oint..."), "action_datum_point",
                 [this] { m_part->onDatumPoint(); });

    // ---- Assembly (Phase 143: its commands were three in the File menu) ----
    QMenu* assemblyMenu = menuBar()->addMenu(tr("&Assembly"));
    sketchAction(assemblyMenu, tr("&Insert Component..."), "action_insert_component",
                 [this] { m_assemblies->onInsertComponent(); });
    sketchAction(assemblyMenu, tr("&Open Part"), "action_open_part",
                 [this] { m_assemblies->onOpenPart(); });
    sketchAction(assemblyMenu, tr("&Move Component..."), "action_move_component",
                 [this] { m_assemblies->onMoveComponent(); });
    sketchAction(assemblyMenu, tr("R&otate Component..."), "action_rotate_component",
                 [this] { m_assemblies->onRotateComponent(); });
    sketchAction(assemblyMenu, tr("Re&name Component..."), "action_rename_component",
                 [this] { m_assemblies->onRenameComponent(); });
    sketchAction(assemblyMenu, tr("&Suppress or Unsuppress Component"), "action_suppress_component",
                 [this] { m_assemblies->onSuppressComponent(); });
    sketchAction(assemblyMenu, tr("&Remove Component"), "action_remove_component",
                 [this] { m_assemblies->onRemoveComponent(); });
    assemblyMenu->addSeparator();
    sketchAction(assemblyMenu, tr("Add &Mate..."), "action_add_mate",
                 [this] { m_assemblies->onAddMate(); });
    sketchAction(assemblyMenu, tr("&Edit Mate..."), "action_edit_mate",
                 [this] { m_assemblies->onEditMate(); });
    sketchAction(assemblyMenu, tr("Remo&ve Mate..."), "action_remove_mate",
                 [this] { m_assemblies->onRemoveMate(); });
    assemblyMenu->addSeparator();
    sketchAction(assemblyMenu, tr("Check &Interference"), "action_check_interference",
                 [this] { m_assemblies->onCheckInterference(); });
    sketchAction(assemblyMenu, tr("Motion St&udy..."), "action_motion_study",
                 [this] { m_assemblies->onMotionStudy(); });
    assemblyMenu->addSeparator();
    sketchAction(assemblyMenu, tr("E&xplode Components..."), "action_explode_components",
                 [this] { m_assemblies->onExplodeComponents(); });
    sketchAction(assemblyMenu, tr("Show Exploded Vie&w..."), "action_show_exploded_view",
                 [this] { m_assemblies->onShowExplodedView(); });
    sketchAction(assemblyMenu, tr("Remove Exp&loded View..."), "action_remove_exploded_view",
                 [this] { m_assemblies->onRemoveExplodedView(); });
    assemblyMenu->addSeparator();
    sketchAction(assemblyMenu, tr("&Pattern Components..."), "action_pattern_components",
                 [this] { m_assemblies->onPatternComponents(); });
    sketchAction(assemblyMenu, tr("Edit Component Pa&ttern..."), "action_edit_component_pattern",
                 [this] { m_assemblies->onEditComponentPattern(); });
    sketchAction(assemblyMenu, tr("Mirror Com&ponents..."), "action_mirror_components",
                 [this] { m_assemblies->onMirrorComponents(); });
    sketchAction(assemblyMenu, tr("Remove Component Patter&n..."),
                 "action_remove_component_pattern",
                 [this] { m_assemblies->onRemoveComponentPattern(); });
    sketchAction(assemblyMenu, tr("&Bill of Materials..."), "action_bill_of_materials",
                 [this] { m_assemblies->onBillOfMaterials(); });

    // ---- Drawing sheets (Phase 148) ----
    QMenu* drawingMenu = menuBar()->addMenu(tr("Drawin&g"));
    sketchAction(drawingMenu, tr("&New Drawing from Part or Assembly..."),
                 "action_new_drawing_from_part", [this] { m_drawings->onNewDrawingFromPart(); });
    drawingMenu->addSeparator();
    sketchAction(drawingMenu, tr("&Title Block..."), "action_drawing_title_block",
                 [this] { m_drawings->onTitleBlock(); });
    sketchAction(drawingMenu, tr("&Scale..."), "action_drawing_scale",
                 [this] { m_drawings->onScale(); });
    sketchAction(drawingMenu, tr("&Update from Part"), "action_update_drawing",
                 [this] { m_drawings->onUpdateFromPart(); });
    drawingMenu->addSeparator();
    sketchAction(drawingMenu, tr("Add Se&ction View..."), "action_add_section_view",
                 [this] { m_drawings->onAddSectionView(); });
    sketchAction(drawingMenu, tr("Add &Detail View"), "action_add_detail_view",
                 [this] { m_drawings->onAddDetailView(); });
    sketchAction(drawingMenu, tr("Add &Auxiliary View"), "action_add_auxiliary_view",
                 [this] { m_drawings->onAddAuxiliaryView(); });
    sketchAction(drawingMenu, tr("&Move View"), "action_move_view",
                 [this] { m_drawings->onMoveView(); });
    sketchAction(drawingMenu, tr("&Remove View..."), "action_remove_view",
                 [this] { m_drawings->onRemoveView(); });
    sketchAction(drawingMenu, tr("View &Properties..."), "action_view_properties",
                 [this] { m_drawings->onViewProperties(); });
    drawingMenu->addSeparator();
    sketchAction(drawingMenu, tr("Add D&imension"), "action_add_drawing_dimension",
                 [this] { m_drawings->onAddDimension(); });
    sketchAction(drawingMenu, tr("Remove Dime&nsion"), "action_remove_drawing_dimension",
                 [this] { m_drawings->onRemoveDimension(); });
    sketchAction(drawingMenu, tr("Add &Hole Callout"), "action_add_hole_callout",
                 [this] { m_drawings->onAddHoleCallout(); });
    sketchAction(drawingMenu, tr("Add &Geometric Tolerance..."), "action_add_tolerance",
                 [this] { m_drawings->onAddTolerance(); });
    sketchAction(drawingMenu, tr("Add Datum &Feature..."), "action_add_datum",
                 [this] { m_drawings->onAddDatum(); });

    // ---- Tools ----
    QMenu* toolsMenu = menuBar()->addMenu(tr("&Tools"));

    toolsMenu->addAction(tr("&Select"), this, &MainWindow::onSelectTool);
    toolsMenu->addAction(tr("&Line"), this, &MainWindow::onLineTool);
    toolsMenu->addAction(tr("&Circle"), this, &MainWindow::onCircleTool);
    toolsMenu->addAction(tr("&Arc"), this, &MainWindow::onArcTool);
    toolsMenu->addAction(tr("&Rectangle"), this, &MainWindow::onRectangleTool);
    toolsMenu->addAction(tr("Pol&ygon"), this, &MainWindow::onPolygonTool);
    toolsMenu->addAction(tr("&Polyline"), this, &MainWindow::onPolylineTool);
    toolsMenu->addAction(tr("&Text"), this, &MainWindow::onTextTool);
    toolsMenu->addAction(tr("&Spline"), this, &MainWindow::onSplineTool);
    toolsMenu->addAction(tr("&Hatch"), this, &MainWindow::onHatchTool);
    toolsMenu->addAction(tr("&Ellipse"), this, &MainWindow::onEllipseTool);
    toolsMenu->addSeparator();
    toolsMenu->addAction(tr("&Move"), this, &MainWindow::onMoveTool);
    toolsMenu->addAction(tr("&Offset"), this, &MainWindow::onOffsetTool);
    toolsMenu->addAction(tr("M&irror"), this, &MainWindow::onMirrorTool);
    toolsMenu->addAction(tr("&Rotate"), this, &MainWindow::onRotateTool);
    toolsMenu->addAction(tr("&Scale"), this, &MainWindow::onScaleTool);
    toolsMenu->addSeparator();
    toolsMenu->addAction(tr("&Trim"), this, &MainWindow::onTrimTool);
    // "(2D)": the command palette lists the part's Fillet and Chamfer too.
    toolsMenu->addAction(tr("&Fillet (2D)"), this, &MainWindow::onFilletTool);
    toolsMenu->addAction(tr("C&hamfer (2D)"), this, &MainWindow::onChamferTool);
    toolsMenu->addAction(tr("&Break"), this, &MainWindow::onBreakTool);
    toolsMenu->addAction(tr("&Extend"), this, &MainWindow::onExtendTool);
    toolsMenu->addAction(tr("&Stretch"), this, &MainWindow::onStretchTool);
    toolsMenu->addAction(tr("Polyline Ed&it"), this, &MainWindow::onPolylineEditTool);
    toolsMenu->addAction(tr("Matc&h Properties"), this, &MainWindow::onMatchPropertiesTool);
    toolsMenu->addSeparator();
    toolsMenu->addAction(tr("Rectangular &Array"), m_drafting.get(),
                         &DraftingCommands::onRectangularArray);
    toolsMenu->addAction(tr("Polar Arra&y"), m_drafting.get(), &DraftingCommands::onPolarArray);
    toolsMenu->addSeparator();

    // Drafting aids: the status bar shows each as a toggle (iconText).
    QMenu* aidsMenu = toolsMenu->addMenu(tr("Drafting &Aids"));
    const auto aid = [this, aidsMenu](const QString& text, const QString& shortName,
                                      const char* name, Qt::Key key) {
        QAction* act = aidsMenu->addAction(text);
        act->setObjectName(QString::fromLatin1(name));
        act->setIconText(shortName);
        act->setShortcut(QKeySequence(key));
        act->setCheckable(true);
        connect(act, &QAction::toggled, this, [this, act] { onDraftingAidToggled(act); });
        return act;
    };
    m_actObjectSnap = aid(tr("Object &Snap"), tr("SNAP"), "action_object_snap", Qt::Key_F3);
    m_actGridSnap = aid(tr("&Grid Snap"), tr("GRID"), "action_grid_snap", Qt::Key_F9);
    m_actOrtho = aid(tr("&Ortho"), tr("ORTHO"), "action_ortho", Qt::Key_F8);
    m_actPolar = aid(tr("&Polar Tracking"), tr("POLAR"), "action_polar", Qt::Key_F10);

    // ---- Measure ----
    QMenu* measureMenu = menuBar()->addMenu(tr("&Measure"));
    measureMenu->addAction(tr("&Distance"), this, &MainWindow::onMeasureDistanceTool);
    measureMenu->addAction(tr("&Angle"), this, &MainWindow::onMeasureAngleTool);
    measureMenu->addAction(tr("A&rea"), this, &MainWindow::onMeasureAreaTool);

    // ---- Dimension ----
    QMenu* dimMenu = menuBar()->addMenu(tr("&Dimension"));
    dimMenu->addAction(tr("&Linear"), this, &MainWindow::onLinearDimTool);
    dimMenu->addAction(tr("&Radial"), this, &MainWindow::onRadialDimTool);
    dimMenu->addAction(tr("&Angular"), this, &MainWindow::onAngularDimTool);
    QAction* dimContinue =
        dimMenu->addAction(tr("&Continue"), this, [this] { activateTool("Continue Dimension"); });
    dimContinue->setObjectName(QStringLiteral("action_dim_continue"));
    QAction* dimBaseline =
        dimMenu->addAction(tr("&Baseline"), this, [this] { activateTool("Baseline Dimension"); });
    dimBaseline->setObjectName(QStringLiteral("action_dim_baseline"));
    dimMenu->addSeparator();
    dimMenu->addAction(tr("L&eader"), this, &MainWindow::onLeaderTool);
    dimMenu->addSeparator();
    QAction* dimStyle =
        dimMenu->addAction(tr("&Style..."), m_drafting.get(), &DraftingCommands::onDimensionStyle);
    dimStyle->setObjectName(QStringLiteral("action_dim_style"));

    // ---- Constraint ----
    QMenu* cstrMenu = menuBar()->addMenu(tr("&Constraint"));
    cstrMenu->addAction(tr("&Coincident"), this, &MainWindow::onConstraintCoincident);
    cstrMenu->addAction(tr("&Horizontal"), this, &MainWindow::onConstraintHorizontal);
    cstrMenu->addAction(tr("&Vertical"), this, &MainWindow::onConstraintVertical);
    cstrMenu->addSeparator();
    cstrMenu->addAction(tr("Per&pendicular"), this, &MainWindow::onConstraintPerpendicular);
    cstrMenu->addAction(tr("P&arallel"), this, &MainWindow::onConstraintParallel);
    cstrMenu->addAction(tr("&Tangent"), this, &MainWindow::onConstraintTangent);
    cstrMenu->addAction(tr("&Equal"), this, &MainWindow::onConstraintEqual);
    cstrMenu->addSeparator();
    cstrMenu->addAction(tr("&Fixed"), this, &MainWindow::onConstraintFixed);
    cstrMenu->addAction(tr("&Distance"), this, &MainWindow::onConstraintDistance);
    cstrMenu->addAction(tr("A&ngle"), this, &MainWindow::onConstraintAngle);

    // ---- Block ----
    QMenu* blockMenu = menuBar()->addMenu(tr("&Block"));
    blockMenu->addAction(tr("&Create Block..."), m_drafting.get(),
                         &DraftingCommands::onCreateBlock);
    blockMenu->addAction(tr("&Insert Block..."), m_drafting.get(),
                         &DraftingCommands::onInsertBlock);
    blockMenu->addSeparator();
    blockMenu->addAction(tr("&Explode"), m_drafting.get(), &DraftingCommands::onExplode);

    // ---- Help ----
    QMenu* helpMenu = menuBar()->addMenu(tr("&Help"));
    QAction* guideAction = helpMenu->addAction(tr("&User Guide"), this, &MainWindow::onUserGuide);
    guideAction->setObjectName(QStringLiteral("action_user_guide"));
    guideAction->setShortcut(QKeySequence::HelpContents);
    helpMenu->addAction(tr("&Getting Started"), this, &MainWindow::onGettingStarted)
        ->setObjectName(QStringLiteral("action_getting_started"));
    helpMenu->addSeparator();
    QAction* aboutAction =
        helpMenu->addAction(tr("&About Horizon CAD"), this, &MainWindow::onAbout);
    aboutAction->setObjectName(QStringLiteral("action_about"));
    aboutAction->setMenuRole(QAction::AboutRole);
    helpMenu->addAction(tr("About &Qt"), qApp, &QApplication::aboutQt)
        ->setMenuRole(QAction::AboutQtRole);
}

// ---------------------------------------------------------------------------
// Ribbon toolbar
// ---------------------------------------------------------------------------

void MainWindow::createRibbonBar() {
    m_ribbonBar = new RibbonBar(this);

    // Helper: add a checkable tool action to a toolbar with icon & shortcut.
    auto* toolGroup = new QActionGroup(this);
    toolGroup->setExclusive(true);

    auto addToolAction = [&](QToolBar* tb, const QString& iconName, const QString& tooltip,
                             auto slot, const QKeySequence& shortcut = {}) -> QAction* {
        auto* act = tb->addAction(IconGenerator::icon(iconName), tooltip, this, slot);
        act->setObjectName(QStringLiteral("tool_") + iconName);  // for tests and automation
        act->setCheckable(true);
        act->setToolTip(
            shortcut.isEmpty()
                ? tooltip
                : QString("%1 (%2)").arg(tooltip, shortcut.toString(QKeySequence::NativeText)));
        if (!shortcut.isEmpty()) act->setShortcut(shortcut);
        toolGroup->addAction(act);
        return act;
    };

    // A command the menus already have (the same shortcut) is the menu's own
    // action, shown on the ribbon too: two actions with one shortcut make it
    // ambiguous, and Qt then runs neither.
    auto menuActionFor = [this](const QKeySequence& shortcut) -> QAction* {
        if (shortcut.isEmpty()) return nullptr;
        for (QAction* existing : menuBar()->findChildren<QAction*>()) {
            if (existing->shortcut() == shortcut) return existing;
        }
        return nullptr;
    };
    auto addAction = [&menuActionFor](QToolBar* tb, const QString& iconName, const QString& tooltip,
                                      auto* receiver, auto slot,
                                      const QKeySequence& shortcut = {}) -> QAction* {
        QAction* act = menuActionFor(shortcut);
        if (act != nullptr) {
            act->setIcon(IconGenerator::icon(iconName));
            // The ribbon's short label ("New"), not the menu's ("New Drawing").
            act->setIconText(tooltip);
            tb->addAction(act);
        } else {
            act = tb->addAction(IconGenerator::icon(iconName), tooltip, receiver, slot);
            if (!shortcut.isEmpty()) act->setShortcut(shortcut);
        }
        act->setObjectName(QStringLiteral("action_") + iconName);  // for tests and automation
        act->setToolTip(
            shortcut.isEmpty()
                ? tooltip
                : QString("%1 (%2)").arg(tooltip, shortcut.toString(QKeySequence::NativeText)));
        return act;
    };

    // A ribbon "group" is a small captioned panel; addGroup returns its
    // toolbar so the same addToolAction/addAction helpers fill it.
    auto group = [&](const QString& tab, const QString& title) {
        return m_ribbonBar->addGroup(tab, title);
    };

    // ---- Home tab ----
    QToolBar* g = group(tr("Home"), tr("File"));
    addAction(g, "new", tr("New"), this, &MainWindow::onNewFile, QKeySequence::New);
    addAction(g, "open", tr("Open"), this, &MainWindow::onOpenFile, QKeySequence::Open);
    addAction(g, "save", tr("Save"), this, &MainWindow::onSaveFile, QKeySequence::Save);

    g = group(tr("Home"), tr("Edit"));
    addAction(g, "undo", tr("Undo"), this, &MainWindow::onUndo, QKeySequence::Undo);
    addAction(g, "redo", tr("Redo"), this, &MainWindow::onRedo, QKeySequence::Redo);
    addAction(g, "copy", tr("Copy"), m_drafting.get(), &DraftingCommands::onCopy,
              QKeySequence::Copy);
    addAction(g, "paste", tr("Paste"), m_drafting.get(), &DraftingCommands::onPaste,
              QKeySequence::Paste);
    addAction(g, "duplicate", tr("Duplicate"), m_drafting.get(), &DraftingCommands::onDuplicate,
              QKeySequence(Qt::CTRL | Qt::Key_D));

    g = group(tr("Home"), tr("Organize"));
    addAction(g, "group", tr("Group"), m_drafting.get(), &DraftingCommands::onGroupEntities,
              QKeySequence(Qt::CTRL | Qt::Key_G));
    addAction(g, "ungroup", tr("Ungroup"), m_drafting.get(), &DraftingCommands::onUngroupEntities,
              QKeySequence(Qt::CTRL | Qt::SHIFT | Qt::Key_G));

    g = group(tr("Home"), tr("Assistant"));
    addAction(g, "assistant", tr("AI Assistant"), this, &MainWindow::showAssistant,
              QKeySequence(Qt::CTRL | Qt::SHIFT | Qt::Key_A));

    g = group(tr("Home"), tr("View"));
    auto* selectAct = addToolAction(g, "select", tr("Select"), &MainWindow::onSelectTool,
                                    QKeySequence(Qt::Key_Space));
    selectAct->setChecked(true);
    addAction(g, "fit-all", tr("Fit All"), this, &MainWindow::onFitAll, QKeySequence(Qt::Key_F));

    // ---- Draw tab ----
    g = group(tr("Draw"), tr("Basic"));
    addToolAction(g, "line", tr("Line"), &MainWindow::onLineTool, QKeySequence(Qt::Key_L));
    addToolAction(g, "rectangle", tr("Rectangle"), &MainWindow::onRectangleTool,
                  QKeySequence(Qt::Key_R));
    addToolAction(g, "polygon", tr("Polygon"), &MainWindow::onPolygonTool,
                  QKeySequence(Qt::SHIFT | Qt::Key_P));
    addToolAction(g, "circle", tr("Circle"), &MainWindow::onCircleTool, QKeySequence(Qt::Key_C));
    addToolAction(g, "arc", tr("Arc"), &MainWindow::onArcTool, QKeySequence(Qt::Key_A));

    g = group(tr("Draw"), tr("Curves"));
    addToolAction(g, "polyline", tr("Polyline"), &MainWindow::onPolylineTool,
                  QKeySequence(Qt::Key_P));
    addToolAction(g, "ellipse", tr("Ellipse"), &MainWindow::onEllipseTool, QKeySequence(Qt::Key_E));
    addToolAction(g, "spline", tr("Spline"), &MainWindow::onSplineTool, QKeySequence(Qt::Key_S));

    g = group(tr("Draw"), tr("Detail"));
    addToolAction(g, "text", tr("Text"), &MainWindow::onTextTool, QKeySequence(Qt::Key_T));
    addToolAction(g, "hatch", tr("Hatch"), &MainWindow::onHatchTool, QKeySequence(Qt::Key_H));

    // ---- Modify tab ----
    g = group(tr("Modify"), tr("Transform"));
    addToolAction(g, "move", tr("Move"), &MainWindow::onMoveTool, QKeySequence(Qt::Key_M));
    addToolAction(g, "rotate", tr("Rotate"), &MainWindow::onRotateTool,
                  QKeySequence(Qt::SHIFT | Qt::Key_R));
    addToolAction(g, "scale", tr("Scale"), &MainWindow::onScaleTool,
                  QKeySequence(Qt::SHIFT | Qt::Key_S));
    addToolAction(g, "mirror", tr("Mirror"), &MainWindow::onMirrorTool,
                  QKeySequence(Qt::SHIFT | Qt::Key_M));

    g = group(tr("Modify"), tr("Modify"));
    addToolAction(g, "trim", tr("Trim"), &MainWindow::onTrimTool, QKeySequence(Qt::Key_X));
    addToolAction(g, "extend", tr("Extend"), &MainWindow::onExtendTool,
                  QKeySequence(Qt::SHIFT | Qt::Key_E));
    addToolAction(g, "offset", tr("Offset"), &MainWindow::onOffsetTool, QKeySequence(Qt::Key_O));
    addToolAction(g, "fillet", tr("Fillet"), &MainWindow::onFilletTool);
    addToolAction(g, "chamfer", tr("Chamfer"), &MainWindow::onChamferTool);
    addToolAction(g, "break", tr("Break"), &MainWindow::onBreakTool, QKeySequence(Qt::Key_B));
    addToolAction(g, "stretch", tr("Stretch"), &MainWindow::onStretchTool, QKeySequence(Qt::Key_W));
    addToolAction(g, "polyline-edit", tr("PL Edit"), &MainWindow::onPolylineEditTool);
    addToolAction(g, "match-properties", tr("Match Properties"),
                  &MainWindow::onMatchPropertiesTool);

    g = group(tr("Modify"), tr("Array"));
    addAction(g, "rect-array", tr("Rect Array"), m_drafting.get(),
              &DraftingCommands::onRectangularArray);
    addAction(g, "polar-array", tr("Polar Array"), m_drafting.get(),
              &DraftingCommands::onPolarArray);

    // ---- Annotate tab ----
    g = group(tr("Annotate"), tr("Dimensions"));
    addToolAction(g, "dim-linear", tr("Linear", "a dimension"), &MainWindow::onLinearDimTool,
                  QKeySequence(Qt::Key_D));
    addToolAction(g, "dim-radial", tr("Radial"), &MainWindow::onRadialDimTool);
    addToolAction(g, "dim-angular", tr("Angular"), &MainWindow::onAngularDimTool);
    addToolAction(g, "leader", tr("Leader"), &MainWindow::onLeaderTool);

    g = group(tr("Annotate"), tr("Measure"));
    addAction(g, "measure-distance", tr("Distance"), this, &MainWindow::onMeasureDistanceTool);
    addAction(g, "measure-angle", tr("Angle"), this, &MainWindow::onMeasureAngleTool);
    addAction(g, "measure-area", tr("Area"), this, &MainWindow::onMeasureAreaTool);

    // ---- Constrain tab ----
    g = group(tr("Constrain"), tr("Geometric"));
    addAction(g, "cstr-coincident", tr("Coincident"), this, &MainWindow::onConstraintCoincident);
    addAction(g, "cstr-horizontal", tr("Horizontal"), this, &MainWindow::onConstraintHorizontal);
    addAction(g, "cstr-vertical", tr("Vertical"), this, &MainWindow::onConstraintVertical);
    addAction(g, "cstr-perpendicular", tr("Perpendicular"), this,
              &MainWindow::onConstraintPerpendicular);
    addAction(g, "cstr-parallel", tr("Parallel"), this, &MainWindow::onConstraintParallel);
    addAction(g, "cstr-tangent", tr("Tangent"), this, &MainWindow::onConstraintTangent);
    addAction(g, "cstr-equal", tr("Equal"), this, &MainWindow::onConstraintEqual);

    g = group(tr("Constrain"), tr("Dimensional"));
    addAction(g, "cstr-fixed", tr("Fixed"), this, &MainWindow::onConstraintFixed);
    addAction(g, "cstr-distance", tr("Distance"), this, &MainWindow::onConstraintDistance);
    addAction(g, "cstr-angle", tr("Angle"), this, &MainWindow::onConstraintAngle);

    // ---- Block tab ----
    g = group(tr("Block"), tr("Blocks"));
    addAction(g, "block-create", tr("Create"), m_drafting.get(), &DraftingCommands::onCreateBlock);
    addAction(g, "block-insert", tr("Insert"), m_drafting.get(), &DraftingCommands::onInsertBlock);
    addAction(g, "block-explode", tr("Explode"), m_drafting.get(), &DraftingCommands::onExplode);

    // ---- 3D tab ----
    g = group(tr("3D"), tr("Primitives"));
    addAction(g, "box", tr("Box"), m_part.get(), &PartCommands::onPrimitiveBox);
    addAction(g, "cylinder", tr("Cylinder"), m_part.get(), &PartCommands::onPrimitiveCylinder);
    addAction(g, "sphere", tr("Sphere"), m_part.get(), &PartCommands::onPrimitiveSphere);
    addAction(g, "cone", tr("Cone"), m_part.get(), &PartCommands::onPrimitiveCone);
    addAction(g, "torus", tr("Torus"), m_part.get(), &PartCommands::onPrimitiveTorus);

    g = group(tr("3D"), tr("Features"));
    addAction(g, "extrude", tr("Extrude"), m_part.get(), &PartCommands::onExtrudeSketch);
    addAction(g, "revolve", tr("Revolve"), m_part.get(), &PartCommands::onRevolveSketch);
    addAction(g, "hole", tr("Hole"), m_part.get(), &PartCommands::onHole);

    g = group(tr("3D"), tr("Sheet Metal"));
    addAction(g, "base-flange", tr("Base Flange"), m_part.get(), &PartCommands::onBaseFlange);
    addAction(g, "flat-pattern", tr("Flat Pattern"), m_exchange.get(),
              &ExchangeCommands::onExportFlatPattern);

    g = group(tr("3D"), tr("Combine Bodies"));
    addAction(g, "boolean-union", tr("Union"), m_part.get(), &PartCommands::onBooleanUnion);
    addAction(g, "boolean-subtract", tr("Subtract"), m_part.get(),
              &PartCommands::onBooleanSubtract);
    addAction(g, "boolean-intersect", tr("Intersect"), m_part.get(),
              &PartCommands::onBooleanIntersect);

    g = group(tr("3D"), tr("Modify"));
    addAction(g, "fillet-3d", tr("Fillet"), m_part.get(), &PartCommands::onFillet);
    addAction(g, "chamfer-3d", tr("Chamfer"), m_part.get(), &PartCommands::onChamfer);
    addAction(g, "shell", tr("Shell"), m_part.get(), &PartCommands::onShell);
    addAction(g, "draft", tr("Draft"), m_part.get(), &PartCommands::onDraft);

    g = group(tr("3D"), tr("Pattern"));
    addAction(g, "pattern-linear", tr("Linear", "a pattern"), m_part.get(),
              &PartCommands::onLinearPattern);
    addAction(g, "pattern-circular", tr("Circular"), m_part.get(),
              &PartCommands::onCircularPattern);
    addAction(g, "mirror-3d", tr("Mirror"), m_part.get(), &PartCommands::onMirror);

    // Wrap the ribbon in a QToolBar so QMainWindow places it below the menu bar.
    auto* ribbonToolBar = new QToolBar(tr("Ribbon"), this);
    ribbonToolBar->setObjectName("RibbonToolBar");
    ribbonToolBar->setMovable(false);
    ribbonToolBar->setFloatable(false);
    ribbonToolBar->addWidget(m_ribbonBar);
    addToolBar(Qt::TopToolBarArea, ribbonToolBar);
}

// ---------------------------------------------------------------------------
// Status bar
// ---------------------------------------------------------------------------

void MainWindow::createStatusBar() {
    auto* sb = statusBar();

    // Coordinates (left).
    m_statusCoords = new QLabel(tr("X: 0.000  Y: 0.000"), this);
    m_statusCoords->setObjectName(QStringLiteral("statusCoords"));
    m_statusCoords->setMinimumWidth(180);
    m_statusCoords->setStyleSheet("QLabel { padding: 0 6px; }");
    sb->addWidget(m_statusCoords);

    // Tool prompt (center, stretch).
    m_statusPrompt = new QLabel(tr("Ready"), this);
    m_statusPrompt->setObjectName(QStringLiteral("statusPrompt"));
    m_statusPrompt->setStyleSheet("QLabel { padding: 0 6px; color: #a0c4ff; }");
    sb->addWidget(m_statusPrompt, 1);

    // Drafting aids, each a toggle: lit when on.
    for (QAction* act : {m_actObjectSnap, m_actGridSnap, m_actOrtho, m_actPolar}) {
        auto* button = new QToolButton(this);
        button->setDefaultAction(act);
        button->setToolButtonStyle(Qt::ToolButtonTextOnly);
        button->setAutoRaise(true);
        button->setStyleSheet(
            "QToolButton { padding: 0 4px; color: #707070; }"
            "QToolButton:checked { color: #80cc80; background: transparent; }");
        sb->addPermanentWidget(button);
    }

    // Selection count.
    m_statusSelection = new QLabel(tr("0 selected"), this);
    m_statusSelection->setMinimumWidth(80);
    m_statusSelection->setStyleSheet("QLabel { padding: 0 6px; }");
    sb->addPermanentWidget(m_statusSelection);

    // A rebuild running on a worker: how far it is, and a way to stop it.
    m_rebuildProgress = new QProgressBar(this);
    m_rebuildProgress->setObjectName(QStringLiteral("rebuildProgress"));
    m_rebuildProgress->setMaximumWidth(140);
    m_rebuildProgress->setTextVisible(false);
    m_rebuildProgress->hide();
    sb->addPermanentWidget(m_rebuildProgress);
    m_rebuildCancel = new QToolButton(this);
    m_rebuildCancel->setObjectName(QStringLiteral("cancelRebuild"));
    m_rebuildCancel->setText(tr("Cancel"));
    m_rebuildCancel->setToolTip(tr("Stop the work running in the background"));
    m_rebuildCancel->hide();
    connect(m_rebuildCancel, &QToolButton::clicked, this, [this] {
        if (m_rebuildJob) {
            m_rebuildAgain = false;
            m_rebuildJob->cancel();
        }
        m_exchange->cancelWork();
        m_assemblies->cancelWork();
        if (m_openTask) m_openTask->cancel();  // dropped once it is read
        if (m_reloadTask) m_reloadTask->cancel();
        if (m_massTask) m_massTask->cancel();
    });
    sb->addPermanentWidget(m_rebuildCancel);
    m_rebuildPoll = new QTimer(this);
    m_rebuildPoll->setInterval(100);
    connect(m_rebuildPoll, &QTimer::timeout, this, &MainWindow::updateRebuildProgress);

    // Autosave that is off or failing, which would otherwise go unnoticed
    // until a crash left nothing to recover.
    m_autosaveWarning = new QLabel(this);
    m_autosaveWarning->setObjectName(QStringLiteral("autosaveWarning"));
    m_autosaveWarning->setStyleSheet("QLabel { padding: 0 6px; color: #ff9a8a; }");
    m_autosaveWarning->hide();
    sb->addPermanentWidget(m_autosaveWarning);

    // Why the part is shown from its facets, where its imports would give it
    // its exact faces: what it says first, and all of it under the pointer.
    m_exactNote = new QLabel(this);
    m_exactNote->setObjectName(QStringLiteral("exactNote"));
    m_exactNote->setStyleSheet("QLabel { padding: 0 6px; color: #e0b060; }");
    m_exactNote->hide();
    sb->addPermanentWidget(m_exactNote);

    // Active tool name.
    m_statusTool = new QLabel(tr("Select"), this);
    m_statusTool->setMinimumWidth(80);
    m_statusTool->setStyleSheet("QLabel { padding: 0 6px; font-weight: bold; color: #ffd080; }");
    sb->addPermanentWidget(m_statusTool);
}

void MainWindow::onDraftingAidToggled(QAction* changed) {
    // Ortho and polar tracking each hold the direction: one at a time.
    if (changed == m_actOrtho && m_actOrtho->isChecked()) {
        const QSignalBlocker quiet(m_actPolar);
        m_actPolar->setChecked(false);
    } else if (changed == m_actPolar && m_actPolar->isChecked()) {
        const QSignalBlocker quiet(m_actOrtho);
        m_actOrtho->setChecked(false);
    }
    Preferences prefs = Preferences::current();
    prefs.objectSnap = m_actObjectSnap->isChecked();
    prefs.gridSnap = m_actGridSnap->isChecked();
    prefs.ortho = m_actOrtho->isChecked();
    prefs.polarTracking = m_actPolar->isChecked();
    prefs.save();
    applyPreferences(prefs);
    statusBar()->showMessage(changed->isChecked() ? tr("%1 on").arg(changed->iconText())
                                                  : tr("%1 off").arg(changed->iconText()),
                             3000);
}

QString MainWindow::toolPrompt() const {
    const Tool* tool = m_viewport ? m_viewport->activeTool() : nullptr;
    if (tool == nullptr) return tr("Ready");
    const std::string prompt =
        tool->promptText() + m_viewport->typedPoint().prompt(m_document->lengthUnit());
    return prompt.empty() ? tr("Ready") : QString::fromStdString(prompt);
}

void MainWindow::updateStatusBar() {
    if (m_viewport && m_viewport->activeTool()) {
        auto* tool = m_viewport->activeTool();
        m_statusTool->setText(QString::fromStdString(tool->name()));
        m_statusPrompt->setText(toolPrompt());
    } else {
        m_statusTool->setText(tr("None"));
        m_statusPrompt->setText(tr("Ready"));
    }

    auto ids = m_viewport->selectionManager().selectedIds();
    int count = static_cast<int>(ids.size());
    m_statusSelection->setText(count == 1 ? tr("1 selected") : tr("%1 selected").arg(count));
}

// ---------------------------------------------------------------------------
// Tool registration
// ---------------------------------------------------------------------------

void MainWindow::registerTools() {
    m_toolManager->registerTool(std::make_unique<SelectTool>());
    m_toolManager->registerTool(std::make_unique<LineTool>());
    m_toolManager->registerTool(std::make_unique<CircleTool>());
    m_toolManager->registerTool(std::make_unique<ArcTool>());
    m_toolManager->registerTool(std::make_unique<RectangleTool>());
    m_toolManager->registerTool(std::make_unique<PolylineTool>());
    m_toolManager->registerTool(std::make_unique<MoveTool>());
    m_toolManager->registerTool(std::make_unique<OffsetTool>());
    m_toolManager->registerTool(std::make_unique<TrimTool>());
    m_toolManager->registerTool(std::make_unique<FilletTool>());
    m_toolManager->registerTool(std::make_unique<ChamferTool>());
    m_toolManager->registerTool(std::make_unique<BreakTool>());
    m_toolManager->registerTool(std::make_unique<ExtendTool>());
    m_toolManager->registerTool(std::make_unique<StretchTool>());
    m_toolManager->registerTool(std::make_unique<PolylineEditTool>());
    m_toolManager->registerTool(std::make_unique<MirrorTool>());
    m_toolManager->registerTool(std::make_unique<RotateTool>());
    m_toolManager->registerTool(std::make_unique<ScaleTool>());
    m_toolManager->registerTool(std::make_unique<PasteTool>(&m_drafting->clipboard()));
    m_toolManager->registerTool(std::make_unique<LinearDimensionTool>());
    m_toolManager->registerTool(
        std::make_unique<ChainDimensionTool>(ChainDimensionTool::Mode::Continue));
    m_toolManager->registerTool(
        std::make_unique<ChainDimensionTool>(ChainDimensionTool::Mode::Baseline));
    m_toolManager->registerTool(std::make_unique<RadialDimensionTool>());
    m_toolManager->registerTool(std::make_unique<AngularDimensionTool>());
    m_toolManager->registerTool(std::make_unique<LeaderTool>());
    m_toolManager->registerTool(std::make_unique<ConstraintTool>());
    m_toolManager->registerTool(std::make_unique<TextTool>());
    m_toolManager->registerTool(std::make_unique<SplineTool>());
    m_toolManager->registerTool(std::make_unique<HatchTool>());
    m_toolManager->registerTool(std::make_unique<EllipseTool>());
    m_toolManager->registerTool(std::make_unique<PolygonTool>());
    m_toolManager->registerTool(std::make_unique<MatchPropertiesTool>());
    m_toolManager->registerTool(std::make_unique<MeasureDistanceTool>());
    m_toolManager->registerTool(std::make_unique<MeasureAngleTool>());
    m_toolManager->registerTool(std::make_unique<MeasureAreaTool>());
}

// ---------------------------------------------------------------------------
// Document tabs
// ---------------------------------------------------------------------------

MainWindow::DocTab* MainWindow::activeTab() {
    int index = m_tabBar->currentIndex();
    if (index < 0 || index >= static_cast<int>(m_tabs.size())) return nullptr;
    return &m_tabs[static_cast<size_t>(index)];
}

QString MainWindow::tabTitleForPath(const std::string& path, const QString& fallback) const {
    if (path.empty()) return fallback;
    // Paths are UTF-8; std::filesystem::path::string() would go through the
    // Windows code page and throw on characters it cannot represent.
    return QFileInfo(QString::fromStdString(path)).fileName();
}

int MainWindow::addDocumentTab(std::shared_ptr<doc::Document> document,
                               std::shared_ptr<doc::AssemblyDocument> assembly,
                               const QString& title, bool behind) {
    watchDocument(document);
    document->undoStack().setLimit(static_cast<std::size_t>(Preferences::current().undoLimit));
    // An assembly's backing document shows its unit: the view's tools ask it.
    if (assembly) document->setLengthUnit(assembly->lengthUnit());
    DocTab tab{std::move(document), std::move(assembly), title, m_nextRecoveryKey++};
    if (!tab.assembly && tab.document->needsBuild()) {
        // A part come in unbuilt (opened, recovered): how long its model
        // takes to build is not known, so Auto builds it on a worker, and a
        // large part does not freeze the window as it opens.
        tab.lastBuildMs = kBuildTimeUnknown;
        tab.modelStale = true;
    }
    m_tabs.push_back(std::move(tab));
    int index = m_tabBar->addTab(title);
    nameCloseButton(*m_tabBar, index);
    if (behind) {
        // Not shown, so not refreshed as the active tab is: its title says
        // it is unsaved all the same.
        refreshModifiedIndicators();
    } else {
        m_tabBar->setCurrentIndex(index);  // triggers onTabChanged
    }
    return index;
}

void MainWindow::activateTabDocument() {
    DocTab* tab = activeTab();
    if (!tab) return;

    // Abort any in-flight tool interaction: tools may hold entity references
    // (copy buffers, first-click state) from the previous document.
    if (m_viewport->activeTool()) {
        m_viewport->activeTool()->cancel();
    }

    // A motion study's positions are of the assembly it studied.
    if (m_assemblies) m_assemblies->closeMotion();

    m_document = tab->document;
    m_assembly = tab->assembly;

    m_viewport->setActiveSketch(nullptr);
    m_viewport->setDocument(m_document.get());
    m_viewport->setActiveSketch(m_document->editedSketch().get());
    for (QAction* action : {m_finishSketchAction, m_projectEdgesAction, m_constructionAction}) {
        if (action) action->setEnabled(m_document->editedSketch() != nullptr);
    }
    if (tab->modelStale) {
        rebuildFeatureTree();
    } else {
        rebuildScene();
    }
    refreshAllPanels();
    updateWindowTitle();
    if (m_aiPanel) {
        if (m_assembly) {
            // Its tab's document carries its undo steps.
            m_aiPanel->setAssembly(m_document, m_assembly, documents(), tab->title);
        } else if (m_drawings && m_drawings->isSheet(m_document.get())) {
            // A sheet keeps its views and annotations, not features: the
            // sheet tools take the part tools' place.
            m_aiPanel->setSheet(m_document, tab->title);
        } else {
            m_aiPanel->setDocument(m_document, tab->title);
        }
    }
    // A sheet is paper, seen from above.
    if (m_drawings && m_drawings->isSheet(m_document.get())) m_drawings->shown(*m_document);
}

void MainWindow::addTab(std::shared_ptr<doc::Document> document, const QString& title) {
    addDocumentTab(std::move(document), nullptr, title);
}

void MainWindow::addTabBehind(std::shared_ptr<doc::Document> document, const QString& title) {
    addDocumentTab(std::move(document), nullptr, title, true);
}

ai::DrawingMade MainWindow::makeDrawingForAssistant(const ai::DrawingRequest& request) {
    ai::DrawingMade made;
    if (!m_drawings) {
        made.error = "Drawing sheets are not available in this window.";
        return made;
    }
    io::DrawingDocumentSpec spec;
    spec.partPath = request.source;
    if (const auto paper = paperSizeNamed(request.paper)) spec.sheet.size = *paper;
    spec.sheet.orientation =
        request.portrait ? model::Orientation::Portrait : model::Orientation::Landscape;
    spec.scale = request.scale;
    model::TitleBlock& block = spec.titleBlock;
    block.title = request.title;
    block.partNumber = request.partNumber;
    if (!request.revision.empty()) block.revision = request.revision;
    block.drawnBy = request.drawnBy;
    block.date = request.date;
    block.material = request.material;
    block.company = request.company;

    QString tab;
    model::Drawing drawing;
    std::string error;
    if (!m_drawings->newDrawing(std::move(spec), true, &tab, &drawing, &error)) {
        made.error = "The drawing could not be made: " + error;
        return made;
    }
    made.tab = tab.toStdString();
    static const char* const kViewNames[] = {"front", "top", "right", "isometric"};
    for (const model::DrawingView& view : drawing.views) {
        if (view.role != model::ViewRole::Projection) continue;
        if (made.scale.empty()) made.scale = model::DrawingGenerator::scaleName(view.scale);
        const auto kind = static_cast<std::size_t>(view.kind);
        if (kind < std::size(kViewNames)) made.views.emplace_back(kViewNames[kind]);
    }
    return made;
}

QString MainWindow::currentTitle() {
    const DocTab* tab = activeTab();
    return tab ? tab->title : QString();
}

void MainWindow::refreshPanels() {
    refreshAllPanels();
    m_viewport->update();
}

void MainWindow::backgroundWorkChanged() {
    // A STEP assembly's parts are counted as they are written.
    if (m_exchange && m_exchange->busy()) {
        m_rebuildPoll->start();
    } else if (!m_rebuildJob) {
        m_rebuildPoll->stop();
    }
    updateBusyIndicator();
}

void MainWindow::runTool(std::unique_ptr<Tool> tool) {
    // The viewport lets go of a tool of the same name before it is replaced.
    m_viewport->setActiveTool(nullptr);
    const std::string name = tool->name();
    m_toolManager->registerTool(std::move(tool));
    activateTool(name);
}

void MainWindow::endTool() {
    onSelectTool();
}

void MainWindow::refreshUsersOf(const std::string& path, bool report) {
    m_assemblies->refreshComponentsOf(path, report);
    m_drawings->refreshDrawingsOf(path);
}

void MainWindow::onTabChanged(int /*index*/) {
    activateTabDocument();
}

void MainWindow::onTabCloseRequested(int index) {
    if (index < 0 || index >= static_cast<int>(m_tabs.size())) return;

    if (!maybeSaveTab(index)) return;

    DocTab tab = m_tabs[static_cast<size_t>(index)];
    tab.document->setChangeCallback(nullptr);
    forgetSnapshot(tab);

    if (tab.assembly) {
        m_docManager.closeAssembly(tab.assembly);
        m_docManager.closeDocument(tab.document);  // backing document
    } else {
        m_docManager.closeDocument(tab.document);
    }
    m_tabs.erase(m_tabs.begin() + index);
    m_tabBar->removeTab(index);

    // Never leave the window without a document.
    if (m_tabs.empty()) {
        auto document = m_docManager.newDocument(doc::DocumentType::Drawing);
        addDocumentTab(std::move(document), nullptr, tr("Drawing 1"));
    } else {
        activateTabDocument();
    }
    // A part closed with its edits discarded: components that shared its
    // document, or its model's mesh, had them. They show its file again.
    if (!tab.assembly && tab.document->isDirty() && !tab.document->filePath().empty()) {
        refreshUsersOf(tab.document->filePath());
    }
}

void MainWindow::rebuildScene() {
    // What was clicked may not be there any more: the model is built anew.
    m_viewport->setModelHover(std::nullopt);
    m_viewport->clearModelSelection();
    m_viewport->sceneGraph().clear();
    // The assembly tree lists what the assembly now holds.
    m_assemblyTreePanel->refresh(m_assembly.get());

    if (m_assembly) {
        const std::string asmDir =
            m_assembly->filePath().empty()
                ? std::string()
                : std::filesystem::path(m_assembly->filePath()).parent_path().string();
        for (auto& comp : m_assembly->components()) {
            if (comp.suppressed) continue;
            if (!comp.cachedMesh) {
                m_docManager.resolveComponent(comp, doc::ComponentState::Lightweight, asmDir);
            }
            if (!comp.cachedMesh) continue;
            auto node =
                std::make_shared<render::SceneNode>(comp.name.empty() ? "Component" : comp.name);
            // One mesh for every instance of a part; a mirrored one's own
            // mirror of it (Phase 162).
            node->shareMesh(comp.mesh());
            // Where it is drawn: moved by the exploded view shown (Phase 161).
            node->setLocalTransform(m_assembly->displayTransform(comp));
            node->setOwnerId(comp.id);  // a click on it names the component
            node->setMaterial(render::Material{math::Vec3{0.62, 0.68, 0.75}, 0.15f, 0.5f, 32.0f});
            m_viewport->sceneGraph().addNode(node);
        }
    } else if (m_document->featureTree().featureCount() > 0) {
        // Build only a model that has not been built: a failed build keeps
        // its partial solid (or none), and building it again here, on the
        // GUI thread, would only fail again. Nor one a worker is building.
        const bool building = m_rebuildJob != nullptr && m_rebuildDocument == m_document;
        if (!m_document->solid() && m_document->needsBuild() && !building) {
            const std::size_t before = m_document->leftOut().size();
            m_document->rebuildModel();
            noteBuildLeftOut(*m_document, before);
        }
        if (m_document->solid()) {
            DocTab* tab = activeTab();
            if (tab != nullptr && tab->document != m_document) tab = nullptr;
            // An exact part is drawn with the mesh its build made, as it is;
            // any other part's faceted solid is meshed here once a build.
            std::shared_ptr<const geo::MeshData> mesh = m_document->exactMesh();
            const bool meshed =
                tab != nullptr && tab->mesh && tab->meshBuild == m_document->builds();
            if (!mesh && meshed) {
                mesh = tab->mesh;
            } else if (!mesh) {
                mesh = std::make_shared<const geo::MeshData>(
                    model::SolidTessellator::tessellate(*m_document->solid()));
                ++m_tessellations;
                if (tab != nullptr) {
                    tab->mesh = mesh;
                    tab->meshBuild = m_document->builds();
                }
            }
            auto node = std::make_shared<render::SceneNode>("FeatureTree Result");
            node->shareMesh(mesh);  // the build's or the tab's, not a copy
            // While a sketch is edited the view works in its frame.
            if (const auto& sketch = m_document->editedSketch()) {
                node->setLocalTransform(sketch->plane().worldToLocalMatrix());
            }
            node->setMaterial(render::Material{math::Vec3{0.55, 0.75, 0.85}, 0.15f, 0.5f, 32.0f});
            m_viewport->sceneGraph().addNode(node);
        }
    }
    updateExactNote();

    m_viewport->update();
}

std::uint64_t MainWindow::tessellations() const {
    return m_tessellations + (m_exchange ? m_exchange->tessellations() : 0);
}

QString MainWindow::exactNoteText(doc::ExactNoteKind kind) {
    switch (kind) {
        case doc::ExactNoteKind::ShownFromFacets:
            return tr("Shown from facets");
        case doc::ExactNoteKind::NotChecked:
            return tr("Exact form not checked");
        case doc::ExactNoteKind::Disagrees:
            return tr("Exact form disagrees with its facets");
        case doc::ExactNoteKind::ImportedInFlatFaces:
            return tr("Imported in flat faces");
        case doc::ExactNoteKind::None:
            break;
    }
    return {};
}

void MainWindow::updateExactNote() {
    const doc::ExactNoteKind kind =
        m_assembly ? doc::ExactNoteKind::None : m_document->exactNoteKind();
    if (kind == doc::ExactNoteKind::None) {
        m_exactNote->hide();
        return;
    }
    m_exactNote->setText(exactNoteText(kind));
    m_exactNote->setToolTip(QString::fromStdString(m_document->exactNote()));
    m_exactNote->show();
}

void MainWindow::showFeatures() {
    m_featureTreePanel->clearFailures();
    m_featureTreePanel->refresh(m_document->featureTree());
    m_featureTreePanel->setConfigurations(m_document->configurations().configurationNames(),
                                          m_document->configurations().active());
    refreshSketchList();
    // What the last build said of them.
    const doc::FeatureTree& tree = m_document->featureTree();
    for (std::size_t i = 0; i < tree.featureCount(); ++i) {
        const std::size_t followed = m_document->edgesFollowed(tree.feature(i)->featureID());
        if (followed > 0) m_featureTreePanel->markFollowed(static_cast<int>(i), followed);
    }
    if (m_document->failedFeatureIndex() >= 0) {
        m_featureTreePanel->markFailed(m_document->failedFeatureIndex(),
                                       m_document->lastBuildMessage());
    }
}

void MainWindow::refreshAllPanels() {
    m_viewport->selectionManager().clearSelection();
    m_layerPanel->refresh();
    m_propertyPanel->refreshLayerList();
    onSelectionChanged();

    m_assemblyTreePanel->refresh(m_assembly.get());
    // The tab that fits the document in front.
    if (m_assembly) {
        m_assemblyTreePanel->raise();
    } else {
        m_featureTreePanel->raise();
    }
    showFeatures();
}

void MainWindow::updateWindowTitle() {
    const std::string& path = m_assembly ? m_assembly->filePath() : m_document->filePath();
    // "[*]" is where Qt shows the modified marker (setWindowModified).
    if (path.empty()) {
        setWindowTitle("Horizon CAD[*]");
    } else {
        setWindowTitle(QString("Horizon CAD - %1[*]").arg(QString::fromStdString(path)));
    }
    if (DocTab* tab = activeTab()) {
        tab->title = tabTitleForPath(path, tab->title);
    }
    refreshModifiedIndicators();
}

bool MainWindow::isTabReadInPart(const DocTab& tab) {
    return tab.assembly ? tab.assembly->readInPart() : tab.document->readInPart();
}

bool MainWindow::isTabModified(const DocTab& tab) const {
    // An assembly's edits are commands on its tab's (backing) document; the
    // assembly's own flag covers changes made outside them (a recovery).
    const bool edited = tab.document->isDirty();
    return tab.assembly ? tab.assembly->isDirty() || edited : edited;
}

void MainWindow::refreshModifiedIndicators() {
    for (size_t i = 0; i < m_tabs.size(); ++i) {
        const DocTab& tab = m_tabs[i];
        QString text = tab.title;
        if (tab.recovered) text += tr(" (recovered)");
        if (isTabReadInPart(tab)) text += tr(" (incomplete)");
        if (isTabModified(tab)) text += QStringLiteral(" *");
        const int index = static_cast<int>(i);
        if (index < m_tabBar->count() && m_tabBar->tabText(index) != text) {
            m_tabBar->setTabText(index, text);
            nameCloseButton(*m_tabBar, index);
        }
    }
    const DocTab* active = activeTab();
    setWindowModified(active != nullptr && isTabModified(*active));
}

bool MainWindow::maybeSaveTab(int index) {
    if (index < 0 || index >= static_cast<int>(m_tabs.size())) return true;
    if (!isTabModified(m_tabs[static_cast<size_t>(index)])) return true;

    // Show the document being asked about; Save acts on the active tab.
    m_tabBar->setCurrentIndex(index);

    QMessageBox box(QMessageBox::Warning, tr("Unsaved Changes"),
                    tr("\"%1\" has unsaved changes.").arg(m_tabs[static_cast<size_t>(index)].title),
                    QMessageBox::Save | QMessageBox::Discard | QMessageBox::Cancel, this);
    box.setInformativeText(tr("Do you want to save them before closing?"));
    box.setDefaultButton(QMessageBox::Save);
    box.setEscapeButton(QMessageBox::Cancel);
    switch (box.exec()) {
        case QMessageBox::Save:
            return saveActiveDocument();
        case QMessageBox::Discard:
            return true;
        default:
            return false;
    }
}

void MainWindow::watchDocument(const std::shared_ptr<doc::Document>& document) {
    // Keep the modified markers current however the document changes: undo
    // stack pushes, undo/redo, and explicit setDirty() from tools.
    document->setChangeCallback([this, changed = document.get()] {
        for (DocTab& tab : m_tabs) {
            if (tab.document.get() == changed) tab.snapshotStale = true;
        }
        refreshModifiedIndicators();
        if (changed == m_document.get()) {
            syncSketchView();
            if (m_aiPanel) m_aiPanel->refreshState();
        }
    });
}

void MainWindow::forgetSnapshot(DocTab& tab) {
    m_recovery->remove(tab.recoveryKey);
    tab.snapshotStale = true;
    tab.recovered = false;  // saved (or closed): it is an ordinary document again
    tab.recoveries = 0;
}

void MainWindow::showAutosaveState(const QString& failure) {
    if (!m_autosaveTimer->isActive()) {
        m_autosaveWarning->hide();  // turned off in the preferences
        return;
    }
    if (!m_recovery->isActive()) {
        m_autosaveWarning->setText(tr("Autosave off"));
        m_autosaveWarning->setToolTip(
            tr("Unsaved changes cannot be recovered after a crash: autosave could not start "
               "(%1).")
                .arg(m_recovery->problem()));
        m_autosaveWarning->show();
    } else if (!failure.isEmpty()) {
        if (m_autosaveWarning->isHidden()) {
            statusBar()->showMessage(tr("Autosave failed: %1").arg(failure), 15000);
        }
        m_autosaveWarning->setText(tr("Autosave failed"));
        m_autosaveWarning->setToolTip(
            tr("The last autosave could not be written (%1), so recent changes cannot be "
               "recovered after a crash. Save your work.")
                .arg(failure));
        m_autosaveWarning->show();
    } else {
        m_autosaveWarning->hide();
    }
}

void MainWindow::autosave() {
    QString failure;
    for (DocTab& tab : m_tabs) {
        if (!isTabModified(tab)) {
            m_recovery->remove(tab.recoveryKey);
            continue;
        }
        // An assembly's edits do not come through the document callback, so
        // a modified assembly is simply written each time.
        if (!tab.snapshotStale && !tab.assembly) continue;
        const std::string& path =
            tab.assembly ? tab.assembly->filePath() : tab.document->filePath();
        const bool written =
            tab.assembly ? m_recovery->snapshot(tab.recoveryKey, *tab.assembly, tab.title,
                                                QString::fromStdString(path), tab.recoveries)
                         : m_recovery->snapshot(tab.recoveryKey, *tab.document, tab.title,
                                                QString::fromStdString(path), tab.recoveries);
        if (written) {
            tab.snapshotStale = false;
        } else if (failure.isEmpty()) {
            failure = m_recovery->problem();
        }
    }
    showAutosaveState(failure);
}

void MainWindow::offerCrashReports() {
    for (const QString& path : crash::pendingReports(crash::reportDirectory())) {
        const QString report = crash::readReport(path);
        QMessageBox box(this);
        box.setIcon(QMessageBox::Warning);
        box.setWindowTitle(tr("Horizon CAD Stopped"));
        box.setText(
            tr("Horizon CAD stopped unexpectedly last time. A report of what happened "
               "was kept on this computer; nothing has been sent."));
        box.setInformativeText(
            tr("To report the problem, save the report and attach it to an "
               "issue. Documents that had unsaved changes, if any, are offered "
               "next, from their autosaved copies."));
        box.setDetailedText(report);
        QPushButton* save = box.addButton(tr("Save Report..."), QMessageBox::ActionRole);
        QPushButton* discard = box.addButton(tr("Delete Report"), QMessageBox::DestructiveRole);
        box.addButton(QMessageBox::Close);
        box.exec();
        if (box.clickedButton() == discard) {
            QFile::remove(path.chopped(4) + QStringLiteral(".dmp"));  // Windows' minidump
            if (!QFile::remove(path)) {
                spdlog::warn("Could not delete the crash report {}", path.toStdString());
            }
            continue;
        }
        if (box.clickedButton() == save) {
            const QString to = QFileDialog::getSaveFileName(
                this, tr("Save Crash Report"), QFileInfo(path).fileName(), tr("Text (*.txt)"));
            QFile out(to);
            if (!to.isEmpty() && out.open(QIODevice::WriteOnly | QIODevice::Truncate)) {
                out.write(report.toUtf8());
            }
        }
        // Kept, and not offered again (deleted, if it cannot be marked).
        if (!crash::markShown(path)) {
            spdlog::warn("Could not mark the crash report {} shown; it will be offered again",
                         path.toStdString());
        }
    }
    crash::prune(crash::reportDirectory());
}

namespace {

/// What a document recovered from @p entry lacks: what its file's read
/// left out, then what its snapshot's read did (@p unread).
std::vector<std::string> recoveredLeftOut(const RecoveryManager::Entry& entry,
                                          const std::vector<std::string>& unread) {
    std::vector<std::string> leftOut = entry.leftOut;
    leftOut.insert(leftOut.end(), unread.begin(), unread.end());
    return leftOut;
}

}  // namespace

void MainWindow::offerRecovery() {
    const std::vector<RecoveryManager::Entry> orphans = m_recovery->claimOrphans();
    if (orphans.empty()) return;

    QString list;
    QStringList again;
    for (const auto& entry : orphans) {
        list += QStringLiteral("\n  \u2022 %1 (%2)")
                    .arg(entry.title,
                         QLocale().toString(entry.savedAt.toLocalTime(), QLocale::ShortFormat));
        if (entry.recoveries > 0) again << entry.title;
    }
    QMessageBox box(QMessageBox::Warning, tr("Recover Documents"),
                    tr("Horizon CAD did not shut down properly. These documents had unsaved "
                       "changes and can be recovered:%1")
                        .arg(list),
                    QMessageBox::Yes | QMessageBox::Discard | QMessageBox::Cancel, this);
    box.button(QMessageBox::Yes)->setText(tr("Recover"));
    box.button(QMessageBox::Cancel)->setText(tr("Later"));
    if (again.isEmpty()) {
        box.setDefaultButton(QMessageBox::Yes);
    } else {
        // Recovered before, and Horizon CAD stopped again: opening one of
        // them may be what stops it. Recover stays there, but it is not the
        // default, so pressing Enter at every start does not repeat it.
        box.setInformativeText(
            tr("Horizon CAD stopped again after these were last recovered: %1. Opening them may "
               "be what stops it. Save your other work before recovering them, or choose Later "
               "to keep them for now.")
                .arg(again.join(QStringLiteral(", "))));
        box.setDefaultButton(QMessageBox::Cancel);
    }
    box.setEscapeButton(QMessageBox::Cancel);
    const int choice = box.exec();
    if (choice == QMessageBox::Cancel) return;  // kept for the next start
    if (choice == QMessageBox::Discard) {
        m_recovery->discardClaimedOrphans();
        return;
    }

    // Counted before anything is opened: if opening one stops the
    // application, the next start knows.
    m_recovery->noteRecoveryAttempt();

    QStringList failed;
    for (const auto& entry : orphans) {
        const std::string snapshot = entry.snapshotPath.toStdString();
        std::string error;
        if (entry.type == QStringLiteral("hzasm")) {
            auto assembly = m_docManager.newAssembly();
            if (!io::NativeFormat::loadAssembly(snapshot, *assembly, &error)) {
                m_docManager.closeAssembly(assembly);
                failed << QStringLiteral("%1: %2").arg(entry.title, QString::fromStdString(error));
                continue;
            }
            assembly->setFilePath(entry.originalPath.toStdString());
            assembly->setDirty(true);
            // Still not saved over the file it was read from in part; and
            // what the snapshot itself could not give back, said.
            const std::vector<std::string> unread = assembly->leftOut();
            assembly->setLeftOut(recoveredLeftOut(entry, unread));
            if (!unread.empty()) reportLeftOut(entry.title, unread);
            m_assemblies->solveAssemblyMates(*assembly);
            auto backing = m_docManager.newDocument(doc::DocumentType::Assembly);
            addDocumentTab(std::move(backing), std::move(assembly), entry.title);
            m_tabs.back().recovered = true;
            m_tabs.back().recoveries = entry.recoveries + 1;
        } else {
            auto document = m_docManager.newDocument(entry.type == QStringLiteral("hzpart")
                                                         ? doc::DocumentType::Part
                                                         : doc::DocumentType::Drawing);
            if (!io::NativeFormat::load(snapshot, *document, &error)) {
                m_docManager.closeDocument(document);
                failed << QStringLiteral("%1: %2").arg(entry.title, QString::fromStdString(error));
                continue;
            }
            // Saving writes back where the document came from; until then it
            // is modified, and autosaved again under this session.
            document->setFilePath(entry.originalPath.toStdString());
            document->setDirty(true);
            const std::vector<std::string> unread = document->leftOut();
            document->setLeftOut(recoveredLeftOut(entry, unread));
            if (!unread.empty()) reportLeftOut(entry.title, unread);
            addDocumentTab(std::move(document), nullptr, entry.title);
            m_tabs.back().recovered = true;
            m_tabs.back().recoveries = entry.recoveries + 1;
        }
    }
    refreshModifiedIndicators();
    // Into this session's snapshots before the old ones go: a crash from
    // here on still finds them, counted.
    autosave();
    m_recovery->discardClaimedOrphans();
    if (!failed.isEmpty()) {
        spdlog::error("Recovery failed for: {}", failed.join("; ").toStdString());
        QMessageBox::warning(
            this, tr("Recover Documents"),
            tr("These documents could not be recovered:\n%1").arg(failed.join('\n')));
    }
}

void MainWindow::closeEvent(QCloseEvent* event) {
    for (int i = 0; i < static_cast<int>(m_tabs.size()); ++i) {
        if (!maybeSaveTab(i)) {
            event->ignore();
            return;
        }
    }
    saveWindowLayout();
    event->accept();
}

// ---------------------------------------------------------------------------
// Slots -- File
// ---------------------------------------------------------------------------

void MainWindow::onNewFile() {
    auto document = m_docManager.newDocument(doc::DocumentType::Drawing);
    addDocumentTab(std::move(document), nullptr, tr("Drawing %1").arg(m_tabs.size() + 1));
}

void MainWindow::onNewPart() {
    auto document = m_docManager.newDocument(doc::DocumentType::Part);
    addDocumentTab(std::move(document), nullptr, tr("Part %1").arg(m_tabs.size() + 1));
}

void MainWindow::onNewAssembly() {
    auto assembly = m_docManager.newAssembly();
    // Assemblies still need a backing Document for the shared viewport.
    auto backing = m_docManager.newDocument(doc::DocumentType::Assembly);
    addDocumentTab(std::move(backing), std::move(assembly),
                   tr("Assembly %1").arg(m_tabs.size() + 1));
}

void MainWindow::applyPreferences(const Preferences& prefs) {
    m_viewport->setDraftingAids(DraftingAids{prefs.objectSnap, prefs.gridSnap, prefs.ortho,
                                             prefs.polarTracking, prefs.polarAngle});
    const std::pair<QAction*, bool> aids[] = {
        {m_actObjectSnap, prefs.objectSnap},
        {m_actGridSnap, prefs.gridSnap},
        {m_actOrtho, prefs.ortho},
        {m_actPolar, prefs.polarTracking},
    };
    for (const auto& [act, on] : aids) {
        const QSignalBlocker quiet(act);
        act->setChecked(on);
    }
    m_autosaveTimer->stop();
    if (prefs.autosaveSeconds > 0) m_autosaveTimer->start(prefs.autosaveSeconds * 1000);
    // As the last write left it: a failure still stands until a write works.
    showAutosaveState(m_recovery->problem());
    m_viewport->snapEngine().setGridSpacing(prefs.gridSpacing);
    m_viewport->setSnapPixels(prefs.snapPixels);
    m_docManager.setNewDocumentUnit(prefs.newDocumentUnit());
    for (const DocTab& tab : m_tabs) {
        tab.document->undoStack().setLimit(static_cast<std::size_t>(prefs.undoLimit));
    }
}

void MainWindow::onPreferences() {
    const QString translations =
        QDir(Application::shippedFilesDirectory()).filePath(QStringLiteral("translations"));
    PreferencesDialog dialog(Preferences::current(), LocaleManager::availableLocales(translations),
                             this);
    if (dialog.exec() != QDialog::Accepted) return;
    const Preferences prefs = dialog.preferences();
    prefs.save();
    applyPreferences(prefs);
}

void MainWindow::onDocumentUnits() {
    // Each unit by its name and symbol, in the order they are offered.
    const auto nameOf = &lengthUnitName;
    QStringList names;
    int current = 0;
    for (std::size_t k = 0; k < math::kLengthUnits.size(); ++k) {
        names << nameOf(math::kLengthUnits[k]);
        if (math::kLengthUnits[k] == m_document->lengthUnit()) current = static_cast<int>(k);
    }
    FeatureForm form(this, tr("Document Units"), m_document->lengthUnit());
    QComboBox* unit = form.choice(QStringLiteral("unit"), tr("Lengths in:"), names);
    unit->setCurrentIndex(current);
    auto* note = new QLabel(tr("The model is kept in millimetres: its unit changes only how its "
                               "lengths are shown and typed, and is saved with it."),
                            &form.dialog());
    note->setWordWrap(true);
    form.dialog().layout()->addWidget(note);
    if (!form.exec()) return;
    const math::LengthUnit chosen =
        math::kLengthUnits[static_cast<std::size_t>(std::max(unit->currentIndex(), 0))];
    if (chosen == m_document->lengthUnit()) return;
    m_document->undoStack().push(
        std::make_unique<doc::SetLengthUnitCommand>(*m_document, chosen, m_assembly.get()));
    refreshAllPanels();
    m_viewport->update();
    m_statusPrompt->setText(tr("Lengths are in %1.").arg(nameOf(chosen).toLower()));
}

void MainWindow::onVariables() {
    if (m_assembly) {
        statusBar()->showMessage(tr("Variables belong to a part or a drawing, not an assembly"));
        return;
    }
    const auto before = m_document->parameterRegistry().definitions();
    VariablesDialog dialog(before, m_document->lengthUnit(), this);
    dialog.setConfigurations(m_document->configurations());
    if (dialog.exec() != QDialog::Accepted) return;
    auto after = dialog.definitions();
    if (after == before) return;
    const auto count = static_cast<int>(after.size());
    m_document->undoStack().push(
        std::make_unique<doc::SetVariablesCommand>(*m_document, std::move(after)));
    // Features whose sizes are expressions of them are built again.
    rebuildFeatureTree();
    m_statusPrompt->setText(tr("%n variable(s).", "", count));
}

void MainWindow::onConfigurations() {
    if (m_assembly) {
        statusBar()->showMessage(tr("Configurations belong to a part, not an assembly"));
        return;
    }
    const doc::ConfigurationTable& before = m_document->configurations();
    ConfigurationsDialog dialog(before, m_document->parameterRegistry().definitions(), this);
    if (dialog.exec() != QDialog::Accepted) return;
    doc::ConfigurationTable after = dialog.table();
    if (after == before) return;
    const auto count = static_cast<int>(after.size());
    m_document->undoStack().push(
        std::make_unique<doc::SetConfigurationsCommand>(*m_document, std::move(after)));
    rebuildFeatureTree();
    m_statusPrompt->setText(tr("%n configuration(s).", "", count));
}

void MainWindow::onConfigurationChosen(const QString& name) {
    doc::ConfigurationTable table = m_document->configurations();
    if (!table.setActive(name.toStdString()) || table == m_document->configurations()) return;
    m_document->undoStack().push(std::make_unique<doc::SetConfigurationsCommand>(
        *m_document, std::move(table), "Configuration"));
    rebuildFeatureTree();
    m_statusPrompt->setText(name.isEmpty() ? tr("Built with its own variables.")
                                           : tr("Built as %1.").arg(name));
}

void MainWindow::onUserGuide() {
    if (m_help == nullptr) {
        m_help = new HelpWindow(this);
        m_help->setAttribute(Qt::WA_DeleteOnClose);
    }
    m_help->showPage(helpPageForContext());
    m_help->show();
    m_help->raise();
    m_help->activateWindow();
}

void MainWindow::onGettingStarted() {
    if (m_tour != nullptr) return;  // already shown
    const auto step = [](QWidget* target, const QString& title, const QString& text) {
        return GettingStartedTour::Step{target, title, text};
    };
    m_tour = new GettingStartedTour(
        this,
        {step(m_ribbonBar, tr("The ribbon"),
              tr("Commands, by tab: Draw and Modify for 2D geometry, 3D for parts, and "
                 "Annotate, Constrain and Block. The menus above hold the same commands, "
                 "and more.")),
         step(m_featureTreePanel, tr("The feature tree"),
              tr("A part's features, in the order they are built. Double-click one to change "
                 "it; right-click to suppress it or roll back to it. The Assembly tab beside "
                 "it lists an assembly's components and mates.")),
         step(m_viewport, tr("The view"),
              tr("Drag with the middle mouse button to orbit, and with Shift held to pan; the "
                 "wheel zooms. Press F to see everything, and click the cube at the top right "
                 "to look along an axis.")),
         step(m_propertyPanel, tr("Properties"),
              tr("What is selected: its layer, colour and sizes, to see and change. Layers is "
                 "in the tab beside it.")),
         step(statusBar(), tr("The status bar"),
              tr("What the active tool is asking for, where the cursor is, and the drafting "
                 "aids: object snap, grid snap, ortho and polar tracking.")),
         // On macOS the menus are at the top of the screen, not the window.
         step(menuBar()->isNativeMenuBar() ? nullptr : menuBar(), tr("Finding your way"),
              tr("Press Ctrl+K and type to find any command. F1 opens the user guide at the "
                 "page for what you are doing, and File > Open Sample has parts, an assembly "
                 "and drawings to explore."))});
}

void MainWindow::offerTour() {
    QSettings settings;
    if (settings.value(QStringLiteral("help/tourOffered"), false).toBool()) return;
    settings.setValue(QStringLiteral("help/tourOffered"), true);
    onGettingStarted();
}

QString MainWindow::helpPageForContext() const {
    if (m_document == nullptr) return QStringLiteral("index.md");
    switch (m_document->type()) {
        case doc::DocumentType::Assembly:
            return QStringLiteral("assemblies.md");
        case doc::DocumentType::Part:
            return m_viewport->activeSketch() != nullptr ? QStringLiteral("sketches.md")
                                                         : QStringLiteral("parts.md");
        case doc::DocumentType::Drawing:
            break;
    }
    return QStringLiteral("drafting.md");
}

void MainWindow::onAbout() {
    const QString version = QString::fromLatin1(hz::version::kString);
#if defined(_MSC_VER)
    const QString compiler = QStringLiteral("MSVC %1").arg(_MSC_VER);
#elif defined(__clang__)
    const QString compiler = QStringLiteral("Clang %1").arg(QStringLiteral(__clang_version__));
#elif defined(__GNUC__)
    const QString compiler = QStringLiteral("GCC %1").arg(QStringLiteral(__VERSION__));
#else
    const QString compiler = tr("an unknown compiler");
#endif
    QMessageBox box(this);
    box.setObjectName(QStringLiteral("aboutDialog"));
    box.setWindowTitle(tr("About Horizon CAD"));
    box.setIconPixmap(windowIcon().pixmap(64, 64));
    box.setText(tr("<h3>Horizon CAD %1</h3><p>2D drafting and 3D parametric modelling.</p>")
                    .arg(version.toHtmlEscaped()));
    box.setInformativeText(
        tr("<p>Source revision %1, %2 build.<br>Built with %3 against Qt %4; running on Qt %5, "
           "%6.</p>"
           "<p>Copyright &copy; 2026 the Horizon CAD contributors.</p>"
           "<p>Horizon CAD is free software: you can redistribute it and/or modify it under the "
           "terms of the GNU General Public License, version 3 or (at your option) any later "
           "version. It comes with ABSOLUTELY NO WARRANTY. The full licence is in the LICENSE "
           "file distributed with Horizon CAD.</p>")
            .arg(QString::fromLatin1(hz::version::kRevision), QStringLiteral(HZ_BUILD_TYPE),
                 compiler.toHtmlEscaped(), QStringLiteral(QT_VERSION_STR), qVersion(),
                 QSysInfo::prettyProductName().toHtmlEscaped()));
    box.setStandardButtons(QMessageBox::Ok);
    box.exec();
}

void MainWindow::onOpenFile() {
    QString fileName = QFileDialog::getOpenFileName(
        this, tr("Open File"), QString(),
        tr("All Supported Files (*.hcad *.hzpart *.hzasm *.hzdwg *.dxf *.dwg);;"
           "Horizon CAD Drawings (*.hcad);;Horizon Parts (*.hzpart);;"
           "Horizon Assemblies (*.hzasm);;Horizon Drawing Sheets (*.hzdwg);;"
           "DXF Files (*.dxf);;DWG Files (*.dwg);;All Files (*)"));
    if (fileName.isEmpty()) return;
    openPath(fileName);
}

bool MainWindow::openPath(const QString& fileName) {
    const std::string path = fileName.toStdString();

    // If the file is already open, just focus its tab.
    for (size_t i = 0; i < m_tabs.size(); ++i) {
        const std::string& tabPath =
            m_tabs[i].assembly ? m_tabs[i].assembly->filePath() : m_tabs[i].document->filePath();
        std::error_code ec;
        if (!tabPath.empty() &&
            std::filesystem::equivalent(std::filesystem::path(tabPath), std::filesystem::path(path),
                                        ec) &&
            !ec) {
            m_tabBar->setCurrentIndex(static_cast<int>(i));
            RecentFiles::add(fileName);
            return true;
        }
    }

    if (fileName.endsWith(".hzdwg", Qt::CaseInsensitive)) {
        if (!m_drawings->open(fileName)) return false;
        RecentFiles::add(fileName);
        return true;
    }

    // What the loaders say is of the file they read last: none, when the
    // manager has the file already.
    m_lastLoadError.clear();
    m_lastLoadReport = {};

    if (fileName.endsWith(".hzasm", Qt::CaseInsensitive)) {
        auto assembly = m_docManager.openAssembly(path);
        if (!assembly) {
            reportFileError(tr("Could not open"), path, m_lastLoadError);
            return false;
        }
        // The manager dedups by canonical path — an existing instance means
        // some tab already shows this assembly; focus it instead of adding
        // a second tab aliasing the same object.
        for (size_t i = 0; i < m_tabs.size(); ++i) {
            if (m_tabs[i].assembly == assembly) {
                m_tabBar->setCurrentIndex(static_cast<int>(i));
                RecentFiles::add(fileName);
                return true;
            }
        }
        // What it left out, as it holds it, and an old one's mates that find nothing, kept
        // (DocumentManager::openAssembly; Ruling 52). Not the loaders' last report: that is of the
        // last part read to check those mates. An assembly's read approximates and converts
        // nothing.
        io::ImportReport report;
        report.skipped = assembly->leftOut();
        report.notApplied = assembly->unresolvedMates();
        const bool readInPart = assembly->readInPart();
        const std::shared_ptr<doc::AssemblyDocument> shown = assembly;
        // Saved assemblies come back positioned by their mates: modified, if
        // that moved anything, so the placing can be saved.
        if (m_assemblies->placeOnOpen(*assembly)) assembly->setDirty(true);
        auto backing = m_docManager.newDocument(doc::DocumentType::Assembly);
        addDocumentTab(std::move(backing), std::move(assembly),
                       tabTitleForPath(path, tr("Assembly")));
        // And what its components' parts, read to place, mate and draw them (by the tab's scene,
        // just built), left out: theirs, said, not the assembly's (the final review's A-I1).
        report.ofComponents = m_docManager.componentsLeftOut(*shown);
        showImportReport(QFileInfo(fileName).fileName(), report, readInPart);
        RecentFiles::add(fileName);
        return true;
    }

    // A large drawing or part is read on a worker, and the window stays free
    // while it is: reading one took seconds.
    const bool drawing = isDrawingFile(fileName);
    if (openOnWorker(fileName)) return startOpen(fileName, drawing);

    if (drawing) {
        auto document = m_docManager.newDocument(doc::DocumentType::Drawing);
        std::string error;
        io::ImportReport report;
        if (!DwgImport::loadDrawing(path, *document, &error, &report)) {
            m_docManager.closeDocument(document);
            reportFileError(tr("Could not open"), path, error);
            return false;
        }
        document->setFilePath(path);
        document->setDirty(false);
        showOpened(std::move(document), fileName, tr("Drawing"), std::move(report));
        return true;
    }

    // .hcad and .hzpart both load through NativeFormat (full document —
    // entities, sketches, feature tree, design variables).
    auto document = m_docManager.openPart(path);
    if (!document) {
        reportFileError(tr("Could not open"), path, m_lastLoadError);
        return false;
    }
    io::ImportReport report = m_lastLoadReport;
    // Read before, for an assembly's component: what was left out then.
    if (report.skipped.empty()) report.skipped = document->leftOut();
    showOpened(std::move(document), fileName, tr("Document"), std::move(report));
    return true;
}

void MainWindow::showOpened(std::shared_ptr<doc::Document> document, const QString& fileName,
                            const QString& fallbackTitle, io::ImportReport report) {
    // The manager dedups by canonical path: a document already open is
    // already in a tab, and that tab is shown.
    for (size_t i = 0; i < m_tabs.size(); ++i) {
        if (m_tabs[i].document == document) {
            m_tabBar->setCurrentIndex(static_cast<int>(i));
            RecentFiles::add(fileName);
            return;
        }
    }
    const bool readInPart = document->readInPart();
    // A migrated part's first build, its first exact one, starts as its tab is added, and may
    // leave out more (Document::applyBuild): what its reading left out is said with that, once
    // the build is applied.
    const bool awaitsBuild = document->firstBuildPending();
    const std::shared_ptr<doc::Document> opened = document;
    addDocumentTab(std::move(document), nullptr,
                   tabTitleForPath(fileName.toStdString(), fallbackTitle));
    DocTab* tab = nullptr;
    for (DocTab& t : m_tabs) {
        if (t.document == opened) tab = &t;
    }
    if (!awaitsBuild || tab == nullptr) {
        showImportReport(QFileInfo(fileName).fileName(), report, readInPart);
        RecentFiles::add(fileName);
        return;
    }
    HeldReport said{QFileInfo(fileName).fileName(), std::move(report)};
    // What a build applied as the tab was added (here, not on a worker) left out, after it. Taken
    // into a local of its own, which clang-tidy-15 sees checked (it lost the check through a
    // reference to a member reached by a pointer).
    std::optional<HeldReport> earlier = std::exchange(tab->heldReport, std::nullopt);
    if (earlier.has_value()) {
        const std::vector<std::string>& built = earlier.value().report.skipped;
        said.report.skipped.insert(said.report.skipped.end(), built.begin(), built.end());
    }
    tab->heldReport = std::move(said);
    RecentFiles::add(fileName);
    showHeldReports();
}

void MainWindow::noteBuildLeftOut(const doc::Document& document, std::size_t before) {
    const std::vector<std::string>& leftOut = document.leftOut();
    if (leftOut.size() <= before) return;
    for (DocTab& tab : m_tabs) {
        if (tab.document.get() != &document || tab.assembly) continue;
        const std::string& path = document.filePath();
        std::optional<HeldReport>& held = tab.heldReport;
        HeldReport said =
            held ? std::move(*held)
                 : HeldReport{path.empty() ? tab.title
                                           : QFileInfo(QString::fromStdString(path)).fileName(),
                              {}};
        said.report.skipped.insert(said.report.skipped.end(),
                                   leftOut.begin() + static_cast<std::ptrdiff_t>(before),
                                   leftOut.end());
        held = std::move(said);
        refreshModifiedIndicators();  // " (incomplete)"
        // Not here: a build is applied inside other work (a rebuild shown, a save).
        QMetaObject::invokeMethod(this, &MainWindow::showHeldReports, Qt::QueuedConnection);
        return;
    }
}

bool MainWindow::reportsHeld() const {
    return std::any_of(m_tabs.begin(), m_tabs.end(),
                       [](const DocTab& tab) { return tab.heldReport.has_value(); });
}

void MainWindow::showHeldReports() {
    for (DocTab& tab : m_tabs) {
        std::optional<HeldReport>& held = tab.heldReport;
        if (!held) continue;
        // Its first build still to come while a build runs (its own, or one it waits for):
        // said once that is applied (onRebuildFinished).
        if (tab.document->firstBuildPending() && m_rebuildJob != nullptr) continue;
        HeldReport said = std::move(*held);
        held.reset();
        const bool readInPart = tab.document->readInPart();
        showImportReport(said.file, said.report, readInPart);
        // The box's own event loop may have changed the tabs: the rest are said after it.
        if (reportsHeld()) {
            QMetaObject::invokeMethod(this, &MainWindow::showHeldReports, Qt::QueuedConnection);
        }
        return;
    }
}

MainWindow::FileOpen MainWindow::readFile(const std::string& path, bool drawing,
                                          const std::atomic<bool>* cancelled) {
    FileOpen open;
    auto document = std::make_shared<doc::Document>();
    bool read = false;
    if (drawing) {
        document->setType(doc::DocumentType::Drawing);
        read = DwgImport::loadDrawing(path, *document, &open.error, &open.report, cancelled);
    } else {
        read = io::NativeFormat::load(path, *document, &open.error, &open.report);
    }
    if (read) open.document = std::move(document);
    return open;
}

bool MainWindow::openOnWorker(const QString& fileName) const {
    // A DWG file is read by another program, which may take its time
    // whatever the file's size.
    return m_rebuildMode == RebuildMode::Always ||
           (m_rebuildMode == RebuildMode::Auto &&
            (DwgImport::isDwg(fileName) || QFileInfo(fileName).size() >= kWorkerImportBytes));
}

bool MainWindow::isDrawingFile(const QString& fileName) {
    return fileName.endsWith(".dxf", Qt::CaseInsensitive) || DwgImport::isDwg(fileName);
}

bool MainWindow::startOpen(const QString& fileName, bool drawing) {
    if (m_openTask) {
        statusBar()->showMessage(
            tr("%1 is still being opened").arg(QFileInfo(m_openFile).fileName()));
        return false;
    }
    m_openFile = fileName;
    m_openDrawing = drawing;
    const std::string path = fileName.toStdString();
    m_openTask = std::make_unique<BackgroundTask<FileOpen>>(
        [path, drawing](const std::atomic<bool>& cancelled) {
            return readFile(path, drawing, &cancelled);
        });
    m_openTask->start([this] {
        QMetaObject::invokeMethod(this, &MainWindow::onOpenFinished, Qt::QueuedConnection);
    });
    m_statusPrompt->setText(tr("Opening %1...").arg(QFileInfo(fileName).fileName()));
    updateBusyIndicator();
    return true;
}

void MainWindow::onOpenFinished() {
    if (!m_openTask || !m_openTask->finished()) return;
    const std::unique_ptr<BackgroundTask<FileOpen>> task = std::move(m_openTask);
    const QString fileName = std::exchange(m_openFile, QString());
    updateBusyIndicator();
    m_statusPrompt->setText(tr("Ready"));
    if (task->cancelled()) {
        statusBar()->showMessage(tr("Open cancelled"), 10000);
        return;
    }
    FileOpen open = task->take();
    if (!task->error().empty()) open.error = task->error();
    const std::string path = fileName.toStdString();
    if (!open.document) {
        reportFileError(tr("Could not open"), path, open.error);
        return;
    }
    std::shared_ptr<doc::Document> document;
    if (m_openDrawing) {
        open.document->setFilePath(path);
        open.document->setDirty(false);
        m_docManager.adoptDocument(open.document);
        document = std::move(open.document);
    } else {
        // Opened meanwhile, from another path to it: that one is shown.
        document = m_docManager.adoptPart(path, std::move(open.document));
    }
    showOpened(std::move(document), fileName, m_openDrawing ? tr("Drawing") : tr("Document"),
               std::move(open.report));
}

void MainWindow::openFiles(const QStringList& fileNames) {
    for (const QString& fileName : fileNames) openPath(fileName);
}

void MainWindow::rebuildRecentMenu() {
    m_recentMenu->clear();
    const QStringList files = RecentFiles::list();
    for (int i = 0; i < files.size(); ++i) {
        const QString& file = files[i];
        const QFileInfo info(file);
        // &1 to &9 are mnemonics; the tenth has none.
        const QString label =
            i < 9 ? tr("&%1 %2").arg(i + 1).arg(info.fileName()) : info.fileName();
        QAction* item = m_recentMenu->addAction(label);
        item->setToolTip(QDir::toNativeSeparators(file));
        item->setStatusTip(QDir::toNativeSeparators(file));
        connect(item, &QAction::triggered, this, [this, file] {
            if (!QFileInfo::exists(file)) {
                RecentFiles::remove(file);
                reportFileError(tr("Could not open"), file.toStdString(),
                                "the file no longer exists; it has been taken off the list");
                return;
            }
            openPath(file);
        });
    }
    if (files.isEmpty()) {
        m_recentMenu->addAction(tr("No Recent Files"))->setEnabled(false);
        return;
    }
    m_recentMenu->addSeparator();
    connect(m_recentMenu->addAction(tr("&Clear Recent Files")), &QAction::triggered, this,
            [] { RecentFiles::clear(); });
}

QString MainWindow::sampleDirectory() {
    QString forced = qEnvironmentVariable("HZ_SAMPLES_DIR");
    if (!forced.isEmpty()) return forced;
    return QDir(Application::shippedFilesDirectory()).filePath(QStringLiteral("samples"));
}

QString MainWindow::sampleCopiesDirectory() {
    QString forced = qEnvironmentVariable("HZ_SAMPLE_COPIES_DIR");
    if (!forced.isEmpty()) return forced;
    return QDir(QStandardPaths::writableLocation(QStandardPaths::DocumentsLocation))
        .filePath(QStringLiteral("Horizon CAD Samples"));
}

namespace {

/// The kinds of document a sample may be, by extension.
const QStringList kSampleFiles = {QStringLiteral("*.hcad"), QStringLiteral("*.hzpart"),
                                  QStringLiteral("*.hzasm"), QStringLiteral("*.hzdwg")};

}  // namespace

void MainWindow::rebuildSampleMenu() {
    m_sampleMenu->clear();
    const QStringList samples =
        QDir(sampleDirectory()).entryList(kSampleFiles, QDir::Files, QDir::Name);
    // Each by its name ("plate-and-pin.hzasm": "Plate and pin (assembly)"),
    // in the order of the names.
    std::vector<std::pair<QString, QString>> items;  // label, file
    for (const QString& file : samples) {
        QString name =
            QFileInfo(file).completeBaseName().replace(QLatin1Char('-'), QLatin1Char(' '));
        if (!name.isEmpty()) name[0] = name[0].toUpper();
        const QString suffix = QFileInfo(file).suffix();
        const QString kind = suffix == QLatin1String("hzpart")  ? tr("part")
                             : suffix == QLatin1String("hzasm") ? tr("assembly")
                             : suffix == QLatin1String("hzdwg") ? tr("drawing sheet")
                                                                : tr("2D drawing");
        items.emplace_back(tr("%1 (%2)").arg(name, kind), file);
    }
    std::sort(items.begin(), items.end(), [](const auto& a, const auto& b) {
        return QString::localeAwareCompare(a.first, b.first) < 0;
    });
    for (const auto& item : items) {
        const QString file = item.second;
        QAction* action = m_sampleMenu->addAction(item.first);
        action->setData(file);
        connect(action, &QAction::triggered, this, [this, file] { openSample(file); });
    }
    if (items.empty()) m_sampleMenu->addAction(tr("No Samples Installed"))->setEnabled(false);
}

bool MainWindow::openSample(const QString& fileName) {
    const QDir from(sampleDirectory());
    const QString copies = sampleCopiesDirectory();
    if (!QDir().mkpath(copies)) {
        reportFileError(tr("Could not open"), fileName.toStdString(),
                        "the folder for the samples, " + copies.toStdString() + ", cannot be made");
        return false;
    }
    const QDir to(copies);
    if (!from.exists(fileName)) {
        reportFileError(tr("Could not open"), fileName.toStdString(),
                        "it is not among the samples in " + from.path().toStdString());
        return false;
    }
    // All of them, as one may need another (an assembly its parts). One
    // already there stays: it may have been changed.
    for (const QString& file : from.entryList(kSampleFiles, QDir::Files)) {
        if (!to.exists(file) && !QFile::copy(from.filePath(file), to.filePath(file))) {
            reportFileError(tr("Could not open"), fileName.toStdString(),
                            "the sample " + file.toStdString() + " could not be copied to " +
                                copies.toStdString());
            return false;
        }
    }
    const QString copy = to.filePath(fileName);
    if (!openPath(copy)) return false;
    statusBar()->showMessage(tr("A copy of the sample, in %1: change it and save it as you like.")
                                 .arg(QDir::toNativeSeparators(copies)),
                             10000);
    return true;
}

void MainWindow::saveWindowLayout() const {
    QSettings settings;
    settings.setValue(QStringLiteral("window/geometry"), saveGeometry());
    settings.setValue(QStringLiteral("window/state"), saveState(kWindowStateVersion));
}

void MainWindow::restoreWindowLayout() {
    const QSettings settings;
    restoreGeometry(settings.value(QStringLiteral("window/geometry")).toByteArray());
    restoreState(settings.value(QStringLiteral("window/state")).toByteArray(), kWindowStateVersion);
}

bool MainWindow::saveActiveDocument() {
    DocTab* tab = activeTab();
    if (!tab) return false;

    // A document read from its file in part is not written over it: what it
    // left out would be lost there. Save asks where, as for a new one.
    if (m_assembly) {
        if (m_assembly->filePath().empty() || m_assembly->readInPart()) {
            onSaveFileAs();
            return !isTabModified(*tab) && !m_assembly->readInPart();
        }
        std::string error;
        if (io::NativeFormat::saveAssembly(m_assembly->filePath(), *m_assembly, &error)) {
            m_assembly->setDirty(false);
            m_document->setDirty(false);  // the undo stack's saved state
            m_docManager.noteSaved(m_assembly);
            forgetSnapshot(*tab);
            RecentFiles::add(QString::fromStdString(m_assembly->filePath()));
            m_statusPrompt->setText(tr("Assembly saved."));
            // Its drawings show it as saved, and so do the assemblies that
            // place it (Phase 159).
            refreshUsersOf(m_assembly->filePath(), /*report=*/false);
            updateWindowTitle();
            return true;
        }
        reportFileError(tr("Could not save"), m_assembly->filePath(), error);
        return false;
    }

    settleFirstBuild();
    // Nor over a DWG file, which Horizon CAD reads but does not write.
    const auto readFromDwg = [this] {
        return DwgImport::isDwg(QString::fromStdString(m_document->filePath()));
    };
    if (m_document->filePath().empty() || m_document->readInPart() || readFromDwg()) {
        onSaveFileAs();
        return !m_document->isDirty() && !m_document->readInPart() && !readFromDwg();
    }
    if (m_drawings->isSheet(m_document.get())) {
        const std::string sheetPath = m_document->filePath();
        std::string error;
        if (!m_drawings->save(*m_document, sheetPath, &error)) {
            reportFileError(tr("Could not save"), sheetPath, error);
            return false;
        }
        m_document->setDirty(false);
        m_docManager.noteSaved(m_document);
        forgetSnapshot(*tab);
        RecentFiles::add(QString::fromStdString(sheetPath));
        m_statusPrompt->setText(tr("Drawing saved."));
        updateWindowTitle();
        return true;
    }
    std::string path = m_document->filePath();
    bool ok = false;
    std::string error;
    io::DxfWriteReport dxfReport;
    if (QString::fromStdString(path).endsWith(".dxf", Qt::CaseInsensitive)) {
        ok = io::DxfFormat::save(path, *m_document, &error, &dxfReport);
    } else {
        // Make sure parts carry a fresh tessellation cache for lightweight
        // assembly loading. A solid may be there and still be out of date:
        // while a rebuild runs on a worker, it is the part before the edit.
        if (m_document->needsBuild()) {
            const std::size_t before = m_document->leftOut().size();
            m_document->rebuildModel();
            noteBuildLeftOut(*m_document, before);
        }
        ok = io::NativeFormat::save(path, *m_document, &error);
    }
    if (ok) {
        m_document->setDirty(false);
        m_docManager.noteSaved(m_document);
        forgetSnapshot(*tab);
        RecentFiles::add(QString::fromStdString(path));
        m_statusPrompt->setText(tr("File saved."));
        updateWindowTitle();
        // The assemblies placing it show it as saved.
        refreshUsersOf(path);
        // What the DXF could not hold as the drawing has it: entities left
        // out, said at every save; layers renamed, which every save of the
        // drawing will rename again, in the status bar.
        if (!dxfReport.leftOut.empty()) {
            ExchangeCommands::showDxfWriteReport(dxfReport, this);
        } else if (!dxfReport.renamed.empty()) {
            m_statusPrompt->setText(tr("File saved; %n layer(s) under a name DXF allows.", nullptr,
                                       static_cast<int>(dxfReport.renamed.size())));
        }
        return true;
    }
    reportFileError(tr("Could not save"), path, error);
    return false;
}

void MainWindow::reportFileError(const QString& summary, const std::string& path,
                                 const std::string& reason) {
    spdlog::error("{} '{}': {}", summary.toStdString(), path,
                  reason.empty() ? std::string("no reason given") : reason);

    // Reasons arrive as clauses ("the file does not exist"); show a sentence.
    QString detail = reason.empty() ? tr("The reason is unknown; see the log for details.")
                                    : QString::fromStdString(reason);
    detail[0] = detail[0].toUpper();
    if (!detail.endsWith('.')) detail += '.';

    const QString name = QFileInfo(QString::fromStdString(path)).fileName();
    QMessageBox::warning(this, tr("Error"), tr("%1 \"%2\".\n\n%3").arg(summary, name, detail));
}

void MainWindow::onSaveFile() {
    saveActiveDocument();
}

void MainWindow::settleFirstBuild() {
    if (m_assembly || !m_document->firstBuildPending()) return;
    // Its first build running on a worker is stopped, and waited for (the job's destructor joins
    // it, between features), before the build here: its result, done or not, is never applied
    // after this one (the final review's A M9). A rebuild asked for meanwhile was of this
    // document as it is now, which this build is.
    if (m_rebuildJob && m_rebuildDocument == m_document) {
        m_rebuildJob->cancel();
        m_rebuildJob.reset();
        m_rebuildDocument.reset();
        m_rebuildAgain = false;
        if (!m_exchange->busy()) m_rebuildPoll->stop();
        m_statusPrompt->setText(tr("Ready"));
        updateBusyIndicator();
    }
    QElapsedTimer clock;
    clock.start();
    const std::size_t before = m_document->leftOut().size();
    m_document->rebuildModel();
    if (DocTab* tab = activeTab()) {
        tab->lastBuildMs = clock.elapsed();
        tab->modelStale = false;
    }
    noteBuildLeftOut(*m_document, before);
    // Shown, as the worker's build would have been once applied (onRebuildFinished): the feature
    // tree, a feature that failed marked, and the scene (Ruling 54: the viewport stayed empty).
    // The document is the active one: settleFirstBuild builds m_document.
    showBuildResult();
    // A report held for that first build is said now that none is to come.
    if (reportsHeld()) {
        QMetaObject::invokeMethod(this, &MainWindow::showHeldReports, Qt::QueuedConnection);
    }
}

void MainWindow::onSaveFileAs() {
    // Before anything is decided of where it goes (a new file, the file it was read from asked
    // about) or what it lacks is set aside: a build that finds it read in part, after them, made
    // the decisions wrong, and was undone with them (owner A2).
    settleFirstBuild();
    QString filter;
    const bool sheet = !m_assembly && m_drawings->isSheet(m_document.get());
    if (m_assembly) {
        filter = tr("Horizon Assemblies (*.hzasm);;All Files (*)");
    } else if (sheet) {
        filter = tr("Horizon Drawing Sheets (*.hzdwg);;All Files (*)");
    } else if (m_document->type() == doc::DocumentType::Part) {
        filter =
            tr("Horizon Parts (*.hzpart);;Horizon CAD Drawings (*.hcad);;"
               "All Files (*)");
    } else {
        filter =
            tr("Horizon CAD Drawings (*.hcad);;Horizon Parts (*.hzpart);;"
               "DXF Files (*.dxf);;All Files (*)");
    }

    // Read in part: saved where its user chooses, the file it was read from
    // only when they say so, knowing what that loses.
    const std::string source = m_assembly ? m_assembly->filePath() : m_document->filePath();
    const bool newFile = (m_assembly ? m_assembly->readInPart() : m_document->readInPart()) ||
                         DwgImport::isDwg(QString::fromStdString(source));
    QString fileName = QFileDialog::getSaveFileName(
        this, newFile ? tr("Save As a New File") : tr("Save File"),
        newFile ? QFileInfo(QString::fromStdString(source)).absolutePath() : QString(), filter);
    if (fileName.isEmpty()) return;
    if (sheet && !fileName.endsWith(".hzdwg", Qt::CaseInsensitive)) {
        // A sheet is only ever a .hzdwg: that is how it is opened again.
        fileName += QStringLiteral(".hzdwg");
    }
    if (DwgImport::isDwg(fileName)) {
        // Written as a Horizon CAD document under a DWG's name, it would be
        // neither: AutoCAD could not open it, and nor could the Open dialog.
        QMessageBox::warning(this, tr("Save File"),
                             tr("Horizon CAD reads DWG files but does not write them. Save the "
                                "drawing as DXF (.dxf), which AutoCAD opens, or as a Horizon CAD "
                                "drawing (.hcad)."));
        return;
    }
    if (!mayReplaceSource(fileName)) return;

    // Apply the new path (and extension-driven type), but roll everything
    // back if the save fails so a bad path doesn't silently retarget the
    // document or flip its type. Saved, it is whole: the file it is saved
    // to has all it holds.
    if (m_assembly) {
        const std::string oldPath = m_assembly->filePath();
        std::vector<std::string> leftOut = m_assembly->leftOut();
        m_assembly->setFilePath(fileName.toStdString());
        m_assembly->setLeftOut({});
        if (!saveActiveDocument()) {
            m_assembly->setFilePath(oldPath);
            m_assembly->setLeftOut(std::move(leftOut));
        }
        refreshModifiedIndicators();
        return;
    }

    const std::string oldPath = m_document->filePath();
    const doc::DocumentType oldType = m_document->type();
    std::vector<std::string> leftOut = m_document->leftOut();
    // The chosen extension drives the document type.
    if (!sheet && fileName.endsWith(".hzpart", Qt::CaseInsensitive)) {
        m_document->setType(doc::DocumentType::Part);
    } else if (!sheet && fileName.endsWith(".hcad", Qt::CaseInsensitive)) {
        m_document->setType(doc::DocumentType::Drawing);
    }
    m_document->setFilePath(fileName.toStdString());
    m_document->setLeftOut({});
    if (!saveActiveDocument()) {
        m_document->setFilePath(oldPath);
        m_document->setType(oldType);
        m_document->setLeftOut(std::move(leftOut));
    }
    refreshModifiedIndicators();
}

bool MainWindow::mayReplaceSource(const QString& fileName) {
    const std::string source = m_assembly ? m_assembly->filePath() : m_document->filePath();
    const bool readInPart = m_assembly ? m_assembly->readInPart() : m_document->readInPart();
    if (!readInPart || !doc::DocumentManager::samePath(fileName.toStdString(), source)) return true;
    QMessageBox box(QMessageBox::Warning, tr("Replace the File It Was Read From?"),
                    tr("\"%1\" has what this document left out when it was read. Saving over "
                       "it loses that for good.")
                        .arg(QFileInfo(fileName).fileName()),
                    QMessageBox::Cancel, this);
    QPushButton* replace = box.addButton(tr("Replace"), QMessageBox::DestructiveRole);
    box.setDefaultButton(QMessageBox::Cancel);
    box.setEscapeButton(QMessageBox::Cancel);
    box.exec();
    return box.clickedButton() == replace;
}

// ---------------------------------------------------------------------------
// Slots -- Import / Export
// ---------------------------------------------------------------------------

void MainWindow::reportLeftOut(const QString& fileName, const std::vector<std::string>& items) {
    io::ImportReport report;
    report.skipped = items;
    showImportReport(fileName, report, /*notSavedOver=*/true);
}

void MainWindow::showImportReport(const QString& file, const io::ImportReport& report,
                                  bool notSavedOver) {
    QStringList converted;
    for (const auto& item : report.converted) converted << QString::fromStdString(item);
    if (report.empty()) {
        // Nothing was lost: a conversion is worth a line, not a warning.
        if (!converted.isEmpty()) {
            statusBar()->showMessage(
                tr("\"%1\": %2").arg(file, converted.join(QStringLiteral("; "))), 15000);
        }
        return;
    }
    QStringList lines;
    for (const auto& item : report.skipped) {
        lines << tr("Left out: %1").arg(QString::fromStdString(item));
    }
    for (const auto& item : report.approximated) {
        lines << tr("Approximated: %1").arg(QString::fromStdString(item));
    }
    for (const auto& item : report.notDrawn) {
        lines << tr("Not drawn: %1").arg(QString::fromStdString(item));
    }
    for (const auto& item : report.notApplied) {
        lines << tr("Not applied: %1").arg(QString::fromStdString(item));
    }
    for (const auto& item : report.ofComponents) {
        lines << tr("Left out of a component's part: %1").arg(QString::fromStdString(item));
    }
    for (const auto& item : converted) lines << tr("Converted: %1").arg(item);
    QMessageBox box(QMessageBox::Warning, tr("Not Everything Was Read"),
                    tr("\"%1\": %2").arg(file, QString::fromStdString(report.summary())),
                    QMessageBox::Ok, this);
    QStringList said;
    if (notSavedOver) {
        said << tr("So that \"%1\" keeps what the document lacks, the document is not saved over "
                   "it: Save asks where to save it instead.")
                    .arg(file);
    } else if (!report.skipped.empty()) {
        said << tr("What was left out is not in the document, and saving will not keep it.");
    } else if (!report.approximated.empty()) {
        // Nothing left out (the final review's A M1): a migrated part's "round now", an import's
        // curve brought in as near as it can be.
        said << tr(
            "What is listed is in the document as it is now, not as the file had it, and "
            "saving writes it so.");
    }
    // Kept by the sheet and its file (Ruling 41): no reason not to save over it.
    if (!report.notDrawn.empty()) {
        said << tr(
            "What is not drawn is kept, and saving keeps it: it is drawn again should the "
            "part have its edges again.");
    }
    // Kept by the assembly and its file (Ruling 52): no reason not to save over it.
    if (!report.notApplied.empty()) {
        said << tr("What is not applied is kept, and saving keeps it as it was read.");
    }
    // A component's part's, not the assembly's: saving the assembly loses nothing (A-I1).
    if (!report.ofComponents.empty()) {
        said << tr(
            "What a component's part left out is the part's: saving the assembly keeps all its "
            "file holds, and the part says it when it is opened.");
    }
    box.setInformativeText(said.join(QLatin1Char(' ')));
    box.setDetailedText(lines.join(QLatin1Char('\n')));
    box.exec();
}

// ---------------------------------------------------------------------------
// Placing components (Phase 143)
// ---------------------------------------------------------------------------

// ---------------------------------------------------------------------------
// Living assemblies (Phase 144)
// ---------------------------------------------------------------------------

void MainWindow::pollPartFiles() {
    // Not under a dialog: one may be choosing among the components' faces.
    if (QApplication::activeModalWidget() != nullptr) return;
    for (const std::string& path : m_docManager.pollExternalChanges()) {
        // A tab showing the file first: a component of a part open in a tab
        // takes the tab's document, which is as old as its read.
        if (!reloadTabsOf(path)) refreshUsersOf(path);
    }
}

bool MainWindow::reloadTabsOf(const std::string& path) {
    const QString name = QFileInfo(QString::fromStdString(path)).fileName();
    for (size_t i = 0; i < m_tabs.size(); ++i) {
        const DocTab& tab = m_tabs[i];
        const std::string& tabPath =
            tab.assembly ? tab.assembly->filePath() : tab.document->filePath();
        if (!doc::DocumentManager::samePath(tabPath, path)) continue;
        if (tab.assembly) {
            statusBar()->showMessage(
                tr("\"%1\" was changed by another program: close it and open it again to "
                   "see the change")
                    .arg(name),
                15000);
            continue;
        }
        const bool modified = isTabModified(tab);
        if (modified) {
            // Never lose the user's edits unasked: keeping them is the default.
            m_tabBar->setCurrentIndex(static_cast<int>(i));
            const std::shared_ptr<doc::Document> asked = tab.document;
            QMessageBox box(QMessageBox::Warning, tr("File Changed on Disk"),
                            tr("\"%1\" was changed by another program, and has unsaved "
                               "changes here.")
                                .arg(name),
                            QMessageBox::Discard | QMessageBox::Ignore, this);
            box.setInformativeText(
                tr("Read it again, losing your changes, or keep your version? Saving yours "
                   "replaces the other program's."));
            box.button(QMessageBox::Discard)->setText(tr("Read Again"));
            box.button(QMessageBox::Ignore)->setText(tr("Keep Mine"));
            box.setDefaultButton(QMessageBox::Ignore);
            box.setEscapeButton(QMessageBox::Ignore);
            if (box.exec() != QMessageBox::Discard) return false;
            // Its place, found again: the tabs may have changed meanwhile.
            i = 0;
            while (i < m_tabs.size() && m_tabs[i].document != asked) ++i;
            if (i == m_tabs.size()) return false;
        }
        reloadTab(i, modified);
        return true;  // one tab shows a file
    }
    return false;
}

void MainWindow::reloadTab(size_t index, bool asked) {
    const std::shared_ptr<doc::Document> old = m_tabs[index].document;
    if (m_drawings->isSheet(old.get())) {
        m_drawings->readAgain(*old);  // a small file, and its part: read here
        return;
    }
    const std::string path = old->filePath();
    const QString fileName = QString::fromStdString(path);
    const bool drawing = isDrawingFile(fileName);
    // A large file is read on a worker, as it is opened: here, reading it
    // again froze the window every time another program saved it.
    if (!openOnWorker(fileName)) {
        const bool replaced = replaceTabDocument(old, readFile(path, drawing), asked);
        refreshUsersOf(path, replaced);
        return;
    }
    if (m_reloadTask) {
        // Its turn comes. Queued by path: the running reading may be of this
        // file, and may have read it before this change.
        m_reloadQueue.emplace_back(path, asked ? old : nullptr);
        return;
    }
    m_reloadDocument = old;
    m_reloadAsked = asked;
    m_reloadTask = std::make_unique<BackgroundTask<FileOpen>>(
        [path, drawing](const std::atomic<bool>& cancelled) {
            return readFile(path, drawing, &cancelled);
        });
    m_reloadTask->start([this] {
        QMetaObject::invokeMethod(this, &MainWindow::onReloadFinished, Qt::QueuedConnection);
    });
    m_statusPrompt->setText(tr("Reading %1 again...").arg(QFileInfo(fileName).fileName()));
    updateBusyIndicator();
}

void MainWindow::onReloadFinished() {
    if (!m_reloadTask || !m_reloadTask->finished()) return;
    const std::unique_ptr<BackgroundTask<FileOpen>> task = std::move(m_reloadTask);
    const std::shared_ptr<doc::Document> old = std::move(m_reloadDocument);
    updateBusyIndicator();
    m_statusPrompt->setText(tr("Ready"));
    const std::string path = old->filePath();
    bool replaced = false;
    if (task->cancelled()) {
        statusBar()->showMessage(
            tr("Reading \"%1\" again was cancelled: its tab shows it as it was read before")
                .arg(QFileInfo(QString::fromStdString(path)).fileName()),
            10000);
    } else {
        FileOpen read = task->take();
        if (!task->error().empty()) read.error = task->error();
        replaced = replaceTabDocument(old, std::move(read), m_reloadAsked);
    }
    refreshUsersOf(path, replaced);
    // The files waiting, until one is read on a worker again.
    while (!m_reloadTask && !m_reloadQueue.empty()) {
        const auto [next, givenUp] = m_reloadQueue.front();
        m_reloadQueue.erase(m_reloadQueue.begin());
        const std::shared_ptr<doc::Document> askedAbout = givenUp.lock();
        size_t i = 0;
        while (i < m_tabs.size() && m_tabs[i].document != askedAbout) ++i;
        if (askedAbout && i < m_tabs.size()) {
            reloadTab(i, true);  // its changes given up already
        } else if (!reloadTabsOf(next)) {
            refreshUsersOf(next);
        }
    }
}

bool MainWindow::replaceTabDocument(const std::shared_ptr<doc::Document>& old, FileOpen read,
                                    bool asked) {
    size_t index = 0;
    while (index < m_tabs.size() && m_tabs[index].document != old) ++index;
    if (index == m_tabs.size()) return false;  // closed meanwhile
    DocTab& tab = m_tabs[index];
    const std::string path = old->filePath();
    const QString name = QFileInfo(QString::fromStdString(path)).fileName();
    if (!read.document) {
        statusBar()->showMessage(
            tr("\"%1\" was changed by another program, and could not be read again: %2")
                .arg(name, QString::fromStdString(read.error)),
            15000);
        return false;
    }
    // Edited while it was read on a worker, and not given up: kept.
    if (!asked && isTabModified(tab)) {
        statusBar()->showMessage(
            tr("\"%1\" was changed by another program; the changes you made meanwhile are "
               "kept, and saving them replaces the other program's")
                .arg(name),
            15000);
        return false;
    }
    const std::shared_ptr<doc::Document> fresh = std::move(read.document);
    fresh->setFilePath(path);
    fresh->setDirty(false);

    // The old document goes: its build, if one runs, is of no use.
    if (m_rebuildJob && m_rebuildDocument == old) m_rebuildJob->cancel();
    old->setChangeCallback(nullptr);
    forgetSnapshot(tab);
    m_docManager.closeDocument(old);
    m_docManager.adoptDocument(fresh);
    m_docManager.noteSaved(fresh);  // found by its path, and watched from now
    watchDocument(fresh);
    fresh->undoStack().setLimit(static_cast<std::size_t>(Preferences::current().undoLimit));
    tab.document = fresh;
    tab.mesh.reset();
    tab.meshBuild = 0;
    tab.lastBuildMs = kBuildTimeUnknown;
    tab.modelStale = fresh->needsBuild();
    tab.heldReport.reset();  // the old document's; this one's reading is said below

    if (&tab == activeTab()) activateTabDocument();
    refreshModifiedIndicators();
    statusBar()->showMessage(
        tr("\"%1\" was changed by another program, and has been read again").arg(name), 10000);
    // Read in part now, it is kept from being saved over the file too.
    if (!read.report.empty()) showImportReport(name, read.report, fresh->readInPart());
    return true;
}

// ---------------------------------------------------------------------------
// Slots -- Edit
// ---------------------------------------------------------------------------

void MainWindow::onUndo() {
    undoOrRedo(true);
}

void MainWindow::onRedo() {
    undoOrRedo(false);
}

void MainWindow::undoOrRedo(bool undo) {
    // A drag under way is put back first (Phase 158): its release would
    // record a step from a snapshot taken before this undo, and undo it.
    // The same for a tool's: a grip, a move, a stretch, a vertex dragged
    // (whose release put back what was undone, and threw away what could be
    // redone), and a tool part way through what it makes, whose points or
    // entities the undo may take away.
    m_viewport->cancelComponentDrag();
    if (Tool* tool = m_viewport->activeTool()) tool->cancel();
    const uint64_t revision = m_document->featureTree().revision();
    if (undo) {
        m_document->undoStack().undo();
    } else {
        m_document->undoStack().redo();
    }
    // The model and the assembly are drawn from what they were last built
    // into; an undo that changed them has to rebuild that.
    if (m_assembly) {
        rebuildScene();
    } else if (m_document->featureTree().revision() != revision) {
        rebuildFeatureTree();
    }
    m_viewport->update();
    m_layerPanel->refresh();
    onSelectionChanged();
}

// ---------------------------------------------------------------------------
// Slots -- View
// ---------------------------------------------------------------------------

void MainWindow::onViewFront() {
    m_viewport->camera().setFrontView();
    m_viewport->update();
}

void MainWindow::onViewTop() {
    m_viewport->camera().setTopView();
    m_viewport->update();
}

void MainWindow::onViewRight() {
    m_viewport->camera().setRightView();
    m_viewport->update();
}

void MainWindow::onViewIsometric() {
    m_viewport->camera().setIsometricView();
    m_viewport->update();
}

void MainWindow::onFitAll() {
    math::BoundingBox bbox;
    for (const auto& entity : m_document->activeDrawing().entities()) {
        auto entityBBox = entity->boundingBox();
        if (entityBBox.isValid()) {
            bbox.expand(entityBBox);
        }
    }
    // And the solids, where they are shown: they were left out, so a part
    // with no drawing fitted nothing.
    for (const render::SceneNode* node : m_viewport->sceneGraph().collectVisibleMeshNodes()) {
        const math::Mat4 world = node->worldTransform();
        const auto& positions = node->mesh().positions;
        for (size_t i = 0; i + 2 < positions.size(); i += 3) {
            bbox.expand(
                world.transformPoint(math::Vec3(positions[i], positions[i + 1], positions[i + 2])));
        }
    }
    if (bbox.isValid()) {
        m_viewport->camera().fitAll(bbox);
    } else {
        m_viewport->camera().setIsometricView();
    }
    m_viewport->update();
}

void MainWindow::onZoomToSelection() {
    math::BoundingBox bbox;
    const auto& selection = m_viewport->selectionManager();
    for (const auto& entity : m_document->activeDrawing().entities()) {
        if (!selection.isSelected(entity->id())) continue;
        const auto box = entity->boundingBox();
        if (box.isValid()) bbox.expand(box);
    }
    if (!bbox.isValid()) {
        m_statusPrompt->setText(tr("Nothing selected to zoom to: Fit All (F) shows everything"));
        return;
    }
    m_viewport->camera().fitAll(bbox);
    m_viewport->update();
}

// ---------------------------------------------------------------------------
// Slots -- Tools
// ---------------------------------------------------------------------------

void MainWindow::onSelectTool() {
    m_toolManager->setActiveTool("Select");
    m_viewport->setActiveTool(m_toolManager->activeTool());
    updateStatusBar();
}

void MainWindow::onLineTool() {
    m_toolManager->setActiveTool("Line");
    m_viewport->setActiveTool(m_toolManager->activeTool());
    updateStatusBar();
}

void MainWindow::onCircleTool() {
    m_toolManager->setActiveTool("Circle");
    m_viewport->setActiveTool(m_toolManager->activeTool());
    updateStatusBar();
}

void MainWindow::onArcTool() {
    m_toolManager->setActiveTool("Arc");
    m_viewport->setActiveTool(m_toolManager->activeTool());
    updateStatusBar();
}

void MainWindow::onRectangleTool() {
    m_toolManager->setActiveTool("Rectangle");
    m_viewport->setActiveTool(m_toolManager->activeTool());
    updateStatusBar();
}

void MainWindow::onPolylineTool() {
    m_toolManager->setActiveTool("Polyline");
    m_viewport->setActiveTool(m_toolManager->activeTool());
    updateStatusBar();
}

void MainWindow::onMoveTool() {
    m_toolManager->setActiveTool("Move");
    m_viewport->setActiveTool(m_toolManager->activeTool());
    updateStatusBar();
}

void MainWindow::onOffsetTool() {
    m_toolManager->setActiveTool("Offset");
    m_viewport->setActiveTool(m_toolManager->activeTool());
    updateStatusBar();
}

void MainWindow::onMirrorTool() {
    m_toolManager->setActiveTool("Mirror");
    m_viewport->setActiveTool(m_toolManager->activeTool());
    updateStatusBar();
}

void MainWindow::onTrimTool() {
    m_toolManager->setActiveTool("Trim");
    m_viewport->setActiveTool(m_toolManager->activeTool());
    updateStatusBar();
}

void MainWindow::onFilletTool() {
    m_toolManager->setActiveTool("Fillet");
    m_viewport->setActiveTool(m_toolManager->activeTool());
    updateStatusBar();
}

void MainWindow::onChamferTool() {
    m_toolManager->setActiveTool("Chamfer");
    m_viewport->setActiveTool(m_toolManager->activeTool());
    updateStatusBar();
}

void MainWindow::onBreakTool() {
    m_toolManager->setActiveTool("Break");
    m_viewport->setActiveTool(m_toolManager->activeTool());
    updateStatusBar();
}

void MainWindow::onExtendTool() {
    m_toolManager->setActiveTool("Extend");
    m_viewport->setActiveTool(m_toolManager->activeTool());
    updateStatusBar();
}

void MainWindow::onStretchTool() {
    m_toolManager->setActiveTool("Stretch");
    m_viewport->setActiveTool(m_toolManager->activeTool());
    updateStatusBar();
}

void MainWindow::onPolylineEditTool() {
    m_toolManager->setActiveTool("PolylineEdit");
    m_viewport->setActiveTool(m_toolManager->activeTool());
    updateStatusBar();
}

void MainWindow::onRotateTool() {
    m_toolManager->setActiveTool("Rotate");
    m_viewport->setActiveTool(m_toolManager->activeTool());
    updateStatusBar();
}

void MainWindow::onScaleTool() {
    m_toolManager->setActiveTool("Scale");
    m_viewport->setActiveTool(m_toolManager->activeTool());
    updateStatusBar();
}

// ---------------------------------------------------------------------------
// Slots -- Dimension tools
// ---------------------------------------------------------------------------

void MainWindow::activateTool(const std::string& name) {
    m_toolManager->setActiveTool(name);
    m_viewport->setActiveTool(m_toolManager->activeTool());
    updateStatusBar();
}

void MainWindow::onLinearDimTool() {
    m_toolManager->setActiveTool("Linear Dimension");
    m_viewport->setActiveTool(m_toolManager->activeTool());
    updateStatusBar();
}

void MainWindow::onRadialDimTool() {
    m_toolManager->setActiveTool("Radial Dimension");
    m_viewport->setActiveTool(m_toolManager->activeTool());
    updateStatusBar();
}

void MainWindow::onAngularDimTool() {
    m_toolManager->setActiveTool("Angular Dimension");
    m_viewport->setActiveTool(m_toolManager->activeTool());
    updateStatusBar();
}

void MainWindow::onLeaderTool() {
    m_toolManager->setActiveTool("Leader");
    m_viewport->setActiveTool(m_toolManager->activeTool());
    updateStatusBar();
}

void MainWindow::onTextTool() {
    m_toolManager->setActiveTool("Text");
    m_viewport->setActiveTool(m_toolManager->activeTool());
    updateStatusBar();
}

void MainWindow::onSplineTool() {
    m_toolManager->setActiveTool("Spline");
    m_viewport->setActiveTool(m_toolManager->activeTool());
    updateStatusBar();
}

void MainWindow::onHatchTool() {
    m_toolManager->setActiveTool("Hatch");
    m_viewport->setActiveTool(m_toolManager->activeTool());
    updateStatusBar();
}

void MainWindow::onEllipseTool() {
    m_toolManager->setActiveTool("Ellipse");
    m_viewport->setActiveTool(m_toolManager->activeTool());
    updateStatusBar();
}

void MainWindow::onPolygonTool() {
    m_toolManager->setActiveTool("Polygon");
    m_viewport->setActiveTool(m_toolManager->activeTool());
    updateStatusBar();
}

void MainWindow::onMatchPropertiesTool() {
    m_toolManager->setActiveTool("Match Properties");
    m_viewport->setActiveTool(m_toolManager->activeTool());
    updateStatusBar();
}

// ---------------------------------------------------------------------------
// Slots -- Measure tools
// ---------------------------------------------------------------------------

void MainWindow::onMeasureDistanceTool() {
    m_toolManager->setActiveTool("MeasureDistance");
    m_viewport->setActiveTool(m_toolManager->activeTool());
    updateStatusBar();
}

void MainWindow::onMeasureAngleTool() {
    m_toolManager->setActiveTool("MeasureAngle");
    m_viewport->setActiveTool(m_toolManager->activeTool());
    updateStatusBar();
}

void MainWindow::onMeasureAreaTool() {
    m_toolManager->setActiveTool("MeasureArea");
    m_viewport->setActiveTool(m_toolManager->activeTool());
    updateStatusBar();
}

// ---------------------------------------------------------------------------
// Slots -- Constraint tools
// ---------------------------------------------------------------------------

static void activateConstraintMode(ToolManager& tm, ViewportWidget* vp, ConstraintTool::Mode mode) {
    tm.setActiveTool("Constraint");
    auto* tool = dynamic_cast<ConstraintTool*>(tm.activeTool());
    if (tool) tool->setMode(mode);
    vp->setActiveTool(tm.activeTool());
}

void MainWindow::onConstraintCoincident() {
    activateConstraintMode(*m_toolManager, m_viewport, ConstraintTool::Mode::Coincident);
    updateStatusBar();
}

void MainWindow::onConstraintHorizontal() {
    activateConstraintMode(*m_toolManager, m_viewport, ConstraintTool::Mode::Horizontal);
    updateStatusBar();
}

void MainWindow::onConstraintVertical() {
    activateConstraintMode(*m_toolManager, m_viewport, ConstraintTool::Mode::Vertical);
    updateStatusBar();
}

void MainWindow::onConstraintPerpendicular() {
    activateConstraintMode(*m_toolManager, m_viewport, ConstraintTool::Mode::Perpendicular);
    updateStatusBar();
}

void MainWindow::onConstraintParallel() {
    activateConstraintMode(*m_toolManager, m_viewport, ConstraintTool::Mode::Parallel);
    updateStatusBar();
}

void MainWindow::onConstraintTangent() {
    activateConstraintMode(*m_toolManager, m_viewport, ConstraintTool::Mode::Tangent);
    updateStatusBar();
}

void MainWindow::onConstraintEqual() {
    activateConstraintMode(*m_toolManager, m_viewport, ConstraintTool::Mode::Equal);
    updateStatusBar();
}

void MainWindow::onConstraintFixed() {
    activateConstraintMode(*m_toolManager, m_viewport, ConstraintTool::Mode::Fixed);
    updateStatusBar();
}

void MainWindow::onConstraintDistance() {
    activateConstraintMode(*m_toolManager, m_viewport, ConstraintTool::Mode::Distance);
    updateStatusBar();
}

void MainWindow::onConstraintAngle() {
    activateConstraintMode(*m_toolManager, m_viewport, ConstraintTool::Mode::Angle);
    updateStatusBar();
}

// ---------------------------------------------------------------------------
// Slots -- Block operations
// ---------------------------------------------------------------------------

// ---------------------------------------------------------------------------
// Slots -- Group / Ungroup
// ---------------------------------------------------------------------------

// ---------------------------------------------------------------------------
// Slots -- Status bar updates
// ---------------------------------------------------------------------------

void MainWindow::onMouseMoved(const hz::math::Vec2& worldPos) {
    const Preferences& prefs = Preferences::current();
    const math::LengthUnit unit = m_document->lengthUnit();
    m_statusCoords->setText(
        tr("X: %1  Y: %2")
            .arg(prefs.formatLength(worldPos.x, unit), prefs.formatLength(worldPos.y, unit)));

    // Update tool prompt dynamically as mouse moves.
    if (m_viewport && m_viewport->activeTool()) m_statusPrompt->setText(toolPrompt());
}

void MainWindow::selectionChanged() {
    onSelectionChanged();
}

void MainWindow::onSelectionChanged() {
    auto ids = m_viewport->selectionManager().selectedIds();
    std::vector<uint64_t> idVec(ids.begin(), ids.end());
    m_propertyPanel->updateForSelection(idVec);
    updateStatusBar();
}

// ---------------------------------------------------------------------------
// Slots -- Sketches
// ---------------------------------------------------------------------------

void MainWindow::newSketchOn(const draft::SketchPlane& plane, const QString& where,
                             const std::string& face) {
    if (m_assembly) {
        statusBar()->showMessage(tr("An assembly has no sketches: sketch in a part"));
        return;
    }
    auto sketch = std::make_shared<doc::Sketch>(plane);
    sketch->setName(tr("Sketch %1").arg(m_document->sketches().size() + 1).toStdString());
    sketch->setFace(face);
    m_document->undoStack().push(std::make_unique<doc::AddSketchCommand>(*m_document, sketch));
    editSketch(sketch);
    statusBar()->showMessage(
        tr("Sketching on %1: draw the profile, then Model > Finish Sketch").arg(where));
}

void MainWindow::onProjectEdges() {
    const auto sketch = m_document->editedSketch();
    if (!sketch) {
        statusBar()->showMessage(tr("Edges are projected into a sketch: edit one first"));
        return;
    }
    const topo::Solid* solid = m_document->exactOrFacetedSolid();
    if (solid == nullptr) {
        statusBar()->showMessage(tr("There is no part to project edges from"));
        return;
    }
    // Each edge once, by the name it is kept by: a Boolean's pieces of one
    // straight edge are listed apart by edgesOf, but are one edge here.
    PickList edges;
    {
        const PickList all = edgesOf(*solid);
        std::set<std::string> listed;
        for (size_t row = 0; row < all.ids.size(); ++row) {
            const std::string whole = model::wholeEdgeName(all.ids[row].tag());
            if (!listed.insert(whole).second) continue;
            edges.ids.push_back(topo::TopologyID::fromTag(whole));
            edges.items.push_back(all.items[row]);
        }
    }
    if (edges.ids.empty()) {
        statusBar()->showMessage(tr("The part has no edges to project"));
        return;
    }
    FeatureForm form(this, tr("Project Edges"), m_document->lengthUnit());
    auto* list = form.checklist(QStringLiteral("edges"), tr("Edges:"), edges.items);
    checkClicked(list, edges, m_viewport->modelSelection(), true);
    auto* kind = form.choice(QStringLiteral("kind"), tr("As:"),
                             {tr("Construction geometry"), tr("Part of the profile")});
    if (!form.exec()) return;

    auto& drawing = m_document->activeDrawing();
    auto add = std::make_unique<doc::CompositeCommand>(tr("Project Edges").toStdString());
    int made = 0;
    QStringList missed;
    for (const int row : FeatureForm::checkedRows(list)) {
        // By its whole name, which lasts through a later feature's Boolean.
        const std::string& name = edges.ids[static_cast<size_t>(row)].tag();
        std::string why;
        auto entity = model::projectEdge(*solid, name, sketch->plane(), &why);
        if (!entity) {
            missed << tr("%1 %2").arg(QString::fromStdString(name), QString::fromStdString(why));
            continue;
        }
        // It follows the edge: each build projects it again, from the part.
        entity->setSourceEdge(name);
        entity->setConstruction(kind->currentIndex() == 0);
        entity->setLayer(m_document->layerManager().currentLayer());
        add->addCommand(std::make_unique<doc::AddEntityCommand>(drawing, std::move(entity)));
        ++made;
    }
    if (made == 0) {
        statusBar()->showMessage(
            missed.isEmpty() ? tr("No edges were chosen")
                             : tr("Nothing projected: %1").arg(missed.join(QStringLiteral("; "))));
        return;
    }
    m_document->undoStack().push(std::move(add));
    m_viewport->update();
    QString message = tr("%n edge(s) projected: they follow the part", "", made);
    if (!missed.isEmpty()) {
        message += tr("; not %1").arg(missed.join(QStringLiteral("; ")));
    }
    statusBar()->showMessage(message);
}

void MainWindow::onToggleConstruction() {
    if (!m_document->editedSketch()) {
        statusBar()->showMessage(tr("Construction geometry is drawn in a sketch: edit one first"));
        return;
    }
    auto& drawing = m_document->activeDrawing();
    std::vector<uint64_t> ids;
    bool all = true;  // all construction already: made geometry again
    for (const uint64_t id : m_viewport->selectionManager().selectedIds()) {
        if (const auto entity = drawing.sharedEntity(id)) {
            ids.push_back(id);
            all = all && entity->construction();
        }
    }
    if (ids.empty()) {
        statusBar()->showMessage(tr("Select lines, arcs or circles of the sketch first"));
        return;
    }
    m_document->undoStack().push(
        std::make_unique<doc::ChangeEntityConstructionCommand>(drawing, ids, !all));
    m_viewport->update();
    const auto count = static_cast<int>(ids.size());
    statusBar()->showMessage(all ? tr("%n made part of the profile again", "", count)
                                 : tr("%n made construction geometry", "", count));
}

void MainWindow::onNewSketchOnPlane(int which) {
    using math::Vec3;
    // Each seen from outside the part's positive octant: XY from above, XZ
    // from the front, YZ from the right; x across and y up the screen.
    switch (which) {
        case 1:
            newSketchOn(draft::SketchPlane(Vec3::Zero, Vec3(0, -1, 0), Vec3::UnitX),
                        tr("the XZ plane"));
            break;
        case 2:
            newSketchOn(draft::SketchPlane(Vec3::Zero, Vec3::UnitX, Vec3::UnitY),
                        tr("the YZ plane"));
            break;
        default:
            newSketchOn(draft::SketchPlane(), tr("the XY plane"));
            break;
    }
}

void MainWindow::onNewSketchOnFace() {
    const topo::Solid* part = m_assembly ? nullptr : m_document->exactOrFacetedSolid();
    if (part == nullptr) {
        statusBar()->showMessage(tr("There is no part to sketch on a face of"));
        return;
    }
    const std::vector<PlaneChoice> faces = planarFacesOf(*part);
    if (faces.empty()) {
        statusBar()->showMessage(tr("The part has no flat face to sketch on"));
        return;
    }
    // A face clicked in the viewport is the one: no need to ask. The first
    // flat one, if several were clicked.
    bool clickedAFace = false;
    for (const auto& pick : m_viewport->modelSelection()) {
        if (pick.edge || pick.owner != 0) continue;
        clickedAFace = true;
        const auto clicked =
            std::find_if(faces.begin(), faces.end(),
                         [&pick](const PlaneChoice& f) { return f.tag == pick.tag; });
        if (clicked != faces.end()) {
            newSketchOn(clicked->plane, tr("a face"), model::wholeFaceName(clicked->tag));
            return;
        }
    }
    if (clickedAFace) {
        statusBar()->showMessage(tr("The face clicked is not flat: a sketch needs a flat face"));
        return;
    }
    QStringList names;
    for (const auto& face : faces) names << face.text;
    FeatureForm form(this, tr("Sketch on a Face"), m_document->lengthUnit());
    auto* choice = form.choice(QStringLiteral("face"), tr("Face:"), names);
    if (!form.exec()) return;
    const auto& picked = faces[static_cast<size_t>(std::max(choice->currentIndex(), 0))];
    newSketchOn(picked.plane, tr("a face"), model::wholeFaceName(picked.tag));
}

void MainWindow::onNewSketchOnDatum() {
    std::vector<draft::SketchPlane> planes;
    QStringList names;
    const auto& tree = m_document->featureTree();
    for (size_t i = 0; i < tree.featureCount(); ++i) {
        const auto* datum = dynamic_cast<const doc::DatumFeature*>(tree.feature(i));
        if (!datum || datum->datumKind() != doc::DatumFeature::DatumKind::Plane) continue;
        planes.push_back(datum->asPlane().toSketchPlane());
        names << QString::fromStdString(datum->name());
    }
    if (m_assembly || planes.empty()) {
        statusBar()->showMessage(tr("The part has no datum plane to sketch on"));
        return;
    }
    FeatureForm form(this, tr("Sketch on a Datum Plane"), m_document->lengthUnit());
    auto* choice = form.choice(QStringLiteral("datum"), tr("Datum plane:"), names);
    if (!form.exec()) return;
    const int index = std::max(choice->currentIndex(), 0);
    newSketchOn(planes[static_cast<size_t>(index)], names[index]);
}

void MainWindow::onEditSketch() {
    const auto& sketches = m_document->sketches();
    if (m_assembly || sketches.empty()) {
        statusBar()->showMessage(
            tr("There is no sketch to edit: make one with Model > New Sketch"));
        return;
    }
    QStringList names;
    int current = 0;
    for (size_t i = 0; i < sketches.size(); ++i) {
        names << QString::fromStdString(sketches[i]->name());
        if (sketches[i]->id() == m_profileSketchId) current = static_cast<int>(i);
    }
    FeatureForm form(this, tr("Edit Sketch"), m_document->lengthUnit());
    auto* choice = form.choice(QStringLiteral("sketch"), tr("Sketch:"), names);
    choice->setCurrentIndex(current);
    if (!form.exec()) return;
    editSketch(sketches[static_cast<size_t>(std::max(choice->currentIndex(), 0))]);
}

void MainWindow::onFinishSketch() {
    const auto edited = m_document->editedSketch();
    if (!edited) return;
    m_profileSketchId = edited->id();
    editSketch(nullptr);
    statusBar()->showMessage(
        tr("%1 finished: Extrude or Revolve takes it").arg(QString::fromStdString(edited->name())));
}

void MainWindow::completeMenusFromRibbon() {
    const auto ribbon = [this](const char* name) {
        return findChild<QAction*>(QString::fromLatin1(name));
    };
    // One Fit All, the ribbon's, which has the shortcut F.
    if (QAction* fit = ribbon("action_fit-all"); fit && m_viewFitAllPlaceholder) {
        fit->setText(tr("Fit &All"));
        m_viewMenu->insertAction(m_viewFitAllPlaceholder, fit);
    }
    if (!m_modelMenu) return;
    // Shortcuts for the commands used most. The single letters are the 2D
    // tools', so these take Ctrl+Shift.
    const std::vector<std::pair<const char*, QKeySequence>> shortcuts = {
        {"action_extrude", QKeySequence(Qt::CTRL | Qt::SHIFT | Qt::Key_E)},
        {"action_revolve", QKeySequence(Qt::CTRL | Qt::SHIFT | Qt::Key_R)},
        {"action_fillet-3d", QKeySequence(Qt::CTRL | Qt::SHIFT | Qt::Key_F)},
        {"action_chamfer-3d", QKeySequence(Qt::CTRL | Qt::SHIFT | Qt::Key_C)},
        {"action_shell", QKeySequence(Qt::CTRL | Qt::SHIFT | Qt::Key_H)},
    };
    for (const auto& [name, keys] : shortcuts) {
        if (QAction* action = ribbon(name)) {
            action->setShortcut(keys);
            action->setToolTip(QStringLiteral("%1 (%2)").arg(
                action->text(), keys.toString(QKeySequence::NativeText)));
        }
    }
    // Named for the palette, where "Linear" alone would be a dimension too.
    if (QAction* linear = ribbon("action_pattern-linear")) linear->setText(tr("Linear Pattern"));
    if (QAction* circular = ribbon("action_pattern-circular")) {
        circular->setText(tr("Circular Pattern"));
    }
    m_modelMenu->addSeparator();
    const std::vector<std::vector<const char*>> groups = {
        {"action_box", "action_cylinder", "action_sphere", "action_cone", "action_torus"},
        {"action_extrude", "action_revolve", "action_hole"},
        {"action_boolean-union", "action_boolean-subtract", "action_boolean-intersect"},
        {"action_fillet-3d", "action_chamfer-3d", "action_shell", "action_draft"},
        {"action_pattern-linear", "action_pattern-circular", "action_mirror-3d"},
    };
    for (const auto& group : groups) {
        for (const char* name : group) {
            if (QAction* action = ribbon(name)) m_modelMenu->addAction(action);
        }
        m_modelMenu->addSeparator();
    }
    auto* mass =
        m_modelMenu->addAction(tr("&Mass Properties..."), this, &MainWindow::onMassProperties);
    mass->setObjectName(QStringLiteral("action_mass_properties"));
    mass->setShortcut(QKeySequence(Qt::CTRL | Qt::SHIFT | Qt::Key_M));
}

void MainWindow::onMassProperties() {
    const QString verb = tr("Mass Properties");
    const topo::Solid* solid = m_part->requireBody(verb);
    if (!solid) return;
    const std::vector<std::pair<QString, std::optional<model::Material>>> materials = {
        {tr("None (volume only)"), std::nullopt},
        {tr("Steel"), model::Material::steel()},
        {tr("Aluminium"), model::Material::aluminum()},
        {tr("Titanium"), model::Material::titanium()},
        {tr("ABS plastic"), model::Material::absPlastic()},
    };
    QStringList names;
    for (const auto& [name, material] : materials) names << name;
    FeatureForm form(this, verb, m_document->lengthUnit());
    auto* choice = form.choice(QStringLiteral("material"), tr("Material:"), names);
    if (!form.exec()) return;
    // Named, not a structured binding: the worker's lambda captures the
    // material, and Clang before 16 (CI's clang-tidy) cannot capture those.
    const auto& chosen = materials[static_cast<size_t>(std::max(choice->currentIndex(), 0))];
    const QString& materialName = chosen.first;
    const std::optional<model::Material>& material = chosen.second;
    const model::Material* density = material ? &*material : nullptr;
    const auto refused = [this](const model::MassProperties& props) {
        statusBar()->showMessage(props.problem.empty()
                                     ? tr("The part's mass properties could not be worked out")
                                     : tr("The part's mass properties could not be worked out: %1")
                                           .arg(QString::fromStdString(props.problem)));
    };

    const auto n = [](double v) { return QString::number(v, 'g', 7); };
    // In the document's unit (Phase 154). Superscripts by code point: the
    // sources are not compiled as UTF-8.
    const math::LengthUnit lengthUnit = m_document->lengthUnit();
    const double per = math::millimetresPer(lengthUnit);
    const std::string_view symbol = math::symbolOf(lengthUnit);
    const QString u = QString::fromLatin1(symbol.data(), static_cast<qsizetype>(symbol.size()));
    const QString u2 = u + QChar(0x00B2);
    const QString u3 = u + QChar(0x00B3);
    const QString cm3 = QStringLiteral("cm") + QChar(0x00B3);
    // The model is in millimetres and densities in kg/m3: a cubic millimetre
    // at 1 kg/m3 weighs a millionth of a gram, and the kernel's inertia,
    // density times mm^5, is in g mm2 times a million.
    constexpr double kGramsPerUnit = 1e-6;
    const bool weighed = material.has_value();
    const auto measures = [=](const model::MassProperties& props) {
        const math::Vec3& c = props.centerOfMass;
        QString text =
            tr("Volume: %1 %2\nSurface area: %3 %4\nCentre of mass: %5 %6")
                .arg(n(props.volume / (per * per * per)), u3, n(props.surfaceArea / (per * per)),
                     u2, formatPoint(math::Vec3{c.x / per, c.y / per, c.z / per}), u);
        if (weighed) text += tr("\nMass: %1 g").arg(n(props.mass * kGramsPerUnit));
        return text;
    };
    const auto inertia = [=](const model::MassProperties& props, const QString& which) {
        const auto& I = props.inertia;
        // g mm2 into g unit2; per unit density, mm5 into unit5.
        const double scale =
            weighed ? kGramsPerUnit / (per * per) : 1.0 / (per * per * per * per * per);
        const QString unit =
            weighed ? QStringLiteral("g ") + u2 : tr("per unit density, %1").arg(u + QChar(0x2075));
        return tr("Inertia about the centre of mass (%1, %2):\n%3  %4  %5\n%6  %7  %8\n%9  %10  "
                  "%11")
            .arg(which, unit, n(I.at(0, 0) * scale), n(I.at(0, 1) * scale), n(I.at(0, 2) * scale),
                 n(I.at(1, 0) * scale), n(I.at(1, 1) * scale), n(I.at(1, 2) * scale),
                 n(I.at(2, 0) * scale))
            .arg(n(I.at(2, 1) * scale), n(I.at(2, 2) * scale));
    };
    const QString header =
        weighed
            ? tr("%1: density %2 g/%3\n\n").arg(materialName, n(material->density / 1000.0), cm3)
            : QString();
    // The part's exact counterpart (an import's bodies as read, a primitive's
    // exact form) is measured, integrated on its exact faces, once, with the
    // integration's estimate of its error; any other part as modelled, and
    // ideally below.
    if (const topo::Solid* exact = m_document->exactSolid()) {
        // Exact to what its file gives its edges, and said so (goal 6): how far
        // its edges were let stand off its faces, where that is past the
        // model's resolution, and the integration's estimate of its error,
        // which counts them, where that is past a billionth or short of the
        // tolerance asked for (its note says so). An import's faces are
        // integrated as they were imported; a part built, or partly built, on
        // its exact faces.
        double standOff = 0.0;
        for (const auto& edge : exact->edges()) {
            if (edge.alive) standOff = std::max(standOff, edge.tolerance);
        }
        const bool tolerant = standOff > topo::exactTolerance(*exact).linear;
        const bool imported = madeOfImportsAlone(*m_document);
        // Exact of what the part is; of a flat import, that is its flat faces.
        const QString first =
            m_document->exactNoteKind() == doc::ExactNoteKind::ImportedInFlatFaces
                ? header + tr("An imported body in the part could not be read exactly: it is "
                              "measured as it is here, in flat faces.\n\n")
                : header;
        MassText wording = [=](const model::IdealMassProperties* measured, const QString& why) {
            if (measured == nullptr) {
                return first +
                       (imported ? tr("Exact (integrated on its faces as they were imported):\n")
                                 : tr("Exact (integrated on its exact faces):\n")) +
                       why;
            }
            const QString within =
                QString::number(100.0 * measured->estimatedError, 'g', 2) + QLatin1Char('%');
            QString said;
            if (tolerant) {
                said = imported
                           ? tr("Exact to %1 %2, as its file gives its edges (integrated on its "
                                "faces as they were imported; its volume and area to within %3):\n")
                           : tr("Exact to %1 %2, as its file gives its edges (integrated on its "
                                "exact faces; its volume and area to within %3):\n");
                // A bound the reader set with a little to spare: its first digits say it.
                said = said.arg(QString::number(standOff / per, 'g', 3), u, within);
            } else if (measured->estimatedError > 1e-9 || !measured->note.empty()) {
                said = imported ? tr("Exact (integrated on its faces as they were imported; its "
                                     "volume and area to within %1):\n")
                                : tr("Exact (integrated on its exact faces; its volume and area "
                                     "to within %1):\n");
                said = said.arg(within);
            } else {
                said = imported ? tr("Exact (integrated on its faces as they were imported):\n")
                                : tr("Exact (integrated on its exact faces):\n");
            }
            return first + said + measures(measured->properties) + QStringLiteral("\n\n") +
                   inertia(measured->properties, tr("exact"));
        };
        // On a worker by the faceted path's rule: always, or in Auto, for a
        // part with many curved faces.
        std::size_t curved = 0;
        for (const auto& face : exact->faces()) {
            curved += face.alive && face.exactSurface &&
                              face.exactSurface->kind() != geo::SurfaceKind::Plane
                          ? 1
                          : 0;
        }
        const bool onWorker = m_rebuildMode == RebuildMode::Always ||
                              (m_rebuildMode == RebuildMode::Auto && curved >= kWorkerIdealFaces);
        if (onWorker) {
            // Shared, not copied: the counterpart is never changed once made.
            measureOnWorker(verb, m_document->sharedExactSolid(), material, std::move(wording));
            return;
        }
        const auto measured = model::MassPropertiesCalculator::computeIdeal(*exact, density);
        if (!measured.properties.valid) {
            refused(measured.properties);
            return;
        }
        QMessageBox::information(this, verb, wording(&measured, {}));
        return;
    }
    const model::MassProperties modelled =
        model::MassPropertiesCalculator::compute(*solid, density);
    if (!modelled.valid) {
        refused(modelled);
        return;
    }

    // Faces that approximate a curved surface: without any, the part is
    // exactly as modelled.
    std::size_t curved = 0;
    for (const auto& face : solid->faces()) curved += face.analyticSurface ? 1 : 0;
    bool curvedEdges = false;
    for (const auto& edge : solid->edges()) {
        curvedEdges = curvedEdges || edge.analyticCurve || (edge.curve && edge.curve->degree() > 1);
    }
    if (curved == 0 && !curvedEdges) {
        QMessageBox::information(
            this, verb,
            header + measures(modelled) +
                tr("\n\nEvery face is flat, so the part is exactly as modelled.\n\n") +
                inertia(modelled, tr("as modelled")));
        return;
    }

    // As modelled, the facets (what Booleans and export use); ideally, the
    // surfaces they approximate. The ideal is null while it is measured, or
    // not there, for @p why.
    MassText wording = [=](const model::IdealMassProperties* ideal, const QString& why) {
        QString text = header + tr("As modelled (its facets, which Booleans and export use):\n") +
                       measures(modelled) +
                       tr("\n\nIdeal (on the curved surfaces the facets approximate):\n");
        if (ideal == nullptr) {
            return text + why + QStringLiteral("\n\n") + inertia(modelled, tr("as modelled"));
        }
        text += measures(ideal->properties);
        // What it was measured on, and how near it came, said apart: it is a
        // measurement refined towards the surfaces, not a closed form.
        if (ideal->onIdealSurfaces) {
            text += tr("\nMeasured on the ideal surfaces: every curved face on its own.");
        } else {
            if (!ideal->withoutIdeal.empty()) {
                QStringList faces;
                for (const auto& face : ideal->withoutIdeal) faces << QString::fromStdString(face);
                text += tr("\nNot all on the ideal surfaces: measured as modelled, with no "
                           "curved surface recorded: %1.")
                            .arg(faces.join(QStringLiteral(", ")));
            }
            if (ideal->partedEdges > 0) {
                text +=
                    tr("\nNot all on the ideal surfaces: %n edge(s) where the curved "
                       "surfaces on either side do not meet.",
                       "", ideal->partedEdges);
            }
        }
        const QString error = QString::number(ideal->estimatedError, 'g', 2);
        const QString tolerance = QString::number(ideal->tolerance, 'g', 2);
        if (ideal->withinTolerance) {
            text += tr("\nEstimated error %1 (relative), within the tolerance of %2.")
                        .arg(error, tolerance);
        } else if (ideal->refinement > 1) {
            text += tr("\nEstimated error %1 (relative): the tolerance of %2 was not reached; "
                       "refining stopped at %3 pieces an edge.")
                        .arg(error, tolerance)
                        .arg(ideal->refinement);
        } else {
            text += tr("\nIts error is not estimated: it was measured once, not refined.");
        }
        return text + QStringLiteral("\n\n") + inertia(ideal->properties, tr("ideal"));
    };

    const bool onWorker = m_rebuildMode == RebuildMode::Always ||
                          (m_rebuildMode == RebuildMode::Auto && curved >= kWorkerIdealFaces);
    if (!onWorker) {
        const auto ideal = model::MassPropertiesCalculator::computeIdeal(*solid, density);
        QMessageBox::information(
            this, verb,
            ideal.properties.valid ? wording(&ideal, {}) : wording(nullptr, notWorkedOut(ideal)));
        return;
    }
    // A copy: the part can be edited, or its tab closed, while it is measured.
    measureOnWorker(verb, model::Pattern::transformed(*solid, math::Mat4::identity()), material,
                    std::move(wording));
}

void MainWindow::measureOnWorker(const QString& verb, std::shared_ptr<const topo::Solid> solid,
                                 const std::optional<model::Material>& material, MassText text) {
    if (m_massTask) {
        // The box open is the measuring's, in its own words.
        statusBar()->showMessage(tr("Mass properties are already being measured"));
        return;
    }
    m_massText = std::move(text);
    m_massTask = std::make_unique<BackgroundTask<model::IdealMassProperties>>(
        [solid = std::move(solid), material](const std::atomic<bool>& cancelled) {
            return model::MassPropertiesCalculator::computeIdeal(
                *solid, material ? &*material : nullptr, 1e-10, &cancelled);
        });
    // Shown now, and the ideal filled in when it is measured; closing it
    // stops the measuring.
    auto* box = new QMessageBox(QMessageBox::Information, verb,
                                m_massText(nullptr, tr("Measuring...")), QMessageBox::Ok, this);
    box->setAttribute(Qt::WA_DeleteOnClose);
    // Found by its name: a message box on macOS has no title.
    box->setObjectName(QStringLiteral("massPropertiesBox"));
    connect(box, &QDialog::finished, this, [this] {
        if (m_massTask) m_massTask->cancel();
    });
    m_massBox = box;
    box->open();
    m_massTask->start([this] {
        QMetaObject::invokeMethod(this, &MainWindow::onMassPropertiesFinished,
                                  Qt::QueuedConnection);
    });
    m_statusPrompt->setText(tr("Measuring mass properties..."));
    updateBusyIndicator();
}

void MainWindow::onMassPropertiesFinished() {
    if (!m_massTask || !m_massTask->finished()) return;
    const std::unique_ptr<BackgroundTask<model::IdealMassProperties>> task = std::move(m_massTask);
    updateBusyIndicator();
    m_statusPrompt->setText(tr("Ready"));
    if (!m_massBox) return;  // closed: nobody waits for it
    if (task->cancelled()) {
        m_massBox->setText(m_massText(nullptr, tr("Not measured: cancelled.")));
        return;
    }
    if (!task->error().empty()) {
        m_massBox->setText(m_massText(
            nullptr,
            tr("It could not be worked out: %1").arg(QString::fromStdString(task->error()))));
        return;
    }
    const auto ideal = task->take();
    m_massBox->setText(ideal.properties.valid ? m_massText(&ideal, {})
                                              : m_massText(nullptr, notWorkedOut(ideal)));
}

void MainWindow::onSectionPlane() {
    FeatureForm form(this, tr("Section Plane"), m_document->lengthUnit());
    auto* axis = form.choice(QStringLiteral("axis"), tr("Across:"), {tr("X"), tr("Y"), tr("Z")});
    auto* at = form.length(QStringLiteral("offset"), tr("At:"), 0.0, -1e6, 1e6);
    auto* keep = form.choice(QStringLiteral("keep"), tr("Keep:"),
                             {tr("What is below it"), tr("What is above it")});
    if (!form.exec()) return;
    math::Vec3 normal;
    (axis->currentIndex() == 0 ? normal.x : axis->currentIndex() == 1 ? normal.y : normal.z) = 1.0;
    // The shader keeps the points with n.p + w >= 0.
    const bool below = keep->currentIndex() == 0;
    const math::Vec3 n = below ? normal * -1.0 : normal;
    m_viewport->setSectionPlane(math::Vec4(n, below ? at->value() : -at->value()));
}

void MainWindow::editSketch(const std::shared_ptr<doc::Sketch>& sketch) {
    if (sketch) m_profileSketchId = sketch->id();
    m_document->editSketch(sketch);
    syncSketchView();
}

void MainWindow::syncSketchView() {
    if (!m_document || !m_viewport) return;
    doc::Sketch* editing = m_document->editedSketch().get();
    if (m_viewport->activeSketch() != editing) {
        // A tool mid-way through something holds points in the frame it
        // began in; however the frame changes (Edit or Finish Sketch, or an
        // undo that takes the sketch away), it starts again.
        if (m_viewport->activeTool()) m_viewport->activeTool()->cancel();
        m_viewport->setActiveSketch(editing);
        rebuildScene();
        refreshAllPanels();
    }
    for (QAction* action : {m_finishSketchAction, m_projectEdgesAction, m_constructionAction}) {
        if (action) action->setEnabled(editing != nullptr);
    }
    refreshSketchList();
}

void MainWindow::refreshSketchList() {
    if (!m_featureTreePanel || !m_document) return;
    std::vector<FeatureTreePanel::SketchRow> rows;
    const auto& tree = m_document->featureTree();
    for (const auto& sketch : m_document->sketches()) {
        FeatureTreePanel::SketchRow row;
        row.id = sketch->id();
        row.name = sketch->name();
        row.face = sketch->face();
        row.editing = sketch == m_document->editedSketch();
        for (size_t i = 0; i < tree.featureCount() && row.usedBy.empty(); ++i) {
            const doc::Feature* feature = tree.feature(i);
            if (feature == nullptr) continue;
            const auto sketches = feature->sketches();
            if (std::find(sketches.begin(), sketches.end(), sketch) != sketches.end()) {
                row.usedBy = feature->name();
            }
        }
        rows.push_back(std::move(row));
    }
    m_featureTreePanel->refreshSketches(rows, m_profileSketchId);
}

bool MainWindow::addFeature(std::unique_ptr<doc::Feature> feature, const QString& verb,
                            const std::shared_ptr<doc::Sketch>& wrapperSketch) {
    // The feature goes in as its step and the model is built once, on a
    // worker when builds are slow. It was built twice: first to try the
    // feature, always here on the GUI thread, then again to show it. One
    // that fails itself is refused when its build is shown
    // (settlePendingAdd).
    auto command =
        std::make_unique<doc::AddFeatureCommand>(*m_document, std::move(feature), wrapperSketch);
    PendingAdd pending;
    pending.document = m_document;
    pending.step = command.get();
    pending.feature = command->feature();
    pending.verb = verb;
    m_document->undoStack().push(std::move(command));
    pending.history = m_document->undoStack().revision();
    m_pendingAdds.put(std::move(pending));
    m_addRefused = false;
    rebuildFeatureTree();
    if (m_addRefused) return false;
    if (!rebuildRunning()) {
        if (m_document->failedFeatureIndex() >= 0) {
            statusBar()->showMessage(
                tr("%1 added, but an earlier feature fails to rebuild").arg(verb));
        } else {
            m_statusPrompt->setText(tr("%1 added.").arg(verb));
        }
    }
    // A sketch it takes is listed as used by it.
    refreshSketchList();
    return true;
}

std::shared_ptr<doc::Sketch> MainWindow::chosenSketch() {
    return m_document->findSketch(m_profileSketchId);
}

bool MainWindow::settlePendingAdd(doc::Document& document) {
    const auto taken = m_pendingAdds.take(document);
    if (!taken) return false;  // nothing added to it waits
    const PendingAdd& pending = *taken;
    // Anything done since the add (an undo, another step) settles it: the
    // feature, if it is still there, stays, failing like any other.
    if (document.undoStack().revision() != pending.history) return false;
    const auto index = document.featureTree().indexOf(pending.feature);
    if (!index || document.failedFeatureIndex() != static_cast<int>(*index)) return false;

    // It fails itself (a Cut that would leave nothing, an Intersect of
    // bodies that do not touch): withdrawn, leaving the part, and the undo
    // history, as they were.
    const QString reason = QString::fromStdString(document.lastBuildMessage());
    document.undoStack().withdraw(pending.step);
    m_addRefused = true;
    if (&document == m_document.get()) {
        rebuildFeatureTree();
    } else {
        for (DocTab& tab : m_tabs) {
            if (tab.document.get() == &document) tab.modelStale = true;  // built when shown
        }
    }
    statusBar()->showMessage(tr("%1 not added: %2").arg(pending.verb, reason));
    return true;
}

// ---------------------------------------------------------------------------
// Slots -- Feature Tree Panel
// ---------------------------------------------------------------------------

const doc::Feature* MainWindow::featureAt(int featureIndex) const {
    const auto& tree = m_document->featureTree();
    if (featureIndex < 0 || static_cast<size_t>(featureIndex) >= tree.featureCount()) {
        return nullptr;
    }
    return tree.feature(static_cast<size_t>(featureIndex));
}

void MainWindow::onFeatureDoubleClicked(int featureIndex) {
    const doc::Feature* feat = featureAt(featureIndex);
    if (!feat) return;

    // One dialog for all of the feature's values (it used to be one prompt
    // per parameter, with no way to back out of the ones already answered).
    const auto params = feat->parameters();
    const auto vectors = feat->vectors();
    const bool buildsBody = feat->createsNewBody();
    const std::string featureId = feat->featureID();
    const QString featureName = QString::fromStdString(feat->name());
    if (params.empty() && vectors.empty() && !buildsBody) {
        statusBar()->showMessage(
            tr("%1 has nothing to edit").arg(QString::fromStdString(feat->name())));
        return;
    }

    FeatureForm form(this, tr("Edit %1").arg(QString::fromStdString(feat->name())),
                     m_document->lengthUnit());
    // Each field shows the stored value as it is — a floor would turn a legal
    // 0 (a pointed cone's radius) into something else before anyone touched
    // it; the feature refuses a value it cannot use. Angles are shown in
    // degrees, counts as whole numbers, a choice as its names. What a field
    // showed is its baseline: a spin box rounds what it is given to its
    // decimals, so an untouched field is one that still shows that, and it
    // keeps the stored value exactly.
    using Kind = doc::Feature::ParameterKind;
    struct Field {
        std::function<double()> read;  ///< in the parameter's own units
        std::function<bool()> touched;
        /// The expression it is given, as kept; empty for a number
        /// (Phase 155). Null for a field that takes none.
        std::function<std::string()> expression;
    };
    std::map<std::string, Field> fields;
    // A length or an angle may be "=expression" of the document's
    // variables, kept with its units written.
    const auto resolverFor = [this](math::QuantityKind kind) -> QuantitySpinBox::Resolver {
        return [this, kind](const std::string& text,
                            std::string* why) -> std::optional<QuantitySpinBox::Worked> {
            const auto parsed = math::Expression::parse(text);
            if (!parsed) {
                if (why != nullptr) *why = "it is not an expression";
                return std::nullopt;
            }
            // As the part is built: its configuration laid over them (156).
            const auto variables = m_document->variables();
            const auto kept =
                math::normalized(*parsed, variables, kind, m_document->lengthUnit(), why);
            if (!kept) return std::nullopt;
            const auto q = math::evaluateQuantity(*kept, variables, why);
            if (!q) return std::nullopt;
            return QuantitySpinBox::Worked{
                kind == math::QuantityKind::Angle ? q->value * math::kRadToDeg : q->value,
                kept->toString()};
        };
    };
    const auto expressionOf = [&feat](const std::string& name) {
        const auto found = feat->parameterExpressions().find(name);
        return found != feat->parameterExpressions().end() ? found->second : std::string();
    };
    for (const auto& [name, value] : params) {
        const QString key = QString::fromStdString(name);
        switch (feat->parameterKind(name)) {
            case Kind::Angle: {
                auto* spin = form.angle(key, parameterLabel(name) + QStringLiteral(":"),
                                        value * math::kRadToDeg, -1e6, 1e6, 3);
                spin->setResolver(resolverFor(math::QuantityKind::Angle));
                if (const std::string kept = expressionOf(name); !kept.empty()) {
                    spin->setExpression(kept, value * math::kRadToDeg);
                }
                fields[name] = {[spin] { return spin->value() * math::kDegToRad; },
                                [spin, shown = spin->value()] { return spin->value() != shown; },
                                [spin] { return spin->expression(); }};
                break;
            }
            case Kind::Count: {
                auto* count = form.count(key, parameterLabel(name) + QStringLiteral(":"),
                                         static_cast<int>(std::lround(value)), 0, 1000000);
                fields[name] = {[count] { return static_cast<double>(count->value()); },
                                [count, shown = count->value()] { return count->value() != shown; },
                                nullptr};
                break;
            }
            case Kind::Choice: {
                QStringList names;
                for (const auto& choiceName : feat->parameterChoices(name)) {
                    names << tr(choiceName.c_str());
                }
                auto* choice = form.choice(key, parameterLabel(name) + QStringLiteral(":"), names);
                choice->setCurrentIndex(
                    std::clamp(static_cast<int>(std::lround(value)), 0,
                               std::max(0, static_cast<int>(names.size()) - 1)));
                fields[name] = {[choice] { return static_cast<double>(choice->currentIndex()); },
                                [choice, shown = choice->currentIndex()] {
                                    return choice->currentIndex() != shown;
                                },
                                nullptr};
                break;
            }
            case Kind::Number: {
                auto* spin = form.number(key, parameterLabel(name) + QStringLiteral(":"), value,
                                         -1e9, 1e9, 4);
                fields[name] = {[spin] { return spin->value(); },
                                [spin, shown = spin->value()] { return spin->value() != shown; },
                                nullptr};
                break;
            }
            case Kind::Length: {
                auto* spin = form.length(key, parameterLabel(name) + QStringLiteral(":"), value,
                                         -1e9, 1e9, 4);
                spin->setResolver(resolverFor(math::QuantityKind::Length));
                if (const std::string kept = expressionOf(name); !kept.empty()) {
                    spin->setExpression(kept, value);
                }
                fields[name] = {[spin] { return spin->value(); },
                                [spin, shown = spin->value()] { return spin->value() != shown; },
                                [spin] { return spin->expression(); }};
                break;
            }
        }
    }

    // Directions: kept, one of the six axis directions, or the way the face
    // or edge clicked on the part points. Points: their coordinates.
    const topo::Solid* part = m_document->exactOrFacetedSolid();
    const std::optional<math::Vec3> clicked =
        part != nullptr ? clickedDirection(*part, m_viewport->modelSelection()) : std::nullopt;
    const std::vector<std::pair<QString, math::Vec3>> axes = {
        {tr("+X"), math::Vec3::UnitX}, {tr("-X"), math::Vec3::UnitX * -1.0},
        {tr("+Y"), math::Vec3::UnitY}, {tr("-Y"), math::Vec3::UnitY * -1.0},
        {tr("+Z"), math::Vec3::UnitZ}, {tr("-Z"), math::Vec3::UnitZ * -1.0}};
    std::map<std::string, std::function<std::optional<math::Vec3>()>> vectorFields;
    for (const auto& [name, value] : vectors) {
        const QString key = QString::fromStdString(name);
        if (doc::Feature::isPoint(name)) {
            auto* x = form.length(key + QStringLiteral("X"), parameterLabel(name) + tr(" x:"),
                                  value.x, -1e9, 1e9, 4);
            auto* y = form.length(key + QStringLiteral("Y"), tr("y:"), value.y, -1e9, 1e9, 4);
            auto* z = form.length(key + QStringLiteral("Z"), tr("z:"), value.z, -1e9, 1e9, 4);
            vectorFields[name] = [x, y, z, sx = x->value(), sy = y->value(),
                                  sz = z->value()]() -> std::optional<math::Vec3> {
                if (x->value() == sx && y->value() == sy && z->value() == sz) return std::nullopt;
                return math::Vec3(x->value(), y->value(), z->value());
            };
            continue;
        }
        QStringList names{tr("As it is, %1").arg(formatPoint(value))};
        std::vector<math::Vec3> directions{value};
        for (const auto& [label, axis] : axes) {
            names << label;
            directions.push_back(axis);
        }
        if (clicked) {
            names << tr("As the face or edge clicked, %1").arg(formatPoint(*clicked));
            directions.push_back(*clicked);
            names << tr("Against the face or edge clicked");
            directions.push_back(*clicked * -1.0);
        }
        auto* choice = form.choice(key, parameterLabel(name) + QStringLiteral(":"), names);
        vectorFields[name] = [choice, directions]() -> std::optional<math::Vec3> {
            const int index = choice->currentIndex();
            if (index <= 0 || index >= static_cast<int>(directions.size())) return std::nullopt;
            return directions[static_cast<size_t>(index)];
        };
    }
    // What it refers to by name (Phase 157): a face of the part, kept as it
    // is or another of its flat faces.
    const auto references = feat->references();
    std::map<std::string, std::function<std::optional<std::string>()>> referenceFields;
    if (!references.empty()) {
        const std::vector<PlaneChoice> flat =
            part != nullptr ? planarFacesOf(*part) : std::vector<PlaneChoice>{};
        for (const auto& [name, value] : references) {
            QStringList names{
                value.empty() ? tr("None") : tr("As it is, %1").arg(QString::fromStdString(value))};
            std::vector<std::string> kept{value};
            for (const auto& face : flat) {
                names << face.text;
                kept.push_back(model::wholeFaceName(face.tag));
            }
            auto* choice = form.choice(QString::fromStdString(name),
                                       parameterLabel(name) + QStringLiteral(":"), names);
            referenceFields[name] = [choice, kept]() -> std::optional<std::string> {
                const int index = choice->currentIndex();
                if (index <= 0 || index >= static_cast<int>(kept.size())) return std::nullopt;
                return kept[static_cast<size_t>(index)];
            };
        }
    }
    QComboBox* result = buildsBody ? form.operationChoice(feat->operation()) : nullptr;
    if (!form.exec()) return;
    // A build that finished while the form was open may have taken the
    // feature away (one just added that failed itself is withdrawn, and
    // freed): it is found again by its ID, and only edited if it is there.
    const auto still = m_document->featureTree().indexOfId(featureId);
    if (!still) {
        statusBar()->showMessage(tr("%1 is gone: it was not changed").arg(featureName));
        return;
    }
    featureIndex = static_cast<int>(*still);
    feat = m_document->featureTree().feature(*still);

    std::map<std::string, double> changed;
    std::map<std::string, std::string> changedExpressions;  // empty: a number again
    for (const auto& [name, field] : fields) {
        if (field.touched()) changed[name] = field.read();
        if (field.expression && field.expression() != expressionOf(name)) {
            changedExpressions[name] = field.expression();
        }
    }
    std::map<std::string, math::Vec3> changedVectors;
    for (const auto& [name, read] : vectorFields) {
        if (const auto value = read()) changedVectors[name] = *value;
    }
    std::map<std::string, std::string> changedReferences;
    for (const auto& [name, read] : referenceFields) {
        if (const auto value = read(); value && *value != references.at(name)) {
            changedReferences[name] = *value;
        }
    }
    // Leave out what the feature refuses (a zero distance, too few segments,
    // an extrusion along its own sketch), and say so.
    QStringList refused;
    if (doc::Feature* target =
            m_document->featureTree().feature(static_cast<size_t>(featureIndex))) {
        for (const std::string& name : doc::refusedParameters(*target, changed)) {
            refused << parameterLabel(name);
            changed.erase(name);
        }
        for (const std::string& name : doc::refusedVectors(*target, changedVectors)) {
            refused << parameterLabel(name);
            changedVectors.erase(name);
        }
    }
    if (!refused.isEmpty()) {
        statusBar()->showMessage(
            tr("%1 cannot use the value given for: %2")
                .arg(QString::fromStdString(feat->name()), refused.join(QStringLiteral(", "))));
    }
    std::optional<doc::BodyOperation> operation;
    if (result) {
        const auto chosen = FeatureForm::operation(result);
        if (chosen != feat->operation()) operation = chosen;
    }
    if (changed.empty() && changedVectors.empty() && !operation && changedExpressions.empty() &&
        changedReferences.empty()) {
        return;
    }

    m_document->undoStack().push(std::make_unique<doc::EditFeatureCommand>(
        *m_document, feat, std::move(changed), operation, std::move(changedVectors),
        std::move(changedExpressions), std::move(changedReferences)));
    rebuildFeatureTree();
}

void MainWindow::onFeatureReordered(int fromIndex, int toIndex) {
    const doc::Feature* feat = featureAt(fromIndex);
    if (!feat || toIndex < 0 || fromIndex == toIndex) {
        rebuildFeatureTree();  // the panel may show a move that did not happen
        return;
    }
    m_document->undoStack().push(
        std::make_unique<doc::MoveFeatureCommand>(*m_document, feat, static_cast<size_t>(toIndex)));
    rebuildFeatureTree();
}

void MainWindow::onFeatureDeleteRequested(int featureIndex) {
    const doc::Feature* feat = featureAt(featureIndex);
    if (!feat) return;
    m_document->undoStack().push(std::make_unique<doc::RemoveFeatureCommand>(*m_document, feat));
    rebuildFeatureTree();
}

void MainWindow::onFeatureSuppressRequested(int featureIndex, bool suppress) {
    const doc::Feature* feat = featureAt(featureIndex);
    if (!feat || feat->isSuppressed() == suppress) return;
    m_document->undoStack().push(
        std::make_unique<doc::SetFeatureSuppressedCommand>(*m_document, feat, suppress));
    rebuildFeatureTree();
}

void MainWindow::onRollbackChanged(int newIndex) {
    if (newIndex == m_document->featureTree().rollbackIndex()) return;
    m_document->undoStack().push(std::make_unique<doc::SetRollbackCommand>(*m_document, newIndex));
    rebuildFeatureTree();
}

void MainWindow::rebuildFeatureTree() {
    DocTab* tab = activeTab();
    const bool onWorker =
        tab != nullptr && !m_assembly &&
        (m_rebuildMode == RebuildMode::Always ||
         (m_rebuildMode == RebuildMode::Auto &&
          (tab->lastBuildMs >= kWorkerRebuildMs || tab->lastBuildMs == kBuildTimeUnknown)));
    if (onWorker) {
        startRebuild();
        return;
    }
    QElapsedTimer clock;
    clock.start();
    const std::size_t before = m_document->leftOut().size();
    m_document->rebuildModel();
    if (tab) {
        tab->lastBuildMs = clock.elapsed();
        tab->modelStale = false;
    }
    noteBuildLeftOut(*m_document, before);
    showBuildResult();
}

void MainWindow::showBuildResult() {
    // A feature just added that fails itself is withdrawn, and the part as
    // it was is built and shown instead.
    if (settlePendingAdd(*m_document)) return;
    showFeatures();

    if (m_document->failedFeatureIndex() >= 0) {
        statusBar()->showMessage(tr("Feature rebuild failed at feature %1: %2")
                                     .arg(m_document->failedFeatureIndex())
                                     .arg(QString::fromStdString(m_document->lastBuildMessage())));
    }

    rebuildScene();
}

void MainWindow::startRebuild() {
    if (m_rebuildJob) {
        // One at a time: this one starts when the running one is done, from
        // the active document as it is then. A running rebuild of this same
        // document is out of date already, so it stops at its next feature;
        // one of another document finishes, and is applied to it.
        m_rebuildAgain = true;
        if (m_rebuildDocument == m_document) m_rebuildJob->cancel();
        return;
    }
    m_rebuildDocument = m_document;
    // Expressions worked out here, on the document itself (Phase 155): the
    // worker works them out on its copy, which goes when it is done, and
    // the parameters kept (and saved) are these.
    m_document->applyExpressions();
    m_rebuildJob = std::make_unique<RebuildJob>(*m_document);
    m_rebuildClock.start();
    // Posted from the worker to this window's thread. The destructor waits
    // for the worker, and Qt drops what is still queued for a deleted object.
    m_rebuildJob->start([this] {
        QMetaObject::invokeMethod(this, &MainWindow::onRebuildFinished, Qt::QueuedConnection);
    });
    m_rebuildPoll->start();
    m_statusPrompt->setText(tr("Rebuilding the model..."));
    updateBusyIndicator();
}

// ---------------------------------------------------------------------------
// WorkbenchHost: what the workbenches ask of the window (Phase 146)
// ---------------------------------------------------------------------------

bool MainWindow::backgroundWorkRunning() const {
    return m_rebuildJob != nullptr || m_exchange->busy() || m_assemblies->busy() ||
           m_openTask != nullptr || m_massTask != nullptr || m_reloadTask != nullptr;
}

std::vector<std::shared_ptr<doc::AssemblyDocument>> MainWindow::openAssemblies() {
    std::vector<std::shared_ptr<doc::AssemblyDocument>> assemblies;
    for (const DocTab& tab : m_tabs) {
        if (tab.assembly) assemblies.push_back(tab.assembly);
    }
    return assemblies;
}

void MainWindow::showStatus(const QString& message, int timeoutMs) {
    statusBar()->showMessage(message, timeoutMs);
}

QString MainWindow::currentStatus() {
    return statusBar()->currentMessage();
}

void MainWindow::setPrompt(const QString& text) {
    m_statusPrompt->setText(text);
}

bool MainWindow::onWorker(bool large) {
    return m_rebuildMode == RebuildMode::Always || (m_rebuildMode == RebuildMode::Auto && large);
}

void MainWindow::updateBusyIndicator() {
    const bool busy = backgroundWorkRunning();
    m_rebuildProgress->setVisible(busy);
    m_rebuildCancel->setVisible(busy);
    // Busy (no steps) until a rebuild, alone, knows how many features it has.
    m_rebuildProgress->setRange(0, 0);
    if (busy) updateRebuildProgress();
}

void MainWindow::updateRebuildProgress() {
    // Steps are shown for one piece of work alone that counts them: a
    // rebuild's features, or the parts of a STEP assembly as they are written.
    if (m_assemblies->busy() || m_openTask || m_massTask || m_reloadTask) return;
    if (m_rebuildJob && !m_exchange->busy()) {
        const int total = m_rebuildJob->total();
        if (total > 0) {
            m_rebuildProgress->setRange(0, total);
            m_rebuildProgress->setValue(m_rebuildJob->done());
        }
        return;
    }
    const auto importing = m_exchange->progress();
    if (importing && !m_rebuildJob) {
        m_rebuildProgress->setRange(0, static_cast<int>(importing->total));
        m_rebuildProgress->setValue(static_cast<int>(importing->written));
        m_statusPrompt->setText(tr("Importing %1: %2 of %3 parts written...")
                                    .arg(importing->file)
                                    .arg(importing->written)
                                    .arg(importing->total));
    }
}

void MainWindow::onRebuildFinished() {
    if (!m_rebuildJob || !m_rebuildJob->finished()) return;
    // The worker is done; destroying the job only joins its thread.
    const std::unique_ptr<RebuildJob> job = std::move(m_rebuildJob);
    const std::shared_ptr<doc::Document> document = std::move(m_rebuildDocument);
    bool again = std::exchange(m_rebuildAgain, false);
    if (!m_exchange->busy()) m_rebuildPoll->stop();  // an import's parts are still counted
    updateBusyIndicator();

    DocTab* tab = nullptr;
    for (DocTab& t : m_tabs) {
        if (t.document == document) tab = &t;
    }
    // A tab closed meanwhile has nothing to apply to.
    if (tab != nullptr) {
        doc::BuildResult result = job->takeResult();
        const bool cancelled = result.cancelled;
        const bool active = document == m_document;
        if (!cancelled && RebuildJob::stampOf(*document) == job->stamp()) {
            const std::size_t before = document->leftOut().size();
            document->applyBuild(std::move(result));
            noteBuildLeftOut(*document, before);
            tab->lastBuildMs = m_rebuildClock.elapsed();
            tab->modelStale = false;
            if (active && !again) {
                m_statusPrompt->setText(tr("Ready"));
                showBuildResult();
            } else if (!active) {
                settlePendingAdd(*document);  // its tab builds it when shown
            }
        } else {
            // Not applied: the model is behind its features until a rebuild
            // catches up — at once if it changed while this one ran, or when
            // its tab is next shown (after a Cancel, too).
            tab->modelStale = true;
            if (active && !cancelled) {
                again = true;
            } else if (active && !again) {
                m_statusPrompt->setText(tr("Ready"));
                statusBar()->showMessage(
                    tr("Rebuild cancelled: the model is as it was before the last change."), 10000);
            }
        }
    }
    if (again) startRebuild();  // the active document, as it is now
    // A report held for a first build (showHeldReports) is said once none is to come.
    if (reportsHeld()) {
        QMetaObject::invokeMethod(this, &MainWindow::showHeldReports, Qt::QueuedConnection);
    }
}

}  // namespace hz::ui
