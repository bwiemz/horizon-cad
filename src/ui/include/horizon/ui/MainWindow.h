#pragma once

#include <QElapsedTimer>
#include <QMainWindow>
#include <QPointer>
#include <atomic>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <memory>
#include <nlohmann/json.hpp>
#include <optional>
#include <vector>

#include "horizon/document/AssemblyDocument.h"
#include "horizon/document/Document.h"
#include "horizon/document/DocumentManager.h"
#include "horizon/document/FeatureTree.h"
#include "horizon/fileio/ImportReport.h"
#include "horizon/fileio/StepFormat.h"
#include "horizon/geometry/MeshData.h"
#include "horizon/math/Vec2.h"
#include "horizon/modeling/MassProperties.h"
#include "horizon/topology/Solid.h"
#include "horizon/ui/BackgroundTask.h"
#include "horizon/ui/ExchangeCommands.h"
#include "horizon/ui/GettingStartedTour.h"
#include "horizon/ui/HelpWindow.h"
#include "horizon/ui/PendingAdds.h"
#include "horizon/ui/Preferences.h"
#include "horizon/ui/RebuildJob.h"
#include "horizon/ui/WorkbenchHost.h"

class QCloseEvent;
class QComboBox;
class QTimer;
class QLabel;
class QTabBar;
class QMenu;
class QProgressBar;
class QToolButton;
class QMessageBox;

namespace hz::ai {
struct DrawingMade;
struct DrawingRequest;
}  // namespace hz::ai

namespace hz::doc {
class Command;
}  // namespace hz::doc

namespace hz::ui {

class ViewportWidget;
class ToolManager;
class PropertyPanel;
class AiAssistantPanel;
class LayerPanel;
class RibbonBar;
class FeatureTreePanel;
class RecoveryManager;
class AssemblyTreePanel;
class AssemblyWorkbench;
class DrawingWorkbench;
class FeatureForm;
class DraftingCommands;
class PartCommands;

/// The main application window for Horizon CAD.
class MainWindow : public QMainWindow, private WorkbenchHost {
    Q_OBJECT

public:
    explicit MainWindow(QWidget* parent = nullptr);
    ~MainWindow() override;

    /// The document shown in the active tab (the blank backing document for
    /// an assembly tab).
    doc::Document* activeDocument() const { return m_document.get(); }

    /// The assembly shown in the active tab, or null when it is not one.
    doc::AssemblyDocument* activeAssembly() const { return m_assembly.get(); }

    /// Autosave and crash recovery for this window's documents.
    const RecoveryManager& recovery() const { return *m_recovery; }

    /// Open @p fileName (a drawing, part, assembly or DXF) in a tab of its
    /// own, or show its tab if it is already open, and remember it in File ▸
    /// Open Recent. Reports a failure to the user and returns false.
    bool openPath(const QString& fileName) override;

    /// Open each of @p fileNames, as from the command line.
    void openFiles(const QStringList& fileNames);

    /// Put @p prefs into effect: the autosave interval, the grid snap and the
    /// snap reach. The display unit is read where lengths are shown.
    void applyPreferences(const Preferences& prefs);

    /// When long work — a model rebuild, a STEP import, an interference
    /// check — runs on a worker thread: when it would freeze the window
    /// (Auto), always, or never.
    enum class RebuildMode { Auto, Always, Never };
    void setRebuildMode(RebuildMode mode) { m_rebuildMode = mode; }

    /// A rebuild is running on a worker.
    bool rebuildRunning() const { return m_rebuildJob != nullptr; }
    /// Anything is running on a worker.
    bool backgroundWorkRunning() const;

    /// What goes to a worker in Auto: a rebuild after one that took longer
    /// than this, a STEP file at least this big (a STEP assembly, whatever
    /// its size), an interference check of at least this many faces.
    static constexpr qint64 kWorkerRebuildMs = 300;
    /// A part's build time before it was first built here (opened, not
    /// built): Auto builds it on a worker, as a slow one.
    static constexpr qint64 kBuildTimeUnknown = -1;

    /// How many times a model has been tessellated for the view or for an
    /// export (ExchangeCommands::tessellations), rather than drawn or written
    /// with a mesh already made (for tests).
    std::uint64_t tessellations() const;

    /// The status line's words for a part's @p kind of exact note
    /// (Document::exactNoteKind), translated; empty for None. The note's
    /// detail, the technical reason, is its tooltip.
    static QString exactNoteText(doc::ExactNoteKind kind);
    static constexpr qint64 kWorkerImportBytes =
        ExchangeCommands::kWorkerImportBytes;  ///< and a file opened
    /// Mass Properties measures the ideal on a worker, in Auto, for a part
    /// with at least this many faces on curved surfaces.
    static constexpr std::size_t kWorkerIdealFaces = 100;

public slots:
    /// Write a recovery snapshot of every modified document that changed since
    /// its last one, and drop the snapshots of documents no longer modified.
    /// Runs on a timer (the "autosave/intervalSeconds" setting, default 120).
    void autosave();

    /// If an earlier session crashed, offer to reopen the documents it left
    /// modified. Called once the window is on screen.
    void offerRecovery();

    /// If an earlier session crashed, show the report it left (Phase 167):
    /// to save and attach to an issue, keep, or delete. Nothing is sent.
    /// Called once the window is on screen, before offerRecovery().
    void offerCrashReports();

    /// Help > User Guide (Phase 168): the guide, at the page for what is
    /// being worked on (a drawing, a sketch, a part, an assembly).
    void onUserGuide();
    /// That page ("parts.md").
    QString helpPageForContext() const;
    /// The guide's window, when it has been opened.
    HelpWindow* helpWindow() const { return m_help; }

    /// Help > Getting Started (Phase 168c): a short tour of the window.
    void onGettingStarted();
    /// The tour, once, the first time Horizon CAD starts (after crash
    /// reports and recovery have been offered).
    void offerTour();
    /// The tour, while it is shown.
    GettingStartedTour* tour() const { return m_tour; }

    /// File > Open Sample (Phase 168b). The samples shipped with the
    /// application: <exe dir>/samples, or HZ_SAMPLES_DIR.
    static QString sampleDirectory();
    /// Where they are copied to be opened, and so saved: "Horizon CAD
    /// Samples" in the user's documents, or HZ_SAMPLE_COPIES_DIR.
    static QString sampleCopiesDirectory();
    /// Open the sample @p fileName ("bracket.hzpart"): the samples are copied
    /// into sampleCopiesDirectory() (all of them, so an assembly finds its
    /// parts; none over a copy already there, which may have been changed),
    /// and the copy opened. False, and said, when it cannot be.
    bool openSample(const QString& fileName);

protected:
    /// Offers to save every modified document; ignores the close if the user
    /// cancels or a save fails.
    void closeEvent(QCloseEvent* event) override;

private slots:
    void onCommandPalette();
    /// Show the AI assistant and put the cursor in its request box.
    void showAssistant();
    void onNewFile();
    void onNewPart();
    void onNewAssembly();
    void onOpenFile();
    void onPreferences();
    /// Edit ▸ Document Units: the unit the active document shows and takes
    /// lengths in (Phase 154), as one undo step.
    void onDocumentUnits();
    /// Edit ▸ Variables: the document's variables, as one undo step
    /// (Phase 155).
    void onVariables();
    /// Edit ▸ Configurations: the part's design table, as one undo step
    /// (Phase 156).
    void onConfigurations();
    /// A configuration chosen in the feature tree, "" for none: the part
    /// built in it, one undo step.
    void onConfigurationChosen(const QString& name);
    void onAbout();
    void onSaveFile();
    void onSaveFileAs();
    void onTabChanged(int index);
    void onTabCloseRequested(int index);

    void onUndo();
    void onRedo();

    void onViewFront();
    void onViewTop();
    void onViewRight();
    void onViewIsometric();
    void onFitAll();
    /// The view fitted to what is selected in the drawing.
    void onZoomToSelection();

    void onSelectTool();
    void onLineTool();
    void onCircleTool();
    void onArcTool();
    void onRectangleTool();
    void onPolylineTool();
    void onMoveTool();
    void onOffsetTool();
    void onMirrorTool();
    void onRotateTool();
    void onScaleTool();
    void onTrimTool();
    void onFilletTool();
    void onChamferTool();
    void onBreakTool();
    void onExtendTool();
    void onStretchTool();
    void onPolylineEditTool();

    void onLinearDimTool();
    /// Dimension > Style: the drawing's dimension style, in a form.
    /// Make the registered tool called @p name the active one.
    void activateTool(const std::string& name);
    void onRadialDimTool();
    void onAngularDimTool();
    void onLeaderTool();
    void onTextTool();
    void onSplineTool();
    void onHatchTool();
    void onEllipseTool();
    void onPolygonTool();
    void onMatchPropertiesTool();

    void onMeasureDistanceTool();
    void onMeasureAngleTool();
    void onMeasureAreaTool();

    void onConstraintCoincident();
    void onConstraintHorizontal();
    void onConstraintVertical();
    void onConstraintPerpendicular();
    void onConstraintParallel();
    void onConstraintTangent();
    void onConstraintEqual();
    void onConstraintFixed();
    void onConstraintDistance();
    void onConstraintAngle();

    // Sketches (Phase 131): a new one on a principal plane (0 XY, 1 XZ,
    // 2 YZ), a face or a datum plane; editing one, and finishing it.
    void onNewSketchOnPlane(int which);
    void onNewSketchOnFace();
    void onNewSketchOnDatum();
    void onEditSketch();
    void onFinishSketch();
    /// Sketch: the part's edges chosen drawn straight onto the sketch edited
    /// (Phase 157), each following its edge when the part changes.
    void onProjectEdges();
    /// Sketch: the selected entities made construction geometry, or, when
    /// all of them are, made geometry of the profile again (Phase 157).
    void onToggleConstruction();

    void onMassProperties();
    void onSectionPlane();

    void onMouseMoved(const hz::math::Vec2& worldPos);
    void onSelectionChanged();

    void onFeatureDoubleClicked(int featureIndex);
    void onFeatureReordered(int fromIndex, int toIndex);
    void onFeatureDeleteRequested(int featureIndex);
    void onFeatureSuppressRequested(int featureIndex, bool suppress);
    void onRollbackChanged(int newIndex);

private:
    /// What is selected, for the assistant's get_selection tool. Not a slot:
    /// moc describes every slot's types, and MSVC failed on nlohmann::json's
    /// ("'tagMSG': an undefined class", from its conversion to anything).
    nlohmann::json assistantSelection() const;

    /// What a document's file lacks, kept to be said (showHeldReports): the file's name, and the
    /// report.
    struct HeldReport {
        QString file;
        io::ImportReport report;
    };

    /// One open document tab. Part/drawing tabs hold `document`; assembly
    /// tabs additionally hold `assembly` (with `document` acting as a blank
    /// backing document so the shared viewport always has one).
    struct DocTab {
        std::shared_ptr<doc::Document> document;
        std::shared_ptr<doc::AssemblyDocument> assembly;
        /// Tab caption without the modified marker.
        QString title;
        /// Identifies this document's autosave snapshot.
        quint64 recoveryKey = 0;
        /// Changed since its last snapshot (or never snapshotted).
        bool snapshotStale = true;
        /// Reopened from a crashed session and not saved since.
        bool recovered = false;
        /// Times it has been recovered without being saved since, this time
        /// included (RecoveryManager::Entry::recoveries, plus one).
        int recoveries = 0;
        /// How long its last model rebuild took, in milliseconds.
        qint64 lastBuildMs = 0;  ///< kBuildTimeUnknown before its first build here
        /// Its model's mesh, tessellated from its build number meshBuild:
        /// the scene is rebuilt for more than a new model (a sketch opened or
        /// closed, the tab shown again), and tessellates only a new one.
        std::shared_ptr<const geo::MeshData> mesh{};
        std::uint64_t meshBuild = 0;
        /// Its model is out of date: a rebuild for it was dropped while
        /// another tab was shown.
        bool modelStale = false;
        /// What is still to be said of what its document lacks: what reading a migrated part
        /// left out, held while its first build runs, and what a build left out of it
        /// (Document::migrated), said in one report once that build is applied.
        std::optional<HeldReport> heldReport{};
    };

    void createMenus();
    void createRibbonBar();
    void createStatusBar();
    /// A drafting aid was switched: keep it, with ortho and polar tracking
    /// never on together, and put it into effect.
    void onDraftingAidToggled(QAction* changed);
    /// The active tool's prompt, with what is typed for it.
    QString toolPrompt() const;
    void registerTools();
    void updateStatusBar();
    void rebuildFeatureTree();

    DocTab* activeTab();
    bool saveActiveDocument();
    /// The active part's first exact build, if it is migrated and that build is still to come (on
    /// a worker, or not yet started): made here, now, so that what it fails on is left out of the
    /// part (Document::applyBuild) before Save or Save As decides where it is written, and the
    /// file it was read from is not written over unasked (owner amendment A2).
    void settleFirstBuild();

    /// File ▸ Open Recent, rebuilt each time it opens.
    void rebuildRecentMenu();
    void rebuildSampleMenu();

    /// Show what the active document's last build gave: failures in the
    /// feature tree panel, and the model in the viewport.
    void showBuildResult();
    /// Rebuild the active document on a worker (see RebuildJob). One runs at
    /// a time: asked again, the running one stops and a new one starts from
    /// the document as it is by then.
    void startRebuild();
    /// A worker's rebuild is done: apply it if the document is where it was.
    void onRebuildFinished();
    void updateRebuildProgress();
    /// Show the progress bar and Cancel while anything runs on a worker.
    void updateBusyIndicator();

    /// A drawing or part file read into a document of its own, on a worker
    /// when the file is large (openOnWorker). A DWG's reading stops when
    /// @p cancelled is set.
    struct FileOpen {
        std::shared_ptr<doc::Document> document;  ///< null when it could not be read
        io::ImportReport report;
        std::string error;
    };
    static FileOpen readFile(const std::string& path, bool drawing,
                             const std::atomic<bool>* cancelled = nullptr);
    bool openOnWorker(const QString& fileName) const;
    /// Whether @p fileName is read as a drawing: a DXF or a DWG file.
    static bool isDrawingFile(const QString& fileName);
    /// Read @p fileName on a worker; its tab is added when it is read.
    bool startOpen(const QString& fileName, bool drawing);
    void onOpenFinished();
    /// Show @p document, just opened from @p fileName: in the tab already
    /// showing it if there is one, else a new tab; what could not be read of
    /// it; and in the recent files. Of a migrated part whose first build
    /// runs on a worker (Document::firstBuildPending), what could not be read
    /// is said once that build is applied, with what it left out.
    void showOpened(std::shared_ptr<doc::Document> document, const QString& fileName,
                    const QString& fallbackTitle, io::ImportReport report);
    /// A build of @p document was applied, its leftOut @p before items long before it: what the
    /// build added (a migrated part's first exact build that failed, Document::applyBuild) is
    /// held in its tab's report (DocTab::heldReport), its tab said to be incomplete, and the
    /// report said soon after (showHeldReports). A document no tab shows keeps it: a tab that
    /// opens it says it.
    void noteBuildLeftOut(const doc::Document& document, std::size_t before);
    /// Say the first tab's held report whose document's first build is not still to come (one
    /// still runs, or waits for the one running): one box, and the rest after it.
    void showHeldReports();
    /// Whether any tab holds a report still to be said.
    bool reportsHeld() const;
    /// The Mass Properties box's text, given the measure (null: none yet, or
    /// none, for the reason given).
    using MassText = std::function<QString(const model::IdealMassProperties*, const QString&)>;
    /// Measure @p solid ideally on a worker, as Mass Properties (@p verb)
    /// asked: its box shown at once in @p text's words while it is measured,
    /// and the measure filled in when it comes. @p solid is not changed while
    /// it is measured: a copy, or the part's exact counterpart. Refused, and
    /// said, while another is measured.
    void measureOnWorker(const QString& verb, std::shared_ptr<const topo::Solid> solid,
                         const std::optional<model::Material>& material, MassText text);
    void onMassPropertiesFinished();

    /// The window's size and position and where its docks are, kept across
    /// sessions.
    void saveWindowLayout() const;
    void restoreWindowLayout();
    /// Add a sketch on @p plane (one undo step) and start editing it; one
    /// on a part's face follows @p face, its whole name (Phase 157).
    void newSketchOn(const draft::SketchPlane& plane, const QString& where,
                     const std::string& face = {});
    /// Edit @p sketch (null: stop editing), and show it.
    void editSketch(const std::shared_ptr<doc::Sketch>& sketch);
    /// Show what the document is editing: the sketch view, with the solids
    /// placed in its frame, or the model; and the Finish Sketch action and
    /// the sketch list as they are.
    void syncSketchView();
    void refreshSketchList();
    /// For every watched file changed on disk: its tabs read again, then
    /// the components placing it refreshed.
    void pollPartFiles();
    /// Tabs showing @p path, changed on disk by another program: one without
    /// unsaved changes is read again; one with them asks whether to read it
    /// again, losing them, or keep its own. An assembly's tab says so only.
    /// True when a reading took over refreshing the components placing it.
    bool reloadTabsOf(const std::string& path);
    /// Read tab @p index's file again, into a new document in place of its
    /// own, and refresh the components placing it: here, or on a worker for
    /// a file openOnWorker() would read there, when the reading is done.
    /// @p asked: its unsaved changes were given up.
    void reloadTab(size_t index, bool asked);
    /// Put what was read of @p old's file in its tab's place. Refused, and
    /// said why, when it could not be read, or its tab has gone or has been
    /// changed meanwhile without @p asked.
    bool replaceTabDocument(const std::shared_ptr<doc::Document>& old, FileOpen read, bool asked);
    void onReloadFinished();
    // --- WorkbenchHost: what the workbenches ask of the window ---
    QWidget* dialogParent() override { return this; }
    doc::Document* currentDocument() override { return m_document.get(); }
    std::shared_ptr<doc::AssemblyDocument> currentAssembly() override { return m_assembly; }
    std::vector<std::shared_ptr<doc::AssemblyDocument>> openAssemblies() override;
    doc::DocumentManager& documents() override { return m_docManager; }
    ViewportWidget& viewport() override { return *m_viewport; }
    void showStatus(const QString& message, int timeoutMs) override;
    QString currentStatus() override;
    void setPrompt(const QString& text) override;
    bool onWorker(bool large) override;
    void backgroundWorkChanged() override;
    void addTab(std::shared_ptr<doc::Document> document, const QString& title) override;
    void addTabBehind(std::shared_ptr<doc::Document> document, const QString& title) override;
    void runTool(std::unique_ptr<Tool> tool) override;
    void endTool() override;

    /// Made the active tab unless @p behind.
    int addDocumentTab(std::shared_ptr<doc::Document> document,
                       std::shared_ptr<doc::AssemblyDocument> assembly, const QString& title,
                       bool behind = false);
    /// The AI assistant's make_drawing: a sheet, in a tab behind the active one.
    ai::DrawingMade makeDrawingForAssistant(const ai::DrawingRequest& request);
    void activateTabDocument();
    void rebuildScene() override;
    /// The status line's note of why the part in front has no exact
    /// counterpart where its bodies would give it one: its kind in the
    /// window's words (exactNoteText), its detail as the tooltip
    /// (Document::exactNote), shown while it has one.
    void updateExactNote();
    /// The part's features and sketches in their panel, with what the last build said of them.
    void showFeatures();
    void refreshAllPanels();
    void updateWindowTitle();

    bool isTabModified(const DocTab& tab) const;
    /// Whether @p tab's document (or assembly) was read from its file in
    /// part, and so is not saved over it (Document::leftOut).
    static bool isTabReadInPart(const DocTab& tab);
    /// Tell the user what reading `file` left out or changed, if anything —
    /// before a save could drop it for good. @p notSavedOver: the document
    /// read from it is kept from being saved over it (it was read in part).
    void showImportReport(const QString& file, const io::ImportReport& report,
                          bool notSavedOver = false) override;
    void reportLeftOut(const QString& fileName, const std::vector<std::string>& items) override;
    /// Whether @p fileName may be written: true unless it is the file the
    /// active document was read from in part, and its user, asked, keeps it.
    bool mayReplaceSource(const QString& fileName) override;
    QString currentTitle() override;
    void refreshPanels() override;
    void rebuildModel() override { rebuildFeatureTree(); }
    /// Add a feature at the end of the history, as one undoable step, and
    /// build the model once, on a worker when builds are slow. A feature
    /// that fails there itself (a Cut that would leave nothing, a fillet too
    /// big for its edge) is refused when that build is shown: the step is
    /// withdrawn, so the part and the undo history are as they were, with
    /// the reason in the status bar. Returns false when it was refused at
    /// once (a build here); true when it was added, or its build is still
    /// running. `wrapperSketch` is a profile sketch made for the feature,
    /// added and undone with it.
    bool addFeature(std::unique_ptr<doc::Feature> feature, const QString& verb,
                    const std::shared_ptr<doc::Sketch>& wrapperSketch = nullptr) override;
    std::shared_ptr<doc::Sketch> chosenSketch() override;
    void finishSketch() override { onFinishSketch(); }
    /// The feature at a panel row of the active part, or null.
    const doc::Feature* featureAt(int featureIndex) const;
    /// Undo (or redo) on the active document, and rebuild what it changed.
    void undoOrRedo(bool undo);
    /// Tab captions and the window title show which documents are modified.
    void refreshModifiedIndicators() override;
    void selectionChanged() override;
    /// The file of the part at @p path changed (saved, read again, changed
    /// by another program, or its edits discarded): the assemblies placing
    /// it and the drawings of it follow. @p report as refreshComponentsOf.
    void refreshUsersOf(const std::string& path, bool report = true);
    /// If the tab's document is modified, focus it and ask Save / Discard /
    /// Cancel. Returns false when the user cancels or the save fails.
    bool maybeSaveTab(int index);

    /// A build of @p document is shown or applied: if it was the one made
    /// for a feature just added, and nothing changed since, and the feature
    /// failed itself, withdraw it and build the part as it was. Returns
    /// whether it did.
    bool settlePendingAdd(doc::Document& document);

    /// Route a document's change notifications to the markers and autosave.
    void watchDocument(const std::shared_ptr<doc::Document>& document);
    /// Drop the tab's snapshot once its document is saved or closed.
    void forgetSnapshot(DocTab& tab);
    /// Show in the status bar that autosave is off (it could not start) or
    /// that its last write failed, with @p failure saying why; else nothing.
    /// Autosave turned off in the preferences shows nothing either.
    void showAutosaveState(const QString& failure = {});

    /// Tell the user a file operation failed and why, and log it.
    /// `summary` is e.g. "Could not open".
    void reportFileError(const QString& summary, const std::string& path,
                         const std::string& reason) override;
    QString tabTitleForPath(const std::string& path, const QString& fallback) const;

    ViewportWidget* m_viewport = nullptr;
    QTabBar* m_tabBar = nullptr;
    std::unique_ptr<ToolManager> m_toolManager;
    doc::DocumentManager m_docManager;
    /// Why the document manager's last part/assembly load failed.
    std::string m_lastLoadError;
    /// What the last native load left out (it skips malformed items).
    io::ImportReport m_lastLoadReport;
    std::unique_ptr<RecoveryManager> m_recovery;
    QTimer* m_autosaveTimer = nullptr;
    QTimer* m_partWatch = nullptr;  ///< polls the files open or placed for changes
    quint64 m_nextRecoveryKey = 1;
    std::vector<DocTab> m_tabs;
    std::shared_ptr<doc::Document> m_document;
    std::shared_ptr<doc::AssemblyDocument> m_assembly;
    PropertyPanel* m_propertyPanel = nullptr;
    LayerPanel* m_layerPanel = nullptr;
    AiAssistantPanel* m_aiPanel = nullptr;
    RibbonBar* m_ribbonBar = nullptr;
    FeatureTreePanel* m_featureTreePanel = nullptr;
    AssemblyTreePanel* m_assemblyTreePanel = nullptr;  ///< tabbed with the feature tree
    QAction* m_finishSketchAction = nullptr;
    QAction* m_projectEdgesAction = nullptr;  ///< only while a sketch is edited
    QAction* m_constructionAction = nullptr;  ///< only while a sketch is edited
    QMenu* m_modelMenu = nullptr;
    QMenu* m_viewMenu = nullptr;
    QAction* m_viewFitAllPlaceholder = nullptr;
    /// Put the ribbon's modelling commands in the Model menu (so the command
    /// palette, which reads the menus, finds them) and its Fit All in View.
    void completeMenusFromRibbon();
    /// The sketch Extrude and Revolve take when none is being edited: the
    /// one chosen in the sketch list, or last made or finished. Sketch ids
    /// are unique across documents, so another document's is simply not found.
    uint64_t m_profileSketchId = 0;
    QMenu* m_recentMenu = nullptr;
    QMenu* m_sampleMenu = nullptr;

    // Model rebuilds on a worker thread (Phase 114).
    RebuildMode m_rebuildMode = RebuildMode::Auto;
    std::unique_ptr<RebuildJob> m_rebuildJob;
    std::shared_ptr<doc::Document> m_rebuildDocument;  ///< what the job builds; kept alive
    bool m_rebuildAgain = false;                       ///< the document changed while the job ran
    PendingAdds m_pendingAdds;  ///< features added whose builds are yet to be seen
    bool m_addRefused = false;  ///< the last add was refused at once
    std::uint64_t m_tessellations = 0;
    QElapsedTimer m_rebuildClock;  ///< since the job started (monotonic)
    QProgressBar* m_rebuildProgress = nullptr;
    QToolButton* m_rebuildCancel = nullptr;
    QTimer* m_rebuildPoll = nullptr;
    std::unique_ptr<BackgroundTask<FileOpen>> m_openTask;
    /// A tab's file read again on a worker, the document it replaces and
    /// whether that one's changes were given up. Files changed meanwhile
    /// wait, each with the document whose changes were given up, if one's
    /// were: that answer holds for that document only.
    std::unique_ptr<BackgroundTask<FileOpen>> m_reloadTask;
    std::shared_ptr<doc::Document> m_reloadDocument;
    bool m_reloadAsked = false;
    std::vector<std::pair<std::string, std::weak_ptr<doc::Document>>> m_reloadQueue;
    QString m_openFile;
    bool m_openDrawing = false;
    /// The assembly commands (Phase 146); they reach the window through
    /// WorkbenchHost.
    std::unique_ptr<AssemblyWorkbench> m_assemblies;
    /// The drawing sheets made from parts (Phase 148), likewise.
    std::unique_ptr<DrawingWorkbench> m_drawings;
    /// File ▸ Import and File ▸ Export, and a STEP import on a worker,
    /// likewise.
    std::unique_ptr<ExchangeCommands> m_exchange;
    /// The commands that add a feature to the part, likewise.
    std::unique_ptr<PartCommands> m_part;
    /// The 2D drafting commands on the selection, and the clipboard.
    std::unique_ptr<DraftingCommands> m_drafting;
    /// The ideal mass properties being measured, the dialog waiting for them,
    /// and its text given them (null: still measuring; a reason: none).
    std::unique_ptr<BackgroundTask<model::IdealMassProperties>> m_massTask;
    QPointer<QMessageBox> m_massBox;
    QPointer<HelpWindow> m_help;
    QPointer<GettingStartedTour> m_tour;
    MassText m_massText;

    // Status bar widgets
    QLabel* m_statusCoords = nullptr;
    QLabel* m_statusPrompt = nullptr;
    QAction* m_actObjectSnap = nullptr;
    QAction* m_actGridSnap = nullptr;
    QAction* m_actOrtho = nullptr;
    QAction* m_actPolar = nullptr;
    QLabel* m_statusSelection = nullptr;
    QLabel* m_statusTool = nullptr;
    QLabel* m_autosaveWarning = nullptr;
    QLabel* m_exactNote = nullptr;
};

}  // namespace hz::ui
