set(CMAKE_AUTOMOC ON)
set(CMAKE_AUTORCC ON)

add_library(hz_ui STATIC
    include/horizon/ui/AiAssistantPanel.h
    include/horizon/ui/AiSettings.h
    include/horizon/ui/AiSettingsDialog.h
    include/horizon/ui/QtHttpTransport.h
    include/horizon/ui/Application.h
    include/horizon/ui/Logging.h
    include/horizon/ui/MainWindow.h
    include/horizon/ui/RecoveryManager.h
    include/horizon/ui/ViewportWidget.h
    include/horizon/ui/ComponentDragger.h
    include/horizon/ui/Triad.h
    include/horizon/ui/Tool.h
    include/horizon/ui/HelpWindow.h
    include/horizon/ui/GettingStartedTour.h
    include/horizon/ui/ToolManager.h
    include/horizon/ui/LineTool.h
    include/horizon/ui/CircleTool.h
    include/horizon/ui/SelectTool.h
    include/horizon/ui/ArcTool.h
    include/horizon/ui/RectangleTool.h
    include/horizon/ui/PolylineTool.h
    include/horizon/ui/MoveTool.h
    include/horizon/ui/OffsetTool.h
    include/horizon/ui/TrimTool.h
    include/horizon/ui/FilletTool.h
    include/horizon/ui/ChamferTool.h
    include/horizon/ui/BreakTool.h
    include/horizon/ui/ExtendTool.h
    include/horizon/ui/StretchTool.h
    include/horizon/ui/PolylineEditTool.h
    include/horizon/ui/MirrorTool.h
    include/horizon/ui/RotateTool.h
    include/horizon/ui/ScaleTool.h
    include/horizon/ui/Clipboard.h
    include/horizon/ui/PasteTool.h
    include/horizon/ui/RectArrayDialog.h
    include/horizon/ui/PolarArrayDialog.h
    include/horizon/ui/PropertyPanel.h
    include/horizon/ui/LayerPanel.h
    include/horizon/ui/LinearDimensionTool.h
    include/horizon/ui/RadialDimensionTool.h
    include/horizon/ui/AngularDimensionTool.h
    include/horizon/ui/LeaderTool.h
    include/horizon/ui/ConstraintTool.h
    include/horizon/ui/InsertBlockTool.h
    include/horizon/ui/InsertBlockDialog.h
    include/horizon/ui/TextTool.h
    include/horizon/ui/SplineTool.h
    include/horizon/ui/HatchTool.h
    include/horizon/ui/EllipseTool.h
    include/horizon/ui/MatchPropertiesTool.h
    include/horizon/ui/PolygonTool.h
    include/horizon/ui/GripManager.h
    include/horizon/ui/MeasureDistanceTool.h
    include/horizon/ui/MeasureAngleTool.h
    include/horizon/ui/MeasureAreaTool.h
    include/horizon/ui/IconGenerator.h
    include/horizon/ui/RibbonBar.h
    include/horizon/ui/OverlayRenderer.h
    include/horizon/ui/ViewportInputHandler.h
    include/horizon/ui/DrawingCache.h
    include/horizon/ui/PendingAdds.h
    include/horizon/ui/ViewportRenderer.h
    include/horizon/ui/FeatureTreePanel.h
    include/horizon/ui/AssemblyTreePanel.h
    include/horizon/ui/AssemblyWorkbench.h
    include/horizon/ui/DraftingCommands.h
    include/horizon/ui/DrawingWorkbench.h
    include/horizon/ui/DwgImport.h
    include/horizon/ui/ExchangeCommands.h
    include/horizon/ui/ModelPicks.h
    include/horizon/ui/PartCommands.h
    include/horizon/ui/PickTool.h
    include/horizon/ui/WorkbenchHost.h
    include/horizon/ui/EdgeRadiiTable.h
    include/horizon/ui/FeatureForm.h
    include/horizon/ui/MotionPlayer.h
    include/horizon/ui/QuantitySpinBox.h
    include/horizon/ui/VariablesDialog.h
    include/horizon/ui/ConfigurationsDialog.h
    include/horizon/ui/LocaleManager.h
    include/horizon/ui/CommandPalette.h
    include/horizon/ui/RecentFiles.h
    include/horizon/ui/Preferences.h
    include/horizon/ui/PreferencesDialog.h
    include/horizon/ui/RebuildJob.h
    include/horizon/ui/BackgroundTask.h
    include/horizon/ui/WorkerThread.h
    include/horizon/ui/TypedLength.h
    include/horizon/ui/TypedPoint.h
    include/horizon/ui/TypedUnits.h
    include/horizon/ui/PdfExport.h
    include/horizon/ui/SelfTest.h
    include/horizon/ui/ChainDimensionTool.h
    src/AiAssistantPanel.cpp
    src/AiSettings.cpp
    src/AiSettingsDialog.cpp
    src/AiSheetTools.cpp
    src/QtHttpTransport.cpp
    src/Application.cpp
    src/CrashReport.cpp
    src/HelpWindow.cpp
    src/GettingStartedTour.cpp
    src/Logging.cpp
    src/RecoveryManager.cpp
    src/RecentFiles.cpp
    src/Preferences.cpp
    src/PreferencesDialog.cpp
    src/RebuildJob.cpp
    src/SelfTest.cpp
    src/WorkerThread.cpp
    src/MainWindow.cpp
    src/EdgeRadiiTable.cpp
    src/FeatureForm.cpp
    src/QuantitySpinBox.cpp
    src/VariablesDialog.cpp
    src/ConfigurationsDialog.cpp
    src/LocaleManager.cpp
    src/CommandPalette.cpp
    src/ViewportWidget.cpp
    src/Triad.cpp
    src/ViewportInputHandler.cpp
    src/DrawingCache.cpp
    src/ViewportRenderer.cpp
    src/ViewCube.cpp
    src/ToolManager.cpp
    src/LineTool.cpp
    src/CircleTool.cpp
    src/SelectTool.cpp
    src/ArcTool.cpp
    src/RectangleTool.cpp
    src/PolylineTool.cpp
    src/MoveTool.cpp
    src/OffsetTool.cpp
    src/TrimTool.cpp
    src/FilletTool.cpp
    src/ChamferTool.cpp
    src/TypedLength.cpp
    src/TypedPoint.cpp
    src/TypedUnits.cpp
    src/PdfExport.cpp
    src/ChainDimensionTool.cpp
    src/BreakTool.cpp
    src/ExtendTool.cpp
    src/StretchTool.cpp
    src/PolylineEditTool.cpp
    src/MirrorTool.cpp
    src/RotateTool.cpp
    src/ScaleTool.cpp
    src/Clipboard.cpp
    src/PasteTool.cpp
    src/RectArrayDialog.cpp
    src/PolarArrayDialog.cpp
    src/PropertyPanel.cpp
    src/LayerPanel.cpp
    src/LinearDimensionTool.cpp
    src/RadialDimensionTool.cpp
    src/AngularDimensionTool.cpp
    src/LeaderTool.cpp
    src/ConstraintTool.cpp
    src/InsertBlockTool.cpp
    src/InsertBlockDialog.cpp
    src/TextTool.cpp
    src/SplineTool.cpp
    src/HatchTool.cpp
    src/EllipseTool.cpp
    src/MatchPropertiesTool.cpp
    src/PolygonTool.cpp
    src/GripManager.cpp
    src/MeasureDistanceTool.cpp
    src/MeasureAngleTool.cpp
    src/MeasureAreaTool.cpp
    src/IconGenerator.cpp
    src/RibbonBar.cpp
    src/OverlayRenderer.cpp
    src/FeatureTreePanel.cpp
    src/AssemblyTreePanel.cpp
    src/AssemblyWorkbench.cpp
    src/MotionPlayer.cpp
    src/DraftingCommands.cpp
    src/DrawingWorkbench.cpp
    src/DwgImport.cpp
    src/ExchangeCommands.cpp
    src/ModelPicks.cpp
    src/PartCommands.cpp
    src/PickTool.cpp
)

target_include_directories(hz_ui
    PUBLIC
        $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
        $<INSTALL_INTERFACE:include>
)

target_link_libraries(hz_ui
    PUBLIC
        Horizon::Math
        Horizon::Geometry
        Horizon::Render
        Horizon::Drafting
        Horizon::Document
        Horizon::FileIO
        Horizon::Constraint
        Horizon::Modeling
        Qt6::Core
        Qt6::Gui
        Qt6::Widgets
        Qt6::OpenGLWidgets
        Qt6::Network
        Horizon::AI
        spdlog::spdlog
)

# Help > About: the version and revision (Horizon::Version) and the build type
# the library was built from.
target_link_libraries(hz_ui PRIVATE Horizon::Version)
# A crash's minidump (Phase 167).
if(WIN32)
    target_link_libraries(hz_ui PRIVATE Dbghelp)
endif()
target_compile_definitions(hz_ui PRIVATE
    HZ_BUILD_TYPE="$<IF:$<CONFIG:>,unspecified,$<CONFIG>>"
)

# The user guide (Phase 168): the Markdown pages of docs/guide, compiled in
# at :/guide and shown by Help > User Guide. A page added there is picked up
# at the next configure.
file(GLOB HZ_GUIDE_PAGES CONFIGURE_DEPENDS ${CMAKE_SOURCE_DIR}/docs/guide/*.md)
qt_add_resources(hz_ui "guide"
    PREFIX "/guide"
    BASE ${CMAKE_SOURCE_DIR}/docs/guide
    FILES ${HZ_GUIDE_PAGES}
)

add_library(Horizon::UI ALIAS hz_ui)
