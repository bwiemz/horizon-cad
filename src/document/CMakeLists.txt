add_library(hz_document STATIC
    src/Document.cpp
    src/CollaborationSession.cpp
    src/BuiltPart.cpp
    src/FeatureTree.cpp
    src/ExactCounterpart.cpp
    src/FormerNames.cpp
    src/FormerSwept.cpp
    src/SheetMetalFeature.cpp
    src/UndoStack.cpp
    src/Commands.cpp
    src/ModelCommands.cpp
    src/ConstraintCommands.cpp
    src/ConstraintSolveHelper.cpp
    src/ParameterRegistry.cpp
    src/ExpressionEngine.cpp
    src/Sketch.cpp
    src/AssemblyDocument.cpp
    src/AssemblyMates.cpp
    src/MotionStudy.cpp
    src/DocumentManager.cpp
    src/BillOfMaterials.cpp
    src/ConfigurationTable.cpp
)

target_include_directories(hz_document
    PUBLIC
        $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
        $<INSTALL_INTERFACE:include>
)

target_link_libraries(hz_document
    PUBLIC
        Horizon::Math
        Horizon::Geometry
        Horizon::Topology
        Horizon::Modeling
        Horizon::Constraint
        Horizon::Drafting
        nlohmann_json::nlohmann_json
)

add_library(Horizon::Document ALIAS hz_document)
