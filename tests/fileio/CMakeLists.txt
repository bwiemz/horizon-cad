find_package(ZLIB REQUIRED)  # the 3MF package's ZIP, read back in its test

add_executable(hz_fileio_tests
    test_FlatPattern.cpp
    test_HoleCallouts.cpp
    test_GdtOnSheets.cpp
    test_AtomicFile.cpp
    test_LoadErrors.cpp
    test_MalformedInput.cpp
    test_PartFormat.cpp
    test_Migration.cpp
    test_AssemblyFormat.cpp
    test_BinaryFormat.cpp
    test_StepFormat.cpp
    test_StepFixtures.cpp
    test_StepFidelity.cpp
    test_StepCurved.cpp
    test_FlatImports.cpp
    test_StepExact.cpp
    test_StepPcurves.cpp
    test_BlendReaders.cpp
    test_StepRounded.cpp
    test_StepBlend.cpp
    test_StepSwept.cpp
    test_IntersectionCurveConsumers.cpp
    test_StepAssembly.cpp
    test_AssemblyStepExport.cpp
    test_DocumentUnits.cpp
    test_ExpressionsIO.cpp
    test_SketchFollowIO.cpp
    test_GltfExport.cpp
    test_ThreeMfExport.cpp
    test_ImportExport.cpp
    test_DxfFidelity.cpp
    test_ExportLimits.cpp
    test_SvgExport.cpp
    test_DxfText.cpp
    test_DrawingExport.cpp
    test_DrawingDocumentIO.cpp
    test_DrawingExact.cpp
    test_DrawingDimensionRenderer.cpp
    test_GeometricToleranceRenderer.cpp
    test_BalloonRenderer.cpp
    test_BomExport.cpp
    test_TitleBlockRenderer.cpp
)

target_compile_definitions(hz_fileio_tests
    PRIVATE
        HZ_STEP_FIXTURE_DIR="${CMAKE_CURRENT_SOURCE_DIR}/fixtures/step"
)

target_link_libraries(hz_fileio_tests
    PRIVATE
        Horizon::FileIO
        Horizon::Document
        Horizon::Modeling
        Horizon::Drafting
        GTest::gtest
        GTest::gtest_main
        ZLIB::ZLIB  # the 3MF package read back
)

include(GoogleTest)
gtest_discover_tests(hz_fileio_tests DISCOVERY_TIMEOUT 120)
