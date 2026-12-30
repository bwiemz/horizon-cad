add_executable(hz_drafting_tests
    test_SpatialIndex.cpp
    test_EntityTransforms.cpp
    test_EntityGeometry.cpp
    test_Snapping.cpp
    test_PlotScene.cpp
    test_DimensionsAndText.cpp
    test_SpatialIndexPerf.cpp
    test_SketchPlane.cpp
    test_SketchPlaneEdgeCases.cpp
    test_DraftDocument.cpp
    test_Duplicates.cpp
    test_CurveEntities.cpp
)

target_link_libraries(hz_drafting_tests
    PRIVATE
        Horizon::Drafting
        GTest::gtest
        GTest::gtest_main
)

include(GoogleTest)
gtest_discover_tests(hz_drafting_tests DISCOVERY_TIMEOUT 120)
