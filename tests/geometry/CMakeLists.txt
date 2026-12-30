add_executable(hz_geometry_tests
    test_NurbsCurve.cpp
    test_SurfaceBuilder.cpp
    test_NurbsSurface.cpp
    test_AnalyticSurfaces.cpp
    test_TorusToItsAxis.cpp
    test_SurfaceRecognition.cpp
    test_Curve3.cpp
    test_Pcurve.cpp
    test_ToNurbs.cpp
    test_Triangulate2D.cpp
    test_IsoCurve.cpp
    test_Outline.cpp
    test_SignedDistance.cpp
    test_IntersectionCurve.cpp
    test_IntersectCurveSurface.cpp
    test_IntersectCurveCurve.cpp
    IntersectOracle.cpp
    test_IntersectPlane.cpp
    test_IntersectCoaxial.cpp
    test_IntersectGeneral.cpp
    test_IntersectSingular.cpp
    test_IntersectTouching.cpp
    test_IntersectRobust.cpp
    test_IntersectAligned.cpp
    test_IntersectFaces.cpp
    test_IntersectBench.cpp
)

target_link_libraries(hz_geometry_tests
    PRIVATE
        Horizon::Geometry
        GTest::gtest
        GTest::gtest_main
)

# How the intersection library puts together what it could not do.
target_include_directories(hz_geometry_tests PRIVATE ${CMAKE_SOURCE_DIR}/src/geometry/src)

include(GoogleTest)
gtest_discover_tests(hz_geometry_tests DISCOVERY_TIMEOUT 120)
