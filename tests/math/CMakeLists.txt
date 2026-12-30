add_executable(hz_math_tests
    test_Vec2.cpp
    test_Vec3.cpp
    test_Mat4.cpp
    test_Quaternion.cpp
    test_Transform.cpp
    test_BoundingBox.cpp
    test_RTree.cpp
    test_Expression.cpp
    test_ExpressionEdgeCases.cpp
    test_GridCell.cpp
    test_IdCounter.cpp
    test_IntervalBands.cpp
    test_Units.cpp
    test_Quantity.cpp
    test_CharConv.cpp
    test_ModelTolerance.cpp
    test_RobustPredicates.cpp
    test_PolynomialRoots.cpp
)

target_link_libraries(hz_math_tests
    PRIVATE
        Horizon::Math
        GTest::gtest
        GTest::gtest_main
)

include(GoogleTest)
gtest_discover_tests(hz_math_tests DISCOVERY_TIMEOUT 120)
