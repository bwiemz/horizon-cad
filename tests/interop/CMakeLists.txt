# The external-file acceptance suite (tests/interop/step/README.md): STEP
# files from other CAD systems, each read as its manifest says and brought
# through Horizon CAD unchanged. hz_step_acceptance writes what it finds for
# tools/interop/occt_check.py, which compares it with OpenCASCADE.
add_library(hz_step_acceptance_lib STATIC StepAcceptance.cpp)
target_include_directories(hz_step_acceptance_lib PUBLIC ${CMAKE_CURRENT_SOURCE_DIR})
target_link_libraries(hz_step_acceptance_lib
    PUBLIC
        Horizon::FileIO
        Horizon::Document
        Horizon::Modeling
        nlohmann_json::nlohmann_json
)

add_executable(hz_step_acceptance step_acceptance_main.cpp)
target_link_libraries(hz_step_acceptance PRIVATE hz_step_acceptance_lib)

# Pairs of exact solids and what the exact Boolean makes of them, and parts and
# their exact fillets, chamfers, shells and drafts, for tools/interop/
# occt_booleans.py, occt_blends.py, occt_shells.py, occt_drafts.py and
# occt_swept.py to do the same with OpenCASCADE.
add_executable(hz_boolean_cases boolean_cases_main.cpp)
target_include_directories(hz_boolean_cases
    PRIVATE
        ${CMAKE_SOURCE_DIR}/src/modeling/src
        ${CMAKE_SOURCE_DIR}/tests/modeling)
target_link_libraries(hz_boolean_cases
    PRIVATE
        Horizon::FileIO
        Horizon::Modeling
        nlohmann_json::nlohmann_json
)

add_executable(hz_interop_tests test_StepAcceptance.cpp test_StepExact.cpp test_OldParts.cpp)
target_include_directories(hz_interop_tests
    PRIVATE
        ${CMAKE_SOURCE_DIR}/src/modeling/src
        ${CMAKE_SOURCE_DIR}/tests/modeling)
target_compile_definitions(hz_interop_tests
    PRIVATE
        HZ_STEP_CORPUS_DIR="${CMAKE_CURRENT_SOURCE_DIR}/step"
        HZ_OLD_PART_DIR="${CMAKE_CURRENT_SOURCE_DIR}/old_parts")
target_link_libraries(hz_interop_tests
    PRIVATE
        hz_step_acceptance_lib
        GTest::gtest
        GTest::gtest_main
)

include(GoogleTest)
gtest_discover_tests(hz_interop_tests DISCOVERY_TIMEOUT 120 PROPERTIES LABELS interop)

# The OpenCASCADE checks' own comparisons (tools/interop/occt_check.py,
# occt_booleans.py, occt_blends.py, occt_shells.py, occt_drafts.py and
# occt_swept.py), run on readings a run kept: plain Python, no OpenCASCADE, no network.
find_package(Python3 COMPONENTS Interpreter QUIET)
if(Python3_Interpreter_FOUND)
    add_test(NAME OcctCheckSelfTest
        COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/test_occt_check.py)
    add_test(NAME OcctBooleansSelfTest
        COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/test_occt_booleans.py)
    add_test(NAME OcctBlendsSelfTest
        COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/test_occt_blends.py)
    add_test(NAME OcctShellsSelfTest
        COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/test_occt_shells.py)
    add_test(NAME OcctDraftsSelfTest
        COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/test_occt_drafts.py)
    add_test(NAME OcctSweptSelfTest
        COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/test_occt_swept.py)
endif()
