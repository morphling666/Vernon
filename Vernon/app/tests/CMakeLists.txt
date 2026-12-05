file(
    GLOB
    TEST_SOURCES
    asset_bootstrap_test.cpp
    authored_roots_test.cpp
    ui_renderer_test.cpp
    ui_test.cpp)

# Create an executable for the tests
add_executable(AppUnitTests ${TEST_SOURCES})

# Link the test executable against GoogleTest and your target library (utils in this case)
target_link_libraries(AppUnitTests VernonEngine GTest::gtest_main)

# Add the tests to the CTest suite
include(GoogleTest)
# The UI tests open a window on a visible desktop, so they carry the label `gui`; `ctest -LE gui` skips them.
gtest_discover_tests(
    AppUnitTests
    TEST_FILTER
    "-UiTest.*:UiRendererTest.*"
    DISCOVERY_TIMEOUT
    60)
gtest_discover_tests(
    AppUnitTests
    TEST_FILTER
    "UiTest.*:UiRendererTest.*"
    DISCOVERY_TIMEOUT
    60
    PROPERTIES LABELS gui)
