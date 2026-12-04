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
gtest_discover_tests(AppUnitTests)
