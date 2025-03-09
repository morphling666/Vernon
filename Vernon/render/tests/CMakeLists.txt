
file(GLOB TEST_SOURCES *.cpp)

# Create an executable for the tests
add_executable(RenderUnitTests ${TEST_SOURCES})

# Link the test executable against GoogleTest and your target library (utils in this case)
target_link_libraries(RenderUnitTests VCore GTest::gtest_main)

# Add the tests to the CTest suite
include(GoogleTest)
gtest_discover_tests(RenderUnitTests)