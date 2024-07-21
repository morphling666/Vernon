
file(GLOB TEST_SOURCES *.cpp)

# Create an executable for the tests
add_executable(RoboticsUnitTests ${TEST_SOURCES})

# Link the test executable against GoogleTest and your target library (utils in this case)
target_link_libraries(RoboticsUnitTests VCore jsoncpp tinyxml2 GTest::gtest_main)

# Add the tests to the CTest suite
include(GoogleTest)
gtest_discover_tests(RoboticsUnitTests)