
file(GLOB TEST_SOURCES ecs_test.cpp job_test.cpp system_test.cpp)

# Create an executable for the tests
add_executable(ArchUnitTests ${TEST_SOURCES})

# Link the test executable against GoogleTest and your target library (utils in this case)
target_link_libraries(ArchUnitTests VCore jsoncpp tinyxml2 ${OpenCV_LIBS} GTest::gtest_main)

# Add the tests to the CTest suite
include(GoogleTest)
gtest_discover_tests(ArchUnitTests)