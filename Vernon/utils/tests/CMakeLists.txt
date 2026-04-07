file(GLOB TEST_SOURCES *.cpp)
file(
    GLOB
    UTILS_SOURCES
    ../*.cpp
    ../../arch/ecs_old/*.cpp)

# Create an executable for the tests
add_executable(UtilsUnitTests ${TEST_SOURCES} ${UTILS_SOURCES})

# Link the test executable against GoogleTest and your target library (utils in this case)
target_link_libraries(
    UtilsUnitTests
    tinyxml2
    ${OpenCV_LIBS}
    nlohmann_json::nlohmann_json
    GTest::gtest_main)

# Add the tests to the CTest suite
include(GoogleTest)
gtest_discover_tests(UtilsUnitTests)
