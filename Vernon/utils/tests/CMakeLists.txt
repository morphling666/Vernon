file(GLOB TEST_SOURCES *.cpp)

add_executable(UtilsUnitTests ${TEST_SOURCES})
target_link_libraries(
    UtilsUnitTests
    VernonUtils
    tinyxml2
    GTest::gtest_main)

# Add the tests to the CTest suite
include(GoogleTest)
gtest_discover_tests(UtilsUnitTests DISCOVERY_TIMEOUT 60)
