
file(GLOB TEST_SOURCES *.cpp)
file(GLOB UTILS_SOURCES ../*.cpp)

# Create an executable for the tests
add_executable(LoggerUnitTests ${TEST_SOURCES} ${UTILS_SOURCES})

# Link the test executable against GoogleTest and your target library (utils in this case)
target_link_libraries(LoggerUnitTests GTest::gtest_main)

# Add the tests to the CTest suite
include(GoogleTest)
gtest_discover_tests(LoggerUnitTests)