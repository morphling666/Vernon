
if(UNIX)
    file(GLOB TEST_SOURCES serialize_test.cpp)
else()
    file(GLOB TEST_SOURCES *.cpp)
endif()
# Create an executable for the tests
add_executable(ReflectionUnitTests ${TEST_SOURCES})

# Link the test executable against GoogleTest and your target library (utils in this case)
target_link_libraries(ReflectionUnitTests VCore GTest::gtest_main)

# Add the tests to the CTest suite
include(GoogleTest)
gtest_discover_tests(ReflectionUnitTests)