file(GLOB TEST_SOURCES *.cpp)

# Create an executable for the tests
add_executable(EditorModuleUnitTests ${TEST_SOURCES})

# Link the test executable against GoogleTest and your target library (utils in this case)
target_link_libraries(
    EditorModuleUnitTests
    VernonEngine
    lua::lua
    sol2::sol2
    GTest::gtest_main)

# Add the tests to the CTest suite
include(GoogleTest)
gtest_discover_tests(EditorModuleUnitTests DISCOVERY_TIMEOUT 60)
