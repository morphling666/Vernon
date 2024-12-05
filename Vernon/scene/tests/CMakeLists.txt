
file(GLOB TEST_SOURCES *.cpp)

# Create an executable for the tests
add_executable(SceneUnitTests ${TEST_SOURCES})

# Link the test executable against GoogleTest and your target library (utils in this case)
target_link_libraries(SceneUnitTests VCore nlohmann_json::nlohmann_json 
    ${OpenGLLIB} ${CocoaLIB} ${IOKitLIB} ${CoreVideoLIB} ${OpenCV_LIBS} GTest::gtest_main)

# Add the tests to the CTest suite
include(GoogleTest)
gtest_discover_tests(SceneUnitTests)