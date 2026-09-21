file(GLOB TEST_SOURCES *.cpp)

# Create an executable for the tests
add_executable(RenderUnitTests ${TEST_SOURCES})

# Link the test executable against GoogleTest and your target library (utils in this case)
target_link_libraries(RenderUnitTests VCore GTest::gtest_main)

target_compile_definitions(RenderUnitTests
                           PRIVATE VERNON_RENDER_TEST_ASSET_ROOT="${CMAKE_CURRENT_SOURCE_DIR}/assets/pipelines")

if(WIN32)
    add_custom_command(
        TARGET RenderUnitTests
        POST_BUILD
        COMMAND ${CMAKE_COMMAND} -E copy $<TARGET_FILE:osqp> $<TARGET_FILE_DIR:RenderUnitTests>)
    add_custom_command(
        TARGET RenderUnitTests
        POST_BUILD
        COMMAND ${CMAKE_COMMAND} -E copy_if_different $<TARGET_FILE:VernonRuntime> $<TARGET_FILE_DIR:RenderUnitTests>
        COMMAND ${CMAKE_COMMAND} -E copy_if_different $<TARGET_FILE:VernonRHI> $<TARGET_FILE_DIR:RenderUnitTests>)
endif()

# Add the tests to the CTest suite
include(GoogleTest)
gtest_discover_tests(RenderUnitTests)
