file(GLOB TEST_SOURCES *.cpp)

# Create an executable for the tests
add_executable(RenderUnitTests ${TEST_SOURCES})

# Link the test executable against GoogleTest and your target library (utils in this case)
target_link_libraries(RenderUnitTests VCore GTest::gtest_main)

target_compile_definitions(
    RenderUnitTests PRIVATE VERNON_PIPELINE_TEST_ASSET_ROOT="${CMAKE_CURRENT_SOURCE_DIR}/assets/pipelines"
                            VERNON_COOKED_PIPELINE_TEST_ASSET_ROOT="${CMAKE_CURRENT_SOURCE_DIR}/assets/pipelines")
if(WIN32 AND CMAKE_SYSTEM_PROCESSOR MATCHES "^(AMD64|amd64|x86_64)$")
    vernon_link_cpu_pipeline_assets(RenderUnitTests
                                    "${CMAKE_CURRENT_SOURCE_DIR}/assets/pipelines/cpu_scale/cpu_scale.pipeline.json")
    target_compile_definitions(RenderUnitTests PRIVATE VERNON_HAS_CPU_PIPELINE_TEST_ASSET=1)
endif()

if(WIN32)
    add_custom_command(
        TARGET RenderUnitTests
        POST_BUILD
        COMMAND ${CMAKE_COMMAND} -E copy $<TARGET_FILE:osqp> $<TARGET_FILE_DIR:RenderUnitTests>)
    add_custom_command(
        TARGET RenderUnitTests
        POST_BUILD
        COMMAND ${CMAKE_COMMAND} -E copy_if_different $<TARGET_FILE:VernonRuntime> $<TARGET_FILE_DIR:RenderUnitTests>)
endif()

# Add the tests to the CTest suite
include(GoogleTest)
gtest_discover_tests(RenderUnitTests)
