file(GLOB TEST_SOURCES *.cpp)
list(
    FILTER
    TEST_SOURCES
    EXCLUDE
    REGEX
    ".*_fuzz_target\\.cpp$")
list(
    REMOVE_ITEM
    TEST_SOURCES
    "${CMAKE_CURRENT_SOURCE_DIR}/render_scene_test.cpp"
    "${CMAKE_CURRENT_SOURCE_DIR}/terrain_patch_test.cpp")

# Create an executable for the tests
add_executable(RenderUnitTests ${TEST_SOURCES})

target_link_libraries(RenderUnitTests PRIVATE VernonEngine GTest::gtest)

target_compile_definitions(RenderUnitTests
                           PRIVATE VERNON_RENDER_TEST_ASSET_ROOT="${CMAKE_CURRENT_SOURCE_DIR}/assets/pipelines")

if(WIN32)
    add_custom_command(
        TARGET RenderUnitTests
        POST_BUILD
        COMMAND ${CMAKE_COMMAND} -E copy $<TARGET_FILE:osqp> $<TARGET_FILE_DIR:RenderUnitTests>)
endif()

add_executable(RenderSceneTests render_scene_test.cpp terrain_patch_test.cpp)
target_link_libraries(RenderSceneTests PRIVATE VernonRenderScene GTest::gtest_main)

# Add the tests to the CTest suite. On the GL 3.3 device the frame runs the compatibility tier, so it runs the frame
# tests.
vernon_add_gpu_tests(RenderUnitTests FILTER_opengl33
                     "FrameGraph*:RenderGraphCompileTest.*:RenderTablesTest.*:SceneFrameTest.*:SceneViewportTest.*")
gtest_discover_tests(RenderSceneTests DISCOVERY_TIMEOUT 60)

# Fuzz targets (requires Clang with libFuzzer)
if(VERNON_ENABLE_FUZZER)
    file(GLOB FUZZ_SOURCES *_fuzz_target.cpp)
    foreach(FUZZ_SRC ${FUZZ_SOURCES})
        get_filename_component(FUZZ_NAME ${FUZZ_SRC} NAME_WE)
        add_executable(${FUZZ_NAME} ${FUZZ_SRC})
        target_link_libraries(${FUZZ_NAME} PRIVATE VernonRenderScene)
        target_compile_options(${FUZZ_NAME} PRIVATE -fsanitize=fuzzer,address,undefined -fno-omit-frame-pointer -g)
        target_link_options(${FUZZ_NAME} PRIVATE -fsanitize=fuzzer,address,undefined)
    endforeach()
endif()
