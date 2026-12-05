file(GLOB TEST_SOURCES *.cpp)
list(
    FILTER
    TEST_SOURCES
    EXCLUDE
    REGEX
    ".*_fuzz_target\\.cpp$")

# Create an executable for the tests
add_executable(TerrainUnitTests ${TEST_SOURCES})

# Link the test executable against GoogleTest and your target library (utils in this case)
target_link_libraries(TerrainUnitTests VernonEngine GTest::gtest_main)

if(WIN32)
    add_custom_command(
        TARGET TerrainUnitTests
        POST_BUILD
        COMMAND ${CMAKE_COMMAND} -E copy $<TARGET_FILE:osqp> $<TARGET_FILE_DIR:TerrainUnitTests>)
endif()

# Add the tests to the CTest suite
include(GoogleTest)
gtest_discover_tests(TerrainUnitTests DISCOVERY_TIMEOUT 60)

# Fuzz targets (requires Clang with libFuzzer)
if(VERNON_ENABLE_FUZZER)
    file(GLOB FUZZ_SOURCES *_fuzz_target.cpp)
    foreach(FUZZ_SRC ${FUZZ_SOURCES})
        get_filename_component(FUZZ_NAME ${FUZZ_SRC} NAME_WE)
        add_executable(${FUZZ_NAME} ${FUZZ_SRC})
        target_link_libraries(${FUZZ_NAME} PRIVATE VernonTerrain)
        target_compile_options(${FUZZ_NAME} PRIVATE -fsanitize=fuzzer,address,undefined -fno-omit-frame-pointer -g)
        target_link_options(${FUZZ_NAME} PRIVATE -fsanitize=fuzzer,address,undefined)
    endforeach()
endif()
