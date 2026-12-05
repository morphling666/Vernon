file(GLOB TEST_SOURCES *.cpp)
list(
    FILTER
    TEST_SOURCES
    EXCLUDE
    REGEX
    ".*_fuzz_target\\.cpp$")

add_executable(WorldUnitTests ${TEST_SOURCES})
target_link_libraries(WorldUnitTests PRIVATE VernonWorld GTest::gtest_main)

include(GoogleTest)
gtest_discover_tests(WorldUnitTests DISCOVERY_TIMEOUT 60)

# Fuzz targets (requires Clang with libFuzzer)
if(VERNON_ENABLE_FUZZER)
    file(GLOB FUZZ_SOURCES *_fuzz_target.cpp)
    foreach(FUZZ_SRC ${FUZZ_SOURCES})
        get_filename_component(FUZZ_NAME ${FUZZ_SRC} NAME_WE)
        add_executable(${FUZZ_NAME} ${FUZZ_SRC})
        target_link_libraries(${FUZZ_NAME} PRIVATE VernonWorld)
        target_compile_options(${FUZZ_NAME} PRIVATE -fsanitize=fuzzer,address,undefined -fno-omit-frame-pointer -g)
        target_link_options(${FUZZ_NAME} PRIVATE -fsanitize=fuzzer,address,undefined)
    endforeach()
endif()
