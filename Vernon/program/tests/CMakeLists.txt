file(GLOB PROGRAM_TEST_SOURCES *.cpp)

add_executable(ProgramUnitTests ${PROGRAM_TEST_SOURCES})
target_link_libraries(ProgramUnitTests VCore GTest::gtest_main)

set(VERNON_PROGRAM_TEST_ASSET_ROOT "${CMAKE_SOURCE_DIR}/Vernon/render/tests/assets/pipelines")
target_compile_definitions(ProgramUnitTests PRIVATE VERNON_PROGRAM_TEST_ASSET_ROOT="${VERNON_PROGRAM_TEST_ASSET_ROOT}")

if(WIN32 AND CMAKE_SYSTEM_PROCESSOR MATCHES "^(AMD64|amd64|x86_64)$")
    vernon_link_cpu_program_assets(ProgramUnitTests
                                   "${VERNON_PROGRAM_TEST_ASSET_ROOT}/cpu_scale/cpu_scale.program.json")
    target_compile_definitions(ProgramUnitTests PRIVATE VERNON_HAS_CPU_PROGRAM_TEST_ASSET=1)
endif()

if(WIN32)
    add_custom_command(
        TARGET ProgramUnitTests
        POST_BUILD
        COMMAND ${CMAKE_COMMAND} -E copy_if_different $<TARGET_FILE:VernonRuntime> $<TARGET_FILE_DIR:ProgramUnitTests>
        COMMAND ${CMAKE_COMMAND} -E copy_if_different $<TARGET_FILE:VernonRHI> $<TARGET_FILE_DIR:ProgramUnitTests>)
endif()

include(GoogleTest)
gtest_discover_tests(ProgramUnitTests)
