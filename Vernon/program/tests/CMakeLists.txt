add_executable(ProgramCoreUnitTests program_binding_test.cpp)
target_link_libraries(ProgramCoreUnitTests VernonProgramCore GTest::gtest_main)

add_executable(ProgramRuntimeTests program_runtime_test.cpp)
target_link_libraries(ProgramRuntimeTests VernonProgramCore GTest::gtest_main)

add_executable(ProgramGraphicsTests program_graphics_test.cpp)
target_link_libraries(
    ProgramGraphicsTests
    VCore
    VernonBackendOpenGL
    VernonBackendRuntime
    VernonRenderLegacyOpenGL
    VernonRenderPasses
    GTest::gtest_main)

add_custom_target(ProgramUnitTests DEPENDS ProgramCoreUnitTests ProgramRuntimeTests ProgramGraphicsTests)

set(VERNON_PROGRAM_TEST_ASSET_ROOT "${CMAKE_CURRENT_SOURCE_DIR}/assets/programs")
target_compile_definitions(ProgramRuntimeTests
                           PRIVATE VERNON_PROGRAM_TEST_ASSET_ROOT="${VERNON_PROGRAM_TEST_ASSET_ROOT}")
target_compile_definitions(ProgramGraphicsTests
                           PRIVATE VERNON_PROGRAM_TEST_ASSET_ROOT="${VERNON_PROGRAM_TEST_ASSET_ROOT}")

if(WIN32 AND CMAKE_SYSTEM_PROCESSOR MATCHES "^(AMD64|amd64|x86_64)$")
    vernon_link_cpu_program_assets(
        ProgramRuntimeTests "${VERNON_PROGRAM_TEST_ASSET_ROOT}/compute/cpu_scale/cpu_scale.program.json"
        "${VERNON_PROGRAM_TEST_ASSET_ROOT}/autodiff/cpu_square/cpu_square.program.json")
    target_compile_definitions(ProgramRuntimeTests PRIVATE VERNON_HAS_CPU_PROGRAM_TEST_ASSET=1)
endif()

if(WIN32)
    foreach(program_test_target IN ITEMS ProgramCoreUnitTests ProgramRuntimeTests ProgramGraphicsTests)
        add_custom_command(
            TARGET ${program_test_target}
            POST_BUILD
            COMMAND ${CMAKE_COMMAND} -E copy_if_different $<TARGET_FILE:VernonRuntime>
                    $<TARGET_FILE_DIR:${program_test_target}>
            COMMAND ${CMAKE_COMMAND} -E copy_if_different $<TARGET_FILE:VernonRHI>
                    $<TARGET_FILE_DIR:${program_test_target}>)
    endforeach()
endif()

include(GoogleTest)
gtest_discover_tests(ProgramCoreUnitTests)
gtest_discover_tests(ProgramRuntimeTests)
gtest_discover_tests(ProgramGraphicsTests)
