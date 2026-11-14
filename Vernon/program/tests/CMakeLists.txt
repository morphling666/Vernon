add_executable(ProgramCoreUnitTests program_binding_test.cpp)
target_link_libraries(ProgramCoreUnitTests PRIVATE VernonProgramCore GTest::gtest_main)

add_executable(ProgramRuntimeTests program_runtime_test.cpp)
target_link_libraries(ProgramRuntimeTests PRIVATE VernonProgramCore GTest::gtest_main)

add_executable(ProgramGraphicsTests program_graphics_test.cpp)
target_link_libraries(
    ProgramGraphicsTests
    PRIVATE VernonEngine
            VernonBackendOpenGL
            VernonBackendRuntime
            GTest::gtest_main)

add_custom_target(ProgramUnitTests DEPENDS ProgramCoreUnitTests ProgramRuntimeTests ProgramGraphicsTests)

# One asset root per target, since the scale Program is cooked for both the CPU and CUDA under one id.
set(VERNON_PROGRAM_TEST_ASSET_ROOT "${CMAKE_CURRENT_BINARY_DIR}/programs")
set(_vernon_test_programs "${CMAKE_CURRENT_SOURCE_DIR}/programs/test_programs.py")
target_compile_definitions(ProgramRuntimeTests
                           PRIVATE VERNON_PROGRAM_TEST_ASSET_ROOT="${VERNON_PROGRAM_TEST_ASSET_ROOT}")
target_compile_definitions(ProgramGraphicsTests
                           PRIVATE VERNON_PROGRAM_TEST_ASSET_ROOT="${VERNON_PROGRAM_TEST_ASSET_ROOT}")

vernon_add_program_asset(
    ProgramTestOpenGLTriangle
    SOURCE
    "${_vernon_test_programs}:triangle"
    TARGET
    opengl
    OUTPUT_DIRECTORY
    "${VERNON_PROGRAM_TEST_ASSET_ROOT}/opengl/tests/triangle")
vernon_add_program_asset(
    ProgramTestOpenGLRecordedOpaque
    SOURCE
    "${_vernon_test_programs}:recorded_opaque"
    TARGET
    opengl
    OUTPUT_DIRECTORY
    "${VERNON_PROGRAM_TEST_ASSET_ROOT}/opengl/tests/recorded_opaque")
vernon_add_program_asset(
    ProgramTestOpenGLRecordedBlended
    SOURCE
    "${_vernon_test_programs}:recorded_blended"
    TARGET
    opengl
    OUTPUT_DIRECTORY
    "${VERNON_PROGRAM_TEST_ASSET_ROOT}/opengl/tests/recorded_blended")
target_link_libraries(ProgramGraphicsTests PRIVATE ProgramTestOpenGLTriangle ProgramTestOpenGLRecordedOpaque
                                                   ProgramTestOpenGLRecordedBlended)

# The cooker emits host CPU objects, which a cross build cannot link.
if(NOT CMAKE_CROSSCOMPILING)
    vernon_add_program_asset(
        ProgramTestCpuScale
        SOURCE
        "${_vernon_test_programs}:scale"
        TARGET
        cpu
        OUTPUT_DIRECTORY
        "${VERNON_PROGRAM_TEST_ASSET_ROOT}/cpu/tests/scale")
    vernon_add_program_asset(
        ProgramTestCpuSquare
        SOURCE
        "${_vernon_test_programs}:square"
        TARGET
        cpu
        OUTPUT_DIRECTORY
        "${VERNON_PROGRAM_TEST_ASSET_ROOT}/cpu/tests/square")
    vernon_add_program_asset(
        ProgramTestCpuOperators
        SOURCE
        "${_vernon_test_programs}:operators"
        TARGET
        cpu
        OUTPUT_DIRECTORY
        "${VERNON_PROGRAM_TEST_ASSET_ROOT}/cpu/tests/operators")
    target_link_libraries(ProgramRuntimeTests PRIVATE ProgramTestCpuScale ProgramTestCpuSquare ProgramTestCpuOperators)
    target_compile_definitions(ProgramRuntimeTests PRIVATE VERNON_HAS_CPU_PROGRAM_TEST_ASSET=1)
endif()

if(VERNON_ENABLE_CUDA_RUNTIME)
    vernon_add_program_asset(
        ProgramTestCudaScale
        SOURCE
        "${_vernon_test_programs}:scale"
        TARGET
        cuda
        OUTPUT_DIRECTORY
        "${VERNON_PROGRAM_TEST_ASSET_ROOT}/cuda/tests/scale")
    target_link_libraries(ProgramRuntimeTests PRIVATE ProgramTestCudaScale)
endif()

include(GoogleTest)
gtest_discover_tests(ProgramCoreUnitTests)
gtest_discover_tests(ProgramRuntimeTests)
gtest_discover_tests(ProgramGraphicsTests)
