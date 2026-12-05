add_executable(ProgramCoreUnitTests program_binding_test.cpp)
target_link_libraries(ProgramCoreUnitTests PRIVATE VernonProgramCore GTest::gtest_main)

add_executable(ProgramRuntimeTests program_runtime_test.cpp)
target_link_libraries(ProgramRuntimeTests PRIVATE VernonProgramCore GTest::gtest_main)

add_executable(ProgramGraphicsTests program_graphics_test.cpp)
target_link_libraries(ProgramGraphicsTests PRIVATE VernonEngine GTest::gtest)

add_custom_target(ProgramUnitTests DEPENDS ProgramCoreUnitTests ProgramRuntimeTests ProgramGraphicsTests)

# One asset root per target, since the scale Program is cooked for both the CPU and CUDA under one id.
set(VERNON_PROGRAM_TEST_ASSET_ROOT "${CMAKE_CURRENT_BINARY_DIR}/programs")
set(_vernon_test_programs "${CMAKE_CURRENT_SOURCE_DIR}/programs/test_programs.py")
target_compile_definitions(ProgramRuntimeTests
                           PRIVATE VERNON_PROGRAM_TEST_ASSET_ROOT="${VERNON_PROGRAM_TEST_ASSET_ROOT}")
target_compile_definitions(ProgramGraphicsTests
                           PRIVATE VERNON_PROGRAM_TEST_ASSET_ROOT="${VERNON_PROGRAM_TEST_ASSET_ROOT}")

# Each graphics device's copy of a graphics Program is under graphics/<target>/, all with the same id; the test mounts
# every one and the Program provider loads the running device's. OpenGL copies cook at GLSL 330 so the 3.3 device runs
# them too.
foreach(_target IN LISTS VERNON_GRAPHICS_TARGETS)
    set(_cook_options)
    if(_target STREQUAL "opengl")
        set(_cook_options COOK_OPTIONS --opengl-version 330)
    endif()
    foreach(_program triangle recorded_opaque recorded_blended)
        vernon_add_program_asset(
            ProgramTest_${_target}_${_program}
            SOURCE
            "${_vernon_test_programs}:${_program}"
            TARGET
            ${_target}
            ${_cook_options}
            OUTPUT_DIRECTORY
            "${VERNON_PROGRAM_TEST_ASSET_ROOT}/graphics/${_target}/tests/${_program}")
        target_link_libraries(ProgramGraphicsTests PRIVATE ProgramTest_${_target}_${_program})
    endforeach()
endforeach()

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
gtest_discover_tests(ProgramCoreUnitTests DISCOVERY_TIMEOUT 60)
gtest_discover_tests(ProgramRuntimeTests DISCOVERY_TIMEOUT 60)
vernon_add_gpu_tests(ProgramGraphicsTests)
