set(VERNON_DSL_SOURCE_DIR
    ""
    CACHE PATH "Optional local VernonDSL checkout override")

if(NOT TARGET VCore)
    message(FATAL_ERROR "IncludeProgram.cmake must be included after creating VCore")
endif()

set(VERNON_ENABLE_CUDA_RUNTIME
    ON
    CACHE BOOL "Enable CUDA Program runtime")
set(VERNON_ENABLE_VULKAN_RUNTIME
    OFF
    CACHE BOOL "Enable Vulkan Program runtime")

find_program(VERNON_UV_EXECUTABLE uv REQUIRED)
if(VERNON_DSL_SOURCE_DIR)
    if(NOT EXISTS "${VERNON_DSL_SOURCE_DIR}/source/lib/runtime/CMakeLists.txt")
        message(FATAL_ERROR "VERNON_DSL_SOURCE_DIR must point to a VernonDSL checkout")
    endif()
    set(_vernon_runtime_source_dir "${VERNON_DSL_SOURCE_DIR}/source/lib/runtime")
    message(STATUS "Using local VernonDSL runtime: ${_vernon_runtime_source_dir}")
else()
    execute_process(
        COMMAND "${VERNON_UV_EXECUTABLE}" run --no-sync python -m vernon_dsl.runtime_source --cmake-dir
        WORKING_DIRECTORY "${CMAKE_SOURCE_DIR}"
        RESULT_VARIABLE vernon_runtime_discovery_result
        OUTPUT_VARIABLE _vernon_runtime_source_dir
        ERROR_VARIABLE vernon_runtime_discovery_error
        OUTPUT_STRIP_TRAILING_WHITESPACE)
    if(NOT
       vernon_runtime_discovery_result
       EQUAL
       0)
        message(
            FATAL_ERROR "Cannot locate VernonRuntime from vernon-lang. Run 'uv sync', or set VERNON_DSL_SOURCE_DIR.\n"
                        "${vernon_runtime_discovery_error}")
    endif()
    if(NOT EXISTS "${_vernon_runtime_source_dir}/CMakeLists.txt")
        message(FATAL_ERROR "vernon-lang returned an invalid runtime source directory")
    endif()
    message(STATUS "Using VernonRuntime from vernon-lang: ${_vernon_runtime_source_dir}")
endif()

# Static on every platform: mobile/web require it, and on desktop it removes the need to stage VernonRuntime/VernonRHI
# DLLs next to every executable and libvcore.
set(VERNON_RUNTIME_LIBRARY_TYPE
    STATIC
    CACHE STRING "Runtime library type: SHARED or STATIC")

set(_vernon_include_current_dir "${CMAKE_INCLUDE_CURRENT_DIR}")
set(CMAKE_INCLUDE_CURRENT_DIR OFF)
add_subdirectory("${_vernon_runtime_source_dir}" "${CMAKE_BINARY_DIR}/VernonRuntime")
set(CMAKE_INCLUDE_CURRENT_DIR "${_vernon_include_current_dir}")
target_link_libraries(VCore PUBLIC Vernon::Runtime Vernon::RHI)

# The cooker must come from the same VernonDSL as the Runtime above, so a local checkout cooks with its own Python
# sources and compiler module rather than the vernon-lang wheel installed in this project.
if(VERNON_DSL_SOURCE_DIR)
    set(_vernon_cook_project "${VERNON_DSL_SOURCE_DIR}")
    set(_vernon_cook_python_path "${VERNON_DSL_SOURCE_DIR}/python")
    file(
        GLOB_RECURSE
        VERNON_PROGRAM_COOK_DEPENDENCIES
        CONFIGURE_DEPENDS
        "${VERNON_DSL_SOURCE_DIR}/python/vernon_dsl/*.py"
        "${VERNON_DSL_SOURCE_DIR}/python/vernon_dsl/_native*"
        "${VERNON_DSL_SOURCE_DIR}/python/vernon_dsl/*.dll"
        "${VERNON_DSL_SOURCE_DIR}/python/vernon_dsl/*.so"
        "${VERNON_DSL_SOURCE_DIR}/python/vernon_dsl/*.dylib")
else()
    set(_vernon_cook_project "${CMAKE_SOURCE_DIR}")
    set(_vernon_cook_python_path)
    set(VERNON_PROGRAM_COOK_DEPENDENCIES "${CMAKE_SOURCE_DIR}/uv.lock")
endif()
execute_process(
    COMMAND "${VERNON_UV_EXECUTABLE}" run --no-sync --project "${_vernon_cook_project}" python -c
            "import sys; print(sys.executable)"
    RESULT_VARIABLE vernon_cook_python_result
    OUTPUT_VARIABLE VERNON_PROGRAM_COOK_PYTHON
    ERROR_VARIABLE vernon_cook_python_error
    OUTPUT_STRIP_TRAILING_WHITESPACE)
if(NOT
   vernon_cook_python_result
   EQUAL
   0)
    message(FATAL_ERROR "Cannot resolve the Python environment of ${_vernon_cook_project}. Run 'uv sync' there.\n"
                        "${vernon_cook_python_error}")
endif()
file(TO_CMAKE_PATH "${VERNON_PROGRAM_COOK_PYTHON}" VERNON_PROGRAM_COOK_PYTHON)
vernon_configure_program_cooker(
    PYTHON
    "${VERNON_PROGRAM_COOK_PYTHON}"
    PYTHON_PATH
    ${_vernon_cook_python_path}
    DEPENDS
    ${VERNON_PROGRAM_COOK_DEPENDENCIES})
