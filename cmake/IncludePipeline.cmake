set(VERNON_DSL_SOURCE_DIR
    "${CMAKE_SOURCE_DIR}/../VernonDSL"
    CACHE PATH "Path to the VernonDSL source tree")

if(NOT TARGET VCore)
    message(FATAL_ERROR "IncludePipeline.cmake must be included after creating VCore")
endif()
if(NOT EXISTS "${VERNON_DSL_SOURCE_DIR}/CMakeLists.txt")
    message(FATAL_ERROR "VERNON_DSL_SOURCE_DIR must point to VernonDSL")
endif()

set(VERNON_ENABLE_COMPILER
    OFF
    CACHE BOOL "" FORCE)
set(VERNON_ENABLE_RUNTIME
    ON
    CACHE BOOL "" FORCE)
set(VERNON_ENABLE_CUDA_RUNTIME
    ON
    CACHE BOOL "Enable CUDA pipeline runtime")
set(VERNON_ENABLE_VULKAN_RUNTIME
    OFF
    CACHE BOOL "Enable Vulkan pipeline runtime")

add_subdirectory("${VERNON_DSL_SOURCE_DIR}" "${CMAKE_BINARY_DIR}/VernonRuntime")
target_link_libraries(VCore PUBLIC Vernon::Runtime)
