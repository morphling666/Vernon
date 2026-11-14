cmake_minimum_required(VERSION 3.11)

project(
    Vernon
    VERSION 0.1
    LANGUAGES C CXX)

set(CMAKE_INCLUDE_CURRENT_DIR ON)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)
set(CMAKE_POSITION_INDEPENDENT_CODE ON)

# Use CCACHE for Vernon building
set(VERNON_BUILD_USE_CCACHE
    OFF
    CACHE BOOL "Use CCache for Vernon building")

if(VERNON_BUILD_USE_CCACHE)
    find_program(CCACHE_PROGRAM ccache)

    if(CCACHE_PROGRAM)
        set_property(GLOBAL PROPERTY RULE_LAUNCH_COMPILE "${CCACHE_PROGRAM}")
        message(STATUS "CCACHE: ON ${CCACHE_PROGRAM}")
    else()
        message(FATAL_ERROR "Unable to find program ccache. Set VERNON_BUILD_USE_CCACHE to OFF")
    endif()
else()
    message(STATUS "CCACHE: OFF")
endif()

option(ENABLE_ISAACLAB "Enable Isaac Lab integration" OFF)
option(VERNON_ENABLE_WARNING_AS_ERROR "Wether to enable warning-as-error detection for Vernon" OFF)
option(VERNON_ENABLE_SANITIZERS "Enable AddressSanitizer + UBSan (use with Debug or RelWithDebInfo)" OFF)
option(
    VERNON_ENABLE_TSAN
    "Enable ThreadSanitizer for data-race detection (GCC/Clang only; mutually exclusive with VERNON_ENABLE_SANITIZERS)"
    OFF)
option(VERNON_ENABLE_FUZZER "Build fuzz targets with libFuzzer (requires Clang)" OFF)
if(VERNON_ENABLE_FUZZER
   AND NOT
       CMAKE_CXX_COMPILER_ID
       MATCHES
       "Clang")
    message(
        FATAL_ERROR "VERNON_ENABLE_FUZZER requires Clang (libFuzzer is not available with ${CMAKE_CXX_COMPILER_ID})")
endif()

if(VERNON_ENABLE_WARNING_AS_ERROR)
    if(CMAKE_CXX_COMPILER_ID STREQUAL "MSVC")
        string(APPEND CMAKE_CXX_FLAGS " /W4 /WX")
    else()
        string(
            APPEND
            CMAKE_CXX_FLAGS
            " -Wall -Wextra -Werror -Wno-unused-but-set-parameter -Wno-unused-variable -Wno-unused-but-set-variable -Wno-address"
        )
    endif()
endif()

add_compile_definitions(PROJECT_DIR=${CMAKE_CURRENT_SOURCE_DIR})

# Optional sanitizers for Debug (diagnose memory/UB/thread bugs). ASan+UBSan and TSan are mutually exclusive (cannot
# link in one binary).
if(VERNON_ENABLE_TSAN AND VERNON_ENABLE_SANITIZERS)
    message(FATAL_ERROR "VERNON_ENABLE_TSAN and VERNON_ENABLE_SANITIZERS cannot both be ON; choose one.")
endif()
if(VERNON_ENABLE_TSAN)
    # Set default build type if none is specified
    if(NOT CMAKE_BUILD_TYPE)
        set(CMAKE_BUILD_TYPE
            "Debug"
            CACHE STRING "Default to Debug build type" FORCE)
    endif()
    if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
        set(TSAN_FLAGS "-fsanitize=thread -fno-omit-frame-pointer -g")
        set(CMAKE_CXX_FLAGS
            "${CMAKE_CXX_FLAGS} ${TSAN_FLAGS}"
            CACHE STRING "" FORCE)
        set(CMAKE_EXE_LINKER_FLAGS
            "${CMAKE_EXE_LINKER_FLAGS} ${TSAN_FLAGS}"
            CACHE STRING "" FORCE)
        message(STATUS "Sanitizers enabled: ThreadSanitizer (data races)")
    else()
        message(WARNING "ThreadSanitizer is only supported with GCC/Clang; VERNON_ENABLE_TSAN ignored.")
    endif()
elseif(VERNON_ENABLE_SANITIZERS)
    # Set default build type if none is specified
    if(NOT CMAKE_BUILD_TYPE)
        set(CMAKE_BUILD_TYPE
            "Debug"
            CACHE STRING "Default to Debug build type" FORCE)
    endif()
    # AddressSanitizer (+ UBSan on GCC/Clang) for memory/UB bugs
    if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
        set(SANITIZER_FLAGS "-fsanitize=address,undefined -fno-omit-frame-pointer -g")
        set(CMAKE_CXX_FLAGS
            "${CMAKE_CXX_FLAGS} ${SANITIZER_FLAGS}"
            CACHE STRING "" FORCE)
        set(CMAKE_EXE_LINKER_FLAGS
            "${CMAKE_EXE_LINKER_FLAGS} ${SANITIZER_FLAGS}"
            CACHE STRING "" FORCE)
        message(STATUS "Sanitizers enabled: AddressSanitizer + UndefinedBehaviorSanitizer")
    elseif(MSVC)
        set(SANITIZER_FLAGS "/fsanitize=address")
        set(CMAKE_CXX_FLAGS
            "${CMAKE_CXX_FLAGS} ${SANITIZER_FLAGS}"
            CACHE STRING "" FORCE)
        set(CMAKE_EXE_LINKER_FLAGS
            "${CMAKE_EXE_LINKER_FLAGS} ${SANITIZER_FLAGS}"
            CACHE STRING "" FORCE)
        message(STATUS "Sanitizers enabled: AddressSanitizer (MSVC)")
    endif()
endif()

# Set default build type if none is specified
if(NOT CMAKE_BUILD_TYPE)
    set(CMAKE_BUILD_TYPE
        "Release"
        CACHE STRING "Default to Release build type" FORCE)
endif()

# Release also emits PDBs so profilers and crash dumps resolve symbols. /DEBUG turns off unreferenced-code removal and
# identical-code folding, which /OPT:REF and /OPT:ICF restore.
if(MSVC)
    add_compile_options("$<$<AND:$<CONFIG:Release>,$<COMPILE_LANGUAGE:C,CXX>>:/Zi>")
    add_link_options("$<$<CONFIG:Release>:/DEBUG;/OPT:REF;/OPT:ICF>")
endif()

# install python venv
include(cmake/PythonVenv.cmake)

# add git pre-commit hook which using python script
include(cmake/GitHook.cmake)

set(BUILD_TESTING
    OFF
    CACHE BOOL "Disable testing for external library" FORCE)

include(cmake/IncludeEigen.cmake)
include(cmake/IncludeGTest.cmake)
include(cmake/IncludeTinyxml2.cmake)
include(cmake/IncludeOsqp.cmake)
include(cmake/IncludeCDT.cmake)
include(cmake/IncludeClipper2.cmake)
include(cmake/ConanEnv.cmake)

include_eigen()
include_tinyxml2()
include_osqp()
include_cdt()
include_clipper2()

message(STATUS "toolchain file: ${CMAKE_TOOLCHAIN_FILE}")
message(STATUS "prefix path: ${CMAKE_PREFIX_PATH}")

# Find the prebuilt packages
find_package(OpenCV REQUIRED)
find_package(nlohmann_json CONFIG REQUIRED)
find_package(NLopt CONFIG REQUIRED)
find_package(assimp CONFIG REQUIRED)
find_package(
    Python 3
    COMPONENTS Interpreter Development.Module
    REQUIRED)
find_package(nanobind CONFIG REQUIRED)
find_package(symengine CONFIG REQUIRED)
find_package(lua REQUIRED)
find_package(sol2 REQUIRED)

if(CMAKE_SYSTEM_NAME STREQUAL "iOS")
    # Add SDL.xcodeproj as subproject
    include(ExternalProject)

    ExternalProject_Add(
        SDLFramework
        SOURCE_DIR ${CMAKE_SOURCE_DIR}/third_party/SDL/Xcode/SDL
        CONFIGURE_COMMAND ""
        BUILD_COMMAND
            ${CMAKE_COMMAND} -E chdir <SOURCE_DIR> xcodebuild -project SDL.xcodeproj -scheme SDL3 -sdk iphonesimulator
            -configuration ${CMAKE_BUILD_TYPE}
            CONFIGURATION_BUILD_DIR=${CMAKE_BINARY_DIR}/${CMAKE_BUILD_TYPE}-iphonesimulator
        INSTALL_COMMAND ""
        BUILD_BYPRODUCTS ${CMAKE_BINARY_DIR}/${CMAKE_BUILD_TYPE}-iphonesimulator/SDL3.framework)

    # Set SDL3 framework path for VCore
    set(SDL3_FRAMEWORK_PATH ${CMAKE_BINARY_DIR}/${CMAKE_BUILD_TYPE}-iphonesimulator)
    message(STATUS "SDL3 Framework Path: ${SDL3_FRAMEWORK_PATH}")
else()
    # use conan's version
    find_package(SDL3 REQUIRED)
endif()

# internal include
include_directories(Vernon)
include_directories(Vernon/external/v-hacd/include)
include_directories(Vernon/external/imgui)
include_directories(Vernon/external/imgui/backends)
include_directories(Vernon/external/ImGuizmo/src)
# Every translation unit that includes imgui.h must see the same configuration.
add_compile_definitions(IMGUI_USER_CONFIG="app/ui/imgui_config.h")

# external include
include_directories(${eigen_SOURCE_DIR})
include_directories(${tinyxml2_SOURCE_DIR})
include_directories(${OpenCV_INCLUDE_DIRS})

# Detect if the current build is desktop (macOS, Windows, Linux)
if(CMAKE_SYSTEM_NAME STREQUAL "Darwin"
   OR CMAKE_SYSTEM_NAME STREQUAL "Windows"
   OR CMAKE_SYSTEM_NAME STREQUAL "Linux")
    set(IS_DESKTOP TRUE)
else()
    set(IS_DESKTOP FALSE)
endif()

# Optionally, print for debug
message(STATUS "IS_DESKTOP = ${IS_DESKTOP}")

if(WIN32)
    # MSVC build need bigobj
    string(APPEND CMAKE_CXX_FLAGS " /bigobj")
    # windows need OpenGL
    find_package(OpenGL REQUIRED)

elseif(APPLE)
    if(CMAKE_SYSTEM_NAME STREQUAL "iOS")
        # iOS / iOS simulator
        find_library(OpenGLES_LIB OpenGLES)
        # UIKit is used instead of Cocoa
        find_library(UIKit_LIB UIKit)
        find_library(QuartzCore_LIB QuartzCore)
        # CoreGraphics / CoreFoundation are often needed too
        find_library(CoreGraphics_LIB CoreGraphics)
        find_library(CoreFoundation_LIB CoreFoundation)
    else()
        # find libs for macos
        find_library(OpenGLLIB OpenGL)
        find_library(CocoaLIB Cocoa)
        find_library(IOKitLIB IOKit)
        find_library(CoreVideoLIB CoreVideo)
    endif()
elseif(UNIX)
    # string(APPEND CMAKE_CXX_FLAGS " -fsanitize=address")
    find_package(OpenGL REQUIRED)
endif()

add_library(VernonSerialization STATIC Vernon/utils/serialization.cpp)
target_include_directories(VernonSerialization PUBLIC ${CMAKE_SOURCE_DIR}/Vernon)
target_link_libraries(VernonSerialization PUBLIC nlohmann_json::nlohmann_json)

add_subdirectory(Vernon/asset)
add_subdirectory(Vernon/geometry)
add_subdirectory(Vernon/physics)
add_subdirectory(Vernon/robotics)
add_subdirectory(Vernon/backends)
add_subdirectory(Vernon/render)
add_subdirectory(Vernon/program)
add_subdirectory(Vernon/app)
add_subdirectory(Vernon/math)
add_subdirectory(Vernon/bindings)
add_subdirectory(Vernon/external)
add_subdirectory(Vernon/editor)
add_subdirectory(Vernon/world)

file(
    GLOB
    BASE_SOURCES
    Vernon/scene/*.cpp
    Vernon/model/*.cpp
    Vernon/model/import/*.cpp
    Vernon/terrain/*.cpp
    Vernon/env.cpp
    Vernon/animation/*.cpp
    Vernon/pcg/*/*.cpp
    Vernon/utils/*.cpp)
list(REMOVE_ITEM BASE_SOURCES "${CMAKE_SOURCE_DIR}/Vernon/utils/serialization.cpp")

if(WIN32)
    # generate static lib on windows now TODO: modify code to support dynamic lib
    add_library(
        VCore STATIC
        ${BASE_SOURCES}
        ${GEOMETRY_SOURCE}
        ${EXTERNAL_SOURCE}
        ${ARCH_SOURCE}
        ${RENDER_SOURCE}
        ${PROGRAM_SOURCE}
        ${ROBOTICS_SOURCE}
        ${MATH_SOURCE}
        ${PHYSICS_SOURCE}
        ${EDITOR_SOURCE})
    if(MSVC)
        target_compile_options(VCore PRIVATE /MP)
    endif()
    target_link_libraries(
        VCore
        PUBLIC VernonAsset
               VernonBackendOpenGL
               VernonProgramCore
               VernonBackendRuntime
               nlohmann_json::nlohmann_json
               NLopt::nlopt
               assimp::assimp
               symengine
               SDL3::SDL3
               lua::lua
               sol2::sol2
               tinyxml2
               osqp
               ${OpenCV_LIBS}
               ${OPENGL_LIBRARIES})

    message(OPENGL_LIBRARIES="${OPENGL_LIBRARIES}")
elseif(APPLE)
    # link_directories(${IPOPT_LIBRARIES})
    add_library(
        VCore SHARED
        ${BASE_SOURCES}
        ${GEOMETRY_SOURCE}
        ${EXTERNAL_SOURCE}
        ${ARCH_SOURCE}
        ${RENDER_SOURCE}
        ${PROGRAM_SOURCE}
        ${ROBOTICS_SOURCE}
        ${MATH_SOURCE}
        ${PHYSICS_SOURCE}
        ${EDITOR_SOURCE})
    if(CMAKE_SYSTEM_NAME STREQUAL "iOS")
        target_link_libraries(
            VCore
            PUBLIC VernonAsset
                   VernonBackendOpenGL
                   VernonProgramCore
                   VernonBackendRuntime
                   nlohmann_json::nlohmann_json
                   NLopt::nlopt
                   assimp::assimp
                   symengine
                   lua::lua
                   sol2::sol2
                   tinyxml2
                   osqp
                   ${OpenCV_LIBS}
                   "-F${SDL3_FRAMEWORK_PATH}"
                   "-framework SDL3"
                   ${OpenGLES_LIB}
                   ${UIKit_LIB}
                   ${QuartzCore_LIB}
                   ${CoreGraphics_LIB}
                   ${CoreFoundation_LIB})
        message("OpenGLES_LIB=${OpenGLES_LIB}")
        message("UIKit_LIB=${UIKit_LIB}")
        message("QuartzCore_LIB=${QuartzCore_LIB}")
        message("CoreGraphics_LIB=${CoreGraphics_LIB}")
        message("CoreFoundation_LIB=${CoreFoundation_LIB}")
        add_dependencies(VCore SDLFramework)
        target_compile_definitions(VCore PRIVATE IMGUI_IMPL_OPENGL_ES3)
        # SDL_MAIN_HANDLED
        target_include_directories(VCore PUBLIC ${CMAKE_SOURCE_DIR}/third_party/SDL/include)
        set_target_properties(VCore PROPERTIES FRAMEWORK TRUE MACOSX_FRAMEWORK_IDENTIFIER personal.VCore)
        install(
            TARGETS VCore
            FRAMEWORK
            FRAMEWORK DESTINATION ${CMAKE_INSTALL_PREFIX}/Frameworks
            ARCHIVE DESTINATION ${CMAKE_INSTALL_PREFIX}/lib)
    else()
        target_link_libraries(
            VCore
            PUBLIC VernonAsset
                   VernonBackendOpenGL
                   VernonProgramCore
                   VernonBackendRuntime
                   nlohmann_json::nlohmann_json
                   NLopt::nlopt
                   assimp::assimp
                   symengine
                   SDL3::SDL3
                   lua::lua
                   sol2::sol2
                   tinyxml2
                   osqp
                   ${OpenCV_LIBS}
                   ${OpenGLLIB}
                   ${CocoaLIB}
                   ${IOKitLIB}
                   ${CoreVideoLIB})
        set_target_properties(
            VCore
            PROPERTIES MACOSX_BUNDLE_GUI_IDENTIFIER my.example.com
                       MACOSX_BUNDLE_BUNDLE_VERSION ${PROJECT_VERSION}
                       MACOSX_BUNDLE_SHORT_VERSION_STRING ${PROJECT_VERSION_MAJOR}.${PROJECT_VERSION_MINOR}
                       MACOSX_BUNDLE TRUE)
    endif()

    message(STATUS "${eigen_SOURCE_DIR}")
    message(STATUS "${glfw_SOURCE_DIR}")
    message(STATUS "${tinyxml2_SOURCE_DIR}")
    message(STATUS "${googletest_SOURCE_DIR}")
    message(STATUS "${OpenCV_INCLUDE_DIRS}")
elseif(UNIX)

    add_library(
        VCore SHARED
        ${BASE_SOURCES}
        ${GEOMETRY_SOURCE}
        ${EXTERNAL_SOURCE}
        ${ARCH_SOURCE}
        ${RENDER_SOURCE}
        ${PROGRAM_SOURCE}
        ${ROBOTICS_SOURCE}
        ${MATH_SOURCE}
        ${PHYSICS_SOURCE}
        ${EDITOR_SOURCE})
    target_link_libraries(
        VCore
        PUBLIC VernonAsset
               VernonBackendOpenGL
               VernonProgramCore
               VernonBackendRuntime
               nlohmann_json::nlohmann_json
               NLopt::nlopt
               assimp::assimp
               symengine
               SDL3::SDL3
               lua::lua
               sol2::sol2
               tinyxml2
               osqp
               ${OpenCV_LIBS}
               ${OPENGL_LIBRARIES})
    message(STATUS OPENGL_LIBRARIES="${OPENGL_LIBRARIES}")
endif()

include(cmake/IncludeProgram.cmake)

# Cooked built-ins mirror assets/builtin/ under the build tree, the models in builtin_models/; createEngineAssetConfig()
# mounts every root, and duplicate asset ids across them are rejected. A Program's id is its directory under a root,
# where the Program provider looks it up; AssetBootstrapTest checks every cooked bundle sits there. Vulkan builds cook
# each graphics Program a second time under vulkan/; the Program provider loads the copy for the device's backend and
# skips the other.
set(VERNON_COOKED_ASSET_DIR "${CMAKE_BINARY_DIR}/assets")
set(VERNON_SHADER_LIBRARY "${CMAKE_SOURCE_DIR}/frontend/python/engine/render/shader")
file(
    GLOB
    VERNON_SHADER_LIBRARY_SOURCES
    CONFIGURE_DEPENDS
    "${VERNON_SHADER_LIBRARY}/*.py")
# Each entry is <target suffix>|<declaration under the shader library>|<its id under pipelines/>|<GLSL version>.
# Programs both tiers run cook at the compatibility tier's GLSL 330; only the high tier's compute Programs need 430.
foreach(
    pipeline IN
    ITEMS
        "CubeMap|cube_map.py:cube_map_asset|cube_map|330"
        "DisplayResolve|display_resolve.py:display_resolve_asset|display_resolve|330"
        "SkyCubeMap|sky.py:cube_map_sky_asset|sky/cube_map|330"
        "SkyIrradiance|sky_light.py:irradiance_asset|sky/irradiance|330"
        "SkyTransmittance|atmosphere.py:transmittance_asset|sky/transmittance|330"
        "SkyMultiScattering|atmosphere.py:multi_scattering_asset|sky/multi_scattering|330"
        "SkyView|atmosphere.py:sky_view_asset|sky/sky_view|330"
        "HighSkyAtmosphere|sky.py:atmosphere_sky_asset|high/sky/atmosphere|330"
        "HighSkyAerialPerspective|atmosphere.py:aerial_perspective_asset|high/sky/aerial_perspective|430"
        "CompatibilitySkyAtmosphere|sky.py:atmosphere_atlas_sky_asset|compatibility/sky/atmosphere|330"
        "CompatibilitySkyAerialPerspective|atmosphere.py:aerial_perspective_atlas_asset|compatibility/sky/aerial_perspective|330"
        "PostTemporal|post.py:temporal_asset|post/temporal|330"
        "PostCopy|post.py:copy_asset|post/copy|330"
        "PostBloomDownsample|post.py:bloom_downsample_asset|post/bloom_downsample|330"
        "PostBloomUpsample|post.py:bloom_upsample_asset|post/bloom_upsample|330"
        "HighPostExposure|post.py:exposure_asset|high/post/exposure|430"
        "CompatibilityPostExposure|post.py:fixed_exposure_asset|compatibility/post/exposure|330"
        "PostDisplay|post.py:display_asset|post/display|330"
        "HighInstanceCull|cull.py:high_instance_cull_asset|high/instance_cull|430"
        "EditorOutline|outline.py:outline_asset|editor/outline|330"
        "EditorDebugLines|debug.py:debug_lines_asset|editor/debug_lines|330"
        "EditorImGui|imgui.py:imgui_asset|editor/imgui|330")
    string(
        REPLACE "|"
                ";"
                pipeline
                "${pipeline}")
    list(
        GET
        pipeline
        0
        suffix)
    list(
        GET
        pipeline
        1
        declaration)
    list(
        GET
        pipeline
        2
        directory)
    list(
        GET
        pipeline
        3
        glsl_version)
    vernon_add_program_asset(
        VernonBuiltin${suffix}
        SOURCE
        "${VERNON_SHADER_LIBRARY}/${declaration}"
        TARGET
        opengl
        COOK_OPTIONS
        --opengl-version
        ${glsl_version}
        OUTPUT_DIRECTORY
        "${VERNON_COOKED_ASSET_DIR}/builtin/pipelines/${directory}"
        PYTHON_PATH
        "${CMAKE_SOURCE_DIR}/frontend/python"
        DEPENDS
        ${VERNON_SHADER_LIBRARY_SOURCES})
    target_link_libraries(VCore PRIVATE VernonBuiltin${suffix})
    if(VERNON_ENABLE_VULKAN_RUNTIME)
        vernon_add_program_asset(
            VernonBuiltinVulkan${suffix}
            SOURCE
            "${VERNON_SHADER_LIBRARY}/${declaration}"
            TARGET
            vulkan
            OUTPUT_DIRECTORY
            "${VERNON_COOKED_ASSET_DIR}/vulkan/builtin/pipelines/${directory}"
            PYTHON_PATH
            "${CMAKE_SOURCE_DIR}/frontend/python"
            DEPENDS
            ${VERNON_SHADER_LIBRARY_SOURCES})
        target_link_libraries(VCore PRIVATE VernonBuiltinVulkan${suffix})
    endif()
    if(VERNON_ENABLE_DIRECTX12_RUNTIME)
        vernon_add_program_asset(
            VernonBuiltinDirectX${suffix}
            SOURCE
            "${VERNON_SHADER_LIBRARY}/${declaration}"
            TARGET
            directx
            OUTPUT_DIRECTORY
            "${VERNON_COOKED_ASSET_DIR}/directx/builtin/pipelines/${directory}"
            PYTHON_PATH
            "${CMAKE_SOURCE_DIR}/frontend/python"
            DEPENDS
            ${VERNON_SHADER_LIBRARY_SOURCES})
        target_link_libraries(VCore PRIVATE VernonBuiltinDirectX${suffix})
    endif()
    if(VERNON_ENABLE_METAL_RUNTIME)
        vernon_add_program_asset(
            VernonBuiltinMetal${suffix}
            SOURCE
            "${VERNON_SHADER_LIBRARY}/${declaration}"
            TARGET
            metal
            OUTPUT_DIRECTORY
            "${VERNON_COOKED_ASSET_DIR}/metal/builtin/pipelines/${directory}"
            PYTHON_PATH
            "${CMAKE_SOURCE_DIR}/frontend/python"
            DEPENDS
            ${VERNON_SHADER_LIBRARY_SOURCES})
        target_link_libraries(VCore PRIVATE VernonBuiltinMetal${suffix})
    endif()
endforeach()
# The scene passes' instance cull where the device has no compute shaders or device draw streams.
vernon_add_program_asset(
    VernonBuiltinInstanceCull
    SOURCE
    "${VERNON_SHADER_LIBRARY}/cull.py:instance_cull_asset"
    TARGET
    cpu
    OUTPUT_DIRECTORY
    "${VERNON_COOKED_ASSET_DIR}/builtin/pipelines/instance_cull"
    PYTHON_PATH
    "${CMAKE_SOURCE_DIR}/frontend/python"
    DEPENDS
    ${VERNON_SHADER_LIBRARY_SOURCES})
target_link_libraries(VCore PRIVATE VernonBuiltinInstanceCull)
include(cmake/VernonMaterialPrograms.cmake)
vernon_add_material_programs(
    VernonBuiltinMaterialPrograms
    MATERIALS
    "${CMAKE_SOURCE_DIR}/assets/builtin/materials"
    TARGET
    opengl
    OUTPUT_DIRECTORY
    "${VERNON_COOKED_ASSET_DIR}/builtin")
target_link_libraries(VCore PRIVATE VernonBuiltinMaterialPrograms)
if(VERNON_ENABLE_VULKAN_RUNTIME)
    vernon_add_material_programs(
        VernonBuiltinVulkanMaterialPrograms
        MATERIALS
        "${CMAKE_SOURCE_DIR}/assets/builtin/materials"
        TARGET
        vulkan
        OUTPUT_DIRECTORY
        "${VERNON_COOKED_ASSET_DIR}/vulkan/builtin")
    target_link_libraries(VCore PRIVATE VernonBuiltinVulkanMaterialPrograms)
endif()
if(VERNON_ENABLE_DIRECTX12_RUNTIME)
    vernon_add_material_programs(
        VernonBuiltinDirectXMaterialPrograms
        MATERIALS
        "${CMAKE_SOURCE_DIR}/assets/builtin/materials"
        TARGET
        directx
        OUTPUT_DIRECTORY
        "${VERNON_COOKED_ASSET_DIR}/directx/builtin")
    target_link_libraries(VCore PRIVATE VernonBuiltinDirectXMaterialPrograms)
endif()
if(VERNON_ENABLE_METAL_RUNTIME)
    vernon_add_material_programs(
        VernonBuiltinMetalMaterialPrograms
        MATERIALS
        "${CMAKE_SOURCE_DIR}/assets/builtin/materials"
        TARGET
        metal
        OUTPUT_DIRECTORY
        "${VERNON_COOKED_ASSET_DIR}/metal/builtin")
    target_link_libraries(VCore PRIVATE VernonBuiltinMetalMaterialPrograms)
endif()
include(cmake/VernonPhysicsPrograms.cmake)
include(cmake/VernonTextureAssets.cmake)
vernon_add_texture_assets(
    VernonBuiltinTextures
    SOURCE_ROOT
    "${CMAKE_SOURCE_DIR}/assets/builtin"
    OUTPUT_DIRECTORY
    "${VERNON_COOKED_ASSET_DIR}/builtin")
target_link_libraries(VCore PRIVATE VernonBuiltinTextures)
target_link_libraries(
    VCore
    PUBLIC VernonSurfaceMesh
           VernonRenderScene
           VernonRenderMaterial
           VernonRenderFrame
           VernonSerialization
           VernonTextureAssetFormat
           VernonWorld)
target_compile_definitions(VCore PRIVATE VERNON_COOKED_ASSET_DIR="${VERNON_COOKED_ASSET_DIR}/")
target_link_libraries(VCore PRIVATE CDT::CDT)
target_link_libraries(VCore PUBLIC Clipper2)

if(NOT CMAKE_CROSSCOMPILING)
    add_executable(VernonModelCooker Vernon/tools/cook_models.cpp)
    target_link_libraries(VernonModelCooker PRIVATE VCore)
    if(WIN32)
        add_custom_command(
            TARGET VernonModelCooker
            POST_BUILD
            COMMAND ${CMAKE_COMMAND} -E copy_if_different $<TARGET_FILE:osqp> $<TARGET_FILE_DIR:VernonModelCooker>)
    endif()
    add_executable(VernonWorldBenchmark Vernon/tools/world_benchmark.cpp)
    target_link_libraries(VernonWorldBenchmark PRIVATE VCore)
    if(WIN32)
        add_custom_command(
            TARGET VernonWorldBenchmark
            POST_BUILD
            COMMAND ${CMAKE_COMMAND} -E copy_if_different $<TARGET_FILE:osqp> $<TARGET_FILE_DIR:VernonWorldBenchmark>)
    endif()
endif()
include(cmake/VernonModelAssets.cmake)
# Its own root: the model cook prunes cooked textures, which the texture cook writes into builtin/.
vernon_add_model_assets(
    VernonBuiltinModels
    SOURCE_ROOTS
    "${CMAKE_SOURCE_DIR}/assets/builtin/models"
    "${CMAKE_SOURCE_DIR}/assets/builtin/robotics/urdf"
    OUTPUT_DIRECTORY
    "${VERNON_COOKED_ASSET_DIR}/builtin_models"
    MATERIAL_ROOTS
    "${CMAKE_SOURCE_DIR}/assets/builtin")
# What mounts the engine's built-in roots (createEngineAssetConfig) links this rather than VCore, so the models it
# mounts are cooked first.
add_library(VernonEngine INTERFACE)
target_link_libraries(VernonEngine INTERFACE VCore VernonBuiltinModels)

add_subdirectory(Vernon/api)
include(cmake/VernonHostApp.cmake)
add_subdirectory(applications/robot_simulator)
add_subdirectory(applications/robot)

if(IS_DESKTOP)
    function(vernon_python_module_output target)
        foreach(
            config IN
            ITEMS DEBUG
                  RELEASE
                  RELWITHDEBINFO
                  MINSIZEREL)
            set_target_properties(${target} PROPERTIES LIBRARY_OUTPUT_DIRECTORY_${config}
                                                       ${CMAKE_CURRENT_LIST_DIR}/frontend/python/engine)
        endforeach()
        set_target_properties(${target} PROPERTIES LIBRARY_OUTPUT_DIRECTORY
                                                   ${CMAKE_CURRENT_LIST_DIR}/frontend/python/engine)
    endfunction()

    # One module: a second copy of the engine would duplicate its registries. NB_STATIC links nanobind into it.
    nanobind_add_module(
        libvcore
        NB_STATIC
        ${WRAPPER_SOURCE}
        ${BINDING_SOURCE}
        Vernon/api/generated/vernon_engine_api_nanobind.cpp)
    # libvcore holds the generated module as its `api` submodule, sharing the engine's handle tables.
    target_compile_definitions(libvcore PRIVATE VERNON_ENGINE_NANOBIND_HOSTED)
    target_link_libraries(libvcore PRIVATE VernonApi)
    vernon_python_module_output(libvcore)
endif()

# create target for Makefile, eg. make lib, make editor and etc.
if(IS_DESKTOP)
    add_custom_target(lib DEPENDS libvcore)
else()
    # Mobile and wasm builds have no Python module.
    add_custom_target(lib DEPENDS VCore)
endif()

add_custom_target(veditor DEPENDS lib Editor)
include_gtest()

enable_testing()

include_directories(${googletest_SOURCE_DIR}/googletest/include)

# Apple clang 21+ libc++ ASAN annotations trigger false positive container-overflow in GoogleTest during test discovery
# and execution. PRE_TEST defers discovery to ctest time; TEST_LAUNCHER wraps both discovery and execution with the
# suppression.
if(VERNON_ENABLE_SANITIZERS
   AND CMAKE_CXX_COMPILER_ID MATCHES ".*Clang"
   AND CMAKE_CXX_COMPILER_VERSION VERSION_GREATER_EQUAL "21")
    set(CMAKE_GTEST_DISCOVER_TESTS_DISCOVERY_MODE "PRE_TEST")
    cmake_policy(SET CMP0178 NEW)
    set(CMAKE_TEST_LAUNCHER
        "${CMAKE_COMMAND}"
        "-E"
        "env"
        "ASAN_OPTIONS=detect_container_overflow=0")
endif()

include(cmake/VernonTestDevices.cmake)
add_subdirectory(Vernon/testing)
add_subdirectory(Vernon/utils/tests)
add_subdirectory(Vernon/asset/tests)
add_subdirectory(Vernon/geometry/tests)
add_subdirectory(Vernon/physics/tests)
add_subdirectory(Vernon/render/tests)
add_subdirectory(Vernon/program/tests)
add_subdirectory(Vernon/robotics/tests)
add_subdirectory(Vernon/app/tests)
add_subdirectory(Vernon/scene/tests)
add_subdirectory(Vernon/model/tests)
add_subdirectory(Vernon/terrain/tests)
add_subdirectory(Vernon/animation/tests)
add_subdirectory(Vernon/math/tests)
add_subdirectory(Vernon/editor/tests)
add_subdirectory(Vernon/pcg/tests)
add_subdirectory(Vernon/world/tests)
add_subdirectory(Vernon/api/tests)
add_subdirectory(applications/robot_simulator/tests)

# create tests target for Makefile
add_custom_target(
    tests
    DEPENDS UtilsUnitTests
            AnimationUnitTests
            AssetUnitTests
            RenderUnitTests
            RenderSceneTests
            ProgramUnitTests
            EditorModuleUnitTests
            AppUnitTests
            GeometryUnitTests
            PhysicsUnitTests
            RoboticsUnitTests
            SceneUnitTests
            ModelUnitTests
            TerrainUnitTests
            MathUnitTests
            PcgUnitTests
            ApiUnitTests
            HostPatrolApp
            RobotSimulatorTests)
