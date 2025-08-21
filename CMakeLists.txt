cmake_minimum_required(VERSION 3.11)

project(Vernon VERSION 0.1 LANGUAGES C CXX)

set(CMAKE_INCLUDE_CURRENT_DIR ON)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

# Use CCACHE for Vernon building
set(VERNON_BUILD_USE_CCACHE OFF CACHE BOOL "Use CCache for Vernon building")

if (VERNON_BUILD_USE_CCACHE)
    find_program(CCACHE_PROGRAM ccache)

    if (CCACHE_PROGRAM)
        set_property(GLOBAL PROPERTY RULE_LAUNCH_COMPILE "${CCACHE_PROGRAM}")
        message(STATUS "CCACHE: ON ${CCACHE_PROGRAM}")
    else()
        message(FATAL_ERROR "Unable to find program ccache. Set VERNON_BUILD_USE_CCACHE to OFF")
    endif()
else()
    message(STATUS "CCACHE: OFF")
endif()

option(VERNON_ENABLE_WARNING_AS_ERROR "Wether to enable warning-as-error detection for Vernon" OFF)

if(VERNON_ENABLE_WARNING_AS_ERROR)
    if(CMAKE_CXX_COMPILER_ID STREQUAL "MSVC")
        string(APPEND CMAKE_CXX_FLAGS " /W4 /WX")
    else()
        string(APPEND CMAKE_CXX_FLAGS " -Wall -Wextra -Werror -Wno-unused-but-set-parameter -Wno-unused-variable -Wno-unused-but-set-variable -Wno-address")
    endif()
endif()

add_compile_definitions(PROJECT_DIR=${CMAKE_CURRENT_SOURCE_DIR}/Vernon)

# Set default build type if none is specified
if(NOT CMAKE_BUILD_TYPE)
    set(CMAKE_BUILD_TYPE "Release" CACHE STRING "Default to Release build type" FORCE)
endif()

# install python venv
include(cmake/PythonVenv.cmake)

# add git pre-commit hook which using python script
include(cmake/GitHook.cmake)

set(BUILD_TESTING OFF CACHE BOOL "Disable testing for external library" FORCE)

include(cmake/IncludeEigen.cmake)
include(cmake/IncludeGTest.cmake)
include(cmake/IncludeTinyxml2.cmake)
include(cmake/IncludeOsqp.cmake)
include(cmake/ConanEnv.cmake)

include_eigen()
include_gtest()
include_tinyxml2()
include_osqp()

# Find the prebuilt packages
find_package(OpenCV REQUIRED)
find_package(nlohmann_json CONFIG REQUIRED)
find_package(NLopt CONFIG REQUIRED)
find_package(assimp CONFIG REQUIRED)
find_package(pybind11 REQUIRED)
find_package(symengine CONFIG REQUIRED)
find_package(SDL3 REQUIRED)
find_package(lua REQUIRED)
find_package(sol2 REQUIRED)

# internal include
include_directories(Vernon)
include_directories(Vernon/external/imgui)
include_directories(Vernon/external/imgui/backends)
include_directories(Vernon/backends/OpenGL/glad/include)

# external include
include_directories(${eigen_SOURCE_DIR})
include_directories(${glfw_SOURCE_DIR}/include)
include_directories(${tinyxml2_SOURCE_DIR})
include_directories(${OpenCV_INCLUDE_DIRS})

# Detect if the current build is desktop (macOS, Windows, Linux)
if(CMAKE_SYSTEM_NAME STREQUAL "Darwin" OR CMAKE_SYSTEM_NAME STREQUAL "Windows" OR CMAKE_SYSTEM_NAME STREQUAL "Linux")
    set(IS_DESKTOP TRUE)
else()
    set(IS_DESKTOP FALSE)
endif()

# Optionally, print for debug
message(STATUS "IS_DESKTOP = ${IS_DESKTOP}")

if (WIN32)
    # MSVC build need bigobj
    string(APPEND CMAKE_CXX_FLAGS " /bigobj")
    # windows need OpenGL and GLEW
    find_package(OpenGL REQUIRED)
    find_package(GLEW REQUIRED)

elseif(APPLE)
    # find libs for macos
    find_library(OpenGLLIB OpenGL)
    find_library(CocoaLIB Cocoa)
    find_library(IOKitLIB IOKit)
    find_library(CoreVideoLIB CoreVideo)
endif()

add_subdirectory(Vernon/geometry)
add_subdirectory(Vernon/physics_engine)
add_subdirectory(Vernon/robotics)
add_subdirectory(Vernon/render)
add_subdirectory(Vernon/arch)
add_subdirectory(Vernon/math)
add_subdirectory(Vernon/wrapper)
add_subdirectory(Vernon/external)
add_subdirectory(Vernon/editor)

file(GLOB BASE_SOURCES Vernon/scene/*.cpp Vernon/reflection/*.cpp Vernon/env.cpp Vernon/animation/*.cpp
    Vernon/stroke/stroke.cpp Vernon/procedual_generator/*.cpp Vernon/utils/*.cpp Vernon/logger/*.cpp
    Vernon/backends/OpenGL/glad/src/*.c)

if (WIN32)
    # include(GenerateExportHeader)
    # generate_export_header(VCore)
    # generate static lib on windows now
    # TODO: modify code to support dynamic lib
    add_library(VCore STATIC ${BASE_SOURCES} ${GEOMETRY_SOURCE} ${EXTERNAL_SOURCE} ${ARCH_SOURCE} ${RENDER_SOURCE} ${ROBOTICS_SOURCE} ${MATH_SOURCE} ${PHYSICS_SOURCE} ${EDITOR_SOURCE})
    target_link_libraries(VCore PUBLIC nlohmann_json::nlohmann_json NLopt::nlopt assimp::assimp symengine SDL3::SDL3 lua::lua sol2::sol2 tinyxml2 osqp ${OpenCV_LIBS} ${OPENGL_LIBRARIES}
    )

    message("${OPENGL_LIBRARIES}")
    message("${GLEW_LIBRARIES}")
    if (IS_DESKTOP)
        pybind11_add_module(libvcore ${WRAPPER_SOURCE} ${PYBIND_SOURCE})
        target_link_libraries(libvcore PRIVATE VCore)
        set_target_properties(libvcore PROPERTIES
            LIBRARY_OUTPUT_DIRECTORY_DEBUG         ${CMAKE_CURRENT_LIST_DIR}/frontend/python/engine
            LIBRARY_OUTPUT_DIRECTORY_RELEASE       ${CMAKE_CURRENT_LIST_DIR}/frontend/python/engine
            LIBRARY_OUTPUT_DIRECTORY_RELWITHDEBINFO ${CMAKE_CURRENT_LIST_DIR}/frontend/python/engine
            LIBRARY_OUTPUT_DIRECTORY_MINSIZEREL    ${CMAKE_CURRENT_LIST_DIR}/frontend/python/engine
        )
    endif()
elseif(APPLE)
    # link_directories(${IPOPT_LIBRARIES})
    add_library(VCore SHARED ${BASE_SOURCES} ${GEOMETRY_SOURCE} ${EXTERNAL_SOURCE} ${ARCH_SOURCE} ${RENDER_SOURCE} ${ROBOTICS_SOURCE} ${MATH_SOURCE} ${PHYSICS_SOURCE} ${EDITOR_SOURCE})
    target_link_libraries(VCore PUBLIC nlohmann_json::nlohmann_json NLopt::nlopt assimp::assimp symengine SDL3::SDL3 lua::lua sol2::sol2 tinyxml2 osqp ${OpenCV_LIBS}
                ${OpenGLLIB} ${CocoaLIB} ${IOKitLIB} ${CoreVideoLIB}
    )

    message(STATUS "${eigen_SOURCE_DIR}")
    message(STATUS "${glfw_SOURCE_DIR}")
    message(STATUS "${tinyxml2_SOURCE_DIR}")
    message(STATUS "${googletest_SOURCE_DIR}")
    message(STATUS "${OpenCV_INCLUDE_DIRS}")

    set_target_properties(VCore PROPERTIES
        MACOSX_BUNDLE_GUI_IDENTIFIER my.example.com
        MACOSX_BUNDLE_BUNDLE_VERSION ${PROJECT_VERSION}
        MACOSX_BUNDLE_SHORT_VERSION_STRING ${PROJECT_VERSION_MAJOR}.${PROJECT_VERSION_MINOR}
        MACOSX_BUNDLE TRUE
    )
    if (IS_DESKTOP)
        pybind11_add_module(libvcore ${WRAPPER_SOURCE} ${PYBIND_SOURCE})
        target_link_libraries(libvcore PRIVATE VCore)
        set_target_properties(libvcore PROPERTIES LIBRARY_OUTPUT_DIRECTORY ${CMAKE_CURRENT_LIST_DIR}/frontend/python/engine)
    endif()
endif()

add_subdirectory(applications/robot_simulator)
# add_subdirectory(applications/game)
# add_subdirectory(applications/cache_model)

# create target for Makefile, eg. make lib, make game and etc.
if (IS_DESKTOP)
    # desktop using pybind
    add_custom_target(lib DEPENDS libvcore)
else()
    # mobile,wasm should not use pybind
    add_custom_target(lib DEPENDS VCore)
endif()

add_custom_target(veditor DEPENDS lib Editor)
# add_custom_target(vgame DEPENDS lib Game)
# add_custom_target(cache_model DEPENDS CacheModel)

enable_testing()

include_directories(${googletest_SOURCE_DIR}/googletest/include)

add_subdirectory(Vernon/utils/tests)
add_subdirectory(Vernon/reflection/tests)
add_subdirectory(Vernon/logger/tests)
add_subdirectory(Vernon/geometry/tests)
add_subdirectory(Vernon/physics_engine/tests)
add_subdirectory(Vernon/render/tests)
add_subdirectory(Vernon/robotics/tests)
add_subdirectory(Vernon/arch/tests)
add_subdirectory(Vernon/scene/tests)
add_subdirectory(Vernon/math/tests)
add_subdirectory(Vernon/editor/tests)

# create tests target for Makefile
add_custom_target(tests DEPENDS UtilsUnitTests ReflectionUnitTests RenderUnitTests EditorModuleUnitTests
    LoggerUnitTests ArchUnitTests GeometryUnitTests PhysicsUnitTests RoboticsUnitTests SceneUnitTests MathUnitTests)
