cmake_minimum_required(VERSION 3.11)

project(Vernon VERSION 0.1 LANGUAGES C CXX)

set(CMAKE_INCLUDE_CURRENT_DIR ON)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)
set(CMAKE_POSITION_INDEPENDENT_CODE ON)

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

option(ENABLE_ISAACLAB "Enable Isaac Lab integration" OFF)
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
include(cmake/IncludeGLFW.cmake)
include(cmake/IncludeGTest.cmake)
include(cmake/IncludeTinyxml2.cmake)
include(cmake/IncludeOsqp.cmake)
include(cmake/VcpkgEnv.cmake)

include_eigen()
include_glfw()
include_gtest()
include_tinyxml2()
include_osqp()

# Find the prebuilt packages
find_package(OpenCV REQUIRED)
find_package(nlohmann_json CONFIG REQUIRED)
find_package(NLopt CONFIG REQUIRED)
find_package(assimp CONFIG REQUIRED)
find_package(pybind11 REQUIRED)
# find_package(GTest CONFIG REQUIRED)
# find_package(glfw3 CONFIG REQUIRED)
# find_package(Eigen3 REQUIRED)

# internal include
include_directories(Vernon)
include_directories(Vernon/external/imgui)
include_directories(Vernon/external/imgui/backends)
include_directories(Vernon/backends/OpenGL/glad/gl/include)

# external include
include_directories(${eigen_SOURCE_DIR})
include_directories(${glfw_SOURCE_DIR}/include)
include_directories(${tinyxml2_SOURCE_DIR})
include_directories(${OpenCV_INCLUDE_DIRS})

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
elseif(UNIX)
    find_package(OpenGL REQUIRED)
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

if (WIN32)
    file(GLOB BASE_SOURCES Vernon/scene/*.cpp Vernon/reflection/*.cpp Vernon/env.cpp Vernon/animation/*.cpp
        Vernon/stroke/stroke.cpp Vernon/procedual_generator/*.cpp Vernon/utils/*.cpp Vernon/logger/*.cpp)
    # generate static lib on windows now
    # TODO: modify code to support dynamic lib
    add_library(VCore STATIC ${BASE_SOURCES} ${GEOMETRY_SOURCE} ${EXTERNAL_SOURCE} ${ARCH_SOURCE} ${RENDER_SOURCE} ${ROBOTICS_SOURCE} ${MATH_SOURCE} ${PHYSICS_SOURCE} ${EDITOR_SOURCE} ${WRAPPER_SOURCE})
    target_link_libraries(VCore PUBLIC nlohmann_json::nlohmann_json pybind11::embed NLopt::nlopt assimp::assimp tinyxml2 osqp ${OpenCV_LIBS} ${OPENGL_LIBRARIES} GLEW::GLEW glfw
    )

    message("${OPENGL_LIBRARIES}")
    message("${GLEW_LIBRARIES}")
    pybind11_add_module(libvcore ${PYBIND_SOURCE})
    target_link_libraries(libvcore PRIVATE VCore)
    set_target_properties(libvcore PROPERTIES
        LIBRARY_OUTPUT_DIRECTORY_DEBUG         ${CMAKE_CURRENT_LIST_DIR}/frontend/python/engine
        LIBRARY_OUTPUT_DIRECTORY_RELEASE       ${CMAKE_CURRENT_LIST_DIR}/frontend/python/engine
        LIBRARY_OUTPUT_DIRECTORY_RELWITHDEBINFO ${CMAKE_CURRENT_LIST_DIR}/frontend/python/engine
        LIBRARY_OUTPUT_DIRECTORY_MINSIZEREL    ${CMAKE_CURRENT_LIST_DIR}/frontend/python/engine
    )
elseif(APPLE)
    file(GLOB BASE_SOURCES Vernon/scene/*.cpp Vernon/reflection/*.cpp Vernon/env.cpp Vernon/animation/*.cpp
        Vernon/stroke/stroke.cpp Vernon/procedual_generator/*.cpp Vernon/utils/*.cpp Vernon/logger/*.cpp)
    add_library(VCore SHARED ${BASE_SOURCES} ${GEOMETRY_SOURCE} ${EXTERNAL_SOURCE} ${ARCH_SOURCE} ${RENDER_SOURCE} ${ROBOTICS_SOURCE} ${MATH_SOURCE} ${PHYSICS_SOURCE} ${EDITOR_SOURCE} ${WRAPPER_SOURCE})
    target_link_libraries(VCore PUBLIC nlohmann_json::nlohmann_json pybind11::embed NLopt::nlopt assimp::assimp tinyxml2 osqp ${OpenCV_LIBS}
                ${OpenGLLIB} ${CocoaLIB} ${IOKitLIB} ${CoreVideoLIB} glfw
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
    pybind11_add_module(libvcore ${PYBIND_SOURCE})
    target_link_libraries(libvcore PRIVATE VCore)
    set_target_properties(libvcore PROPERTIES LIBRARY_OUTPUT_DIRECTORY ${CMAKE_CURRENT_LIST_DIR}/frontend/python/engine)
elseif(UNIX)
    file(GLOB BASE_SOURCES Vernon/scene/*.cpp Vernon/reflection/*.cpp Vernon/env.cpp Vernon/animation/*.cpp
        Vernon/stroke/stroke.cpp Vernon/procedual_generator/*.cpp Vernon/utils/*.cpp Vernon/logger/*.cpp Vernon/backends/OpenGL/glad/gl/src/gl.c)

    include_directories(${OPENGL_INCLUDE_DIR})
    add_library(VCore SHARED ${BASE_SOURCES} ${GEOMETRY_SOURCE} ${EXTERNAL_SOURCE} ${ARCH_SOURCE} ${RENDER_SOURCE} ${ROBOTICS_SOURCE} ${MATH_SOURCE} ${PHYSICS_SOURCE} ${EDITOR_SOURCE} ${WRAPPER_SOURCE})
    target_link_libraries(VCore PUBLIC nlohmann_json::nlohmann_json pybind11::embed NLopt::nlopt assimp::assimp tinyxml2 osqp ${OpenCV_LIBS} glfw ${OPENGL_LIBRARIES})
    pybind11_add_module(libvcore ${PYBIND_SOURCE})
    target_link_libraries(libvcore PRIVATE VCore)
    set_target_properties(libvcore PROPERTIES
        LIBRARY_OUTPUT_DIRECTORY_DEBUG         ${CMAKE_CURRENT_LIST_DIR}/frontend/python/engine
        LIBRARY_OUTPUT_DIRECTORY_RELEASE       ${CMAKE_CURRENT_LIST_DIR}/frontend/python/engine
        LIBRARY_OUTPUT_DIRECTORY_RELWITHDEBINFO ${CMAKE_CURRENT_LIST_DIR}/frontend/python/engine
        LIBRARY_OUTPUT_DIRECTORY_MINSIZEREL    ${CMAKE_CURRENT_LIST_DIR}/frontend/python/engine
    )
endif()

add_subdirectory(applications/robot_simulator)
# add_subdirectory(applications/game)
# add_subdirectory(applications/cache_model)

# create target for Makefile, eg. make lib, make game and etc.
add_custom_target(lib DEPENDS libvcore)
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
