cmake_minimum_required(VERSION 3.11)

project(Vernon VERSION 0.1 LANGUAGES CXX)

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
include(cmake/IncludeGLFW.cmake)
include(cmake/IncludeGTest.cmake)
include(cmake/IncludeTinyxml2.cmake)
include(cmake/VcpkgEnv.cmake)

include_eigen()
include_glfw()
include_gtest()
# include_json()
include_tinyxml2()

# Find the prebuilt packages
find_package(OpenCV REQUIRED)
find_package(nlohmann_json CONFIG REQUIRED)
find_package(NLopt CONFIG REQUIRED)
find_package(pybind11 REQUIRED)
# find_package(GTest CONFIG REQUIRED)
# find_package(glfw3 CONFIG REQUIRED)
# find_package(Eigen3 REQUIRED)

# internal include
include_directories(Vernon)
include_directories(Vernon/external/imgui)
include_directories(Vernon/external/imgui/backends)

# external include
include_directories(${eigen_SOURCE_DIR})
include_directories(${glfw_SOURCE_DIR}/include)
include_directories(${tinyxml2_SOURCE_DIR})
include_directories(${OpenCV_INCLUDE_DIRS})

if (WIN32)

    string(APPEND CMAKE_CXX_FLAGS " /bigobj")
    # include_directories(${glew_SOURCE_DIR})
    find_package(OpenGL REQUIRED)
    find_package(GLEW REQUIRED)
    # include_directories(C:\\Users\\12825\\vcpkg\\installed\\x64-windows\\include)
    # link_directories(C:\\Users\\12825\\vcpkg\\installed\\x64-windows\\lib)
    # include_directories(.\\vcpkg\\installed\\x64-windows\\include)
    # link_directories(.\\vcpkg\\installed\\x64-windows\\lib)
    # include_directories(${OPENGL_INCLUDE_DIR})
    # include_directories(${GLEW_INCLUDE_DIRS})
elseif(APPLE)
    # include_directories(/usr/local/Cellar/jsoncpp/1.9.6/include)
    # include_directories(/usr/local/Cellar/tinyxml2/10.0.0/include)
    # link_directories(/usr/local/Cellar/jsoncpp/1.9.6/lib)
    # link_directories(/usr/local/Cellar/tinyxml2/10.0.0/lib)

    find_library(OpenGLLIB OpenGL)
    find_library(CocoaLIB Cocoa)
    find_library(IOKitLIB IOKit)
    find_library(CoreVideoLIB CoreVideo)
endif()

# find_package(Python3 REQUIRED)
# set(pybind11_DIR /usr/local/lib/python3.11/site-packages/pybind11/share/cmake/pybind11)
# find_package(pybind11 REQUIRED)
# find_package(pybind11 REQUIRED HINTS "${Python3_SITELIB}")

add_subdirectory(Vernon/geometry)
add_subdirectory(Vernon/physics_engine)
add_subdirectory(Vernon/robotics)
add_subdirectory(Vernon/render)
add_subdirectory(Vernon/arch)
add_subdirectory(Vernon/math)
add_subdirectory(Vernon/wrapper)
add_subdirectory(Vernon/external)

file(GLOB BASE_SOURCES Vernon/scene/*.cpp Vernon/reflection/*.cpp Vernon/env.cpp Vernon/animation/*.cpp
    Vernon/stroke/stroke.cpp Vernon/procedual_generator/*.cpp Vernon/utils/*.cpp Vernon/logger/*.cpp)

if (WIN32)
    # include(GenerateExportHeader)
    # generate_export_header(VCore)
    # generate static lib on windows now
    # TODO: modify code to support dynamic lib
    add_library(VCore STATIC ${BASE_SOURCES} ${GEOMETRY_SOURCE} ${EXTERNAL_SOURCE} ${ARCH_SOURCE} ${RENDER_SOURCE} ${ROBOTICS_SOURCE} ${MATH_SOURCE} ${PHYSICS_SOURCE})
    target_link_libraries(VCore PUBLIC nlohmann_json::nlohmann_json pybind11::embed NLopt::nlopt tinyxml2 ${OpenCV_LIBS} ${OPENGL_LIBRARIES} GLEW::GLEW glfw
    )

    message("${OPENGL_LIBRARIES}")
    message("${GLEW_LIBRARIES}")
    # set_target_properties(VCore PROPERTIES WIN32_EXECUTABLE TRUE)
    set_target_properties(VCore PROPERTIES
       MSVC_RUNTIME_LIBRARY "MultiThreaded$<$<CONFIG:Debug>:Debug>DLL"
       WIN64 ON
       VS_PLATFORM_TOOLSET_HOST_ARCHITECTURE x64
    )
elseif(APPLE)
    add_library(VCore SHARED ${BASE_SOURCES} ${GEOMETRY_SOURCE} ${EXTERNAL_SOURCE} ${ARCH_SOURCE} ${RENDER_SOURCE} ${ROBOTICS_SOURCE} ${MATH_SOURCE} ${PHYSICS_SOURCE})
    target_link_libraries(VCore PUBLIC nlohmann_json::nlohmann_json pybind11::embed NLopt::nlopt tinyxml2 ${OpenCV_LIBS}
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
endif()

add_subdirectory(applications/robot_simulator)
# add_subdirectory(applications/game)
# add_subdirectory(applications/cache_model)

# create target for Makefile, eg. make lib, make game and etc.
add_custom_target(lib DEPENDS VCore)
add_custom_target(veditor DEPENDS lib Editor)
# add_custom_target(vgame DEPENDS lib Game)
# add_custom_target(cache_model DEPENDS CacheModel)

enable_testing()

include_directories(${googletest_SOURCE_DIR}/googletest/include)

add_subdirectory(Vernon/utils/tests)
add_subdirectory(Vernon/reflection/tests)
add_subdirectory(Vernon/logger/tests)
add_subdirectory(Vernon/geometry/tests)
add_subdirectory(Vernon/robotics/tests)
add_subdirectory(Vernon/arch/tests)
add_subdirectory(Vernon/scene/tests)
add_subdirectory(Vernon/math/tests)

# create tests target for Makefile
add_custom_target(tests DEPENDS UtilsUnitTests ReflectionUnitTests
    LoggerUnitTests ArchUnitTests GeometryUnitTests RoboticsUnitTests SceneUnitTests MathUnitTests)
