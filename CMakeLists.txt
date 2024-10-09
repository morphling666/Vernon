cmake_minimum_required(VERSION 3.11)

project(Vernon VERSION 0.1 LANGUAGES CXX)

set(CMAKE_INCLUDE_CURRENT_DIR ON)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

# deperecate cmds for qt backend, disable it now
set(EDITOR OFF)

if (${EDITOR})
    set(QT_BACKEND ON)
    add_compile_definitions(USE_QT_BACKEDN)
endif()
add_compile_definitions(PROJECT_DIR=${CMAKE_CURRENT_SOURCE_DIR}/Vernon)

# if(CMAKE_BUILD_TYPE STREQUAL "")
#     set(CMAKE_BUILD_TYPE "Debug")
# endif()
add_compile_options(-O2)
add_compile_options(-g)
# add_compile_options(-O3)

include_directories(Vernon)
include_directories(Vernon/external/imgui)
include_directories(Vernon/external/imgui/backends)
include_directories(Vernon/external/stb)
include_directories(Vernon/external/tinyxml2)
include_directories(Vernon/external/jsoncpp/include)
include_directories(binding/rust/vernon/target/cxxbridge)

if (WIN32)
    set(CMAKE_TOOLCHAIN_FILE .\\vcpkg\\scripts\\buildsystems\\vcpkg.cmake)
endif()

find_package(OpenCV 4 REQUIRED)
# Find the GTest package
find_package(GTest CONFIG REQUIRED)
find_package(glfw3 CONFIG REQUIRED)
find_package(Eigen3 REQUIRED)

if (WIN32)
    find_package(jsoncpp REQUIRED)
    find_package(tinyxml2 REQUIRED)
    find_package(OpenGL REQUIRED)
    find_package(GLEW REQUIRED)
    # include_directories(C:\\Users\\12825\\vcpkg\\installed\\x64-windows\\include)
    # link_directories(C:\\Users\\12825\\vcpkg\\installed\\x64-windows\\lib)
    include_directories(.\\vcpkg\\installed\\x64-windows\\include)
    link_directories(.\\vcpkg\\installed\\x64-windows\\lib)
    include_directories(${OPENGL_INCLUDE_DIR})
    include_directories(${GLEW_INCLUDE_DIRS})
elseif(APPLE)
    include_directories(${EIGEN3_INCLUDE_DIR})
    include_directories(${OpenCV_INCLUDE_DIRS})

    link_directories(${OpenCV_LINK_DIRS})
    link_directories(${CMAKE_CURRENT_SOURCE_DIR}/build/Vernon/external/jsoncpp/src/lib_json)
    link_directories(${CMAKE_CURRENT_SOURCE_DIR}/build/Vernon/external/tinyxml2)

    if (NOT ${EDITOR})
        find_library(OpenGLLIB OpenGL)
        find_library(CocoaLIB Cocoa)
        find_library(IOKitLIB IOKit)
        find_library(CoreVideoLIB CoreVideo)
    endif()
endif()

# find_package(Python3 REQUIRED)
# set(pybind11_DIR /usr/local/lib/python3.11/site-packages/pybind11/share/cmake/pybind11)
# find_package(pybind11 REQUIRED)
# find_package(pybind11 REQUIRED HINTS "${Python3_SITELIB}")
if (${EDITOR})
    find_package(QT NAMES Qt6 Qt5 REQUIRED COMPONENTS OpenGLWidgets)
    find_package(Qt${QT_VERSION_MAJOR} REQUIRED COMPONENTS OpenGLWidgets)
endif()

add_subdirectory(Vernon/geometry)
add_subdirectory(Vernon/physics_engine)
add_subdirectory(Vernon/robotics)
add_subdirectory(Vernon/render)
add_subdirectory(Vernon/arch)
add_subdirectory(Vernon/wrapper)
add_subdirectory(Vernon/external)
add_subdirectory(Vernon/external/tinyxml2)
add_subdirectory(Vernon/external/jsoncpp)

file(GLOB BASE_SOURCES Vernon/scene/*.cpp Vernon/reflection/*.cpp Vernon/env.cpp Vernon/animation/*.cpp
    Vernon/stroke/stroke.cpp Vernon/procedual_generator/*.cpp Vernon/utils/*.cpp Vernon/logger/*.cpp)

if (${EDITOR})
    set(CMAKE_AUTOUIC ON)
    set(CMAKE_AUTOMOC ON)
    set(CMAKE_AUTORCC ON)

    file(GLOB EDITOR_SOURCES main.cpp main_editor_proxy.cpp editor/*.cpp editor/material_editor/*cpp editor/component/*.cpp)
    file(GLOB QRC_SOURCES theme/dark/*.qrc)

    qt_add_resources(QRC_FILES ${QRC_SOURCES})

    set(PROJECT_SOURCES
            ${QRC_FILES}
            ${EDITOR_SOURCES}
            editor/main_editor.ui
            editor/material_editor/material_editor.ui
    )

    if(${QT_VERSION_MAJOR} GREATER_EQUAL 6 AND ${EDITOR})
        qt_add_executable(Editor
            MANUAL_FINALIZATION
            ${BASE_SOURCES} ${PROJECT_SOURCES}
        )
    else()
        if(ANDROID)
            add_library(VCore SHARED
                ${BASE_SOURCES} ${PROJECT_SOURCES}
            )
        else()
            add_executable(Editor
                ${BASE_SOURCES} ${PROJECT_SOURCES}
            )
        endif()
    endif()

    target_link_libraries(VCore PRIVATE Qt${QT_VERSION_MAJOR}::OpenGLWidgets)

    if(QT_VERSION_MAJOR EQUAL 6 AND ${EDITOR})
        target_link_libraries(Editor PRIVATE VCore)
        qt_finalize_executable(Editor)
    endif()
endif()

if (WIN32)
    # include(GenerateExportHeader)
    # generate_export_header(VCore)
    # generate static lib on windows now
    # TODO: modify code to support dynamic lib
    add_library(VCore STATIC ${BASE_SOURCES} ${GEOMETRY_SOURCE} ${EXTERNAL_SOURCE} ${ARCH_SOURCE} ${RENDER_SOURCE} ${ROBOTICS_SOURCE} ${PHYSICS_SOURCE})
    target_link_libraries(VCore PUBLIC jsoncpp tinyxml2 ${OpenCV_LIBS} ${OPENGL_LIBRARIES} ${GLEW_LIBRARIES} glfw
    )
    message("${OPENGL_LIBRARIES}")
    message("${GLEW_LIBRARIES}")
    # set_target_properties(Vernon PROPERTIES WIN32_EXECUTABLE TRUE)
    # set_target_properties(VCore PROPERTIES
    #    MSVC_RUNTIME_LIBRARY "MultiThreaded$<$<CONFIG:Debug>:Debug>DLL"
    #    WIN64 ON
    #    VS_PLATFORM_TOOLSET_HOST_ARCHITECTURE x64
    # )
elseif(APPLE)
    add_library(VCore SHARED ${BASE_SOURCES} ${GEOMETRY_SOURCE} ${EXTERNAL_SOURCE} ${ARCH_SOURCE} ${RENDER_SOURCE} ${ROBOTICS_SOURCE} ${PHYSICS_SOURCE})
    target_link_libraries(VCore PUBLIC jsoncpp tinyxml2 ${OpenCV_LIBS}
                ${OpenGLLIB} ${CocoaLIB} ${IOKitLIB} ${CoreVideoLIB} glfw
    )
    set_target_properties(VCore PROPERTIES
        MACOSX_BUNDLE_GUI_IDENTIFIER my.example.com
        MACOSX_BUNDLE_BUNDLE_VERSION ${PROJECT_VERSION}
        MACOSX_BUNDLE_SHORT_VERSION_STRING ${PROJECT_VERSION_MAJOR}.${PROJECT_VERSION_MINOR}
        MACOSX_BUNDLE TRUE
    )
endif()

add_subdirectory(applications/game)
add_subdirectory(applications/robot_simulator)
add_subdirectory(applications/cache_model)

# create target for Makefile, eg. make lib, make game and etc.
add_custom_target(lib DEPENDS VCore jsoncpp_lib jsoncpp_static tinyxml2)
add_custom_target(vgame DEPENDS lib Game)
add_custom_target(veditor DEPENDS lib Editor)
add_custom_target(cache_model DEPENDS CacheModel)

enable_testing()

add_subdirectory(Vernon/utils/tests)
add_subdirectory(Vernon/reflection/tests)
add_subdirectory(Vernon/logger/tests)
add_subdirectory(Vernon/geometry/tests)
add_subdirectory(Vernon/robotics/tests)
add_subdirectory(Vernon/arch/tests)
add_subdirectory(Vernon/scene/tests)

# create tests target for Makefile
add_custom_target(tests DEPENDS jsontestrunner_exe xmltest jsoncpp_test UtilsUnitTests ReflectionUnitTests
    LoggerUnitTests ArchUnitTests GeometryUnitTests RoboticsUnitTests SceneUnitTests)
