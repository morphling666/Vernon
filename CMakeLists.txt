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

add_compile_options(-O2)
add_compile_options(-g)
# add_compile_options(-std=gnu++1z)
# add_compile_options(-arch x86_64)

include_directories(Vernon)
include_directories(Vernon/external/imgui)
include_directories(Vernon/external/imgui/backends)
include_directories(Vernon/external/stb)
include_directories(Vernon/external/tinyxml2)
include_directories(Vernon/external/jsoncpp/include)
include_directories(binding/rust/vernon/target/cxxbridge)

find_package(OpenCV 4 REQUIRED)
# Find the GTest package
find_package(GTest REQUIRED)

if (WIN32)
    set (CMAKE_PREFIX_PATH "C:\\Qt\\6.4.0\\msvc2019_64;venv\\Scripts")
    include_directories(C:\\Users\\12825\\vcpkg\\installed\\x64-windows\\include)
    link_directories(C:\\Users\\12825\\vcpkg\\installed\\x64-windows\\lib)
elseif(APPLE)
    include_directories(/usr/local/include)
    include_directories(${OpenCV_INCLUDE_DIRS})
    # include_directories(/usr/local/Cellar/jsoncpp/1.9.5/include)
    # include_directories(/usr/local/Cellar/tinyxml2/10.0.0/include)

    link_directories(/usr/local/lib)
    link_directories(/usr/local/Cellar/opencv/4.9.0_4/lib)
    # link_directories(/usr/local/Cellar/jsoncpp/1.9.5/lib)
    # link_directories(/usr/local/Cellar/tinyxml2/10.0.0/lib)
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
add_library(VCore SHARED ${BASE_SOURCES} ${GEOMETRY_SOURCE} ${EXTERNAL_SOURCE} ${ARCH_SOURCE} ${RENDER_SOURCE} ${ROBOTICS_SOURCE} ${PHYSICS_SOURCE})
# add_library(VCore STATIC ${BASE_SOURCES} ${GEOMETRY_SOURCE} ${EXTERNAL_SOURCE} ${ARCH_SOURCE} ${RENDER_SOURCE} ${ROBOTICS_SOURCE} ${PHYSICS_SOURCE})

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
# elseif(APPLE)
#     target_link_libraries(Vernon PUBLIC ${OpenGLLIB} ${CocoaLIB} ${IOKitLIB} ${CoreVideoLIB} glfw)
    # message("${OpenGLLIB}, ${CocoaLIB}, ${IOKitLIB}, ${CoreVideoLIB}")
endif()

if (WIN32)
    target_link_libraries(VCore PRIVATE jsoncpp tinyxml2 opencv_calib3d4 opencv_core4 opencv_dnn4
                        opencv_features2d4 opencv_flann4 opencv_highgui4 opencv_imgcodecs4
                        opencv_imgproc4 opencv_ml4 opencv_objdetect4 opencv_photo4
                        opencv_stitching4 opencv_video4 opencv_videoio4
                        external arch wrapper render geometry physics_engine robotics
    )
    # set_target_properties(Vernon PROPERTIES WIN32_EXECUTABLE TRUE)
    set_target_properties(VCore PROPERTIES
        MSVC_RUNTIME_LIBRARY "MultiThreaded$<$<CONFIG:Debug>:Debug>DLL"
        WIN64 ON
        VS_PLATFORM_TOOLSET_HOST_ARCHITECTURE x64
    )
elseif(APPLE)
    # target_link_libraries(VCore PUBLIC jsoncpp tinyxml2 ${OpenCV_LIBS}
    #                     external arch wrapper render geometry physics_engine robotics
    # )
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
# add_subdirectory(applications/robot_simulator)

# create target for Makefile, eg. make lib, make game and etc.
add_custom_target(lib DEPENDS VCore)
add_custom_target(game DEPENDS Game)
# add_custom_target(robot_sim DEPENDS robot_simulator)

enable_testing()

add_subdirectory(Vernon/utils/tests)
add_subdirectory(Vernon/reflection/tests)
add_subdirectory(Vernon/logger/tests)
add_subdirectory(Vernon/geometry/tests)
add_subdirectory(Vernon/robotics/tests)
add_subdirectory(Vernon/arch/tests)
add_subdirectory(Vernon/scene/tests)

# create tests target for Makefile
add_custom_target(tests DEPENDS UtilsUnitTests ReflectionUnitTests LoggerUnitTests ArchUnitTests GeometryUnitTests RoboticsUnitTests SceneUnitTests)

