cmake_minimum_required(VERSION 3.11)

project(robot_simulator VERSION 0.1 LANGUAGES CXX)

set(CMAKE_INCLUDE_CURRENT_DIR ON)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)
#set(CMAKE_VERBOSE_MAKEFILEON ON)
add_compile_definitions(PROJECT_DIR=${CMAKE_CURRENT_SOURCE_DIR}/../..)

add_compile_options(-O2)
add_compile_options(-g)
# add_compile_options(-std=gnu++1z)
# add_compile_options(-arch x86_64)
include_directories(../..)
include_directories(../../external/imgui)
include_directories(../../external/imgui/backends)
include_directories(../../external/stb)

if (WIN32)
    set (CMAKE_PREFIX_PATH "C:\\Qt\\6.4.0\\msvc2019_64;venv\\Scripts")
    include_directories(C:\\Users\\12825\\vcpkg\\installed\\x64-windows\\include)
    link_directories(C:\\Users\\12825\\vcpkg\\installed\\x64-windows\\lib)
elseif(APPLE)
    include_directories(/usr/local/include)
    include_directories(/usr/local/Cellar/opencv/4.8.0_1/include/opencv4)
    include_directories(/usr/local/Cellar/jsoncpp/1.9.5/include)
    include_directories(/usr/local/Cellar/tinyxml2/9.0.0/include)

    link_directories(/usr/local/lib)
    link_directories(/usr/local/Cellar/jsoncpp/1.9.5/lib)
    link_directories(/usr/local/Cellar/opencv/4.8.0_1/lib)
    link_directories(/usr/local/Cellar/tinyxml2/9.0.0/lib)
    find_library(OpenGLLIB OpenGL)
    find_library(CocoaLIB Cocoa)
    find_library(IOKitLIB IOKit)
    find_library(CoreVideoLIB CoreVideo)
endif()

find_package(Python3 REQUIRED)
find_package(pybind11 REQUIRED HINTS "${Python3_SITELIB}")

add_subdirectory(../../geometry gemetry_dir)
add_subdirectory(../../physics_engine physics_dir)
add_subdirectory(../../robotics robotics_dir)
add_subdirectory(../../render render_dir)

# set(CMAKE_AUTOUIC ON)
# set(CMAKE_AUTOMOC ON)
# set(CMAKE_AUTORCC ON)

file(GLOB BASE_SOURCES main.cpp editor.cpp ../../scene.cpp ../../arch/ui_system/application.cpp ../../arch/ui_system/window.cpp ../../arch/ui_system/dialog.cpp
    ../../arch/ui_system/device_input.cpp ../../arch/ecs/component.cpp ../../external/imgui/backends/imgui_impl_glfw.cpp
    ../../external/imgui/backends/imgui_impl_opengl3.cpp ../../external/imgui/imgui.cpp ../../external/imgui/imgui_demo.cpp
    ../../external/imgui/imgui_draw.cpp ../../external/imgui/imgui_tables.cpp ../../external/imgui/imgui_widgets.cpp
    ../../reflection/*.cpp ../../env.cpp ../../animation/*.cpp ../../stroke/stroke.cpp ../../procedual_generator/*.cpp ../../utils/*.cpp ../../logger/*.cpp)

if (WIN32)
    add_executable(robot_simulator ${BASE_SOURCES})
    target_link_libraries(robot_simulator PRIVATE render physics_engine robotics geometry jsoncpp tinyxml2
                        opencv_calib3d4 opencv_core4 opencv_dnn4 opencv_features2d4
                        opencv_flann4 opencv_highgui4 opencv_imgcodecs4
                        opencv_imgproc4 opencv_ml4 opencv_objdetect4 opencv_photo4
                        opencv_stitching4 opencv_video4 opencv_videoio4
    )
    # set_target_properties(robot_simulator PROPERTIES WIN32_EXECUTABLE TRUE)
    set_target_properties(robot_simulator PROPERTIES
        MSVC_RUNTIME_LIBRARY "MultiThreaded$<$<CONFIG:Debug>:Debug>DLL"
        WIN64 ON
        VS_PLATFORM_TOOLSET_HOST_ARCHITECTURE x64
    )
elseif(APPLE)
    add_executable(robot_simulator ${BASE_SOURCES})
    target_link_libraries(robot_simulator ${OpenGLLIB} ${CocoaLIB} ${IOKitLIB} ${CoreVideoLIB} glfw render physics_engine robotics geometry jsoncpp tinyxml2
                        opencv_calib3d opencv_core opencv_features2d
                        opencv_flann opencv_highgui opencv_img_hash opencv_imgcodecs
                        opencv_imgproc opencv_ml opencv_objdetect opencv_photo
                        opencv_stitching opencv_superres opencv_video opencv_videostab
    )
    set_target_properties(robot_simulator PROPERTIES
        MACOSX_BUNDLE_GUI_IDENTIFIER my.example.com
        MACOSX_BUNDLE_BUNDLE_VERSION ${PROJECT_VERSION}
        MACOSX_BUNDLE_SHORT_VERSION_STRING ${PROJECT_VERSION_MAJOR}.${PROJECT_VERSION_MINOR}
        MACOSX_BUNDLE TRUE
    )
endif()
