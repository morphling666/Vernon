cmake_minimum_required(VERSION 3.5)

project(Vernon VERSION 0.1 LANGUAGES CXX)

set(CMAKE_INCLUDE_CURRENT_DIR ON)

set(CMAKE_AUTOUIC ON)
set(CMAKE_AUTOMOC ON)
set(CMAKE_AUTORCC ON)

set(CMAKE_CXX_STANDARD 11)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

include_directories(.)
include_directories(/usr/local/include)
include_directories(/usr/local/Cellar/opencv/4.5.5_3/include/opencv4)
include_directories(/usr/local/Cellar/jsoncpp/1.9.5/include)
link_directories(/usr/local/Cellar/jsoncpp/1.9.5/lib)
link_directories(/usr/local/Cellar/opencv/4.5.5_3/lib)

find_package(QT NAMES Qt6 Qt5 REQUIRED COMPONENTS OpenGLWidgets)
find_package(Qt${QT_VERSION_MAJOR} REQUIRED COMPONENTS OpenGLWidgets)

# add_subdirectory(geometry)
# add_subdirectory(physical_engine)
# add_subdirectory(render)
# add_subdirectory(animation)

set(PROJECT_SOURCES
        main.cpp
        mainwindow.cpp
        MyOpenGLWidget.cpp
        mainwindow.ui
)

file(GLOB BASE_SOURCES Scene.cpp animation/*.cpp stroke/*.cpp procedual_generator/*.cpp utils/*.cpp)
file(GLOB GEOMETRY_SOURCES geometry/*.cpp geometry/mesh/*.cpp geometry/voronoi/*.cpp)
file(GLOB RENDER_SOURCES render/*.cpp render/light/*.cpp render/material/*.cpp)
file(GLOB PHYSICAL_SOURCES physical_engine/*.cpp)

if(${QT_VERSION_MAJOR} GREATER_EQUAL 6)
    qt_add_executable(Vernon
        MANUAL_FINALIZATION
        ${RENDER_SOURCES} ${GEOMETRY_SOURCES} ${PHYSICAL_SOURCES} ${BASE_SOURCES} ${PROJECT_SOURCES}
    )
else()
    if(ANDROID)
        add_library(Vernon SHARED
            ${RENDER_SOURCES} ${GEOMETRY_SOURCES} ${PHYSICAL_SOURCES} ${BASE_SOURCES} ${PROJECT_SOURCES}
        )
    else()
        add_executable(Vernon
            ${RENDER_SOURCES} ${GEOMETRY_SOURCES} ${PHYSICAL_SOURCES} ${BASE_SOURCES} ${PROJECT_SOURCES}
        )
    endif()
endif()


target_link_libraries(Vernon PRIVATE Qt${QT_VERSION_MAJOR}::OpenGLWidgets
                    # Qt${QT_VERSION_MAJOR}::Widgets
                    jsoncpp opencv_calib3d opencv_core opencv_features2d
                    opencv_flann opencv_highgui opencv_img_hash opencv_imgcodecs
                    opencv_imgproc opencv_ml opencv_objdetect opencv_photo
                    opencv_stitching opencv_superres opencv_video opencv_videostab)

# target_link_libraries(Vernon PRIVATE Qt${QT_VERSION_MAJOR}::Core
#                     Qt${QT_VERSION_MAJOR}::Gui
#                     Qt${QT_VERSION_MAJOR}::OpenGL
#                     Qt${QT_VERSION_MAJOR}::OpenGLWidgets
#                     Qt${QT_VERSION_MAJOR}::Widgets
#                     render physical_engine geometry animation
#                     jsoncpp opencv_calib3d opencv_core opencv_features2d
#                     opencv_flann opencv_highgui opencv_img_hash opencv_imgcodecs
#                     opencv_imgproc opencv_ml opencv_objdetect opencv_photo
#                     opencv_stitching opencv_superres opencv_video opencv_videostab)

set_target_properties(Vernon PROPERTIES
    MACOSX_BUNDLE_GUI_IDENTIFIER my.example.com
    MACOSX_BUNDLE_BUNDLE_VERSION ${PROJECT_VERSION}
    MACOSX_BUNDLE_SHORT_VERSION_STRING ${PROJECT_VERSION_MAJOR}.${PROJECT_VERSION_MINOR}
    MACOSX_BUNDLE TRUE
    WIN32_EXECUTABLE TRUE
)

if(QT_VERSION_MAJOR EQUAL 6)
    qt_finalize_executable(Vernon)
endif()
