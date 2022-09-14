cmake_minimum_required(VERSION 3.5)

project(Vernon VERSION 0.1 LANGUAGES CXX)

set(CMAKE_INCLUDE_CURRENT_DIR ON)

set(CMAKE_AUTOUIC ON)
set(CMAKE_AUTOMOC ON)
set(CMAKE_AUTORCC ON)

set(CMAKE_CXX_STANDARD 11)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

#message(STATUS ${QT_VERSION_MAJOR})

include_directories(.)
include_directories(/usr/local/include)
include_directories(/usr/local/Cellar/opencv/4.5.5_3/include/opencv4)
include_directories(/usr/local/Cellar/jsoncpp/1.9.5/include)
link_directories(/usr/local/Cellar/jsoncpp/1.9.5/lib)
link_directories(/usr/local/Cellar/opencv/4.5.5_3/lib)
# find_package(QT NAMES Qt6 Qt5 COMPONENTS Core OpenGL OpenGLWidgets Widgets QREQUIRED)
#find_package(Qt${QT_VERSION_MAJOR} REQUIRED COMPONENTS Core Gui OpenGL OpenGLWidgets Widgets)
find_package(Qt6 REQUIRED COMPONENTS OpenGL)
find_package(Qt6 REQUIRED COMPONENTS OpenGLWidgets)
find_package(Qt6 REQUIRED COMPONENTS Core)
find_package(Qt6 REQUIRED COMPONENTS Gui)
find_package(Qt6 REQUIRED COMPONENTS Widgets)
# find_package(Qt${QT_VERSION_MAJOR} COMPONENTS Core Gui OpenGL OpenGLWidgets Widgets REQUIRED)
# if(Qt6Gui_FOUND)
#     message(FATAL_ERROR "CURL library found")
# else(Qt6Gui_FOUND)
#     message(FATAL_ERROR "CURL library not found")
# endif(Qt6Gui_FOUND)

add_subdirectory(geometry)
add_subdirectory(physical_engine)
add_subdirectory(render)
add_subdirectory(animation)

# set(PROJECT_SOURCES
#         main.cpp
#         mainwindow.cpp
#         mainwindow.h
#         mainwindow.ui
#         MyOpenGLWidget.cpp
#         Scene.cpp
#         stroke/*.cpp
#         procedual_generator/*.cpp
#         utils/*.cpp
# )

file(GLOB PROJECT_SOURCES main.cpp mainwindow.cpp mainwindow.h mainwindow.ui MyOpenGLWidget.cpp Scene.cpp stroke/*.cpp procedual_generator/*.cpp utils/*.cpp)

# if(${QT_VERSION_MAJOR} GREATER_EQUAL 6)
#     qt_add_executable(Vernon
#         MANUAL_FINALIZATION
#         ${PROJECT_SOURCES}
#     )
# else()
#     if(ANDROID)
#         add_library(Vernon SHARED
#             ${PROJECT_SOURCES}
#         )
#     else()
#         add_executable(Vernon
#             ${PROJECT_SOURCES}
#         )
#     endif()
# endif()
add_executable(Vernon ${PROJECT_SOURCES})

# target_link_libraries(Vernon PRIVATE Qt${QT_VERSION_MAJOR}::Core
#                     Qt${QT_VERSION_MAJOR}::Gui
#                     Qt${QT_VERSION_MAJOR}::OpenGL
#                     Qt${QT_VERSION_MAJOR}::OpenGLWidgets
#                     Qt${QT_VERSION_MAJOR}::Widgets
#                     geometry render physical_engine animation)
target_link_libraries(Vernon PRIVATE Qt6::Core
                    Qt6::Gui
                    Qt6::OpenGL
                    Qt6::OpenGLWidgets
                    Qt6::Widgets
                    render physical_engine geometry animation
                    jsoncpp opencv_calib3d opencv_core opencv_features2d
                    opencv_flann opencv_highgui opencv_img_hash opencv_imgcodecs
                    opencv_imgproc opencv_ml opencv_objdetect opencv_photo
                    opencv_stitching opencv_superres opencv_video opencv_videostab)

set_target_properties(Vernon PROPERTIES
    MACOSX_BUNDLE_GUI_IDENTIFIER my.example.com
    MACOSX_BUNDLE_BUNDLE_VERSION ${PROJECT_VERSION}
    MACOSX_BUNDLE_SHORT_VERSION_STRING ${PROJECT_VERSION_MAJOR}.${PROJECT_VERSION_MINOR}
)

if(QT_VERSION_MAJOR EQUAL 6)
    qt_finalize_executable(Vernon)
endif()
