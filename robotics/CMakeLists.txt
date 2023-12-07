cmake_minimum_required(VERSION 3.5)

project(robotics)

set(CMAKE_AUTOUIC OFF)
set(CMAKE_AUTOMOC OFF)
set(CMAKE_AUTORCC OFF)

file(GLOB BASE_SOURCE *.cpp)

add_library(robotics STATIC ${BASE_SOURCE})
#add_library(robotics SHARED ${BASE_SOURCE})

#target_link_libraries(robotics PRIVATE Qt${QT_VERSION_MAJOR}::OpenGLWidgets)
target_link_libraries(robotics PRIVATE)