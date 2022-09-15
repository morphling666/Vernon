cmake_minimum_required(VERSION 3.5)

project(physical_engine)

set(CMAKE_AUTOUIC OFF)
set(CMAKE_AUTOMOC OFF)
set(CMAKE_AUTORCC OFF)

file(GLOB BASE_SOURCE *.cpp)

add_library(physical_engine STATIC ${BASE_SOURCE})
#add_library(physical_engine SHARED ${BASE_SOURCE})

target_link_libraries(physical_engine PRIVATE Qt${QT_VERSION_MAJOR}::OpenGLWidgets)