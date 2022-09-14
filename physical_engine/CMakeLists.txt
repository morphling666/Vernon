cmake_minimum_required(VERSION 3.5)

project(physical_engine)

# include_directories(..)

file(GLOB BASE_SOURCE *.cpp)

add_library(physical_engine STATIC ${BASE_SOURCE})
#add_library(physical_engine SHARED ${BASE_SOURCE})

target_link_libraries(physical_engine PRIVATE Qt6::Widgets Qt6::Gui Qt6::OpenGLWidgets Qt6::OpenGL)