cmake_minimum_required(VERSION 3.5)

project(render)

file(GLOB BASE_SOURCE *.cpp)
file(GLOB LIGHT_SOURCE light/*.cpp)
file(GLOB MATERIAL_SOURCE material/*.cpp)

add_library(render STATIC ${BASE_SOURCE} ${LIGHT_SOURCE} ${MATERIAL_SOURCE})
#add_library(render SHARED ${BASE_SOURCE} ${LIGHT_SOURCE} ${MATERIAL_SOURCE})

target_link_libraries(render PRIVATE Qt6::Widgets Qt6::Gui Qt6::OpenGLWidgets Qt6::OpenGL)