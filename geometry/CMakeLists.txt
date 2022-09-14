cmake_minimum_required(VERSION 3.5)

project(geometry)

# include_directories(..)
find_package(Qt6 REQUIRED COMPONENTS OpenGL)
find_package(Qt6 REQUIRED COMPONENTS OpenGLWidgets)
find_package(Qt6 REQUIRED COMPONENTS Core)
find_package(Qt6 REQUIRED COMPONENTS Gui)
find_package(Qt6 REQUIRED COMPONENTS Widgets)

file(GLOB BASE_SOURCE *.cpp)
file(GLOB MESH_SOURCE mesh/*.cpp)
file(GLOB VORONOI_SOURCE voronoi/*.cpp)

add_library(geometry STATIC ${BASE_SOURCE} ${MESH_SOURCE} ${VORONOI_SOURCE})
#add_library(geometry SHARED ${BASE_SOURCE} ${MESH_SOURCE} ${VORONOI_SOURCE})

target_link_libraries(geometry PRIVATE Qt6::Widgets Qt6::Gui Qt6::OpenGLWidgets Qt6::OpenGL)