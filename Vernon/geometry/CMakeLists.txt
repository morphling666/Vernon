cmake_minimum_required(VERSION 3.11)

project(geometry)

file(GLOB BASE_SOURCE *.cpp)
file(GLOB ALGORITHM_SOURCE algorithm/*.cpp)
file(GLOB COMMON_SOURCE common/*.cpp)
file(GLOB DDG_SOURCE ddg/*.cpp)
file(GLOB MESH_SOURCE volume_mesh/*.cpp)
# The mesh and its operator framework without the algorithms, so CPU-only libraries such as render's tables can hold
# meshes without linking the engine.
add_library(
    VernonSurfaceMesh STATIC
    surface_mesh/mesh_attributes.cpp
    surface_mesh/mesh_change.cpp
    surface_mesh/mesh_operator.cpp
    surface_mesh/polygon_triangulation.cpp
    surface_mesh/shapes.cpp
    surface_mesh/surface_mesh.cpp)
target_include_directories(VernonSurfaceMesh PUBLIC ${CMAKE_SOURCE_DIR}/Vernon)
target_link_libraries(VernonSurfaceMesh PRIVATE CDT::CDT)

set(SURFACE_MESH_SOURCE ${CMAKE_CURRENT_SOURCE_DIR}/surface_mesh/skin.cpp)

set(GEOMETRY_SOURCE
    ${BASE_SOURCE}
    ${ALGORITHM_SOURCE}
    ${COMMON_SOURCE}
    ${DDG_SOURCE}
    ${MESH_SOURCE}
    ${SURFACE_MESH_SOURCE}
    PARENT_SCOPE)
