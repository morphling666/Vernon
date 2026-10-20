cmake_minimum_required(VERSION 3.11)

project(geometry)

file(GLOB BASE_SOURCE *.cpp)
file(GLOB ALGORITHM_SOURCE algorithm/*.cpp)
file(GLOB COMMON_SOURCE common/*.cpp)
file(GLOB MESH_SOURCE volume_mesh/*.cpp)
file(GLOB SURFACE_MESH_SOURCE surface_mesh/*.cpp)

set(GEOMETRY_SOURCE
    ${BASE_SOURCE}
    ${ALGORITHM_SOURCE}
    ${COMMON_SOURCE}
    ${MESH_SOURCE}
    ${SURFACE_MESH_SOURCE}
    PARENT_SCOPE)
