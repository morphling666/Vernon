cmake_minimum_required(VERSION 3.11)

project(editor)

file(
    GLOB
    BASE_SOURCE
    module_lib.cpp
    transform_gizmo.cpp
    viewport.cpp)
file(GLOB NODE_SOURCE node/*.cpp)

set(EDITOR_SOURCE
    ${BASE_SOURCE} ${NODE_SOURCE}
    PARENT_SCOPE)
