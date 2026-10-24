cmake_minimum_required(VERSION 3.11)

project(editor)

file(
    GLOB
    BASE_SOURCE
    editor_camera.cpp
    inspector.cpp
    selection.cpp
    transform_gizmo.cpp
    viewport.cpp)

set(EDITOR_SOURCE
    ${BASE_SOURCE}
    PARENT_SCOPE)
