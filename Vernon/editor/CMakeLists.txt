add_library(
    VernonEditor STATIC
    editor_camera.cpp
    inspector.cpp
    selection.cpp
    transform_gizmo.cpp
    viewport.cpp)
target_include_directories(VernonEditor PUBLIC ${CMAKE_SOURCE_DIR}/Vernon)
target_link_libraries(VernonEditor PUBLIC VernonApp VernonModel VernonScene)
