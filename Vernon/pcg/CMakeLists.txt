add_library(
    VernonPcg STATIC
    layout/footprint_index.cpp
    layout/planar_area.cpp
    layout/region_index.cpp
    layout/road_areas.cpp
    mesh/building_mesh.cpp
    mesh/road_mesh.cpp
    terrain/landscape.cpp
    terrain/terrain_surface.cpp)
target_include_directories(VernonPcg PUBLIC ${CMAKE_SOURCE_DIR}/Vernon)
target_link_libraries(
    VernonPcg
    PUBLIC VernonGeometry Clipper2
    PRIVATE CDT::CDT)
