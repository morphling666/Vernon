add_library(
    VernonTerrain STATIC
    dressed_tiles.cpp
    landscape_actor.cpp
    landscape_terrain.cpp
    planet_actor.cpp
    planet_terrain.cpp
    prop_catalog.cpp
    terrain.cpp
    terrain_tiles.cpp)
target_include_directories(VernonTerrain PUBLIC ${CMAKE_SOURCE_DIR}/Vernon)
target_link_libraries(VernonTerrain PUBLIC VernonModel VernonPcg VernonScene)
