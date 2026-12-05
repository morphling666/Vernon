add_library(
    VernonScene STATIC
    camera.cpp
    render_proxies.cpp
    render_records.cpp
    render_tables.cpp
    scene_viewport.cpp)
target_include_directories(VernonScene PUBLIC ${CMAKE_SOURCE_DIR}/Vernon)
target_link_libraries(VernonScene PUBLIC VernonAsset VernonRender VernonWorld)
