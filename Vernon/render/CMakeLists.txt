add_library(VernonRenderResource INTERFACE)
target_include_directories(VernonRenderResource INTERFACE ${CMAKE_SOURCE_DIR}/Vernon)
target_link_libraries(VernonRenderResource INTERFACE Vernon::Runtime VernonUtils)

add_library(VernonRenderImage STATIC ${tinyexr_SOURCE_DIR}/deps/miniz/miniz.c image.cpp)
target_include_directories(
    VernonRenderImage
    PUBLIC ${CMAKE_SOURCE_DIR}/Vernon
    PRIVATE ${stb_SOURCE_DIR}
            ${stb_SOURCE_DIR}/deprecated
            ${tinyexr_SOURCE_DIR}
            ${tinyexr_SOURCE_DIR}/deps/miniz)
target_link_libraries(VernonRenderImage PUBLIC VernonUtils)

add_library(
    VernonRenderDevice STATIC
    readback.cpp
    texture/sampler_cache.cpp
    texture/texture.cpp
    texture/texture_resource.cpp
    texture/texture_storage.cpp)
target_include_directories(VernonRenderDevice PUBLIC ${CMAKE_SOURCE_DIR}/Vernon)
target_link_libraries(VernonRenderDevice PUBLIC VernonRenderResource VernonRenderImage VernonBackendGraphics)

# The cooker links only this library: the engine links the cooked built-ins, so the engine cannot build the cooker.
add_library(
    VernonTextureAssetFormat STATIC
    texture/asset/texture_artifact.cpp
    texture/asset/texture_asset.cpp
    texture/asset/texture_compiler.cpp
    texture/asset/texture_cook.cpp)
target_include_directories(VernonTextureAssetFormat PUBLIC ${CMAKE_SOURCE_DIR}/Vernon)
target_link_libraries(VernonTextureAssetFormat PUBLIC VernonRenderResource VernonRenderImage
                                                      nlohmann_json::nlohmann_json)

if(NOT CMAKE_CROSSCOMPILING)
    add_executable(VernonTextureCooker ${CMAKE_SOURCE_DIR}/Vernon/tools/texture_cooker.cpp)
    target_link_libraries(VernonTextureCooker PRIVATE VernonTextureAssetFormat)
endif()

add_library(
    VernonRenderScene STATIC
    scene/geometry_kind.cpp
    scene/geometry_table.cpp
    scene/mesh_geometry.cpp
    scene/render_scene.cpp
    scene/terrain_patch.cpp)
target_include_directories(VernonRenderScene PUBLIC ${CMAKE_SOURCE_DIR}/Vernon)
target_link_libraries(VernonRenderScene PUBLIC VernonSurfaceMesh)

add_library(
    VernonRenderMaterial STATIC
    material/asset/material_asset.cpp
    material/asset/material_binding.cpp
    material/asset/material_provider.cpp
    material/asset/surface_material.cpp)
target_include_directories(VernonRenderMaterial PUBLIC ${CMAKE_SOURCE_DIR}/Vernon)
target_link_libraries(VernonRenderMaterial PUBLIC VernonProgramCore VernonRenderDevice nlohmann_json::nlohmann_json)

add_library(
    VernonRenderFrame STATIC
    frame/atmosphere.cpp
    frame/cascaded_shadows.cpp
    frame/cull_tree.cpp
    frame/debug_draw.cpp
    frame/frame_graph.cpp
    frame/frame_values.cpp
    frame/geometry_kind_passes.cpp
    frame/instance_table.cpp
    frame/mesh_geometry_passes.cpp
    frame/post_passes.cpp
    frame/render_graph.cpp
    frame/scene_passes.cpp
    frame/selection_outline.cpp
    frame/sky_passes.cpp
    frame/terrain_geometry_passes.cpp)
target_include_directories(VernonRenderFrame PUBLIC ${CMAKE_SOURCE_DIR}/Vernon)
target_link_libraries(VernonRenderFrame PUBLIC VernonRenderMaterial VernonRenderScene)

add_library(VernonRender STATIC render_asset_providers.cpp texture/asset/texture_asset_provider.cpp)
target_include_directories(VernonRender PUBLIC ${CMAKE_SOURCE_DIR}/Vernon)
target_link_libraries(VernonRender PUBLIC VernonRenderFrame VernonTextureAssetFormat)
