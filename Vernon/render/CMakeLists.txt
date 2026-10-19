cmake_minimum_required(VERSION 3.11)

project(render)

add_library(VernonRenderResource INTERFACE)
target_include_directories(VernonRenderResource INTERFACE ${CMAKE_SOURCE_DIR}/Vernon)
target_link_libraries(VernonRenderResource INTERFACE Vernon::RHI)

add_library(
    VernonRenderDevice STATIC
    render_target.cpp
    render_target_scope.cpp
    texture/sampler_cache.cpp
    texture/texture_resource.cpp
    texture/texture_storage.cpp)
target_include_directories(VernonRenderDevice PUBLIC ${CMAKE_SOURCE_DIR}/Vernon)
target_link_libraries(VernonRenderDevice PUBLIC VernonRenderResource VernonBackendRuntime)

add_library(VernonRenderGraph STATIC executable_node.cpp execution_graph.cpp render_pass_base.cpp)
target_include_directories(VernonRenderGraph PUBLIC ${CMAKE_SOURCE_DIR}/Vernon)
target_link_libraries(VernonRenderGraph PUBLIC VernonRenderDevice VernonProgramCore)

# The cooker links only this library: VCore links the cooked built-ins, so VCore cannot build the cooker.
add_library(
    VernonTextureAssetFormat STATIC
    texture/asset/texture_artifact.cpp
    texture/asset/texture_asset.cpp
    texture/asset/texture_compiler.cpp
    texture/asset/texture_cook.cpp)
target_include_directories(VernonTextureAssetFormat PUBLIC ${CMAKE_SOURCE_DIR}/Vernon)
target_link_libraries(
    VernonTextureAssetFormat
    PUBLIC VernonRenderResource nlohmann_json::nlohmann_json
    PRIVATE ${OpenCV_LIBS})

if(NOT CMAKE_CROSSCOMPILING)
    add_executable(VernonTextureCooker texture/asset/texture_cooker_main.cpp)
    target_link_libraries(VernonTextureCooker PRIVATE VernonTextureAssetFormat)
endif()

add_library(VernonRenderScene STATIC scene/geometry_table.cpp scene/render_scene.cpp)
target_include_directories(VernonRenderScene PUBLIC ${CMAKE_SOURCE_DIR}/Vernon)

add_library(VernonRenderMaterial STATIC material/asset/material_asset.cpp material/asset/material_binding.cpp
                                        material/asset/material_provider.cpp)
target_include_directories(VernonRenderMaterial PUBLIC ${CMAKE_SOURCE_DIR}/Vernon)
target_link_libraries(VernonRenderMaterial PUBLIC VernonProgramCore VernonRenderDevice nlohmann_json::nlohmann_json)

add_library(
    VernonRenderFrame STATIC
    frame/atmosphere.cpp
    frame/cascaded_shadows.cpp
    frame/debug_draw.cpp
    frame/device_buffer.cpp
    frame/frame_graph.cpp
    frame/frame_values.cpp
    frame/post_passes.cpp
    frame/render_graph.cpp
    frame/scene_passes.cpp
    frame/selection_outline.cpp
    frame/sky_passes.cpp)
target_include_directories(VernonRenderFrame PUBLIC ${CMAKE_SOURCE_DIR}/Vernon)
target_link_libraries(VernonRenderFrame PUBLIC VernonRenderMaterial VernonRenderScene)

add_library(
    VernonRenderLegacyOpenGL STATIC
    ../geometry/curve.cpp
    ../geometry/voronoi/delaunay3D.cpp
    ../geometry/voronoi/voronoi.cpp
    ../stroke/stroke.cpp
    bone_buffer.cpp
    material/material.cpp
    mesh_render_pass.cpp
    pass/bloom.cpp
    pass/bound_renderer.cpp
    pass/csm.cpp
    pass/deferred_shading.cpp
    pass/forward_shading.cpp
    pass/outline_pass.cpp
    pass/ssao.cpp
    pass/terrain_pass.cpp
    readback.cpp
    render_pass.cpp
    render_system.cpp
    renderer.cpp
    shader/shader.cpp
    texture/texture.cpp)
target_include_directories(VernonRenderLegacyOpenGL PUBLIC ${CMAKE_SOURCE_DIR}/Vernon)
target_link_libraries(
    VernonRenderLegacyOpenGL
    PUBLIC VernonBackendRuntime
           VernonProgramCore
           VernonRenderDevice
           VernonRenderGraph
    PRIVATE nlohmann_json::nlohmann_json SDL3::SDL3)

add_library(
    VernonRenderPasses STATIC
    pass/collider_renderer.cpp
    pass/coord_shading.cpp
    pass/IBL.cpp
    pass/mesh_preprocessor.cpp
    pass/render_group.cpp)
target_include_directories(VernonRenderPasses PUBLIC ${CMAKE_SOURCE_DIR}/Vernon)
target_link_libraries(
    VernonRenderPasses
    PUBLIC VernonProgramCore VernonRenderGraph
    PRIVATE VernonRenderLegacyOpenGL)

file(GLOB BASE_SOURCE *.cpp)
list(
    REMOVE_ITEM
    BASE_SOURCE
    "${CMAKE_CURRENT_SOURCE_DIR}/bone_buffer.cpp"
    "${CMAKE_CURRENT_SOURCE_DIR}/mesh_render_pass.cpp"
    "${CMAKE_CURRENT_SOURCE_DIR}/readback.cpp"
    "${CMAKE_CURRENT_SOURCE_DIR}/executable_node.cpp"
    "${CMAKE_CURRENT_SOURCE_DIR}/execution_graph.cpp"
    "${CMAKE_CURRENT_SOURCE_DIR}/render_pass.cpp"
    "${CMAKE_CURRENT_SOURCE_DIR}/render_pass_base.cpp"
    "${CMAKE_CURRENT_SOURCE_DIR}/render_system.cpp"
    "${CMAKE_CURRENT_SOURCE_DIR}/renderer.cpp")
set(ASSET_SOURCE
    ${CMAKE_CURRENT_SOURCE_DIR}/material/asset/material_library_provider.cpp
    ${CMAKE_CURRENT_SOURCE_DIR}/shader/asset/shader_provider.cpp
    ${CMAKE_CURRENT_SOURCE_DIR}/texture/asset/texture_asset_provider.cpp)
file(GLOB LIGHT_SOURCE light/*.cpp)
file(GLOB MATERIAL_SOURCE material/*.cpp)
list(REMOVE_ITEM MATERIAL_SOURCE "${CMAKE_CURRENT_SOURCE_DIR}/material/material.cpp")
file(GLOB PASS_SOURCE pass/*.cpp)
list(
    REMOVE_ITEM
    PASS_SOURCE
    "${CMAKE_CURRENT_SOURCE_DIR}/pass/IBL.cpp"
    "${CMAKE_CURRENT_SOURCE_DIR}/pass/bloom.cpp"
    "${CMAKE_CURRENT_SOURCE_DIR}/pass/bound_renderer.cpp"
    "${CMAKE_CURRENT_SOURCE_DIR}/pass/collider_renderer.cpp"
    "${CMAKE_CURRENT_SOURCE_DIR}/pass/coord_shading.cpp"
    "${CMAKE_CURRENT_SOURCE_DIR}/pass/csm.cpp"
    "${CMAKE_CURRENT_SOURCE_DIR}/pass/deferred_shading.cpp"
    "${CMAKE_CURRENT_SOURCE_DIR}/pass/forward_shading.cpp"
    "${CMAKE_CURRENT_SOURCE_DIR}/pass/mesh_preprocessor.cpp"
    "${CMAKE_CURRENT_SOURCE_DIR}/pass/outline_pass.cpp"
    "${CMAKE_CURRENT_SOURCE_DIR}/pass/render_group.cpp"
    "${CMAKE_CURRENT_SOURCE_DIR}/pass/ssao.cpp"
    "${CMAKE_CURRENT_SOURCE_DIR}/pass/terrain_pass.cpp")

set(RENDER_SOURCE
    ${BASE_SOURCE}
    ${ASSET_SOURCE}
    ${LIGHT_SOURCE}
    ${MATERIAL_SOURCE}
    ${PASS_SOURCE}
    PARENT_SCOPE)
# add_library(render STATIC ${BASE_SOURCE} ${LIGHT_SOURCE} ${MATERIAL_SOURCE}) add_library(render SHARED ${BASE_SOURCE}
# ${LIGHT_SOURCE} ${MATERIAL_SOURCE})

# if (${QT_BACKEND}) target_link_libraries(render PRIVATE Qt${QT_VERSION_MAJOR}::OpenGLWidgets) else()
# target_link_libraries(render PRIVATE jsoncpp tinyxml2 ${OpenCV_LIBS} ${OpenGLLIB} ${CocoaLIB} ${IOKitLIB}
# ${CoreVideoLIB} glfw) endif()
