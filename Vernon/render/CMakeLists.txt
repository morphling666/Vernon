cmake_minimum_required(VERSION 3.11)

project(render)

add_library(VernonRenderResource INTERFACE)
target_include_directories(VernonRenderResource INTERFACE ${CMAKE_SOURCE_DIR}/Vernon)
target_link_libraries(VernonRenderResource INTERFACE Vernon::RHI)

add_library(
    VernonRenderDevice STATIC
    render_target.cpp
    render_target_scope.cpp
    texture_resource.cpp
    texture_storage.cpp)
target_include_directories(VernonRenderDevice PUBLIC ${CMAKE_SOURCE_DIR}/Vernon)
target_link_libraries(VernonRenderDevice PUBLIC VernonRenderResource VernonBackendRuntime)

add_library(VernonRenderGraph STATIC executable_node.cpp execution_graph.cpp render_pass_base.cpp)
target_include_directories(VernonRenderGraph PUBLIC ${CMAKE_SOURCE_DIR}/Vernon)
target_link_libraries(VernonRenderGraph PUBLIC VernonRenderDevice VernonProgramCore)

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
    shader.cpp
    texture.cpp)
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
    "${CMAKE_CURRENT_SOURCE_DIR}/renderer.cpp"
    "${CMAKE_CURRENT_SOURCE_DIR}/shader.cpp"
    "${CMAKE_CURRENT_SOURCE_DIR}/texture.cpp"
    "${CMAKE_CURRENT_SOURCE_DIR}/texture_storage.cpp")
file(GLOB ASSET_SOURCE asset/*.cpp)
file(GLOB TEXTURE_ASSET_SOURCE asset/texture/*.cpp)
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
    ${TEXTURE_ASSET_SOURCE}
    ${LIGHT_SOURCE}
    ${MATERIAL_SOURCE}
    ${PASS_SOURCE}
    PARENT_SCOPE)
# add_library(render STATIC ${BASE_SOURCE} ${LIGHT_SOURCE} ${MATERIAL_SOURCE}) add_library(render SHARED ${BASE_SOURCE}
# ${LIGHT_SOURCE} ${MATERIAL_SOURCE})

# if (${QT_BACKEND}) target_link_libraries(render PRIVATE Qt${QT_VERSION_MAJOR}::OpenGLWidgets) else()
# target_link_libraries(render PRIVATE jsoncpp tinyxml2 ${OpenCV_LIBS} ${OpenGLLIB} ${CocoaLIB} ${IOKitLIB}
# ${CoreVideoLIB} glfw) endif()
