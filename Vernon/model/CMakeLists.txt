add_library(
    VernonModel STATIC
    animation_document.cpp
    asset_cook.cpp
    deformable_mesh.cpp
    document_json.cpp
    import/gltf.cpp
    import/gltf_import.cpp
    import/imported_mesh.cpp
    import/imported_scene.cpp
    import/importer.cpp
    import/object_loader.cpp
    mesh_build.cpp
    mesh_document.cpp
    model.cpp
    model_artifact.cpp
    model_asset_providers.cpp
    model_assets.cpp
    model_cook.cpp
    model_import.cpp
    prefab_cook.cpp
    prefab_physics.cpp
    procedural_mesh.cpp
    skeleton_document.cpp
    source_mesh.cpp)
target_include_directories(VernonModel PUBLIC ${CMAKE_SOURCE_DIR}/Vernon)
target_link_libraries(
    VernonModel
    PUBLIC VernonAnimation
           VernonGeometry
           VernonPhysics
           VernonRender
           VernonScene
           nlohmann_json::nlohmann_json)
