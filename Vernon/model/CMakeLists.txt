add_library(
    VernonModel STATIC
    deformable_mesh.cpp
    import/assimp_import.cpp
    import/gltf.cpp
    import/gltf_import.cpp
    import/imported_mesh.cpp
    import/imported_scene.cpp
    import/importer.cpp
    import/object_loader.cpp
    mesh_build.cpp
    model.cpp
    model_artifact.cpp
    model_asset_providers.cpp
    model_assets.cpp
    model_cook.cpp
    prefab_cook.cpp
    prefab_physics.cpp
    procedural_mesh.cpp)
target_include_directories(VernonModel PUBLIC ${CMAKE_SOURCE_DIR}/Vernon)
target_link_libraries(
    VernonModel
    PUBLIC VernonAnimation
           VernonGeometry
           VernonPhysics
           VernonRender
           VernonScene
           nlohmann_json::nlohmann_json
    PRIVATE assimp::assimp)
