add_library(
    VernonApi STATIC
    animator.cpp
    api_runtime.cpp
    generated/vernon_api_scene.cpp
    generated/vernon_api_thunks.cpp
    impl/animator_impl.cpp
    impl/scene_impl.cpp
    impl/terrain_impl.cpp
    impl/viewport_impl.cpp
    impl/world_impl.cpp
    prefab_instance.cpp
    scene_file.cpp
    transform_abi.cpp)
target_include_directories(VernonApi PUBLIC ${CMAKE_SOURCE_DIR}/Vernon)
target_link_libraries(VernonApi PUBLIC VernonEngine nlohmann_json::nlohmann_json)

# Rewrites the generated files from the schema; the ApiGeneratedUpToDate test fails while they differ.
add_custom_target(
    vernon_api_generate
    COMMAND ${Python_EXECUTABLE} -m engine.api_gen
    WORKING_DIRECTORY ${CMAKE_SOURCE_DIR}
    VERBATIM)
