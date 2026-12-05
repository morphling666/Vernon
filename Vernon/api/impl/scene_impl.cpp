#include "api/c_values.h"
#include "api/generated/vernon_engine_api_impl.h"
#include "api/scene_file.h"

#include <filesystem>
#include <string>

namespace vernon::api::impl {

vh::Status scene_save(world::World &world, std::string_view path) {
    return toVh(writeSceneFile(world, std::filesystem::u8path(path)));
}

vh::Result<std::unique_ptr<world::World>> scene_load(std::string_view path) {
    auto world = world_create();
    if (!world.ok()) {
        return world;
    }
    // A world that failed to load is dropped, never returned holding part of the file.
    auto loaded = readSceneFile(*world.value(), std::filesystem::u8path(path));
    if (!loaded) {
        return vh::fail(std::move(loaded).unwrap_err());
    }
    return world;
}

} // namespace vernon::api::impl
