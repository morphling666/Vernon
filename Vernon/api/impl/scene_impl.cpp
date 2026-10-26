#include "api/generated/vernon_api_cpp.h"
#include "api/scene_file.h"

#include <filesystem>
#include <string>

namespace vernon::api::impl {

Result<Unit, std::string> sceneSave(world::World &world, std::string_view path) {
    return writeSceneFile(world, std::filesystem::u8path(path));
}

Result<std::unique_ptr<world::World>, std::string> sceneLoad(std::string_view path) {
    auto world = worldCreate();
    if (!world) {
        return world;
    }
    // A world that failed to load is dropped, never returned holding part of the file.
    auto loaded = readSceneFile(*world.unwrap(), std::filesystem::u8path(path));
    if (!loaded) {
        return Err(std::move(loaded).unwrap_err());
    }
    return world;
}

} // namespace vernon::api::impl