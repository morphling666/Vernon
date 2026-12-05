#ifndef VERNON_API_SCENE_BATCH_H
#define VERNON_API_SCENE_BATCH_H

#include "utils/result.hpp"
#include "utils/types.h"
#include "world/entity.h"
#include "world/world.h"

#include <filesystem>
#include <string>
#include <string_view>
#include <vector>

namespace vernon::api {

/// A scene loaded as the template of a batch of physics worlds (specs/physics/world.md 8).
struct SceneBatch {
    /// The top-level entities that simulate nothing (static colliders, the `PhysicsSettings`, lights), loaded once
    /// and shared by every world.
    std::vector<world::Entity> shared;
    /// Per world its simulated top-level entities, in the order of their ids in the file. Each entity loaded for a
    /// world has its `PhysicsWorld`, as a simulated part sits in world space rather than below its instance.
    std::vector<std::vector<world::Entity>> worlds;
};

/// Loads scene file `text` once and its simulated top-level entities `worlds` times, as Isaac Lab clones one
/// environment's prims per environment. A top-level entity is simulated when it or an entity below it (in its space, or
/// a part of its prefab instance) has a body, an articulation, a deformable or a continuum; world 0's keep the file's
/// ids and the copies take fresh ones, each
/// copy's references to a shared entity resolving to it. A static collider without its own world is in every world.
Result<SceneBatch, std::string> loadSceneBatch(world::World &world, std::string_view text,
                                               const std::filesystem::path &directory, u32 worlds);
Result<SceneBatch, std::string> readSceneBatch(world::World &world, const std::filesystem::path &path, u32 worlds);

} // namespace vernon::api

#endif
