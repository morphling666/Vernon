#ifndef VERNON_API_PREFAB_INSTANCE_H
#define VERNON_API_PREFAB_INSTANCE_H

#include "asset/asset_handle.h"
#include "model/model_assets.h"
#include "model/prefab_instance.h"
#include "utils/result.hpp"
#include "world/world.h"

#include <map>
#include <string>
#include <string_view>

namespace vernon::api {

/// The id of the part at `path` of the instance keeping `instance`; never 0.
world::StableId partId(world::StableId instance, std::string_view path);

/// The prefab `instance` names: its cooked asset, or its file imported.
Result<asset::AssetHandle<PrefabAsset>, std::string> prefabOf(const PrefabInstance &instance);

/// Spawns the prefab the entity's `PrefabInstance` names under it, simulated when the prefab has physics, tags each
/// entity spawning made with its `PrefabPart`, giving it the id its path derives, and gives the entity the
/// `PrefabSkeletons` spawning made. Returns the parts by path; nothing is left when this fails.
Result<std::map<std::string, world::Entity>, std::string> spawnInstance(world::World &world, world::Entity instance);

/// A new instance of the native model file at `path`, named by the file's stem, at the origin of `parent`'s space
/// (the world's for none), with its parts spawned; nothing is left when this fails.
Result<world::Entity, std::string> spawnFileInstance(world::World &world, std::string_view path, world::Entity parent);

/// A new instance of the cooked prefab `asset_id`, named by the id's last segment, at the origin of `parent`'s space
/// (the world's for none), with its parts spawned; nothing is left when this fails.
Result<world::Entity, std::string> spawnAssetInstance(world::World &world, const asset::AssetId &asset_id,
                                                      world::Entity parent = world::Entity{});

} // namespace vernon::api

#endif