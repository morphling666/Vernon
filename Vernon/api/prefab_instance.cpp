#include "api/prefab_instance.h"

#include "asset/asset_service.h"
#include "model/import/imported_scene.h"
#include "model/model.h"
#include "model/model_asset_providers.h"
#include "model/prefab_physics.h"
#include "scene/render_components.h"
#include "utils/format.hpp"
#include "world/name.h"
#include "world/owned_by.h"

#include <algorithm>
#include <cctype>
#include <filesystem>
#include <unordered_map>
#include <unordered_set>
#include <utility>

namespace vernon::api {
namespace {

// A name escaped so that a path splits only at its separators: '/' between levels, '#' before a sibling index and ':'
// before a record's use.
std::string label(const world::World &world, world::Entity part) {
    std::string label;
    if (auto name = world.get<world::Name>(part)) {
        for (const char c : name->get().value) {
            if (c == '/' || c == '#' || c == ':' || c == '\\') {
                label += '\\';
            }
            label += c;
        }
    }
    return label;
}
} // namespace

Result<asset::AssetHandle<PrefabAsset>, std::string> prefabOf(const PrefabInstance &instance) {
    if (instance.asset.empty() == instance.path.empty()) {
        return Err(std::string("a prefab instance names either an asset or a path"));
    }
    if (!instance.asset.empty()) {
        return asset::AssetService::load<PrefabAsset>(instance.asset);
    }
    std::string extension = std::filesystem::path(instance.path).extension().string();
    std::transform(extension.begin(), extension.end(), extension.begin(),
                   [](unsigned char c) { return static_cast<char>(std::tolower(c)); });
    if (extension == ".urdf" || extension == ".xml") {
        return Err(utils::format("cannot load raw robot file '{}' at runtime; cook it offline with "
                                 "'python -m engine.assets cook-robot' and reference its .cooked.vprefab AssetId via "
                                 "PrefabInstance.asset",
                                 instance.path));
    }
    return importModel(instance.path);
}

namespace {

// Paths the parts that spawning made under `instance`, those it owned `before` aside. A node part's path is the names
// down the ownership from the instance, an index after a name its earlier siblings share and for no name. A record is
// named by asset id, which for an import holds a hash of the file's place or content, so it is pathed by its first use
// instead, as the mesh or a slot's material of the first renderer in path order that draws it.
Result<std::map<std::string, world::Entity>, std::string> pathParts(const world::World &world, world::Entity instance,
                                                                    const std::unordered_set<world::Entity> &before) {
    std::vector<world::Entity> spawned;
    for (const world::Entity part : world.sources<world::OwnedBy>(instance)) {
        if (before.count(part) == 0) {
            spawned.push_back(part);
        }
    }
    for (usize next = 0; next < spawned.size(); ++next) {
        const std::vector<world::Entity> &owned = world.sources<world::OwnedBy>(spawned[next]);
        spawned.insert(spawned.end(), owned.begin(), owned.end());
    }
    const std::unordered_set<world::Entity> made(spawned.begin(), spawned.end());
    std::unordered_set<world::Entity> records;
    for (const world::Entity part : spawned) {
        if (auto renderer = world.get<MeshRenderer>(part)) {
            std::vector<world::Entity> drawn{renderer->get().mesh};
            for (const auto &[slot, material] : renderer->get().materials) {
                drawn.push_back(material);
            }
            for (const world::Entity record : drawn) {
                if (made.count(record) != 0) {
                    records.insert(record);
                }
            }
        }
    }

    std::map<std::string, world::Entity> parts;
    std::unordered_set<world::Entity> pathed;
    std::vector<std::pair<world::Entity, std::string>> pending{{instance, ""}};
    while (!pending.empty()) {
        auto [owner, prefix] = std::move(pending.back());
        pending.pop_back();
        std::unordered_map<std::string, usize> seen;
        for (const world::Entity part : world.sources<world::OwnedBy>(owner)) {
            if (records.count(part) != 0 || (owner == instance && before.count(part) != 0)) {
                continue;
            }
            std::string path = prefix + label(world, part);
            const usize index = seen[path]++;
            if (index > 0 || path.size() == prefix.size()) {
                path += utils::format("#{}", index);
            }
            pending.emplace_back(part, path + "/");
            pathed.insert(part);
            parts.emplace(std::move(path), part);
        }
    }
    std::map<std::string, world::Entity> uses;
    for (const auto &[path, part] : parts) {
        if (auto renderer = world.get<MeshRenderer>(part)) {
            uses.emplace(path + ":mesh", renderer->get().mesh);
            for (const auto &[slot, material] : renderer->get().materials) {
                uses.emplace(utils::format("{}:material{}", path, slot), material);
            }
        }
    }
    for (const auto &[use, record] : uses) {
        if (records.count(record) != 0 && pathed.insert(record).second) {
            parts.emplace(use, record);
        }
    }
    if (pathed.size() != spawned.size()) {
        return Err(std::string("a record no renderer of the prefab draws"));
    }
    return Ok(std::move(parts));
}
} // namespace

world::StableId partId(world::StableId instance, std::string_view path) {
    // FNV-1a over the instance id's bytes and the path, then the splitmix64 finalizer to spread the low bits.
    u64 hash = 0xcbf29ce484222325ULL;
    const auto mix = [&hash](u8 byte) { hash = (hash ^ byte) * 0x100000001b3ULL; };
    for (usize shift = 0; shift < 64; shift += 8) {
        mix(static_cast<u8>(instance >> shift));
    }
    for (const char c : path) {
        mix(static_cast<u8>(c));
    }
    hash = (hash ^ (hash >> 30)) * 0xbf58476d1ce4e5b9ULL;
    hash = (hash ^ (hash >> 27)) * 0x94d049bb133111ebULL;
    hash ^= hash >> 31;
    return hash == 0 ? 1 : hash;
}

Result<std::map<std::string, world::Entity>, std::string> spawnInstance(world::World &world, world::Entity instance) {
    auto placed = world.get<PrefabInstance>(instance);
    if (!placed) {
        return Err(utils::format("{} has no PrefabInstance", world::describe(instance)));
    }
    const PrefabInstance source = placed->get();
    const std::string named = source.asset.empty() ? source.path : source.asset;
    auto prefab = prefabOf(source);
    if (!prefab) {
        return Err(
            utils::format("cannot {} {}: {}", source.asset.empty() ? "import" : "load", named, prefab.unwrap_err()));
    }
    const PrefabAsset &asset = *prefab.unwrap();
    const std::vector<world::Entity> &owned = world.sources<world::OwnedBy>(instance);
    const std::unordered_set<world::Entity> before(owned.begin(), owned.end());
    const bool simulated = !asset.bodies.empty() || !asset.collisions.empty() || !asset.actuators.empty() ||
                           !asset.deformables.empty() || !asset.continua.empty();
    auto spawned = simulated ? physics::spawnSimulated(world, asset, instance) : spawn(world, asset, instance);
    if (!spawned) {
        return Err(utils::format("cannot spawn {}: {}", named, spawned.unwrap_err()));
    }
    auto parts = pathParts(world, instance, before)
                     .and_then([&](std::map<std::string, world::Entity> paths)
                                   -> Result<std::map<std::string, world::Entity>, std::string> {
                         const world::StableId instance_id = *world.id(instance);
                         for (const auto &[path, part] : paths) {
                             if (auto rekeyed = world.setId(part, partId(instance_id, path)); !rekeyed) {
                                 return Err(utils::format("part {}: {}", path, rekeyed.unwrap_err()));
                             }
                             world.set(part, PrefabPart{instance, path}).expect("a spawned part is alive");
                         }
                         return Ok(std::move(paths));
                     });
    if (!parts) {
        const std::vector<world::Entity> now = world.sources<world::OwnedBy>(instance);
        for (const world::Entity part : now) {
            if (before.count(part) == 0) {
                world.destroy(part).expect("a spawned part is alive");
            }
        }
        return Err(utils::format("{}: {}", named, parts.unwrap_err()));
    }
    world.set(instance, PrefabSkeletons{spawned.unwrap().kinematicSkeletons()}).expect("the instance is alive");
    return parts;
}

Result<world::Entity, std::string> spawnFileInstance(world::World &world, std::string_view path, world::Entity parent) {
    const world::Entity instance = spawnPart(world, std::filesystem::path(path).stem().string(), parent,
                                             SpaceTransform(utils::RigidTransform<f64, 3>{}));
    world.set(instance, PrefabInstance{{}, std::string(path), false}).expect("a new instance is alive");
    if (auto spawned = spawnInstance(world, instance); !spawned) {
        world.destroy(instance).expect("a new instance is alive");
        return Err(std::move(spawned).unwrap_err());
    }
    return Ok(instance);
}

Result<world::Entity, std::string> spawnAssetInstance(world::World &world, const asset::AssetId &asset_id,
                                                      world::Entity parent) {
    if (auto valid = asset_id.validate(); !valid) {
        return Err(std::move(valid).unwrap_err());
    }
    const std::string &id = asset_id.string();
    const usize slash = id.rfind('/');
    const std::string name = slash == std::string::npos ? id : id.substr(slash + 1);
    const world::Entity instance = spawnPart(world, name, parent, SpaceTransform(utils::RigidTransform<f64, 3>{}));
    world.set(instance, PrefabInstance{id, {}, false}).expect("a new instance is alive");
    if (auto spawned = spawnInstance(world, instance); !spawned) {
        world.destroy(instance).expect("a new instance is alive");
        return Err(std::move(spawned).unwrap_err());
    }
    return Ok(instance);
}

} // namespace vernon::api