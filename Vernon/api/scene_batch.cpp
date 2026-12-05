#include "api/scene_batch.h"

#include "api/scene_file.h"
#include "model/prefab_instance.h"
#include "physics/articulation.h"
#include "physics/body_inertia.h"
#include "physics/physics_components.h"
#include "utils/file_io.h"
#include "utils/format.hpp"
#include "world/transform_hierarchy.h"

#include <algorithm>
#include <unordered_map>
#include <unordered_set>
#include <utility>

namespace vernon::api {
namespace {

// A simulated part sits in world space rather than in its instance's, so a part belongs to its instance.
world::Entity topOf(const world::World &world, world::Entity entity) {
    for (;;) {
        if (const auto part = world.get<PrefabPart>(entity)) {
            entity = part->get().instance;
            continue;
        }
        const auto parent = world.get<ParentFromLocal>(entity);
        if (!parent || !parent->get().parent.valid()) {
            return entity;
        }
        entity = parent->get().parent;
    }
}

bool simulates(const world::World &world, world::Entity entity) {
    return world.has<physics::BodyInertia>(entity) || world.has<physics::Articulation>(entity) ||
           world.has<physics::Deformable>(entity) || world.has<physics::Continuum>(entity);
}

} // namespace

Result<SceneBatch, std::string> loadSceneBatch(world::World &world, std::string_view text,
                                               const std::filesystem::path &directory, u32 worlds) {
    if (worlds == 0) {
        return Err(std::string("a batch has at least one world"));
    }
    auto first = loadScene(world, text, directory, SceneLoad{});
    if (!first) {
        return Err(std::move(first).unwrap_err());
    }
    const std::unordered_map<world::StableId, world::Entity> &loaded = first.unwrap();
    std::unordered_set<world::Entity> simulated;
    for (const auto &[id, entity] : loaded) {
        if (simulates(world, entity)) {
            simulated.insert(topOf(world, entity));
        }
    }
    if (simulated.empty()) {
        return Err(std::string("the scene simulates nothing"));
    }
    SceneBatch batch;
    SceneLoad copy;
    copy.fresh_ids = true;
    std::vector<world::StableId> roots;
    for (const auto &[id, entity] : loaded) {
        const world::Entity top = topOf(world, entity);
        if (simulated.count(top) == 0) {
            copy.given.emplace(id, entity);
            if (top == entity) {
                batch.shared.push_back(entity);
            }
        } else if (top == entity) {
            roots.push_back(id);
        }
    }
    std::sort(roots.begin(), roots.end());
    std::sort(batch.shared.begin(), batch.shared.end(),
              [&](world::Entity a, world::Entity b) { return *world.id(a) < *world.id(b); });
    batch.worlds.resize(worlds);
    for (u32 w = 0; w < worlds; ++w) {
        std::unordered_map<world::StableId, world::Entity> copied;
        if (w > 0) {
            auto loaded_copy = loadScene(world, text, directory, copy);
            if (!loaded_copy) {
                return Err(utils::format("world {}: {}", w, loaded_copy.unwrap_err()));
            }
            copied = std::move(loaded_copy).unwrap();
        }
        const std::unordered_map<world::StableId, world::Entity> &of = w == 0 ? loaded : copied;
        for (const auto &[id, entity] : of) {
            if (copy.given.count(id) != 0) {
                continue;
            }
            if (auto set = world.set(entity, physics::PhysicsWorld{w}); !set) {
                return Err(std::move(set).unwrap_err());
            }
        }
        for (const world::StableId root : roots) {
            batch.worlds[w].push_back(of.at(root));
        }
    }
    return Ok(std::move(batch));
}

Result<SceneBatch, std::string> readSceneBatch(world::World &world, const std::filesystem::path &path, u32 worlds) {
    auto text = utils::readFile(path);
    if (!text) {
        return Err(utils::format("cannot open {}: {}", path.string(), text.unwrap_err()));
    }
    auto batch = loadSceneBatch(world, text.unwrap(), std::filesystem::absolute(path).parent_path(), worlds);
    if (!batch) {
        return Err(utils::format("{}: {}", path.string(), batch.unwrap_err()));
    }
    return batch;
}

} // namespace vernon::api
