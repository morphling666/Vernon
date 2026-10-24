#include "api/generated/vernon_api_cpp.h"
#include "scene/frame_inputs.h"
#include "scene/imported_scene.h"
#include "scene/model.h"
#include "scene/model_asset_providers.h"
#include "scene/render_proxies.h"
#include "utils/format.hpp"

namespace vernon::api::impl {
namespace {

Result<Unit, std::string> requireParent(const world::World &world, world::Entity parent) {
    if (parent.valid() && !world.alive(parent)) {
        return Err(utils::format("parent: {} is not alive", world::describe(parent)));
    }
    return Ok(Unit{});
}

} // namespace

Result<std::unique_ptr<world::World>, std::string> worldCreate() {
    auto world = std::make_unique<world::World>();
    world->addDerivation<TransformHierarchy>();
    world->addDerivation<RenderProxies>();
    return Ok(std::move(world));
}

Result<world::Entity, std::string> entityCreate(world::World &world) { return Ok(world.create()); }

Result<Unit, std::string> entityDestroy(world::World &world, world::Entity entity) { return world.destroy(entity); }

Result<bool, std::string> entityAlive(world::World &world, world::Entity entity) { return Ok(world.alive(entity)); }

Result<u64, std::string> entityId(world::World &world, world::Entity entity) {
    const Option<world::StableId> id = world.id(entity);
    if (!id) {
        return Err(utils::format("entity: {} is not alive", world::describe(entity)));
    }
    return Ok(*id);
}

Result<world::Entity, std::string> entityFind(world::World &world, u64 id) {
    return Ok(world.find(id).value_or(world::Entity{}));
}

Result<world::Entity, std::string> spawnPart(world::World &world, std::string_view name, world::Entity parent,
                                             const SpaceTransform &parent_from_local) {
    return requireParent(world, parent).map([&](Unit) {
        return vernon::spawnPart(world, std::string(name), parent, parent_from_local);
    });
}

Result<world::Entity, std::string> importModel(world::World &world, std::string_view path, world::Entity parent) {
    auto required = requireParent(world, parent);
    if (!required) {
        return Err(std::move(required).unwrap_err());
    }
    auto prefab = vernon::importModel(std::string(path));
    if (!prefab) {
        return Err(utils::format("cannot import {}: {}", path, prefab.unwrap_err()));
    }
    auto spawned = spawn(world, *prefab.unwrap(), parent);
    if (!spawned) {
        return Err(std::move(spawned).unwrap_err());
    }
    // A node's parent precedes it, so the first node is a root.
    const std::vector<world::Entity> &nodes = spawned.unwrap().nodes;
    if (nodes.empty()) {
        return Err(utils::format("{} has no nodes", path));
    }
    return Ok(nodes.front());
}

Result<SpaceTransform, std::string> lookAt(const Eigen::Vector3d &eye, const Eigen::Vector3d &focus,
                                           const Eigen::Vector3d &up) {
    return Camera::lookAt(eye, focus, up).map([](const utils::RigidTransform<f64, 3> &pose) {
        return SpaceTransform(pose);
    });
}

} // namespace vernon::api::impl
