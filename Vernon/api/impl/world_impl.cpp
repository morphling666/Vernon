#include "api/generated/vernon_api_cpp.h"
#include "api/prefab_instance.h"
#include "model/import/imported_scene.h"
#include "model/prefab_instance.h"
#include "scene/camera.h"
#include "scene/render_proxies.h"
#include "scene/render_records.h"
#include "utils/format.hpp"
#include "world/owned_by.h"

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
    return spawnFileInstance(world, path, parent);
}

Result<world::Entity, std::string> prefabPart(world::World &world, world::Entity instance, std::string_view path) {
    if (!world.alive(instance) || !world.get<PrefabInstance>(instance)) {
        return Err(utils::format("instance: {} is no prefab instance", world::describe(instance)));
    }
    std::vector<world::Entity> pending = world.sources<world::OwnedBy>(instance);
    while (!pending.empty()) {
        const world::Entity part = pending.back();
        pending.pop_back();
        if (auto tag = world.get<PrefabPart>(part); tag && tag->get().instance == instance && tag->get().path == path) {
            return Ok(part);
        }
        const std::vector<world::Entity> &owned = world.sources<world::OwnedBy>(part);
        pending.insert(pending.end(), owned.begin(), owned.end());
    }
    return Ok(world::Entity{});
}

Result<Unit, std::string> materialOverride(world::World &world, world::Entity material, std::string_view parameters) {
    auto record = Material::cast(world, material);
    if (!record) {
        return Err("material: " + record.unwrap_err());
    }
    const nlohmann::json overrides = nlohmann::json::parse(parameters, nullptr, false);
    if (overrides.is_discarded() || !overrides.is_object()) {
        return Err(std::string("parameters: not a JSON object"));
    }
    return render::material::deriveContent(*record.unwrap().instance(), overrides)
        .and_then([&](render::material::MaterialInstance instance) {
            return record.unwrap().set(std::make_shared<const render::material::MaterialInstance>(std::move(instance)));
        });
}

Result<SpaceTransform, std::string> lookAt(const Eigen::Vector3d &eye, const Eigen::Vector3d &focus,
                                           const Eigen::Vector3d &up) {
    return Camera::lookAt(eye, focus, up).map([](const utils::RigidTransform<f64, 3> &pose) {
        return SpaceTransform(pose);
    });
}

} // namespace vernon::api::impl
