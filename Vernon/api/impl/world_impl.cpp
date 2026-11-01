#include "api/c_values.h"
#include "api/generated/vernon_engine_api_impl.h"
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

vh::Status requireParent(const world::World &world, world::Entity parent) {
    if (parent.valid() && !world.alive(parent)) {
        return vh::fail(utils::format("parent: {} is not alive", world::describe(parent)));
    }
    return {};
}

} // namespace

// Zero, and any bits of generation 0, name no entity; no entity is zero.
world::Entity convert(VernonEngineEntity value) {
    const world::Entity entity{static_cast<u32>(value.bits & 0xFFFFFFFFULL), static_cast<u32>(value.bits >> 32)};
    return entity.valid() ? entity : world::Entity{};
}

VernonEngineEntity convert(const world::Entity &value) {
    if (!value.valid()) {
        return VernonEngineEntity{0};
    }
    return VernonEngineEntity{(static_cast<u64>(value.generation) << 32) | value.index};
}

vh::Result<std::unique_ptr<world::World>> world_create() {
    auto world = std::make_unique<world::World>();
    world->addDerivation<TransformHierarchy>();
    world->addDerivation<RenderProxies>();
    return world;
}

vh::Status world_destroy(std::unique_ptr<world::World> /*world*/) { return {}; }

vh::Result<world::Entity> entity_create(world::World &world) { return world.create(); }

vh::Status entity_destroy(world::World &world, world::Entity entity) { return toVh(world.destroy(entity)); }

vh::Result<bool> entity_alive(const world::World &world, world::Entity entity) { return world.alive(entity); }

vh::Result<u64> entity_id(const world::World &world, world::Entity entity) {
    const Option<world::StableId> id = world.id(entity);
    if (!id) {
        return vh::fail(utils::format("entity: {} is not alive", world::describe(entity)));
    }
    return static_cast<u64>(*id);
}

vh::Result<world::Entity> entity_find(const world::World &world, u64 id) {
    return world.find(id).value_or(world::Entity{});
}

vh::Result<world::Entity> spawn_part(world::World &world, std::string_view name, world::Entity parent,
                                     const VernonEngineTransform &parent_from_local) {
    if (vh::Status required = requireParent(world, parent); !required.ok()) {
        return std::move(required.error());
    }
    auto transform = fromC(parent_from_local);
    if (!transform) {
        return vh::fail("parent_from_local: " + transform.unwrap_err());
    }
    return vernon::spawnPart(world, std::string(name), parent, transform.unwrap());
}

vh::Result<world::Entity> import_model(world::World &world, std::string_view path, world::Entity parent) {
    if (vh::Status required = requireParent(world, parent); !required.ok()) {
        return std::move(required.error());
    }
    return toVh(spawnFileInstance(world, path, parent));
}

vh::Result<world::Entity> prefab_part(const world::World &world, world::Entity instance, std::string_view path) {
    if (!world.alive(instance) || !world.get<PrefabInstance>(instance)) {
        return vh::fail(utils::format("instance: {} is no prefab instance", world::describe(instance)));
    }
    std::vector<world::Entity> pending = world.sources<world::OwnedBy>(instance);
    while (!pending.empty()) {
        const world::Entity part = pending.back();
        pending.pop_back();
        if (auto tag = world.get<PrefabPart>(part); tag && tag->get().instance == instance && tag->get().path == path) {
            return part;
        }
        const std::vector<world::Entity> &owned = world.sources<world::OwnedBy>(part);
        pending.insert(pending.end(), owned.begin(), owned.end());
    }
    return world::Entity{};
}

vh::Status material_override(world::World &world, world::Entity material, std::string_view parameters) {
    auto record = Material::cast(world, material);
    if (!record) {
        return vh::fail("material: " + record.unwrap_err());
    }
    const nlohmann::json overrides = nlohmann::json::parse(parameters, nullptr, false);
    if (overrides.is_discarded() || !overrides.is_object()) {
        return vh::fail("parameters: not a JSON object");
    }
    return toVh(render::material::deriveContent(*record.unwrap().instance(), overrides)
                    .and_then([&](render::material::MaterialInstance instance) {
                        return record.unwrap().set(
                            std::make_shared<const render::material::MaterialInstance>(std::move(instance)));
                    }));
}

vh::Result<VernonEngineTransform> look_at(const f64 (&eye)[3], const f64 (&focus)[3], const f64 (&up)[3]) {
    auto pose = Camera::lookAt(fromC(eye), fromC(focus), fromC(up));
    if (!pose) {
        return vh::fail(std::move(pose).unwrap_err());
    }
    return toC(SpaceTransform(pose.unwrap()));
}

} // namespace vernon::api::impl
