#include "scene/render_records.h"

#include "world/name.h"
#include "world/owned_by.h"

namespace vernon {
namespace {

Result<world::Entity, std::string> spawnRecord(world::World &world, std::string name, world::Entity owner) {
    if (owner.valid() && !world.alive(owner)) {
        return Err("the owner " + world::describe(owner) + " of record '" + name + "' is not alive");
    }
    const world::Entity entity = world.create();
    world.set(entity, world::Name{std::move(name)}).expect("a created entity is alive");
    if (owner.valid()) {
        world.set(entity, world::OwnedBy{owner}).expect("a record's owner is alive");
    }
    return Ok(entity);
}

} // namespace

Result<Mesh, std::string> Mesh::spawn(world::World &world, std::string name, world::Entity owner,
                                      render::Geometry geometry) {
    auto entity = spawnRecord(world, std::move(name), owner);
    if (!entity) {
        return Err(std::move(entity).unwrap_err());
    }
    world.set(entity.unwrap(), MeshResource{std::move(geometry)}).expect("a new record is alive");
    return cast(world, entity.unwrap());
}

Result<Unit, std::string> Mesh::set(render::Geometry geometry) const {
    if (geometry.usage != this->geometry().usage) {
        return Err(world::describe(entity()) + " keeps its usage across revisions");
    }
    Aspect::write<MeshResource>().geometry = std::move(geometry);
    return Ok(unit);
}

Result<Unit, std::string> Mesh::write(std::shared_ptr<const render::GeometryInput> input) const {
    auto written = render::writeGeometry(geometry(), std::move(input));
    if (!written) {
        return Err(world::describe(entity()) + ": " + written.unwrap_err());
    }
    Aspect::write<MeshResource>().geometry = std::move(written).unwrap();
    return Ok(unit);
}

Result<Material, std::string> Material::spawn(world::World &world, std::string name, world::Entity owner,
                                              MaterialRef instance) {
    if (instance == nullptr) {
        return Err("material record '" + name + "' needs an instance");
    }
    auto entity = spawnRecord(world, std::move(name), owner);
    if (!entity) {
        return Err(std::move(entity).unwrap_err());
    }
    world.set(entity.unwrap(), MaterialResource{std::move(instance)}).expect("a new record is alive");
    return cast(world, entity.unwrap());
}

Result<Unit, std::string> Material::set(MaterialRef instance) const {
    if (instance == nullptr) {
        return Err(world::describe(entity()) + " needs an instance");
    }
    write<MaterialResource>().instance = std::move(instance);
    return Ok(unit);
}

} // namespace vernon
