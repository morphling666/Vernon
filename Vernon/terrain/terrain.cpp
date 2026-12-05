#include "terrain/terrain.h"

#include "asset/asset_service.h"
#include "terrain/landscape_terrain.h"
#include "terrain/planet_terrain.h"

#include <algorithm>
#include <array>
#include <utility>
#include <vector>

namespace vernon {
namespace {

/// How `Terrain` finds and builds the backend of one kind of terrain component.
struct TerrainKind {
    const char *name;
    bool (*holds)(const world::World &world, world::Entity entity);
    void (*collect)(world::World &world, std::vector<world::Entity> &entities);
    Result<std::unique_ptr<TerrainBackend>, std::string> (*create)(world::World &world, world::Entity entity,
                                                                   MaterialRef material);
};

template <typename Component> bool holds(const world::World &world, world::Entity entity) {
    return world.has<Component>(entity);
}

template <typename Component> void collect(world::World &world, std::vector<world::Entity> &entities) {
    world.each<Component>([&](world::Entity entity, const Component &) { entities.push_back(entity); });
}

template <typename Component>
TerrainKind kind(const char *name,
                 Result<std::unique_ptr<TerrainBackend>, std::string> (*create)(world::World &, world::Entity,
                                                                                MaterialRef)) {
    return {name, &holds<Component>, &collect<Component>, create};
}

// A new kind of terrain adds its entry here.
const std::array<TerrainKind, 2> &terrainKinds() {
    static const std::array<TerrainKind, 2> kinds{
        kind<PlanetTerrain>("planet terrain", &createPlanetTerrainBackend),
        kind<LandscapeTerrain>("landscape", &createLandscapeTerrainBackend),
    };
    return kinds;
}

/// The kind of the terrain component `entity` holds.
Result<usize, std::string> kindOf(const world::World &world, world::Entity entity) {
    std::vector<usize> held;
    for (usize kind = 0; kind < terrainKinds().size(); ++kind) {
        if (terrainKinds()[kind].holds(world, entity)) {
            held.push_back(kind);
        }
    }
    if (held.size() == 1) {
        return Ok(held.front());
    }
    if (held.empty()) {
        return Err("entity " + world::describe(entity) + " holds no terrain component");
    }
    return Err("entity " + world::describe(entity) + " holds both a " + terrainKinds()[held[0]].name + " and a " +
               terrainKinds()[held[1]].name);
}

} // namespace

bool holdsTerrain(const world::World &world, world::Entity entity) {
    for (const TerrainKind &kind : terrainKinds()) {
        if (kind.holds(world, entity)) {
            return true;
        }
    }
    return false;
}

std::vector<world::Entity> terrainEntities(world::World &world) {
    std::vector<world::Entity> entities;
    const auto &kinds = terrainKinds();
    for (usize kind = 0; kind < kinds.size(); ++kind) {
        std::vector<world::Entity> held;
        kinds[kind].collect(world, held);
        // An entity holding several kinds is listed once, under the first.
        for (const world::Entity entity : held) {
            const auto earlier = [&](const TerrainKind &other) { return other.holds(world, entity); };
            if (std::none_of(kinds.begin(), kinds.begin() + kind, earlier)) {
                entities.push_back(entity);
            }
        }
    }
    return entities;
}

Terrain::Terrain(world::World &world, world::Entity entity, MaterialRef material)
    : world_(&world), entity_(entity), material_(std::move(material)) {}

Result<std::unique_ptr<Terrain>, std::string> Terrain::create(world::World &world, world::Entity entity) {
    if (!world.alive(entity)) {
        return Err(std::string("a terrain's entity is not alive"));
    }
    if (auto kind = kindOf(world, entity); !kind) {
        return Err(std::move(kind).unwrap_err());
    }
    auto material = asset::AssetService::load<render::material::MaterialInstance>(asset::AssetId("materials/terrain"));
    if (!material) {
        return Err(std::move(material).unwrap_err());
    }
    std::unique_ptr<Terrain> terrain(new Terrain(world, entity, material.unwrap().shared()));
    if (auto built = terrain->refresh(); !built) {
        return Err(std::move(built).unwrap_err());
    }
    return Ok(std::move(terrain));
}

Terrain::~Terrain() = default;

Result<Unit, std::string> Terrain::refresh() {
    if (!world_->alive(entity_)) {
        return Err(std::string("a terrain's entity was destroyed"));
    }
    auto kind = kindOf(*world_, entity_);
    if (!kind) {
        return Err(std::move(kind).unwrap_err());
    }
    if (backend_ != nullptr && kind.unwrap() == kind_) {
        return Ok(unit);
    }
    auto created = terrainKinds()[kind.unwrap()].create(*world_, entity_, material_);
    if (!created) {
        return Err(std::move(created).unwrap_err());
    }
    backend_ = std::move(created).unwrap();
    kind_ = kind.unwrap();
    return Ok(unit);
}

Result<Unit, std::string> Terrain::update(world::Entity camera, std::array<u32, 2> extent) {
    if (auto refreshed = refresh(); !refreshed) {
        return Err(std::move(refreshed).unwrap_err());
    }
    auto placed = terrainCamera(*world_, camera, entity_, extent);
    if (!placed) {
        return Err(std::move(placed).unwrap_err());
    }
    return backend_->update(placed.unwrap());
}

} // namespace vernon
