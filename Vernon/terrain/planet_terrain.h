#ifndef VERNON_SCENE_PLANET_TERRAIN_H
#define VERNON_SCENE_PLANET_TERRAIN_H

#include "terrain/terrain.h"

#include <memory>
#include <string>
#include <string_view>

namespace vernon {

/// Places a planet's terrain around an anchor in the entity's space, the anchor's east-north-up frame in meters. A
/// `Terrain` draws it; its tiles are runtime content, so scene files save only this.
struct PlanetTerrain {
    static constexpr std::string_view type_name = "vernon:PlanetTerrain";

    /// The folder the planet keeps its generated tiles in, holding only recently used ones in memory.
    std::string storage;
    /// The prop catalog (`PropCatalog::load`) naming the meshes its tiles' labels draw; none draws only the ground,
    /// buildings and roads.
    std::string props;
    /// The sphere's radius in meters.
    f64 radius{6'371'000.0};
    /// How many levels of detail the tiles have.
    u32 lod_count{17};
    /// A tile has 2 to this power cells along each side.
    u32 resolution_power{8};
    /// The anchor's latitude and longitude in degrees and its altitude in meters.
    f64 latitude{};
    f64 longitude{};
    f64 altitude{};
};

/// The backend drawing the entity's `PlanetTerrain` as a `PlanetActor` with `material`. A new anchor moves the terrain;
/// a change to any other field builds the planet anew. Its ground height is an error before the first update.
Result<std::unique_ptr<TerrainBackend>, std::string>
createPlanetTerrainBackend(world::World &world, world::Entity entity, MaterialRef material);

} // namespace vernon

#endif
