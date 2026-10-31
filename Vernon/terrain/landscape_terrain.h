#ifndef VERNON_SCENE_LANDSCAPE_TERRAIN_H
#define VERNON_SCENE_LANDSCAPE_TERRAIN_H

#include "terrain/terrain.h"

#include <memory>
#include <string>
#include <string_view>

namespace vernon {

/// Places a flat square terrain on the xy plane of the entity's space, centered on its origin with +z up, in meters:
/// the ground most games stand on. A `Terrain` draws it; its tiles are runtime content, so scene files save only this.
struct LandscapeTerrain {
    static constexpr std::string_view type_name = "vernon:Landscape";

    /// The folder the landscape keeps its baked tiles in, holding only recently used ones in memory.
    std::string storage;
    /// The prop catalog (`PropCatalog::load`) naming the meshes its tiles' labels draw; none draws only the ground,
    /// buildings and roads.
    std::string props;
    /// The square's side in meters.
    f64 length{10'240.0};
    /// How many levels of detail the tiles have.
    u32 lod_count{7};
    /// A tile has 2 to this power cells along each side.
    u32 resolution_power{8};
};

/// The backend drawing the entity's `LandscapeTerrain` as a `LandscapeActor` with `material`. A change to any field
/// builds the landscape anew.
Result<std::unique_ptr<TerrainBackend>, std::string>
createLandscapeTerrainBackend(world::World &world, world::Entity entity, MaterialRef material);

} // namespace vernon

#endif
