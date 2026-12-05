#ifndef VERNON_SCENE_TERRAIN_H
#define VERNON_SCENE_TERRAIN_H

#include "terrain/terrain_tiles.h"

#include <array>
#include <memory>
#include <string>
#include <vector>

namespace vernon {

/// Keeps the tiles of one kind of terrain component drawn under the entity holding it. Each kind (`PlanetTerrain`,
/// `LandscapeTerrain`) has a backend, and `Terrain` picks one by the component its entity holds.
class TerrainBackend {
public:
    virtual ~TerrainBackend() = default;

    /// Reads the entity's component again, building the terrain anew when the fields it was built from changed, and
    /// draws the tiles selected for `camera`, placed in the entity's space.
    virtual Result<Unit, std::string> update(const TerrainCamera &camera) = 0;
    /// The height in the entity's space of the terrain below its point (`east`, `north`).
    virtual Result<f64, std::string> groundHeight(f64 east, f64 north) const = 0;
    /// The height in the entity's space of the highest walkable surface below its point (`east`, `north`) no higher
    /// than `below`: the terrain, or a bridge deck standing over it.
    virtual Result<f64, std::string> surfaceHeight(f64 east, f64 north, f64 below) const = 0;
    /// The transient entity the tiles are spawned under, owned by the terrain's entity.
    virtual world::Entity root() const = 0;
    virtual usize tileCount() const = 0;
};

/// Whether the entity holds a terrain component of a kind a `Terrain` draws.
bool holdsTerrain(const world::World &world, world::Entity entity);

/// The entities holding a terrain component of a kind a `Terrain` draws.
std::vector<world::Entity> terrainEntities(world::World &world);

/// Draws the terrain component of an entity, with the tiles a camera selects, through the backend of its kind. Trading
/// the component for one of another kind builds the terrain anew on the next update; an entity holding two kinds is an
/// error. The world must outlive the terrain and place entities (`TransformHierarchy`).
class Terrain {
public:
    /// Tiles draw the "materials/terrain" asset, so the asset service must have started.
    static Result<std::unique_ptr<Terrain>, std::string> create(world::World &world, world::Entity entity);
    Terrain(const Terrain &) = delete;
    Terrain &operator=(const Terrain &) = delete;
    /// Destroys the tiles, unless destroying the entity already did.
    ~Terrain();

    /// Draws the tiles selected for entity `camera`, a `Camera` placed rigidly in the terrain's space, drawing an image
    /// of `extent` pixels.
    Result<Unit, std::string> update(world::Entity camera, std::array<u32, 2> extent);
    /// The height in the entity's space of the terrain below its point (`east`, `north`), as its backend finds it.
    Result<f64, std::string> groundHeight(f64 east, f64 north) const { return backend_->groundHeight(east, north); }
    /// The height in the entity's space of the highest walkable surface below its point (`east`, `north`) no higher
    /// than `below`, as its backend finds it.
    Result<f64, std::string> surfaceHeight(f64 east, f64 north, f64 below) const {
        return backend_->surfaceHeight(east, north, below);
    }

    world::World &world() const { return *world_; }
    world::Entity entity() const { return entity_; }
    world::Entity root() const { return backend_->root(); }
    usize tileCount() const { return backend_->tileCount(); }

private:
    Terrain(world::World &world, world::Entity entity, MaterialRef material);
    /// Builds the backend of the entity's kind unless it is the one drawing; the old backend stays when that fails.
    Result<Unit, std::string> refresh();

    world::World *world_;
    world::Entity entity_;
    MaterialRef material_;
    // Indexes the kinds `terrain.cpp` lists; `backend_` is that kind's and never null once created.
    usize kind_{};
    std::unique_ptr<TerrainBackend> backend_;
};

} // namespace vernon

#endif
