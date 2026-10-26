#ifndef VERNON_SCENE_LANDSCAPE_ACTOR_H
#define VERNON_SCENE_LANDSCAPE_ACTOR_H

#include "scene/terrain_tiles.h"

#include <string>
#include <unordered_map>

namespace vernon {

/// The patch drawing `tile` of `landscape` on its plane, in the landscape's frame, as `terrainTileCells` grids it.
Result<render::TerrainPatch, std::string>
landscapeTilePatch(const Landscape &landscape, const utils::QuadNodeIndex &index, const TerrainTile &tile);

/// Keeps a world's terrain in step with the landscape tiles a camera selects. The terrain space, the parent's local
/// space or world space without one, is the landscape's frame. The actor's root entity sits at its origin, owned by the
/// parent and tagged `Transient` so scene files never save tiles; a tile entity under it draws its patch by a
/// `MeshRenderer`. The landscape and the world must outlive the actor, and the world must place entities
/// (`TransformHierarchy`).
class LandscapeActor {
public:
    /// Tiles draw `terrain_material`; a null one draws the default lit material. `parent`, when given, must be alive.
    LandscapeActor(Landscape *landscape, world::World *world, world::Entity parent, MaterialRef terrain_material);
    LandscapeActor(const LandscapeActor &) = delete;
    LandscapeActor &operator=(const LandscapeActor &) = delete;
    /// Destroys its root, and with it every tile, unless destroying the parent already did.
    ~LandscapeActor();

    /// Draws the tiles selected for `camera`, placed in terrain space. Tiles no longer selected are destroyed, new ones
    /// are spawned, and a selected tile whose version changed is rebuilt.
    Result<Unit, std::string> update(const TerrainCamera &camera);

    world::Entity root() const { return root_; }
    usize tileCount() const { return tiles_.size(); }
    /// The height of the terrain at terrain-space point (`east`, `north`): the leaf tile there as its patch draws it.
    f64 groundHeight(f64 east, f64 north) const { return landscape_->sampleHeight(east, north); }
    /// The entity of a drawn tile.
    Option<world::Entity> tileEntity(const utils::QuadNodeIndex &index) const;

private:
    struct TileEntry {
        world::Entity entity;
        u32 version{};
    };

    Landscape *landscape_;
    world::World *world_;
    world::Entity root_;
    // The record tiles draw with, owned by the root; null for the default lit material.
    world::Entity terrain_material_;
    std::unordered_map<TerrainTileId, TileEntry> tiles_;
};

} // namespace vernon

#endif