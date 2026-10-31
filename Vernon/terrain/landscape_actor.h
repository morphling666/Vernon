#ifndef VERNON_SCENE_LANDSCAPE_ACTOR_H
#define VERNON_SCENE_LANDSCAPE_ACTOR_H

#include "terrain/dressed_tiles.h"

#include <string>
#include <vector>

namespace vernon {

/// The patch drawing `tile` of `landscape` on its plane, in the landscape's frame, as `terrainTileCells` grids it.
Result<render::TerrainPatch, std::string>
landscapeTilePatch(const Landscape &landscape, const utils::QuadNodeIndex &index, const TerrainTile &tile);

/// A landscape's square as the one chart 0 `DressedTiles` draws, on its plane. The landscape must outlive it.
class LandscapeTerrainSource final : public TerrainSource {
public:
    explicit LandscapeTerrainSource(Landscape &landscape) : landscape_(&landscape), surface_(landscape.length()) {}

    const TerrainSurface &surface() const override { return surface_; }
    u32 lodNum() const override { return landscape_->lodNum(); }
    u32 resolutionPower() const override { return landscape_->resolutionPower(); }
    f64 tileSize(u32 lod) const override { return landscape_->getTileSize(lod); }
    utils::QuadNodeIndex tileIndex(u32 /*chart*/, TerrainTileId id) const override {
        return landscape_->getTileIndex(id);
    }
    const TerrainTile &loadTile(u32 /*chart*/, const utils::QuadNodeIndex &index) const override {
        return landscape_->loadTile(index);
    }
    Option<SpawnFieldMetaData> loadSpawnField(SpawnFieldId id) const override { return landscape_->loadSpawnField(id); }
    f64 groundHeight(const Eigen::Vector3d &point) const override {
        return landscape_->sampleHeight(point.x(), point.y());
    }
    Result<render::TerrainPatch, std::string> patch(u32 /*chart*/, const utils::QuadNodeIndex &index,
                                                    const TerrainTile &tile) const override {
        return landscapeTilePatch(*landscape_, index, tile);
    }
    std::string tileName(u32 chart, const utils::QuadNodeIndex &index) const override;

private:
    Landscape *landscape_;
    PlaneSurface surface_;
};

/// Keeps a world's terrain in step with the landscape tiles a camera selects, each with what it carries
/// (`DressedTiles`). The terrain space, the parent's local space or world space without one, is the landscape's frame.
/// The actor's root entity sits at its origin, owned by the parent and tagged `Transient` so scene files never save
/// tiles; a tile entity under it draws its patch by a `MeshRenderer`. The landscape and the world must outlive the
/// actor, and the world must place entities (`TransformHierarchy`).
class LandscapeActor {
public:
    /// Tiles draw `terrain_material`; a null one draws the default lit material. `parent`, when given, must be alive.
    /// Sites and ground cover draw what `props` names.
    LandscapeActor(Landscape *landscape, world::World *world, world::Entity parent, MaterialRef terrain_material,
                   PropCatalog props);
    LandscapeActor(const LandscapeActor &) = delete;
    LandscapeActor &operator=(const LandscapeActor &) = delete;
    /// Destroys its root, and with it every tile, unless destroying the parent already did.
    ~LandscapeActor();

    /// Draws the tiles selected for `camera`, placed in terrain space. Tiles no longer selected are destroyed with
    /// their site meshes, new ones are spawned, and a selected tile whose version changed is rebuilt.
    Result<Unit, std::string> update(const TerrainCamera &camera);
    /// Draws `tiles`, as `update` does for the tiles a camera selects, with ground cover around terrain-space `eye`.
    Result<Unit, std::string> update(const std::vector<utils::QuadNodeIndex> &tiles,
                                     const Eigen::Vector3d &eye = Eigen::Vector3d::Zero());

    world::Entity root() const { return root_; }
    usize tileCount() const { return tiles_.tileCount(); }
    /// The height of the terrain at terrain-space point (`east`, `north`): the leaf tile there as its patch draws it.
    f64 groundHeight(f64 east, f64 north) const { return landscape_->sampleHeight(east, north); }
    /// The height of the highest walkable surface under terrain-space point (`east`, `north`) no higher than `below`:
    /// a drawn bridge deck there, or else the ground.
    f64 surfaceHeight(f64 east, f64 north, f64 below) const {
        return tiles_.surfaceHeight(groundHeight(east, north), east, north, below);
    }
    /// The entity of a drawn tile.
    Option<world::Entity> tileEntity(const utils::QuadNodeIndex &index) const;
    /// The site mesh entities standing on a drawn tile.
    std::vector<world::Entity> siteEntities(const utils::QuadNodeIndex &index) const;
    /// Grass grows on leaf tiles within `meters` of the eye, from the next update on; 0 grows none.
    void setGroundCoverRadius(f64 meters) { tiles_.setGroundCoverRadius(meters); }
    usize groundCoverChunkCount() const { return tiles_.groundCoverChunkCount(); }
    usize groundCoverInstanceCount() const { return tiles_.groundCoverInstanceCount(); }

private:
    Result<Unit, std::string> draw(const std::vector<utils::QuadNodeIndex> &visible, const Eigen::Vector3d &eye);

    Landscape *landscape_;
    world::World *world_;
    world::Entity root_;
    // The record tiles draw with, owned by the root; null for the default lit material.
    world::Entity terrain_material_;
    LandscapeTerrainSource source_;
    DressedTiles tiles_;
};

} // namespace vernon

#endif
