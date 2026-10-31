#ifndef VERNON_SCENE_PLANET_ACTOR_H
#define VERNON_SCENE_PLANET_ACTOR_H

#include "terrain/dressed_tiles.h"

#include <algorithm>
#include <string>
#include <utility>
#include <vector>

namespace vernon {

/// The patch drawing `tile` of face `fid`: a vertex samples the tile's per-cell heights bilinearly at its uv, clamped
/// to the edge cells, and a cell weights layers 1 to 4 by the tile's pavement, grass, sand and water weights, leaving
/// dirt to layer 0. The face axes are the planet's, so the patch is in planet (ECEF) coordinates.
Result<render::TerrainPatch, std::string> terrainTilePatch(const Planet &planet, u32 fid,
                                                           const utils::QuadNodeIndex &index, const TerrainTile &tile);

/// A planet's six cube faces as the charts `DressedTiles` draws, on its sphere. The planet must outlive it.
class PlanetTerrainSource final : public TerrainSource {
public:
    explicit PlanetTerrainSource(Planet &planet) : planet_(&planet), surface_(planet) {}

    const TerrainSurface &surface() const override { return surface_; }
    u32 lodNum() const override { return planet_->lodNum(); }
    u32 resolutionPower() const override { return planet_->resolutionPower(); }
    f64 tileSize(u32 lod) const override { return planet_->getTileSize(lod); }
    utils::QuadNodeIndex tileIndex(u32 chart, TerrainTileId id) const override {
        return planet_->getTileIndex(chart, id);
    }
    const TerrainTile &loadTile(u32 chart, const utils::QuadNodeIndex &index) const override {
        return planet_->loadTile(chart, index);
    }
    Option<SpawnFieldMetaData> loadSpawnField(SpawnFieldId id) const override;
    f64 groundHeight(const Eigen::Vector3d &point) const override { return planet_->sampleHeight(point); }
    Result<render::TerrainPatch, std::string> patch(u32 chart, const utils::QuadNodeIndex &index,
                                                    const TerrainTile &tile) const override {
        return terrainTilePatch(*planet_, chart, index, tile);
    }
    std::string tileName(u32 chart, const utils::QuadNodeIndex &index) const override;

private:
    Planet *planet_;
    SphereSurface surface_;
};

/// Keeps a world's terrain in step with the planet tiles selected around an anchor, each with what it carries
/// (`DressedTiles`). The terrain space, the parent's local space or world space without one, is the east-north-up
/// frame of the anchor last passed to `update`, in meters. The actor's root entity, owned by the parent and tagged
/// `Transient` so scene files never save tiles, places planet coordinates in it, so a tile entity, drawing its patch by
/// a `MeshRenderer`, and the site entities its tile owns keep their planet poses and only the root moves with the
/// anchor. The planet and the world must outlive the actor, and the world must place entities (`TransformHierarchy`).
class PlanetActor {
public:
    using TileKey = DressedTiles::Key;
    using TileSelection = std::vector<std::pair<u32, utils::QuadNodeIndex>>;

    /// Tiles draw `terrain_material`; a null one draws the default lit material. `parent`, when given, must be alive.
    /// Sites and ground cover draw what `props` names.
    PlanetActor(Planet *planet, world::World *world, world::Entity parent, MaterialRef terrain_material,
                PropCatalog props);
    PlanetActor(const PlanetActor &) = delete;
    PlanetActor &operator=(const PlanetActor &) = delete;
    /// Destroys its root, and with it every tile and site, unless destroying the parent already did.
    ~PlanetActor();

    /// Draws the tiles selected for `camera`, placed in terrain space, around `anchor`. Tiles no longer selected are
    /// destroyed with their site meshes, new ones are spawned, and a selected tile whose version changed is rebuilt.
    Result<Unit, std::string> update(const GlobalPosition &anchor, const TerrainCamera &camera);
    /// Draws `tiles` around `anchor`, as the camera overload does for the tiles it selects.
    Result<Unit, std::string> update(const GlobalPosition &anchor, const TileSelection &tiles);

    world::Entity root() const { return root_; }
    usize tileCount() const { return tiles_.tileCount(); }
    /// The height where the vertical line through terrain-space point (`east`, `north`) meets the terrain: the leaf
    /// tile there as its patch draws it, in the frame of the anchor last drawn around. It is found to within the
    /// terrain's slope squared times the square of the point's distance from the anchor over the planet's radius. A
    /// coarser tile drawn instead, and the 8-bit heights the device decodes, can stand off it by a fraction of their
    /// cells' relief.
    Result<f64, std::string> groundHeight(f64 east, f64 north) const;
    /// The height of the highest walkable surface under terrain-space point (`east`, `north`) no higher than `below`:
    /// a drawn bridge deck there, or else the ground as `groundHeight` finds it.
    Result<f64, std::string> surfaceHeight(f64 east, f64 north, f64 below) const;
    /// The entity of a drawn tile.
    Option<world::Entity> tileEntity(u32 fid, const utils::QuadNodeIndex &index) const;
    /// The site mesh entities standing on a drawn tile.
    std::vector<world::Entity> siteEntities(u32 fid, const utils::QuadNodeIndex &index) const;
    /// Grass grows on leaf tiles within `meters` of the eye, from the next update on; 0 grows none.
    void setGroundCoverRadius(f64 meters) { tiles_.setGroundCoverRadius(meters); }
    /// The ground cover chunks drawn, and the grass clumps they draw.
    usize groundCoverChunkCount() const { return tiles_.groundCoverChunkCount(); }
    usize groundCoverInstanceCount() const { return tiles_.groundCoverInstanceCount(); }

private:
    /// `eye` is in terrain space; ground cover grows around it.
    Result<Unit, std::string> draw(const GlobalPosition &anchor,
                                   const std::unordered_map<u32, std::vector<TerrainTileId>> &selected,
                                   const Eigen::Vector3d &eye);

    Planet *planet_;
    world::World *world_;
    world::Entity parent_;
    world::Entity root_;
    // The record tiles draw with, owned by the root; null for the default lit material.
    world::Entity terrain_material_;
    PlanetTerrainSource source_;
    DressedTiles tiles_;
    // The anchor the root places planet coordinates for; the root starts at the identity these describe.
    Eigen::Matrix3d enu_basis_ = Eigen::Matrix3d::Identity();
    Eigen::Vector3d anchor_ecef_ = Eigen::Vector3d::Zero();
};

} // namespace vernon

#endif
