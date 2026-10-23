#ifndef VERNON_SCENE_PLANET_ACTOR_H
#define VERNON_SCENE_PLANET_ACTOR_H

#include "procedual_generator/landscape.h"
#include "render/scene/terrain_patch.h"
#include "scene/frame_inputs.h"
#include "scene/model.h"
#include "world/world.h"

#include <array>
#include <memory>
#include <string>
#include <unordered_map>
#include <utility>
#include <vector>

namespace vernon {

/// The patch drawing `tile` of face `fid`: a vertex samples the tile's per-cell heights bilinearly at its uv, clamped
/// to the edge cells, and a cell weights layers 1 to 4 by the tile's pavement, grass, sand and water weights, leaving
/// dirt to layer 0. The face axes are the planet's, so the patch is in planet (ECEF) coordinates.
Result<render::TerrainPatch, std::string> terrainTilePatch(const Planet &planet, u32 fid,
                                                           const utils::QuadNodeIndex &index, const TerrainTile &tile);

/// The terrain camera of `camera`, placed rigidly, drawing an image of `extent` pixels. World space is the anchor's
/// east-north-up frame, as `PlanetActor` keeps it.
Result<TerrainCamera, std::string> terrainCamera(const Camera &camera, std::array<u32, 2> extent);

/// Keeps a world's terrain in step with the planet tiles selected around an anchor. World space is the east-north-up
/// frame of the anchor last passed to `update`, in meters. The actor's root entity places planet coordinates in it, so
/// a tile entity, drawing its patch by a `MeshRenderer`, and the site entities its tile owns keep their planet poses
/// and only the root moves with the anchor. The planet and the world must outlive the actor, and the world must place
/// entities (`TransformHierarchy`).
class PlanetActor {
public:
    using TileKey = std::pair<u32, TerrainTileId>;
    using TileSelection = std::vector<std::pair<u32, utils::QuadNodeIndex>>;

    /// Tiles draw `terrain_material`; a null one draws the default lit material.
    PlanetActor(Planet *planet, world::World *world, MaterialRef terrain_material);
    PlanetActor(const PlanetActor &) = delete;
    PlanetActor &operator=(const PlanetActor &) = delete;
    /// Destroys its root, and with it every tile and site.
    ~PlanetActor();

    /// Draws the tiles selected for `camera` around `anchor`. Tiles no longer selected are destroyed with their site
    /// meshes, new ones are spawned, and a selected tile whose version changed is rebuilt.
    Result<Unit, std::string> update(const GlobalPosition &anchor, const TerrainCamera &camera);
    /// Draws `tiles` around `anchor`, as the camera overload does for the tiles it selects.
    Result<Unit, std::string> update(const GlobalPosition &anchor, const TileSelection &tiles);

    world::Entity root() const { return root_; }
    usize tileCount() const { return tiles_.size(); }
    /// The world height where the vertical line through world point (`east`, `north`) meets the terrain: the leaf tile
    /// there as its patch draws it, in the frame of the anchor last drawn around. It is found to within the terrain's
    /// slope squared times the square of the point's distance from the anchor over the planet's radius. A coarser tile
    /// drawn instead, and the 8-bit heights the device decodes, can stand off it by a fraction of their cells' relief.
    Result<f64, std::string> groundHeight(f64 east, f64 north) const;
    /// The entity of a drawn tile.
    Option<world::Entity> tileEntity(u32 fid, const utils::QuadNodeIndex &index) const;
    /// The site mesh entities standing on a drawn tile.
    std::vector<world::Entity> siteEntities(u32 fid, const utils::QuadNodeIndex &index) const;

private:
    struct TileEntry {
        world::Entity entity;
        std::vector<world::Entity> sites;
        u32 version{};
    };
    /// A site prefab, its records shared by every site drawing it, and the scale bringing it to its label's standard
    /// size.
    struct SiteMesh {
        asset::AssetHandle<PrefabAsset> prefab;
        SpawnedResources resources;
        f32 base_scale{1.0F};
    };

    Result<Unit, std::string> draw(const GlobalPosition &anchor,
                                   const std::unordered_map<u32, std::vector<TerrainTileId>> &selected);
    Result<Unit, std::string> buildTile(TileEntry &entry, u32 fid, const utils::QuadNodeIndex &index,
                                        const TerrainTile &tile);
    void spawnSites(TileEntry &entry, u32 fid, const utils::QuadNodeIndex &index, const TerrainTile &tile,
                    const Eigen::Vector3d &tile_origin_ecef);
    /// None when the label's asset does not load, which is logged once.
    const SiteMesh *siteMesh(const std::string &label);
    Result<SiteMesh, std::string> loadSiteMesh(const std::string &path, const std::string &label);

    Planet *planet_;
    world::World *world_;
    world::Entity root_;
    // The record tiles draw with, owned by the root; null for the default lit material.
    world::Entity terrain_material_;
    // The anchor the root places planet coordinates for; the root starts at the identity these describe.
    Eigen::Matrix3d enu_basis_ = Eigen::Matrix3d::Identity();
    Eigen::Vector3d anchor_ecef_ = Eigen::Vector3d::Zero();
    std::unordered_map<TileKey, TileEntry> tiles_;
    // Keyed by asset path; a failed load keeps an empty entry.
    std::unordered_map<std::string, Option<SiteMesh>> site_meshes_;
};

} // namespace vernon

#endif
