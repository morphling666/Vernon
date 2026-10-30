#ifndef VERNON_SCENE_PLANET_ACTOR_H
#define VERNON_SCENE_PLANET_ACTOR_H

#include "scene/building_mesh.h"
#include "scene/road_mesh.h"
#include "scene/terrain_tiles.h"
#include "scene/transform_hierarchy.h"

#include <algorithm>
#include <array>
#include <map>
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

/// Tiles up to this many levels coarser than the leaves draw their road sites as meshes; coarser ones leave roads to
/// the terrain's pavement paint, which reads the same from that far.
inline constexpr u32 road_lod_reach = 2;

/// Keeps a world's terrain in step with the planet tiles selected around an anchor. The terrain space, the parent's
/// local space or world space without one, is the east-north-up frame of the anchor last passed to `update`, in meters.
/// The actor's root entity, owned by the parent and tagged `Transient` so scene files never save tiles, places planet
/// coordinates in it, so a tile entity, drawing its patch by a `MeshRenderer`, and the site entities its tile owns keep
/// their planet poses and only the root moves with the anchor. The planet and the world must outlive the actor, and
/// the world must place entities (`TransformHierarchy`).
class PlanetActor {
public:
    using TileKey = std::pair<u32, TerrainTileId>;
    using TileSelection = std::vector<std::pair<u32, utils::QuadNodeIndex>>;

    /// Tiles draw `terrain_material`; a null one draws the default lit material. `parent`, when given, must be alive.
    PlanetActor(Planet *planet, world::World *world, world::Entity parent, MaterialRef terrain_material);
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
    usize tileCount() const { return tiles_.size(); }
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
    /// Grass grows on leaf tiles within `meters` of the eye, from the next update on; 0 grows none. Chunks are
    /// whole, so the grass material's distance fade must end a half chunk diagonal inside the radius to hide them.
    void setGroundCoverRadius(f64 meters) { cover_radius_ = std::max(meters, 0.0); }
    /// The ground cover chunks drawn, and the grass clumps they draw.
    usize groundCoverChunkCount() const;
    usize groundCoverInstanceCount() const;

private:
    struct CoverChunk {
        /// An instanced entity per clump mesh.
        std::vector<world::Entity> entities;
        usize instances{};
    };
    struct TileEntry {
        world::Entity entity;
        std::vector<world::Entity> sites;
        /// The ground cover chunks drawn, by chunk index within the tile plus the chunk count times the tier.
        std::unordered_map<u32, CoverChunk> cover;
        /// Where the tile entity places its origin, in planet coordinates.
        Eigen::Vector3d origin_ecef = Eigen::Vector3d::Zero();
        /// The tops of the bridge decks its roads draw, which walkers stand on.
        std::vector<RoadDeckTriangle> decks;
        u32 version{};
    };
    /// A site prefab, its records shared by every site drawing it, and the scale bringing it to its label's standard
    /// size.
    struct SiteMesh {
        asset::AssetHandle<PrefabAsset> prefab;
        SpawnedResources resources;
        f32 base_scale{1.0F};
    };
    /// A building's mesh record and the kit modules it places, in its site frame.
    struct BuildingRecord {
        world::Entity mesh;
        std::vector<BuildingPart> parts;
    };
    /// The kit modules a tile's buildings place, in its tile entity's space, by module and packed sRGB tint
    /// (`packTint`), so each pair draws as one instanced prefab.
    using ModuleInstances = std::map<std::pair<u32, u32>, std::vector<SpaceTransform>>;

    /// `eye` is in terrain space; ground cover grows around it.
    Result<Unit, std::string> draw(const GlobalPosition &anchor,
                                   const std::unordered_map<u32, std::vector<TerrainTileId>> &selected,
                                   const Eigen::Vector3d &eye);
    void updateGroundCover(const Eigen::Vector3d &eye);
    /// Spawns chunk `chunk` of a leaf tile's lawn, or of its tall grass when `tall`.
    CoverChunk spawnCoverChunk(const TileEntry &entry, u32 fid, const utils::QuadNodeIndex &index,
                               const TerrainTile &tile, u32 chunk, bool tall);
    void destroyCover(TileEntry &entry);
    Result<Unit, std::string> buildTile(TileEntry &entry, u32 fid, const utils::QuadNodeIndex &index,
                                        const TerrainTile &tile);
    void spawnSites(TileEntry &entry, u32 fid, const utils::QuadNodeIndex &index, const TerrainTile &tile,
                    const Eigen::Vector3d &tile_origin_ecef);
    /// The prefab drawing a site of `label`, its leaves in the label's tint that `variant` picks; none when the asset
    /// does not load, which is logged once.
    const SiteMesh *siteMesh(const std::string &label, u64 variant);
    /// The prefab drawing `label` with its "paint" node in packed sRGB `tint`; the untinted one when the node is
    /// missing, which is logged once.
    const SiteMesh *paintedSiteMesh(const std::string &label, u32 tint);
    /// `base`, loaded from `path`, with node `node`'s materials in sRGB `tint`, made on first use; `base` when that
    /// fails.
    const SiteMesh *tintedSiteMesh(const std::string &path, const SiteMesh *base, const char *node,
                                   const Eigen::Vector3f &tint);
    Result<SiteMesh, std::string> loadSiteMesh(const std::string &path, const std::string &label);
    /// The building a site's payload codes, grown on first use and kept for the site's place and payload; null when
    /// the payload is malformed, which is logged once. The site stands at `site_ecef`, `site_height` above the sphere,
    /// along `axes` (its left, up and heading), so the ground under the footprint is sampled there.
    const BuildingRecord *building(const std::string &payload, const Eigen::Vector3d &site_ecef,
                                   const Eigen::Matrix3d &axes, f32 site_height, const std::string &key);
    /// Spawns the building `meta` codes on its tile, at finest-grid `cell`, `height` above the sphere along `up`, and
    /// adds the kit modules it places to `modules`.
    void spawnBuilding(TileEntry &entry, const std::pair<u32, u32> &cell, const MeshMetaData &meta,
                       const Eigen::Vector3d &up, const Eigen::Matrix3d &enu, f32 height,
                       const Eigen::Vector3d &tile_origin_ecef, ModuleInstances &modules);
    /// Spawns one instanced prefab per module and tint of `modules` on the tile, among its sites.
    void spawnModules(TileEntry &entry, const ModuleInstances &modules);
    /// The materials buildings draw their slots with (building_mesh.h), made on first use.
    const std::array<world::Entity, building_slot_count> &buildingMaterials();
    /// Spawns one mesh of the tile's road sites' `payloads`, laid on the tile's heights as its patch draws them and on
    /// the leaves' beyond a leaf; none on tiles coarser than `road_lod_reach` above the leaves, where roads are paint.
    void spawnRoads(TileEntry &entry, u32 fid, const utils::QuadNodeIndex &index, const TerrainTile &tile,
                    const std::vector<const std::string *> &payloads);
    /// Spawns one instanced railing prefab along a tile's bridge `railings`, among its sites.
    void spawnRailings(TileEntry &entry, const std::vector<RoadRailing> &railings);
    /// The materials roads draw their slots with (road_mesh.h), made on first use.
    const std::array<world::Entity, road_slot_count> &roadMaterials();

    Planet *planet_;
    world::World *world_;
    world::Entity parent_;
    world::Entity root_;
    // The record tiles draw with, owned by the root; null for the default lit material.
    world::Entity terrain_material_;
    // The anchor the root places planet coordinates for; the root starts at the identity these describe.
    Eigen::Matrix3d enu_basis_ = Eigen::Matrix3d::Identity();
    Eigen::Vector3d anchor_ecef_ = Eigen::Vector3d::Zero();
    std::unordered_map<TileKey, TileEntry> tiles_;
    f64 cover_radius_{56.0};
    // Keyed by asset path, and a tinted variant by the path and its tint, sharing the path's meshes; a failed load
    // keeps an empty entry. Node-based, so the pointers `siteMesh` returns stay valid as it grows.
    std::unordered_map<std::string, Option<SiteMesh>> site_meshes_;
    // Buildings, their mesh records owned by the root, by site place and payload; none for a payload that does not
    // grow. Node-based, so the pointers `building` returns stay valid as it grows.
    std::unordered_map<std::string, Option<BuildingRecord>> buildings_;
    std::array<world::Entity, building_slot_count> building_materials_{};
    std::array<world::Entity, road_slot_count> road_materials_{};
    // The spawn fields ground cover has read, by id; none for one that does not load.
    std::unordered_map<SpawnFieldId, Option<SpawnFieldMetaData>> spawn_fields_;
};

} // namespace vernon

#endif
