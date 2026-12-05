#ifndef VERNON_SCENE_DRESSED_TILES_H
#define VERNON_SCENE_DRESSED_TILES_H

#include "geometry/common/bound.hpp"
#include "pcg/mesh/building_mesh.h"
#include "pcg/mesh/road_mesh.h"
#include "pcg/terrain/terrain_surface.h"
#include "terrain/prop_catalog.h"
#include "terrain/terrain_tiles.h"
#include "world/transform_hierarchy.h"

#include <algorithm>
#include <array>
#include <map>
#include <string>
#include <unordered_map>
#include <unordered_set>
#include <utility>
#include <vector>

namespace vernon {

/// Tiles up to this many levels coarser than the leaves draw their road sites as meshes; coarser ones leave roads to
/// the terrain's pavement paint, which reads the same from that far.
inline constexpr u32 road_lod_reach = 2;

/// What `DressedTiles` reads of the terrain it draws: a planet's cube faces, or a landscape's one chart 0.
class TerrainSource {
public:
    virtual ~TerrainSource() = default;

    virtual const TerrainSurface &surface() const = 0;
    virtual u32 lodNum() const = 0;
    virtual u32 resolutionPower() const = 0;
    /// The side of a tile of `lod`, in meters.
    virtual f64 tileSize(u32 lod) const = 0;
    virtual utils::QuadNodeIndex tileIndex(u32 chart, TerrainTileId id) const = 0;
    virtual const TerrainTile &loadTile(u32 chart, const utils::QuadNodeIndex &index) const = 0;
    virtual Option<SpawnFieldMetaData> loadSpawnField(SpawnFieldId id) const = 0;
    /// The height above the datum of the leaves' ground under surface point `point`.
    virtual f64 groundHeight(const Eigen::Vector3d &point) const = 0;
    /// The patch drawing `tile`, in the surface's coordinates.
    virtual Result<render::TerrainPatch, std::string> patch(u32 chart, const utils::QuadNodeIndex &index,
                                                            const TerrainTile &tile) const = 0;
    /// The name of the entity drawing a tile.
    virtual std::string tileName(u32 chart, const utils::QuadNodeIndex &index) const = 0;
};

/// The tiles of a terrain drawn in a world, each with what it carries: its PCG site meshes, the buildings grown from
/// their payloads with their kit modules, its road sites as one mesh with railings along their decks, and on leaves
/// near the eye, ground cover. Everything stands on the terrain's `TerrainSurface`, so a planet and a landscape draw
/// alike. Sites, kit modules and railings draw the meshes `props` gives their labels, and ground cover grows what it
/// names; a label it does not know draws nothing.
///
/// Tiles and what they carry are spawned under `root`, in the surface's coordinates; the terrain space walkers and
/// cameras use is the frame `setFrame` gives. The source and the world must outlive it, and the world must place
/// entities (`TransformHierarchy`).
class DressedTiles {
public:
    using Key = std::pair<u32, TerrainTileId>;

    /// Tiles draw `material`, a record `root` owns, or the default lit material for none.
    DressedTiles(const TerrainSource &source, world::World &world, world::Entity root, world::Entity material,
                 PropCatalog props);
    DressedTiles(const DressedTiles &) = delete;
    DressedTiles &operator=(const DressedTiles &) = delete;

    /// Terrain space in the surface's coordinates: surface point p lies at `basis^T (p - origin)` in it.
    void setFrame(const Eigen::Matrix3d &basis, const Eigen::Vector3d &origin);
    /// Draws the tiles `keep` and only them: tiles no longer kept are destroyed with what stands on them, new ones are
    /// spawned, and a kept tile whose version changed is rebuilt. Ground cover then grows around terrain-space point
    /// `eye`.
    Result<Unit, std::string> draw(const std::unordered_set<Key> &keep, const Eigen::Vector3d &eye);

    usize tileCount() const { return tiles_.size(); }
    Option<world::Entity> tileEntity(const Key &key) const;
    /// The site entities standing on a drawn tile.
    std::vector<world::Entity> siteEntities(const Key &key) const;
    /// The height of the highest drawn bridge deck under terrain-space point (`east`, `north`) no higher than `below`,
    /// or `ground` when none stands above it. Decks span tens of meters, over which a planet's sphere falls by
    /// millimeters, so they are flat in terrain space.
    f64 surfaceHeight(f64 ground, f64 east, f64 north, f64 below) const;

    /// Grass grows on leaf tiles within `meters` of the eye, from the next draw on; 0 grows none. Chunks are whole, so
    /// the grass material's distance fade must end a half chunk diagonal inside the radius to hide them.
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
        /// Where the tile entity places its origin, in the surface's coordinates.
        Eigen::Vector3d origin = Eigen::Vector3d::Zero();
        /// The tops of the bridge decks its roads draw, which walkers stand on.
        std::vector<pcg::RoadDeckTriangle> decks;
        /// Bounds `decks`, in the surface's coordinates; invalid without decks.
        geometry::SphereBound3d deck_bound;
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
        std::vector<pcg::BuildingPart> parts;
    };
    /// The kit modules a tile's buildings place, in its tile entity's space, by module and packed sRGB tint
    /// (`packTint`), so each pair draws as one instanced prefab.
    using ModuleInstances = std::map<std::pair<u32, u32>, std::vector<SpaceTransform>>;

    /// Surface point `point` in terrain space.
    Eigen::Vector3d local(const Eigen::Vector3d &point) const { return basis_.transpose() * (point - origin_); }
    void updateGroundCover(const Eigen::Vector3d &eye);
    /// Spawns chunk `chunk` of a leaf tile's lawn, or of its tall grass when `tall`.
    CoverChunk spawnCoverChunk(const TileEntry &entry, u32 chart, const utils::QuadNodeIndex &index,
                               const TerrainTile &tile, u32 chunk, bool tall);
    void destroyCover(TileEntry &entry);
    Result<Unit, std::string> buildTile(TileEntry &entry, u32 chart, const utils::QuadNodeIndex &index,
                                        const TerrainTile &tile);
    void spawnSites(TileEntry &entry, u32 chart, const utils::QuadNodeIndex &index, const TerrainTile &tile);
    /// The prefab drawing a site of `label`, its tint node in the color `variant` picks; none when the catalog does not
    /// know the label or its mesh does not load, either logged once.
    const SiteMesh *siteMesh(const std::string &label, u64 variant);
    /// The prefab drawing `label` with its paint node in packed sRGB `tint`; the untinted one for a prop with no paint
    /// node.
    const SiteMesh *paintedSiteMesh(const std::string &label, u32 tint);
    /// `base`, loaded from `path`, with node `node`'s materials in sRGB `tint`, made on first use; `base` when that
    /// fails.
    const SiteMesh *tintedSiteMesh(const std::string &path, const SiteMesh *base, const std::string &node,
                                   const Eigen::Vector3f &tint);
    Result<SiteMesh, std::string> loadSiteMesh(const std::string &path, const PropMesh &prop);
    /// A building site of a tile: the building `meta` codes at finest-grid `cell`, standing at surface point `site`,
    /// `height` above the datum, along `axes` (its left, up and heading); `key` keeps its building in `buildings_`.
    struct BuildingSite {
        const MeshMetaData *meta{};
        f32 height{};
        Eigen::Matrix3d axes;
        Eigen::Vector3d site;
        std::string key;
    };
    BuildingSite buildingSite(const std::pair<u32, u32> &cell, const MeshMetaData &meta, const Eigen::Vector3d &foot,
                              f32 height) const;
    /// Grows the buildings of `sites` not in `buildings_` yet, sampling the ground under each footprint; a payload
    /// that is malformed or does not grow is logged once and kept as none.
    void growBuildings(const std::vector<BuildingSite> &sites);
    /// Spawns the building of `site`, grown by `growBuildings`, on its tile and adds the kit modules it places to
    /// `modules`.
    void spawnBuilding(TileEntry &entry, const BuildingSite &site, ModuleInstances &modules);
    /// Spawns one instanced prefab per module and tint of `modules` on the tile, among its sites.
    void spawnModules(TileEntry &entry, const ModuleInstances &modules);
    /// The materials buildings draw their slots with (building_mesh.h), made on first use.
    const std::array<world::Entity, pcg::building_slot_count> &buildingMaterials();
    /// Spawns one mesh of the tile's road sites' `payloads`, laid on the tile's heights as its patch draws them and on
    /// the leaves' beyond a leaf; none on tiles coarser than `road_lod_reach` above the leaves, where roads are paint.
    void spawnRoads(TileEntry &entry, u32 chart, const utils::QuadNodeIndex &index, const TerrainTile &tile,
                    const std::vector<const std::string *> &payloads);
    /// Spawns one instanced railing prefab along a tile's bridge `railings`, among its sites.
    void spawnRailings(TileEntry &entry, const std::vector<pcg::RoadRailing> &railings);
    /// The materials roads draw their slots with (road_mesh.h), made on first use.
    const std::array<world::Entity, pcg::road_slot_count> &roadMaterials();

    const TerrainSource *source_;
    const TerrainSurface *surface_;
    world::World *world_;
    world::Entity root_;
    world::Entity material_;
    PropCatalog props_;
    // Labels the catalog does not know, each logged once.
    std::unordered_set<std::string> unknown_labels_;
    Eigen::Matrix3d basis_ = Eigen::Matrix3d::Identity();
    Eigen::Vector3d origin_ = Eigen::Vector3d::Zero();
    std::unordered_map<Key, TileEntry> tiles_;
    f64 cover_radius_{56.0};
    // Keyed by asset path, and a tinted variant by the path and its tint, sharing the path's meshes; a failed load
    // keeps an empty entry. Node-based, so the pointers `siteMesh` returns stay valid as it grows.
    std::unordered_map<std::string, Option<SiteMesh>> site_meshes_;
    // Buildings, their mesh records owned by the root, by site place and payload; none for a payload that does not
    // grow. Node-based, so the pointers `building` returns stay valid as it grows.
    std::unordered_map<std::string, Option<BuildingRecord>> buildings_;
    std::array<world::Entity, pcg::building_slot_count> building_materials_{};
    std::array<world::Entity, pcg::road_slot_count> road_materials_{};
    // The spawn fields ground cover has read, by id; none for one that does not load.
    std::unordered_map<SpawnFieldId, Option<SpawnFieldMetaData>> spawn_fields_;
};

} // namespace vernon

#endif
