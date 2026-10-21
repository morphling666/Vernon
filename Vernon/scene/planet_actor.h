#ifndef VERNON_SCENE_PLANET_ACTOR_H
#define VERNON_SCENE_PLANET_ACTOR_H

#include "procedual_generator/landscape.h"
#include "render/scene/terrain_patch.h"
#include "scene/component/geometry_component.h"
#include "scene/component/terrain_component.h"

#include <memory>
#include <string>
#include <unordered_map>
#include <utility>
#include <vector>

namespace vernon {
class Object;
class Scene;

/// The patch drawing `tile` of face `fid`: a vertex samples the tile's per-cell heights bilinearly at its uv, clamped
/// to the edge cells, and a cell weights layers 1 to 4 by the tile's pavement, grass, sand and water weights, leaving
/// dirt to layer 0. The face axes are the planet's, so the patch is in planet (ECEF) coordinates.
Result<render::TerrainPatch, std::string> terrainTilePatch(const Planet &planet, u32 fid,
                                                           const utils::QuadNodeIndex &index, const TerrainTile &tile);

/// Keeps a scene's terrain in step with the planet tiles selected for its active camera: an object with a terrain
/// component per tile, and an object per site mesh standing on it. The scene is in the east-north-up frame of the
/// anchor last passed to `update`, in meters; every placement is computed in f64 and cast only once relative to it.
/// The planet and the scene must outlive the actor.
class PlanetActor {
public:
    using TileKey = std::pair<u32, TerrainTileId>;
    using TileSelection = std::vector<std::pair<u32, utils::QuadNodeIndex>>;

    /// Tiles draw `terrain_material`; a null one draws the default lit material.
    PlanetActor(Planet *planet, Scene *scene, MaterialRef terrain_material);
    PlanetActor(const PlanetActor &) = delete;
    PlanetActor &operator=(const PlanetActor &) = delete;
    /// Removes the objects it added from the scene.
    ~PlanetActor();

    /// Selects the tiles for the active camera, or the override, around `anchor`. Tiles no longer selected leave the
    /// scene with their site meshes, new ones join it, and a selected tile whose version changed is rebuilt. Every
    /// object is placed anew when the anchor moved.
    Result<Unit, std::string> update(const GlobalPosition &anchor);
    /// The tiles `update` draws instead of those selected for the camera; none selects for the camera again.
    void setTileSelectionOverride(TileSelection tiles);

    usize tileCount() const { return tiles_.size(); }
    /// The terrain object of a drawn tile.
    Option<Object *> tileObject(u32 fid, const utils::QuadNodeIndex &index) const;
    /// The site mesh objects standing on a drawn tile.
    std::vector<Object *> siteObjects(u32 fid, const utils::QuadNodeIndex &index) const;

private:
    /// An object and its pose in planet coordinates, from which `place` derives its frame in the anchor's.
    struct Placed {
        std::shared_ptr<Object> object;
        Eigen::Vector3d origin_ecef;
        Eigen::Matrix3d axes_ecef;
    };
    struct TileEntry {
        Placed terrain;
        TerrainComponent *component{nullptr};
        std::vector<Placed> sites;
        u32 version{};
    };
    /// A mesh node of a site mesh asset, placed in the asset's frame.
    struct SiteNode {
        std::string name;
        MeshHandle mesh;
        SlotMaterials materials;
        Eigen::Matrix4f transform;
    };
    /// The mesh nodes of a site mesh asset and the scale bringing it to its label's standard size.
    struct SiteMesh {
        std::vector<SiteNode> nodes;
        f32 base_scale{1.0F};
    };

    Result<Unit, std::string> buildTile(TileEntry &entry, u32 fid, const utils::QuadNodeIndex &index,
                                        const TerrainTile &tile);
    void spawnSites(TileEntry &entry, u32 fid, const utils::QuadNodeIndex &index, const TerrainTile &tile);
    void removeSites(TileEntry &entry);
    /// None when the label's asset does not load, which is logged once.
    const SiteMesh *siteMesh(const std::string &label);
    void place(const Placed &placed) const;

    Planet *planet_;
    Scene *scene_;
    MaterialRef terrain_material_;
    Eigen::Matrix3d enu_basis_ = Eigen::Matrix3d::Identity();
    Eigen::Vector3d anchor_ecef_ = Eigen::Vector3d::Zero();
    TileSelection tile_selection_override_;
    std::unordered_map<TileKey, TileEntry> tiles_;
    // Keyed by asset path; a failed load keeps an empty entry.
    std::unordered_map<std::string, Option<SiteMesh>> site_meshes_;
};

} // namespace vernon

#endif
