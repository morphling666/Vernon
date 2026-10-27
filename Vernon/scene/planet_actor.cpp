#include "scene/planet_actor.h"

#include "env.h"
#include "logger/logger.h"
#include "scene/model_asset_providers.h"
#include "scene/render_records.h"
#include "scene/terrain_tiles.h"
#include "scene/transform_hierarchy.h"

#include <algorithm>
#include <cmath>
#include <tuple>
#include <unordered_set>

namespace vernon {

namespace {

using Rigid = utils::RigidTransform<f64, 3>;

struct TerrainMeshAssetSpec {
    const char *file_name;
    f32 standard_extent_m;
};

const TerrainMeshAssetSpec *terrainMeshAssetSpec(const std::string &label) {
    static const std::unordered_map<std::string, TerrainMeshAssetSpec> specs = {
        {"building", {"simple_cottage.glb", 12.0F}},
        {"house", {"simple_cottage.glb", 12.0F}},
        {"tree", {"tree_large_round_a.glb", 10.0F}},
        {"plant", {"grass_patch_a.glb", 1.5F}},
        {"tree_large_round_a", {"tree_large_round_a.glb", 10.0F}},
        {"tree_large_pine_b", {"tree_large_pine_b.glb", 12.0F}},
        {"tree_small_sapling_c", {"tree_small_sapling_c.glb", 4.0F}},
        {"rock_small_a", {"rock_small_a.glb", 0.8F}},
        {"rock_medium_b", {"rock_medium_b.glb", 1.8F}},
        {"rock_stack_c", {"rock_stack_c.glb", 2.4F}},
        {"flower_red_single", {"flower_red_single.glb", 0.45F}},
        {"flower_yellow_single", {"flower_yellow_single.glb", 0.45F}},
        {"flower_blue_single", {"flower_blue_single.glb", 0.45F}},
        {"grass_patch_a", {"grass_patch_a.glb", 1.2F}},
        {"grass_patch_b", {"grass_patch_b.glb", 1.2F}},
        {"wooden_bench", {"wooden_bench.glb", 2.0F}},
        {"lamp_round_top", {"lamp_round_top.glb", 4.0F}},
        {"wooden_direction_sign", {"wooden_direction_sign.glb", 2.2F}},
        {"low_fence_segment", {"low_fence_segment.glb", 3.0F}},
        {"hedge_segment", {"hedge_segment.glb", 3.0F}},
        {"reeds_cluster", {"reeds_cluster.glb", 1.4F}},
        {"creature_nest", {"creature_nest.glb", 1.0F}},
        {"simple_cottage", {"simple_cottage.glb", 5.0F}},
        {"cubit_center", {"cubit_center.glb", 16.0F}},
        {"friendly_ruin_arch", {"friendly_ruin_arch.glb", 4.5F}},
        {"glow_crystal_cluster", {"glow_crystal_cluster.glb", 1.8F}},
        {"small_portal_stone", {"small_portal_stone.glb", 3.0F}},
    };
    const auto iter = specs.find(label);
    return iter != specs.end() ? &iter->second : nullptr;
}

std::string terrainMeshFileName(const std::string &label) {
    const auto *spec = terrainMeshAssetSpec(label);
    if (spec != nullptr) {
        return spec->file_name;
    }
    return label + ".glb";
}

f32 terrainMeshBaseScale(const std::string &label, const Eigen::Vector3f &aabb_size) {
    constexpr f32 k_min_source_extent_m = 1e-4F;
    const auto *spec = terrainMeshAssetSpec(label);
    if (spec == nullptr) {
        return 1.0F;
    }
    const f32 source_extent = aabb_size.maxCoeff();
    if (source_extent <= k_min_source_extent_m) {
        return 1.0F;
    }
    return spec->standard_extent_m / source_extent;
}

std::string tileName(u32 fid, const utils::QuadNodeIndex &index) {
    return "terrain f" + std::to_string(fid) + " l" + std::to_string(index.lod) + " u" + std::to_string(index.u_idx) +
           " v" + std::to_string(index.v_idx);
}

Eigen::Vector3d anchorEcef(const GlobalPosition &anchor, f64 radius) {
    return anchor.gpsToUnit() * (anchor.altitude + radius);
}

} // namespace

Result<render::TerrainPatch, std::string> terrainTilePatch(const Planet &planet, u32 fid,
                                                           const utils::QuadNodeIndex &index, const TerrainTile &tile) {
    auto cells = terrainTileCells(tileName(fid, index), tile);
    if (!cells) {
        return Err(std::move(cells).unwrap_err());
    }
    render::TerrainPatch patch = std::move(cells).unwrap();
    const Eigen::Vector3d normal = planet.cubeFaceToXYZ<f64>(fid, 0.0, 0.0);
    patch.face.col(0) = planet.cubeFaceToXYZ<f64>(fid, 1.0, 0.0) - normal;
    patch.face.col(1) = planet.cubeFaceToXYZ<f64>(fid, 0.0, 1.0) - normal;
    patch.face.col(2) = normal;
    const f64 tiles = static_cast<f64>(1ULL << index.lod);
    patch.center = terrainCellCenter(index.u_idx, index.v_idx, tiles);
    patch.extent = 2.0 / tiles;
    patch.radius = planet.radius();
    return Ok(std::move(patch));
}

PlanetActor::PlanetActor(Planet *planet, world::World *world, world::Entity parent, MaterialRef terrain_material)
    : planet_(planet), world_(world), parent_(parent), root_(spawnTerrainRoot(*world_, "planet", parent)) {
    terrain_material_ = spawnTerrainMaterial(*world_, root_, std::move(terrain_material));
}

PlanetActor::~PlanetActor() {
    if (world_->alive(root_)) {
        world_->destroy(root_).expect("the planet root is alive");
    }
}

Option<world::Entity> PlanetActor::tileEntity(u32 fid, const utils::QuadNodeIndex &index) const {
    const auto found = tiles_.find({fid, planet_->getTileFlattenId(fid, index)});
    if (found == tiles_.end()) {
        return none;
    }
    return found->second.entity;
}

std::vector<world::Entity> PlanetActor::siteEntities(u32 fid, const utils::QuadNodeIndex &index) const {
    const auto found = tiles_.find({fid, planet_->getTileFlattenId(fid, index)});
    return found != tiles_.end() ? found->second.sites : std::vector<world::Entity>{};
}

Result<f64, std::string> PlanetActor::groundHeight(f64 east, f64 north) const {
    // A planet has a positive radius, so only an actor that never drew has its anchor at the planet's center.
    if (anchor_ecef_.isZero()) {
        return Err(std::string("the planet has drawn around no anchor yet"));
    }
    // The terrain is sampled along the direction through the point at the height the previous sample found; each
    // sample shrinks the error by the terrain's slope times the distance from the anchor over the radius.
    constexpr i32 samples = 2;
    f64 height = 0.0;
    for (i32 sample = 0; sample < samples; ++sample) {
        const Eigen::Vector3d direction =
            (anchor_ecef_ + (enu_basis_ * Eigen::Vector3d(east, north, height))).normalized();
        const Eigen::Vector3d surface = direction * (planet_->radius() + planet_->sampleHeight(direction));
        height = enu_basis_.col(2).dot(surface - anchor_ecef_);
    }
    return Ok(height);
}

Result<Unit, std::string> PlanetActor::update(const GlobalPosition &anchor, const TerrainCamera &camera) {
    std::unordered_map<u32, std::vector<TerrainTileId>> selected;
    planet_->regionSelection(
        calculateTerrainCameraParam(camera, anchorEcef(anchor, planet_->radius()), anchor.getENUBasis()), selected);
    return draw(anchor, selected);
}

Result<Unit, std::string> PlanetActor::update(const GlobalPosition &anchor, const TileSelection &tiles) {
    std::unordered_map<u32, std::vector<TerrainTileId>> selected;
    for (const auto &[fid, index] : tiles) {
        selected[fid].push_back(planet_->getTileFlattenId(fid, index));
    }
    return draw(anchor, selected);
}

Result<Unit, std::string> PlanetActor::draw(const GlobalPosition &anchor,
                                            const std::unordered_map<u32, std::vector<TerrainTileId>> &selected) {
    const Eigen::Matrix3d enu_basis = anchor.getENUBasis();
    const Eigen::Vector3d anchor_ecef = anchorEcef(anchor, planet_->radius());
    if (enu_basis != enu_basis_ || anchor_ecef != anchor_ecef_) {
        auto rotation = utils::Rotation<f64, 3>::from(enu_basis.transpose());
        if (!rotation) {
            return Err(std::string("the planet anchor has no east-north-up basis"));
        }
        auto anchor_from_planet = Rigid::from(std::move(rotation).unwrap(), -(enu_basis.transpose() * anchor_ecef));
        if (!anchor_from_planet) {
            return Err(std::string("the planet anchor is not finite"));
        }
        world_->set(root_, ParentFromLocal{parent_, std::move(anchor_from_planet).unwrap()})
            .expect("the planet root takes a transform");
        enu_basis_ = enu_basis;
        anchor_ecef_ = anchor_ecef;
    }

    std::unordered_set<TileKey> keep;
    for (const auto &[fid, ids] : selected) {
        std::vector<utils::QuadNodeIndex> visible;
        for (const TerrainTileId id : ids) {
            visible.push_back(planet_->getTileIndex(fid, id));
            keep.insert({fid, id});
        }
        if (auto *landscape = planet_->getLandscape(fid); landscape != nullptr) {
            landscape->bakeAncestors(visible);
        }
    }
    for (auto iter = tiles_.begin(); iter != tiles_.end();) {
        if (keep.count(iter->first) != 0) {
            ++iter;
            continue;
        }
        world_->destroy(iter->second.entity).expect("the planet's tiles stay alive");
        iter = tiles_.erase(iter);
    }
    for (const TileKey &key : keep) {
        const auto &[fid, id] = key;
        const utils::QuadNodeIndex index = planet_->getTileIndex(fid, id);
        const TerrainTile &tile = planet_->loadTile(fid, index);
        const auto [found, inserted] = tiles_.try_emplace(key);
        TileEntry &entry = found->second;
        if (inserted || entry.version != tile.version) {
            auto built = buildTile(entry, fid, index, tile);
            if (!built) {
                if (inserted) {
                    tiles_.erase(found);
                }
                return built;
            }
        }
    }
    return Ok(unit);
}

Result<Unit, std::string> PlanetActor::buildTile(TileEntry &entry, u32 fid, const utils::QuadNodeIndex &index,
                                                 const TerrainTile &tile) {
    auto patch = terrainTilePatch(*planet_, fid, index, tile);
    if (!patch) {
        return Err(std::move(patch).unwrap_err());
    }
    const bool rebuilt = entry.entity.valid();
    auto origin_ecef = drawTerrainTile(*world_, root_, terrain_material_, tileName(fid, index),
                                       std::move(patch).unwrap(), entry.entity);
    if (!origin_ecef) {
        return Err(std::move(origin_ecef).unwrap_err());
    }
    if (rebuilt) {
        for (const world::Entity site : entry.sites) {
            world_->destroy(site).expect("a tile's sites stay alive");
        }
        entry.sites.clear();
    }
    entry.version = tile.version;
    spawnSites(entry, fid, index, tile, origin_ecef.unwrap());
    return Ok(unit);
}

void PlanetActor::spawnSites(TileEntry &entry, u32 fid, const utils::QuadNodeIndex &index, const TerrainTile &tile,
                             const Eigen::Vector3d &tile_origin_ecef) {
    // `tile.meshes` is keyed by the global cell of the finest grid, `resolutionPower` levels below the leaves,
    // whatever the tile's own lod, so ancestors and leaves place a mesh identically.
    const u32 finest_lod = planet_->lodNum() - 1 + planet_->resolutionPower();
    const f64 tiles = static_cast<f64>(1ULL << finest_lod);
    const f64 span = static_cast<f64>(1ULL << (finest_lod - index.lod));
    const f64 start_u = index.u_idx * span;
    const f64 start_v = index.v_idx * span;
    for (const auto &[cell, metas] : tile.meshes) {
        const f32 height = sampleTileHeight(tile.height_map, (cell.first + 0.5 - start_u) / span,
                                            (cell.second + 0.5 - start_v) / span);
        const Eigen::Vector2d point = terrainCellCenter(cell.first, cell.second, tiles);
        const Eigen::Vector3d up = planet_->cubeFaceToXYZ<f64>(fid, point.x(), point.y()).normalized();
        const Eigen::Matrix3d enu = GlobalPosition::getENUBasisFromDirection(up);
        for (const MeshMetaData &meta : metas) {
            const SiteMesh *site = siteMesh(meta.label);
            if (site == nullptr) {
                continue;
            }
            // Assets stand on +y and face +z (glTF); a site faces its yaw, counterclockwise from east.
            // In f32, cos and sin are a unit pair only to f32 rounding, too loose for a rotation.
            const f64 yaw = meta.yaw;
            const Eigen::Vector3d heading = (std::cos(yaw) * enu.col(0)) + (std::sin(yaw) * enu.col(1));
            Eigen::Matrix3d axes;
            axes << up.cross(heading), up, heading;
            const f64 scale = site->base_scale * std::max(0.01F, meta.size_scale);
            const auto tile_from_site =
                utils::VectorScaleTransform<f64, 3>::from(
                    utils::Rotation<f64, 3>::from(axes).expect("a site's axes are orthonormal"),
                    Eigen::Vector3d::Constant(scale), (up * (planet_->radius() + height)) - tile_origin_ecef)
                    .expect("a site's pose is finite");
            const world::Entity entity = spawnPart(*world_, meta.label, entry.entity, tile_from_site);
            vernon::spawn(*world_, *site->prefab, site->resources, entity).expect("a loaded site asset spawns");
            entry.sites.push_back(entity);
        }
    }
}

const PlanetActor::SiteMesh *PlanetActor::siteMesh(const std::string &label) {
    if (label.empty()) {
        return nullptr;
    }
    const std::string path =
        vernon_base_dir + "applications/robot/assets/props/meshes/product/" + terrainMeshFileName(label);
    const auto [found, inserted] = site_meshes_.try_emplace(path);
    if (inserted) {
        auto site = loadSiteMesh(path, label);
        if (!site) {
            VLogging.getLogger("Planet").VError("cannot load {}: {}", path, site.unwrap_err());
            return nullptr;
        }
        found->second = std::move(site).unwrap();
    }
    return found->second ? &*found->second : nullptr;
}

Result<PlanetActor::SiteMesh, std::string> PlanetActor::loadSiteMesh(const std::string &path,
                                                                     const std::string &label) {
    auto prefab = importModel(path);
    if (!prefab) {
        return Err(std::move(prefab).unwrap_err());
    }
    auto bounds = restBounds(*prefab.unwrap());
    if (!bounds) {
        return Err(std::move(bounds).unwrap_err());
    }
    auto resources = spawnResources(*world_, *prefab.unwrap(), root_);
    if (!resources) {
        return Err(std::move(resources).unwrap_err());
    }
    const geometry::AxisAlignedBound3f &box = bounds.unwrap();
    return Ok(
        SiteMesh{prefab.unwrap(), std::move(resources).unwrap(),
                 terrainMeshBaseScale(label, !box.valid() ? Eigen::Vector3f::Zero() : Eigen::Vector3f(box.sizes()))});
}

} // namespace vernon
