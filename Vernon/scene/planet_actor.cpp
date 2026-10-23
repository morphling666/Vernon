#include "scene/planet_actor.h"

#include "env.h"
#include "geometry/common/bound.hpp"
#include "logger/logger.h"
#include "scene/gltf_adaptor.h"
#include "scene/render_records.h"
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

constexpr f32 min_skirt_depth = 5.0F;

/// The height at tile uv (u, v) in [0, 1]^2 of per-cell `heights`, indexed (u, v): bilinear between cell centers and
/// clamped to the edge cells, as a linear clamp-to-edge texture fetch would.
f32 sampleTileHeight(const Eigen::MatrixXf &heights, f64 u, f64 v) {
    const auto axis = [](f64 coordinate, Eigen::Index cells) {
        const f64 texel = std::clamp((coordinate * static_cast<f64>(cells)) - 0.5, 0.0, static_cast<f64>(cells - 1));
        const auto first = static_cast<Eigen::Index>(std::floor(texel));
        return std::tuple{first, std::min<Eigen::Index>(first + 1, cells - 1), texel - static_cast<f64>(first)};
    };
    const auto [u0, u1, s] = axis(u, heights.rows());
    const auto [v0, v1, t] = axis(v, heights.cols());
    const f64 near = ((1.0 - s) * heights(u0, v0)) + (s * heights(u1, v0));
    const f64 far = ((1.0 - s) * heights(u0, v1)) + (s * heights(u1, v1));
    return static_cast<f32>(((1.0 - t) * near) + (t * far));
}

/// The face point (a, b) of the center of cell (u, v) on a face of `tiles` cells per side.
Eigen::Vector2d cellCenter(f64 u, f64 v, f64 tiles) {
    return {(((u + 0.5) / tiles) * 2.0) - 1.0, (((v + 0.5) / tiles) * 2.0) - 1.0};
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
    const Eigen::MatrixXf &cells = tile.height_map;
    const auto resolution = static_cast<u32>(cells.rows());
    if (resolution == 0 || cells.cols() != cells.rows() || tile.layer_weight.rows() != terrain_layer_num ||
        tile.layer_weight.cols() != cells.size()) {
        return Err(tileName(fid, index) + " lacks a square height map with a weight column per cell");
    }
    render::TerrainPatch patch;
    const Eigen::Vector3d normal = planet.cubeFaceToXYZ<f64>(fid, 0.0, 0.0);
    patch.face.col(0) = planet.cubeFaceToXYZ<f64>(fid, 1.0, 0.0) - normal;
    patch.face.col(1) = planet.cubeFaceToXYZ<f64>(fid, 0.0, 1.0) - normal;
    patch.face.col(2) = normal;
    const f64 tiles = static_cast<f64>(1ULL << index.lod);
    patch.center = cellCenter(index.u_idx, index.v_idx, tiles);
    patch.extent = 2.0 / tiles;
    patch.radius = planet.radius();
    patch.resolution = resolution;
    const f64 side = resolution;
    patch.heights.reserve(static_cast<usize>(resolution + 1) * (resolution + 1));
    for (u32 row = 0; row <= resolution; ++row) {
        for (u32 column = 0; column <= resolution; ++column) {
            patch.heights.push_back(sampleTileHeight(cells, column / side, row / side));
        }
    }
    const auto weight = [&](TerrainLayerKind kind, Eigen::Index cell) {
        return tile.layer_weight(static_cast<Eigen::Index>(kind), cell);
    };
    patch.layer_weights.resize(cells.size());
    for (Eigen::Index cell = 0; cell < cells.size(); ++cell) {
        patch.layer_weights[cell] = {weight(TerrainLayerKind::Pavement, cell), weight(TerrainLayerKind::Grass, cell),
                                     weight(TerrainLayerKind::Sand, cell), weight(TerrainLayerKind::Water, cell)};
    }
    patch.skirt_depth = std::max(cells.maxCoeff() - cells.minCoeff(), min_skirt_depth);
    return Ok(std::move(patch));
}

Result<TerrainCamera, std::string> terrainCamera(const Camera &camera, std::array<u32, 2> extent) {
    const auto rigid = transformAs<Rigid>(camera.worldFromCamera());
    if (!rigid) {
        return Err("camera " + world::describe(camera.entity()) + " is not placed rigidly");
    }
    const CameraLens &optics = camera.lens();
    return Ok(TerrainCamera{rigid->get(), optics.vertical_fov, optics.z_near, optics.z_far, static_cast<f64>(extent[0]),
                            static_cast<f64>(extent[1])});
}

PlanetActor::PlanetActor(Planet *planet, world::World *world, MaterialRef terrain_material)
    : planet_(planet), world_(world), root_(spawnPart(*world_, "planet", {}, Rigid{})) {
    if (terrain_material != nullptr) {
        terrain_material_ = Material::spawn(*world_, "terrain material", root_, std::move(terrain_material))
                                .expect("the planet root is alive")
                                .entity();
    }
}

PlanetActor::~PlanetActor() { world_->destroy(root_).expect("the planet root stays alive"); }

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
        world_->set(root_, ParentFromLocal{{}, std::move(anchor_from_planet).unwrap()})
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
    const auto shared = std::make_shared<const render::TerrainPatch>(std::move(patch).unwrap());
    auto geometry = render::makeGeometry(render::terrainGeometry(shared));
    if (!geometry) {
        return Err(tileName(fid, index) + ": " + geometry.unwrap_err());
    }
    const Eigen::Vector3d origin_ecef = render::terrainPatchOrigin(*shared);
    const Rigid planet_from_tile = Rigid::from({}, origin_ecef).expect("a patch origin is finite");
    if (entry.entity.valid()) {
        const world::Entity mesh = world_->get<MeshRenderer>(entry.entity).expect("a tile draws its patch").get().mesh;
        Mesh::cast(*world_, mesh)
            .expect("a tile owns its patch")
            .set(std::move(geometry).unwrap())
            .expect("a patch stays static");
        world_->set(entry.entity, ParentFromLocal{root_, planet_from_tile}).expect("a tile takes its transform");
        for (const world::Entity site : entry.sites) {
            world_->destroy(site).expect("a tile's sites stay alive");
        }
        entry.sites.clear();
    } else {
        entry.entity = spawnPart(*world_, tileName(fid, index), root_, planet_from_tile);
        const Mesh mesh = Mesh::spawn(*world_, tileName(fid, index), entry.entity, std::move(geometry).unwrap())
                              .expect("a new tile is alive");
        MeshRenderer renderer{mesh.entity(), {}};
        if (terrain_material_.valid()) {
            renderer.materials.emplace(0, terrain_material_);
        }
        world_->set(entry.entity, std::move(renderer)).expect("a tile takes its renderer");
    }
    entry.version = tile.version;
    spawnSites(entry, fid, index, tile, origin_ecef);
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
        const Eigen::Vector2d point = cellCenter(cell.first, cell.second, tiles);
        const Eigen::Vector3d up = planet_->cubeFaceToXYZ<f64>(fid, point.x(), point.y()).normalized();
        const Eigen::Matrix3d enu = GlobalPosition::getENUBasisFromDirection(up);
        for (const MeshMetaData &meta : metas) {
            const SiteMesh *site = siteMesh(meta.label);
            if (site == nullptr) {
                continue;
            }
            // Assets stand on +y and face +z (glTF); a site faces its yaw, counterclockwise from east.
            const Eigen::Vector3d heading = (std::cos(meta.yaw) * enu.col(0)) + (std::sin(meta.yaw) * enu.col(1));
            Eigen::Matrix3d axes;
            axes << up.cross(heading), up, heading;
            const f64 scale = site->base_scale * std::max(0.01F, meta.size_scale);
            const auto tile_from_site =
                utils::VectorScaleTransform<f64, 3>::from(
                    utils::Rotation<f64, 3>::from(axes).expect("a site's axes are orthonormal"),
                    Eigen::Vector3d::Constant(scale), (up * (planet_->radius() + height)) - tile_origin_ecef)
                    .expect("a site's pose is finite");
            const world::Entity entity = spawnPart(*world_, meta.label, entry.entity, tile_from_site);
            vernon::spawn(*world_, site->scene, site->resources, entity).expect("a loaded site asset spawns");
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
        auto imported =
            GLTFParser::parse(path).and_then([](const GLTFData &data) { return GLTFImporter(data).import(); });
        if (!imported) {
            VLogging.getLogger("Planet").VError("cannot load {}: {}", path, imported.unwrap_err());
            return nullptr;
        }
        SiteMesh site{std::move(imported).unwrap(), {}, 1.0F};
        auto resources = spawnResources(*world_, site.scene, root_);
        if (!resources) {
            VLogging.getLogger("Planet").VError("cannot load {}: {}", path, resources.unwrap_err());
            return nullptr;
        }
        site.resources = std::move(resources).unwrap();
        Eigen::AlignedBox3f bounds;
        for (usize index = 0; index < site.scene.nodes.size(); ++index) {
            const Eigen::Matrix4f transform = utils::matrix(site.scene.rootFromLocal(index)).cast<f32>();
            for (const ImportedRenderer &renderer : site.scene.nodes[index].renderers) {
                const Eigen::AlignedBox3f local = site.scene.meshes[renderer.mesh].geometry.bounds;
                if (!local.isEmpty()) {
                    const geometry::AxisAlignedBound3f node_bounds =
                        geometry::AxisAlignedBound3f(local.min(), local.max()).getTransformed(transform);
                    bounds.extend(node_bounds.minVertex());
                    bounds.extend(node_bounds.maxVertex());
                }
            }
        }
        site.base_scale =
            terrainMeshBaseScale(label, bounds.isEmpty() ? Eigen::Vector3f::Zero() : Eigen::Vector3f(bounds.sizes()));
        found->second = std::move(site);
    }
    return found->second ? &*found->second : nullptr;
}

} // namespace vernon
