#include "scene/planet_actor.h"

#include "asset/asset_service.h"
#include "env.h"
#include "logger/logger.h"
#include "render/material/asset/surface_material.h"
#include "scene/building_mesh.h"
#include "scene/mesh_build.h"
#include "scene/model_asset_providers.h"
#include "scene/render_components.h"
#include "scene/render_records.h"
#include "scene/terrain_tiles.h"
#include "scene/transform_hierarchy.h"
#include "utils/format.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <tuple>
#include <unordered_set>

namespace vernon {

namespace {

using Rigid = utils::RigidTransform<f64, 3>;

/// The mesh a placement label draws, under applications/robot/assets/props/meshes. The labels are the baked tiles'
/// vocabulary, so a new mesh replaces a label's file here rather than the label itself.
struct TerrainMeshAssetSpec {
    const char *file_name;
    /// The source's largest extent is scaled to this; 0 keeps a mesh authored in meters, as the kit's are
    /// (applications/robot/props_kit).
    f32 standard_extent_m;
    /// sRGB base colors for the model's `leaves` node, which a kit tree tints with its material's base color (its
    /// first entry is the model's own, trees.py's tint); each site draws one, picked from its place, and repeating
    /// one weights it. Empty keeps the model's.
    std::vector<Eigen::Vector3f> leaf_tints;
};

const std::vector<Eigen::Vector3f> &broadleafTints() {
    static const std::vector<Eigen::Vector3f> tints = {
        {0.70F, 0.92F, 0.38F}, {0.70F, 0.92F, 0.38F}, {0.52F, 0.80F, 0.36F},
        {0.84F, 0.94F, 0.36F}, {1.0F, 0.68F, 0.26F},
    };
    return tints;
}

const std::vector<Eigen::Vector3f> &conifersTints() {
    static const std::vector<Eigen::Vector3f> tints = {
        {0.42F, 0.74F, 0.50F},
        {0.42F, 0.74F, 0.50F},
        {0.36F, 0.66F, 0.58F},
        {0.50F, 0.76F, 0.44F},
    };
    return tints;
}

const TerrainMeshAssetSpec *terrainMeshAssetSpec(const std::string &label) {
    static const std::unordered_map<std::string, TerrainMeshAssetSpec> specs = {
        {"building", {"product/simple_cottage.glb", 12.0F}},
        {"house", {"product/simple_cottage.glb", 12.0F}},
        {"tree", {"kit/tree_round.glb", 0.0F, broadleafTints()}},
        {"plant", {"kit/grass_tuft_a.glb", 0.0F}},
        {"tree_large_round_a", {"kit/tree_round.glb", 0.0F, broadleafTints()}},
        {"tree_large_pine_b", {"kit/tree_pine.glb", 0.0F, conifersTints()}},
        {"tree_small_sapling_c", {"kit/tree_sapling.glb", 0.0F, broadleafTints()}},
        {"rock_small_a", {"kit/rock_small.glb", 0.0F}},
        {"rock_medium_b", {"kit/rock_medium.glb", 0.0F}},
        {"rock_stack_c", {"kit/rock_stack.glb", 0.0F}},
        {"flower_red_single", {"kit/flower_red.glb", 0.0F}},
        {"flower_yellow_single", {"kit/flower_yellow.glb", 0.0F}},
        {"flower_blue_single", {"kit/flower_blue.glb", 0.0F}},
        {"grass_patch_a", {"kit/grass_tuft_a.glb", 0.0F}},
        {"grass_patch_b", {"kit/grass_tuft_b.glb", 0.0F}},
        {"grass_card_a", {"kit/grass_card_a.glb", 0.0F}},
        {"grass_card_b", {"kit/grass_card_b.glb", 0.0F}},
        {"grass_tall", {"kit/grass_tall.glb", 0.0F}},
        {"flower_card_red", {"kit/flower_card_red.glb", 0.0F}},
        {"flower_card_yellow", {"kit/flower_card_yellow.glb", 0.0F}},
        {"flower_card_blue", {"kit/flower_card_blue.glb", 0.0F}},
        {"wooden_bench", {"kit/bench.glb", 0.0F}},
        {"lamp_round_top", {"kit/lamp.glb", 0.0F}},
        {"wooden_direction_sign", {"kit/signpost.glb", 0.0F}},
        {"low_fence_segment", {"kit/fence.glb", 0.0F}},
        {"hedge_segment", {"kit/hedge.glb", 0.0F}},
        {"reeds_cluster", {"kit/reeds.glb", 0.0F}},
        {"creature_nest", {"kit/nest.glb", 0.0F}},
        {"cubit_center", {"product/cubit_center.glb", 16.0F}},
        {"mart", {"product/mart.glb", 12.0F}},
        {"friendly_ruin_arch", {"kit/ruin_arch.glb", 0.0F}},
        {"glow_crystal_cluster", {"kit/crystal_cluster.glb", 0.0F}},
        {"small_portal_stone", {"kit/portal_stone.glb", 0.0F}},
        {"house_sill", {"kit/house_sill.glb", 0.0F}},
        {"house_flower_box_red", {"kit/house_flower_box_red.glb", 0.0F}},
        {"house_flower_box_yellow", {"kit/house_flower_box_yellow.glb", 0.0F}},
        {"house_flower_box_blue", {"kit/house_flower_box_blue.glb", 0.0F}},
        {"house_shutter", {"kit/house_shutter.glb", 0.0F}},
        {"house_canopy", {"kit/house_canopy.glb", 0.0F}},
        {"house_porch", {"kit/house_porch.glb", 0.0F}},
        {"house_downpipe", {"kit/house_downpipe.glb", 0.0F}},
        {"house_downpipe_head", {"kit/house_downpipe_head.glb", 0.0F}},
        {"house_downpipe_shoe", {"kit/house_downpipe_shoe.glb", 0.0F}},
        {"lot_fence", {"kit/lot_fence.glb", 0.0F}},
        {"lot_fence_post", {"kit/lot_fence_post.glb", 0.0F}},
        {std::string(road_railing_label), {"kit/bridge_railing.glb", 0.0F}},
        {"lot_gate", {"kit/lot_gate.glb", 0.0F}},
        {"lot_hedge", {"kit/lot_hedge.glb", 0.0F}},
        {"lot_shrub", {"kit/lot_shrub.glb", 0.0F}},
        {"lot_stone", {"kit/lot_stone.glb", 0.0F}},
        {"lot_flower_bed_warm", {"kit/lot_flower_bed_warm.glb", 0.0F}},
        {"lot_flower_bed_cool", {"kit/lot_flower_bed_cool.glb", 0.0F}},
        {"lot_mailbox", {"kit/lot_mailbox.glb", 0.0F}},
        {"lot_bins", {"kit/lot_bins.glb", 0.0F}},
        {"lot_tree", {"kit/tree_round.glb", 0.0F}},
    };
    const auto iter = specs.find(label);
    return iter != specs.end() ? &iter->second : nullptr;
}

std::string terrainMeshFileName(const std::string &label) {
    const auto *spec = terrainMeshAssetSpec(label);
    if (spec != nullptr) {
        return spec->file_name;
    }
    return "product/" + label + ".glb";
}

f32 terrainMeshBaseScale(const std::string &label, const Eigen::Vector3f &aabb_size) {
    constexpr f32 k_min_source_extent_m = 1e-4F;
    const auto *spec = terrainMeshAssetSpec(label);
    if (spec == nullptr || spec->standard_extent_m == 0.0F) {
        return 1.0F;
    }
    const f32 source_extent = aabb_size.maxCoeff();
    if (source_extent <= k_min_source_extent_m) {
        return 1.0F;
    }
    return spec->standard_extent_m / source_extent;
}

f32 srgbToLinear(f32 c) { return c <= 0.04045F ? c / 12.92F : std::pow((c + 0.055F) / 1.055F, 2.4F); }

/// A module's tint quantized to 8 bits a channel, so buildings of one color scheme share an instanced prefab.
constexpr u32 no_tint = 0xffffffffU;
u32 packTint(const Option<Eigen::Vector3f> &tint) {
    if (!tint) {
        return no_tint;
    }
    const auto channel = [](f32 c) { return static_cast<u32>(std::lround(std::clamp(c, 0.0F, 1.0F) * 255.0F)); };
    return (channel(tint->x()) << 16U) | (channel(tint->y()) << 8U) | channel(tint->z());
}
Eigen::Vector3f unpackTint(u32 tint) {
    return {static_cast<f32>((tint >> 16U) & 0xffU) / 255.0F, static_cast<f32>((tint >> 8U) & 0xffU) / 255.0F,
            static_cast<f32>(tint & 0xffU) / 255.0F};
}

/// Draws the prefab `spawned` placed on `part` once per transform of `part_from_instances`, each a placement of the
/// whole prefab in the part's space.
void instance(world::World &world, world::Entity part, const SpawnedPrefab &spawned,
              const std::vector<SpaceTransform> &part_from_instances) {
    // `spawn` puts each renderer on an entity of its own at its node, so the renderers are what sits on a node.
    std::vector<world::Entity> renderers;
    for (const world::Entity node : spawned.nodes) {
        for (const world::Entity placed : world.sources<ParentFromLocal>(node)) {
            if (world.has<MeshRenderer>(placed)) {
                renderers.push_back(placed);
            }
        }
    }
    for (const world::Entity renderer : renderers) {
        // Instances are relative to the renderer, which the prefab's nodes may place off the part.
        SpaceTransform part_from_renderer = Rigid{};
        for (world::Entity at = renderer; at != part;) {
            const auto local = world.get<ParentFromLocal>(at);
            if (!local || !local->get().parent.valid()) {
                break;
            }
            part_from_renderer = compose(local->get().transform, part_from_renderer);
            at = local->get().parent;
        }
        const SpaceTransform renderer_from_part = inverse(part_from_renderer);
        MeshInstances instances;
        instances.transforms.reserve(part_from_instances.size());
        for (const SpaceTransform &placed : part_from_instances) {
            instances.transforms.push_back(compose(renderer_from_part, compose(placed, part_from_renderer)));
        }
        world.set(renderer, std::move(instances)).expect("a spawned renderer is alive");
    }
}

/// A hash of a site's place, the same wherever and whenever its tile is drawn, so a site keeps its variant.
u64 siteVariant(const std::pair<u32, u32> &cell, usize index) {
    u64 hash = (static_cast<u64>(cell.first) << 32U) ^ cell.second ^ (static_cast<u64>(index) * 0x9e3779b97f4a7c15ULL);
    hash = (hash ^ (hash >> 30U)) * 0xbf58476d1ce4e5b9ULL;
    hash = (hash ^ (hash >> 27U)) * 0x94d049bb133111ebULL;
    return hash ^ (hash >> 31U);
}

/// A clump mesh of the ground cover (applications/robot/props_kit/grass.py) and the range of its scales.
struct CoverMesh {
    const char *label;
    f64 scale_min;
    f64 scale_max;
};
enum CoverKind : u8 { LawnShort = 0, LawnLong = 1, Tall = 2, FlowerRed = 3, FlowerYellow = 4, FlowerBlue = 5 };
/// Ground cover is drawn in tiers, each its own chunks within its own radius: the lawn from the grass layer, and what
/// spawn fields grow, tall grass where monsters appear and meadow flowers, which are seen from farther, their
/// materials (materials/encounter_grass, materials/meadow) fading out farther.
enum CoverTier : u32 { LawnTier = 0, TallTier = 1 };
constexpr u32 cover_tier_count = 2;
/// The radius tall grass grows within, past where materials/encounter_grass has faded it out by half a chunk diagonal.
constexpr f64 tall_radius = 115.0;
constexpr std::array<CoverMesh, 6> cover_meshes{{{"grass_card_a", 0.8, 1.25},
                                                 {"grass_card_b", 0.8, 1.2},
                                                 {"grass_tall", 0.8, 1.2},
                                                 {"flower_card_red", 0.8, 1.2},
                                                 {"flower_card_yellow", 0.8, 1.2},
                                                 {"flower_card_blue", 0.8, 1.2}}};
/// The clump mesh a vegetation spawn field's label grows as (applications/robot/game_runtime.py's MeadowPolicy);
/// labels missing here grow nothing.
constexpr std::array<std::pair<const char *, CoverKind>, 3> vegetation_covers{
    {{"flower_red", FlowerRed}, {"flower_yellow", FlowerYellow}, {"flower_blue", FlowerBlue}}};
constexpr const char *vegetation_category = "vegetation";
/// The share of the lawn a meadow's heart clears for its flowers.
constexpr f64 meadow_thinning = 0.7;
/// Lawn clumps per square meter of ground whose grass weight is full, before the patch noise thins it.
constexpr f64 cover_density = 2.5;
/// Tall grass clumps per square meter inside an encounter area, which replace the lawn there.
constexpr f64 tall_density = 2.0;
/// Spawn fields of this category are where monsters appear, and grow tall grass, as encounter grass in the monster
/// games marks them.
constexpr const char *encounter_category = "monster";
/// Meters over which an encounter area's tall grass thins out at its rim.
constexpr f64 tall_rim = 2.5;
/// The server shapes the grass weight into clearings and lush pockets (layer_weights.py's vegetation noise), which
/// the lawn follows: it thickens from `cover_min_weight` to full at `lawn_full_weight`, grows longer toward
/// `lush_weight`, and wildflowers sprinkle the pockets from `wild_weight` up, `wild_density` per square meter at 255.
constexpr f64 lawn_full_weight = 200.0;
constexpr f64 lush_weight = 250.0;
constexpr f64 wild_weight = 232.0;
constexpr f64 wild_density = 1.0;
/// Meters across the squares a wildflower pocket takes its dominant color from, so a pocket reads as one splash.
constexpr f64 wild_color_scale = 10.0;
constexpr f64 wild_dominance = 0.75;
/// Cells whose pavement, sand and water weights sum to this or more grow no tall grass, so encounter areas stop at
/// roads and shores.
constexpr u32 tall_blocked_weight = 128;
/// A leaf tile's ground cover is drawn in this many chunks per side, about 19 m on a 150 m tile, so the cover around
/// the eye is a few dozen chunks.
constexpr u32 cover_chunks_per_side = 8;
/// Cells whose grass weight is below this grow no clumps, so paths and field edges stay clean.
constexpr u8 cover_min_weight = 96;

/// SplitMix64's finalizer: the generator of a cell's clumps, seeded by the cell, so a chunk grows the same grass every
/// time it is drawn.
u64 mix64(u64 state) {
    state = (state ^ (state >> 30U)) * 0xbf58476d1ce4e5b9ULL;
    state = (state ^ (state >> 27U)) * 0x94d049bb133111ebULL;
    return state ^ (state >> 31U);
}

f64 smoothstep(f64 edge0, f64 edge1, f64 x) {
    const f64 t = std::clamp((x - edge0) / (edge1 - edge0), 0.0, 1.0);
    return t * t * (3.0 - (2.0 * t));
}

/// Value noise in [0, 1] with lattice points one unit apart, smoothly interpolated; `seed` picks an independent field.
f64 valueNoise(u64 seed, f64 x, f64 y) {
    const f64 fx = std::floor(x);
    const f64 fy = std::floor(y);
    const auto lattice = [seed](f64 ix, f64 iy) {
        const u64 hash = mix64(
            seed ^ mix64(static_cast<u64>(static_cast<i64>(ix)) ^ (static_cast<u64>(static_cast<i64>(iy)) << 32U)));
        return static_cast<f64>(hash >> 11U) * 0x1.0p-53;
    };
    const f64 sx = smoothstep(0.0, 1.0, x - fx);
    const f64 sy = smoothstep(0.0, 1.0, y - fy);
    const f64 bottom = lattice(fx, fy) + (sx * (lattice(fx + 1.0, fy) - lattice(fx, fy)));
    const f64 top = lattice(fx, fy + 1.0) + (sx * (lattice(fx + 1.0, fy + 1.0) - lattice(fx, fy + 1.0)));
    return bottom + (sy * (top - bottom));
}

/// A spawn field's area in a tile grid's global cells, as VirtualPlanet's spawn region sampler reads its points: the
/// disc of its radius around a single point, otherwise the band of that radius along the polyline through them, which
/// closes when the last point repeats the first. A loop's band does not fill its interior.
struct FieldArea {
    std::vector<Eigen::Vector2d> points;
    f64 radius{};
    Eigen::AlignedBox2d bounds;
    /// An encounter area grows tall grass; otherwise a meadow grows the clump meshes `weights` picks, as shares
    /// summing to 1, `density` of them per square meter at its heart.
    bool encounter{};
    std::array<f64, cover_meshes.size()> weights{};
    f64 density{};

    f64 distance(const Eigen::Vector2d &at) const {
        if (points.size() == 1) {
            return (at - points.front()).norm();
        }
        f64 nearest = std::numeric_limits<f64>::infinity();
        for (usize i = 0; i + 1 < points.size(); ++i) {
            const Eigen::Vector2d segment = points[i + 1] - points[i];
            const f64 length2 = segment.squaredNorm();
            const f64 t = length2 > 0.0 ? std::clamp((at - points[i]).dot(segment) / length2, 0.0, 1.0) : 0.0;
            nearest = std::min(nearest, (at - (points[i] + (t * segment))).norm());
        }
        return nearest;
    }
};

/// The encounter areas and meadows of the spawn fields reaching leaf tile `tile` of face `fid`, whose cells are
/// `cell_side` meters, in its grid's global cells. Fields load through `cache`, which keeps a field that does not load
/// as none.
std::vector<FieldArea> fieldAreas(const Planet &planet,
                                  std::unordered_map<SpawnFieldId, Option<SpawnFieldMetaData>> &cache, u32 fid,
                                  const TerrainTile &tile, f64 cell_side) {
    const auto resolution = static_cast<f64>(tile.height_map.rows());
    // Field points are cells of the finest grid, `finest` of them across one of the tile's.
    const f64 finest = static_cast<f64>(1ULL << planet.resolutionPower()) / resolution;
    std::vector<FieldArea> areas;
    for (const SpawnFieldId id : tile.field_ids) {
        auto [found, inserted] = cache.try_emplace(id);
        if (inserted) {
            SpawnFieldMetaData field;
            if (planet.loadSpawnField(id, field)) {
                found->second = std::move(field);
            }
        }
        if (!found->second) {
            continue;
        }
        const SpawnFieldMetaData &field = *found->second;
        FieldArea area;
        area.encounter = field.category == encounter_category;
        if (!area.encounter) {
            if (field.category != vegetation_category) {
                continue;
            }
            f64 total = 0.0;
            for (const SpawnTypeMetaData &type : field.spawn_types) {
                for (const auto &[label, kind] : vegetation_covers) {
                    if (type.label == label && type.weight > 0.0F) {
                        area.weights[kind] += type.weight;
                        total += type.weight;
                    }
                }
            }
            if (total == 0.0 || field.density <= 0.0F) {
                continue;
            }
            for (f64 &weight : area.weights) {
                weight /= total;
            }
            area.density = field.density;
        }
        area.radius = field.radius_m / cell_side;
        for (const SpawnFieldPoint &point : field.points) {
            if (point.fid != fid) {
                continue;
            }
            const Eigen::Vector2d at(((point.u + 0.5) / finest) - 0.5, ((point.v + 0.5) / finest) - 0.5);
            area.points.push_back(at);
            area.bounds.extend(at - Eigen::Vector2d::Constant(area.radius));
            area.bounds.extend(at + Eigen::Vector2d::Constant(area.radius));
        }
        if (!area.points.empty()) {
            areas.push_back(std::move(area));
        }
    }
    return areas;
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

Result<f64, std::string> PlanetActor::surfaceHeight(f64 east, f64 north, f64 below) const {
    auto ground = groundHeight(east, north);
    if (!ground) {
        return ground;
    }
    f64 best = ground.unwrap();
    // Decks span tens of meters, over which the sphere falls by millimeters, so they are flat in the anchor's frame.
    const Eigen::Matrix3d local_from_planet = enu_basis_.transpose();
    for (const auto &[key, entry] : tiles_) {
        for (const RoadDeckTriangle &triangle : entry.decks) {
            std::array<Eigen::Vector3d, 3> local;
            for (usize k = 0; k < 3; ++k) {
                local[k] = local_from_planet * (triangle[k] - anchor_ecef_);
            }
            const Eigen::Vector2d a = local[0].head<2>();
            const Eigen::Vector2d ab = local[1].head<2>() - a;
            const Eigen::Vector2d ac = local[2].head<2>() - a;
            const Eigen::Vector2d ap = Eigen::Vector2d(east, north) - a;
            const f64 det = (ab.x() * ac.y()) - (ab.y() * ac.x());
            if (std::abs(det) < 1e-12) {
                continue;
            }
            const f64 s = ((ap.x() * ac.y()) - (ap.y() * ac.x())) / det;
            const f64 t = ((ab.x() * ap.y()) - (ab.y() * ap.x())) / det;
            if (s < 0.0 || t < 0.0 || s + t > 1.0) {
                continue;
            }
            const f64 height = local[0].z() + (s * (local[1].z() - local[0].z())) + (t * (local[2].z() - local[0].z()));
            if (height <= below && height > best) {
                best = height;
            }
        }
    }
    return Ok(best);
}

Result<Unit, std::string> PlanetActor::update(const GlobalPosition &anchor, const TerrainCamera &camera) {
    std::unordered_map<u32, std::vector<TerrainTileId>> selected;
    planet_->regionSelection(
        calculateTerrainCameraParam(camera, anchorEcef(anchor, planet_->radius()), anchor.getENUBasis()), selected);
    return draw(anchor, selected, camera.anchor_from_camera.translation());
}

Result<Unit, std::string> PlanetActor::update(const GlobalPosition &anchor, const TileSelection &tiles) {
    std::unordered_map<u32, std::vector<TerrainTileId>> selected;
    for (const auto &[fid, index] : tiles) {
        selected[fid].push_back(planet_->getTileFlattenId(fid, index));
    }
    return draw(anchor, selected, Eigen::Vector3d::Zero());
}

Result<Unit, std::string> PlanetActor::draw(const GlobalPosition &anchor,
                                            const std::unordered_map<u32, std::vector<TerrainTileId>> &selected,
                                            const Eigen::Vector3d &eye) {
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
        const TerrainTile &resident = planet_->loadTile(fid, index);
        const auto [found, inserted] = tiles_.try_emplace(key);
        TileEntry &entry = found->second;
        if (inserted || entry.version != resident.version) {
            // Sites sample the leaves' heights, and loading a leaf can evict this tile from the planet's cache, so the
            // tile is built from a copy.
            const TerrainTile tile = resident;
            auto built = buildTile(entry, fid, index, tile);
            if (!built) {
                if (inserted) {
                    tiles_.erase(found);
                }
                return built;
            }
        }
    }
    updateGroundCover(eye);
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
        entry.decks.clear();
        // The new heights and weights grow other grass; the next ground cover update respawns it.
        destroyCover(entry);
    }
    entry.origin_ecef = origin_ecef.unwrap();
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
    ModuleInstances modules;
    std::vector<const std::string *> roads;
    for (const auto &[cell, metas] : tile.meshes) {
        const f32 height = sampleTileHeight(tile.height_map, (cell.first + 0.5 - start_u) / span,
                                            (cell.second + 0.5 - start_v) / span);
        const Eigen::Vector2d point = terrainCellCenter(cell.first, cell.second, tiles);
        const Eigen::Vector3d up = planet_->cubeFaceToXYZ<f64>(fid, point.x(), point.y()).normalized();
        const Eigen::Matrix3d enu = GlobalPosition::getENUBasisFromDirection(up);
        for (usize i = 0; i < metas.size(); ++i) {
            const MeshMetaData &meta = metas[i];
            if (meta.payload.archetype == building_archetype) {
                spawnBuilding(entry, cell, meta, up, enu, height, tile_origin_ecef, modules);
                continue;
            }
            if (meta.payload.archetype == road_archetype) {
                roads.push_back(&meta.payload.data);
                continue;
            }
            const SiteMesh *site = siteMesh(meta.label, siteVariant(cell, i));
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
    spawnModules(entry, modules);
    spawnRoads(entry, fid, index, tile, roads);
}

void PlanetActor::spawnRoads(TileEntry &entry, u32 fid, const utils::QuadNodeIndex &index, const TerrainTile &tile,
                             const std::vector<const std::string *> &payloads) {
    const u32 leaf_lod = planet_->lodNum() - 1;
    if (payloads.empty() || index.lod + road_lod_reach < leaf_lod || tile.height_map.size() == 0) {
        return;
    }
    // A road reaching past its tile reads the leaf there, which a coarse tile's patch does not draw: it stays on its
    // own heights, clamped to their edge.
    const auto height = [&](const Eigen::Vector3d &direction) -> f64 {
        const auto [face, u, v] = Planet::mapToTileFractional(direction, index.lod);
        const f64 fu = u - static_cast<f64>(index.u_idx);
        const f64 fv = v - static_cast<f64>(index.v_idx);
        const bool inside = face == fid && fu >= 0.0 && fu <= 1.0 && fv >= 0.0 && fv <= 1.0;
        if (!inside && index.lod == leaf_lod) {
            return planet_->sampleHeight(direction);
        }
        return sampleTileHeight(tile.height_map, std::clamp(fu, 0.0, 1.0), std::clamp(fv, 0.0, 1.0));
    };
    RoadMeshBuilder builder(RoadGround{height, planet_->radius(), entry.origin_ecef});
    for (const std::string *payload : payloads) {
        auto road = decodeRoad(*payload);
        if (!road) {
            VLogging.getLogger("Planet").VError("cannot decode a road of {} bytes: {}", payload->size(),
                                                road.unwrap_err());
            continue;
        }
        builder.add(road.unwrap());
    }
    entry.decks = builder.decks();
    spawnRailings(entry, builder.railings());
    auto mesh = std::move(builder).finish();
    if (!mesh) {
        return;
    }
    auto geometry = buildGeometry(std::move(mesh).unwrap());
    if (!geometry) {
        VLogging.getLogger("Planet").VError("cannot build a tile's road geometry: {}", geometry.unwrap_err());
        return;
    }
    const world::Entity record =
        Mesh::spawn(*world_, "roads", entry.entity, std::move(geometry).unwrap()).expect("a tile is alive").entity();
    const world::Entity entity = spawnPart(*world_, "roads", entry.entity, Rigid{});
    const auto &materials = roadMaterials();
    MeshRenderer renderer{record, {}};
    for (u32 slot = 0; slot < road_slot_count; ++slot) {
        if (materials[slot].valid()) {
            renderer.materials.emplace(slot, materials[slot]);
        }
    }
    world_->set(entity, std::move(renderer)).expect("a new road entity is alive");
    entry.sites.push_back(entity);
    entry.sites.push_back(record);
}

void PlanetActor::spawnRailings(TileEntry &entry, const std::vector<RoadRailing> &railings) {
    if (railings.empty()) {
        return;
    }
    const std::string label(road_railing_label);
    const SiteMesh *site = siteMesh(label, 0);
    if (site == nullptr) {
        return;
    }
    // A run is cut into whole sections stretched along it, so sections meet end to end.
    std::vector<SpaceTransform> transforms;
    for (const RoadRailing &run : railings) {
        const Eigen::Vector3d up = run.up.normalized();
        const Eigen::Vector3d span = run.to - run.from;
        const Eigen::Vector3d flat = span - (up * span.dot(up));
        const f64 length = flat.norm();
        if (length < 1e-3) {
            continue;
        }
        const Eigen::Vector3d along = flat / length;
        Eigen::Matrix3d axes;
        axes << along, up, along.cross(up);
        const f64 sections = std::max(1.0, std::round(length / road_railing_m));
        const f64 stretch = length / (sections * road_railing_m);
        for (f64 k = 0.0; k < sections; k += 1.0) {
            const Eigen::Vector3d middle = run.from + (span * ((k + 0.5) / sections));
            transforms.emplace_back(utils::VectorScaleTransform<f64, 3>::from(
                                        utils::Rotation<f64, 3>::from(axes).expect("a railing's axes are orthonormal"),
                                        Eigen::Vector3d(stretch, 1.0, 1.0), middle)
                                        .expect("a railing's pose is finite"));
        }
    }
    if (transforms.empty()) {
        return;
    }
    const world::Entity part = spawnPart(*world_, label, entry.entity, Rigid{});
    const SpawnedPrefab spawned =
        vernon::spawn(*world_, *site->prefab, site->resources, part).expect("a loaded railing spawns");
    instance(*world_, part, spawned, transforms);
    entry.sites.push_back(part);
}

const std::array<world::Entity, road_slot_count> &PlanetActor::roadMaterials() {
    if (road_materials_[0].valid()) {
        return road_materials_;
    }
    struct Surface {
        f32 roughness;
        /// The texture set under textures/building, a color map and its `_normal` map; none for an untextured slot.
        const char *textures;
    };
    // Slot order is road_mesh.h's.
    const std::array<Surface, road_slot_count> surfaces{
        {{0.92F, "asphalt"}, {0.86F, "paving"}, {0.8F, "stone"}, {0.7F, nullptr}}};
    auto base = asset::AssetService::load<render::material::MaterialInstance>(asset::AssetId("materials/default_lit"));
    if (!base) {
        VLogging.getLogger("Planet").VError("cannot load the road material: {}", base.unwrap_err());
        return road_materials_;
    }
    for (u32 slot = 0; slot < road_slot_count; ++slot) {
        const Surface &surface = surfaces[slot];
        nlohmann::json overrides = nlohmann::json::object();
        overrides["params"] = {{"roughness", surface.roughness}};
        if (surface.textures != nullptr) {
            const std::string set = std::string("textures/building/") + surface.textures;
            overrides["base_color_map"] = set;
            overrides["normal_map"] = set + "_normal";
        }
        auto derived = render::material::deriveContent(*base.unwrap(), overrides);
        if (!derived) {
            VLogging.getLogger("Planet").VError("cannot derive the road material: {}", derived.unwrap_err());
            continue;
        }
        road_materials_[slot] =
            Material::spawn(*world_, std::string("road ") + road_slot_names[slot], root_,
                            std::make_shared<const render::material::MaterialInstance>(std::move(derived).unwrap()))
                .expect("the planet root is alive")
                .entity();
    }
    return road_materials_;
}

void PlanetActor::spawnModules(TileEntry &entry, const ModuleInstances &modules) {
    for (const auto &[key, transforms] : modules) {
        const auto &[module, tint] = key;
        const std::string label = building_module_names[module];
        const SiteMesh *site = tint == no_tint ? siteMesh(label, 0) : paintedSiteMesh(label, tint);
        if (site == nullptr) {
            continue;
        }
        const world::Entity part = spawnPart(*world_, label, entry.entity, Rigid{});
        const SpawnedPrefab spawned =
            vernon::spawn(*world_, *site->prefab, site->resources, part).expect("a loaded kit module spawns");
        instance(*world_, part, spawned, transforms);
        entry.sites.push_back(part);
    }
}

void PlanetActor::spawnBuilding(TileEntry &entry, const std::pair<u32, u32> &cell, const MeshMetaData &meta,
                                const Eigen::Vector3d &up, const Eigen::Matrix3d &enu, f32 height,
                                const Eigen::Vector3d &tile_origin_ecef, ModuleInstances &modules) {
    const f64 yaw = meta.yaw;
    const Eigen::Vector3d heading = (std::cos(yaw) * enu.col(0)) + (std::sin(yaw) * enu.col(1));
    Eigen::Matrix3d axes;
    axes << up.cross(heading), up, heading;
    const Eigen::Vector3d site_ecef = up * (planet_->radius() + height);
    const std::string key = utils::format("{} {} ", cell.first, cell.second) + meta.payload.data;
    const BuildingRecord *record = building(meta.payload.data, site_ecef, axes, height, key);
    if (record == nullptr) {
        return;
    }
    const auto tile_from_site = Rigid::from(utils::Rotation<f64, 3>::from(axes).expect("a site's axes are orthonormal"),
                                            site_ecef - tile_origin_ecef)
                                    .expect("a site's pose is finite");
    for (const BuildingPart &part : record->parts) {
        const auto site_from_module =
            utils::VectorScaleTransform<f64, 3>::from(
                utils::Rotation<f64, 3>::from(part.axes).expect("a module's axes are orthonormal"), part.scale,
                part.position)
                .expect("a module's pose is finite");
        modules[{static_cast<u32>(part.module), packTint(part.tint)}].push_back(
            compose(SpaceTransform(tile_from_site), SpaceTransform(site_from_module)));
    }
    const world::Entity entity = spawnPart(*world_, meta.label, entry.entity, tile_from_site);
    const auto &materials = buildingMaterials();
    MeshRenderer renderer{record->mesh, {}};
    for (u32 slot = 0; slot < building_slot_count; ++slot) {
        if (materials[slot].valid()) {
            renderer.materials.emplace(slot, materials[slot]);
        }
    }
    world_->set(entity, std::move(renderer)).expect("a new building is alive");
    entry.sites.push_back(entity);
}

const PlanetActor::BuildingRecord *PlanetActor::building(const std::string &payload, const Eigen::Vector3d &site_ecef,
                                                         const Eigen::Matrix3d &axes, f32 site_height,
                                                         const std::string &key) {
    const auto [found, inserted] = buildings_.try_emplace(key);
    if (!inserted) {
        return found->second ? &*found->second : nullptr;
    }
    auto decoded = decodeBuilding(payload);
    if (!decoded) {
        VLogging.getLogger("Planet").VError("cannot decode a building: {}", decoded.unwrap_err());
        return nullptr;
    }
    BuildingShape shape = std::move(decoded).unwrap();
    // The ground under the corners, the edges' midpoints and the middle, against the height the site stands at.
    // Ring x runs along the heading and y to its left: the axes' third and first columns.
    f64 low = std::numeric_limits<f64>::infinity();
    f64 high = -low;
    const auto sample = [&](const Eigen::Vector2d &p) {
        const Eigen::Vector3d at = site_ecef + (axes.col(2) * p.x()) + (axes.col(0) * p.y());
        const f64 ground = planet_->sampleHeight(at) - site_height;
        low = std::min(low, ground);
        high = std::max(high, ground);
    };
    sample(Eigen::Vector2d::Zero());
    for (usize i = 0; i < shape.ring.size(); ++i) {
        sample(shape.ring[i]);
        sample(0.5 * (shape.ring[i] + shape.ring[(i + 1) % shape.ring.size()]));
    }
    shape.ground_min = low;
    shape.ground_max = high;
    auto model = buildingModel(shape);
    if (!model) {
        VLogging.getLogger("Planet").VError("cannot grow a building: {}", model.unwrap_err());
        return nullptr;
    }
    BuildingModel grown = std::move(model).unwrap();
    // Site-frame x is the axes' first column and z their third; a part's height is the second.
    for (BuildingPart &part : grown.parts) {
        if (!part.ground_reach) {
            continue;
        }
        f64 ground = std::numeric_limits<f64>::infinity();
        for (const f64 side : {-1.0, 0.0, 1.0}) {
            const Eigen::Vector3d p = part.position + (part.axes.col(0) * (side * *part.ground_reach));
            const Eigen::Vector3d at = site_ecef + (axes.col(0) * p.x()) + (axes.col(2) * p.z());
            ground = std::min(ground, planet_->sampleHeight(at) - site_height);
        }
        part.position.y() += ground;
    }
    auto geometry = buildGeometry(std::move(grown.mesh));
    if (!geometry) {
        VLogging.getLogger("Planet").VError("cannot build a building's geometry: {}", geometry.unwrap_err());
        return nullptr;
    }
    found->second = BuildingRecord{Mesh::spawn(*world_, "building", root_, std::move(geometry).unwrap())
                                       .expect("the planet root is alive")
                                       .entity(),
                                   std::move(grown.parts)};
    return &*found->second;
}

const std::array<world::Entity, building_slot_count> &PlanetActor::buildingMaterials() {
    if (building_materials_[0].valid()) {
        return building_materials_;
    }
    struct Surface {
        const char *base;
        f32 roughness;
        /// The texture set under textures/building, a color map and its `_normal` map; none for an untextured slot.
        const char *textures;
    };
    // Plaster, stone and roofs read matte; glass is smooth so it catches the sky. Slot order is building_mesh.h's.
    const std::array<Surface, building_slot_count> surfaces{{{"materials/default_lit", 0.82F, nullptr},
                                                             {"materials/default_lit", 0.12F, nullptr},
                                                             {"materials/building_window", 0.0F, nullptr},
                                                             {"materials/default_lit", 0.88F, "plaster"},
                                                             {"materials/default_lit", 0.7F, "roof_tiles"},
                                                             {"materials/default_lit", 0.9F, "stone"},
                                                             {"materials/default_lit", 0.75F, "wood"}}};
    for (u32 slot = 0; slot < building_slot_count; ++slot) {
        const Surface &surface = surfaces[slot];
        auto base = asset::AssetService::load<render::material::MaterialInstance>(asset::AssetId(surface.base));
        if (!base) {
            VLogging.getLogger("Planet").VError("cannot load the building material: {}", base.unwrap_err());
            continue;
        }
        nlohmann::json overrides = nlohmann::json::object();
        if (std::string_view(surface.base) == "materials/default_lit") {
            overrides["params"] = {{"roughness", surface.roughness}};
        }
        if (surface.textures != nullptr) {
            const std::string set = std::string("textures/building/") + surface.textures;
            overrides["base_color_map"] = set;
            overrides["normal_map"] = set + "_normal";
        }
        auto derived = render::material::deriveContent(*base.unwrap(), overrides);
        if (!derived) {
            VLogging.getLogger("Planet").VError("cannot derive the building material: {}", derived.unwrap_err());
            continue;
        }
        building_materials_[slot] =
            Material::spawn(*world_, std::string("building ") + building_slot_names[slot], root_,
                            std::make_shared<const render::material::MaterialInstance>(std::move(derived).unwrap()))
                .expect("the planet root is alive")
                .entity();
    }
    return building_materials_;
}

usize PlanetActor::groundCoverChunkCount() const {
    usize count = 0;
    for (const auto &[key, entry] : tiles_) {
        count += entry.cover.size();
    }
    return count;
}

usize PlanetActor::groundCoverInstanceCount() const {
    usize count = 0;
    for (const auto &[key, entry] : tiles_) {
        for (const auto &[chunk, cover] : entry.cover) {
            count += cover.instances;
        }
    }
    return count;
}

void PlanetActor::destroyCover(TileEntry &entry) {
    for (const auto &[chunk, cover] : entry.cover) {
        for (const world::Entity entity : cover.entities) {
            world_->destroy(entity).expect("a tile's ground cover stays alive");
        }
    }
    entry.cover.clear();
}

void PlanetActor::updateGroundCover(const Eigen::Vector3d &eye) {
    const u32 leaf_lod = planet_->lodNum() - 1;
    for (auto &[key, entry] : tiles_) {
        const auto &[fid, id] = key;
        const utils::QuadNodeIndex index = planet_->getTileIndex(fid, id);
        if (index.lod != leaf_lod || cover_radius_ == 0.0) {
            destroyCover(entry);
            continue;
        }
        const TerrainTile &tile = planet_->loadTile(fid, index);
        const auto resolution = static_cast<u32>(tile.height_map.rows());
        if (resolution == 0 || resolution % cover_chunks_per_side != 0) {
            continue;
        }
        const u32 cells = resolution / cover_chunks_per_side;
        const f64 tiles = static_cast<f64>(1ULL << index.lod) * resolution;
        // A chunk stays until the eye is half a chunk past the radius, so one moving along the edge does not respawn
        // it every frame.
        const f64 half_chunk = 0.5 * planet_->getTileSize(index.lod) / cover_chunks_per_side;
        for (u32 key = 0; key < cover_tier_count * cover_chunks_per_side * cover_chunks_per_side; ++key) {
            const u32 chunk = key % (cover_chunks_per_side * cover_chunks_per_side);
            const auto tier = static_cast<CoverTier>(key / (cover_chunks_per_side * cover_chunks_per_side));
            const f64 radius = tier == LawnTier ? cover_radius_ : std::max(cover_radius_, tall_radius);
            const f64 keep_radius = radius + half_chunk;
            const f64 mid_u = ((chunk % cover_chunks_per_side) + 0.5) * cells;
            const f64 mid_v = ((chunk / cover_chunks_per_side) + 0.5) * cells;
            const f32 height = sampleTileHeight(tile.height_map, mid_u / resolution, mid_v / resolution);
            const Eigen::Vector2d point =
                terrainCellCenter((static_cast<f64>(index.u_idx) * resolution) + mid_u - 0.5,
                                  (static_cast<f64>(index.v_idx) * resolution) + mid_v - 0.5, tiles);
            const Eigen::Vector3d ecef =
                planet_->cubeFaceToXYZ<f64>(fid, point.x(), point.y()).normalized() * (planet_->radius() + height);
            const f64 distance = ((enu_basis_.transpose() * (ecef - anchor_ecef_)) - eye).norm();
            const auto drawn = entry.cover.find(key);
            if (drawn == entry.cover.end() && distance <= radius) {
                entry.cover.emplace(key, spawnCoverChunk(entry, fid, index, tile, chunk, tier == TallTier));
            } else if (drawn != entry.cover.end() && distance > keep_radius) {
                for (const world::Entity entity : drawn->second.entities) {
                    world_->destroy(entity).expect("a tile's ground cover stays alive");
                }
                entry.cover.erase(drawn);
            }
        }
    }
}

PlanetActor::CoverChunk PlanetActor::spawnCoverChunk(const TileEntry &entry, u32 fid, const utils::QuadNodeIndex &index,
                                                     const TerrainTile &tile, u32 chunk, bool tall) {
    const auto resolution = static_cast<u32>(tile.height_map.rows());
    const u32 cells = resolution / cover_chunks_per_side;
    const u32 first_u = (chunk % cover_chunks_per_side) * cells;
    const u32 first_v = (chunk / cover_chunks_per_side) * cells;
    const f64 tiles = static_cast<f64>(1ULL << index.lod) * resolution;
    const f64 cell_side = planet_->getTileSize(index.lod) / resolution;
    const f64 clumps_per_cell = cover_density * cell_side * cell_side;
    const f64 tall_per_cell = tall_density * cell_side * cell_side;
    const u64 noise_seed = mix64(static_cast<u64>(fid) + 0x6c61776eULL);

    std::vector<FieldArea> areas;
    const Eigen::AlignedBox2d chunk_box(
        Eigen::Vector2d(first_u, first_v) + Eigen::Vector2d(index.u_idx, index.v_idx) * resolution,
        Eigen::Vector2d(first_u + cells, first_v + cells) + Eigen::Vector2d(index.u_idx, index.v_idx) * resolution);
    for (FieldArea &area : fieldAreas(*planet_, spawn_fields_, fid, tile, cell_side)) {
        if (area.bounds.intersects(chunk_box)) {
            areas.push_back(std::move(area));
        }
    }
    std::array<std::vector<utils::SimilarityTransform<f64, 3>>, cover_meshes.size()> clumps;
    const auto place = [&](usize mesh, u32 u, u32 v, f64 du, f64 dv, f64 yaw, f64 scale) {
        const f32 height = sampleTileHeight(tile.height_map, (u + 0.5 + du) / resolution, (v + 0.5 + dv) / resolution);
        const Eigen::Vector2d point = terrainCellCenter((static_cast<f64>(index.u_idx) * resolution) + u + du,
                                                        (static_cast<f64>(index.v_idx) * resolution) + v + dv, tiles);
        const Eigen::Vector3d up = planet_->cubeFaceToXYZ<f64>(fid, point.x(), point.y()).normalized();
        const Eigen::Matrix3d enu = GlobalPosition::getENUBasisFromDirection(up);
        const Eigen::Vector3d heading = (std::cos(yaw) * enu.col(0)) + (std::sin(yaw) * enu.col(1));
        Eigen::Matrix3d axes;
        axes << up.cross(heading), up, heading;
        clumps[mesh].push_back(utils::SimilarityTransform<f64, 3>::from(
                                   utils::Rotation<f64, 3>::from(axes).expect("a clump's axes are orthonormal"), scale,
                                   (up * (planet_->radius() + height)) - entry.origin_ecef)
                                   .expect("a clump's pose is finite"));
    };
    for (u32 v = first_v; v < first_v + cells; ++v) {
        for (u32 u = first_u; u < first_u + cells; ++u) {
            const auto weight_of = [&](TerrainLayerKind kind) -> u32 {
                return tile.layer_weight(static_cast<Eigen::Index>(kind), u + (v * resolution));
            };
            const u32 weight = weight_of(TerrainLayerKind::Grass);
            const u64 global_u = (static_cast<u64>(index.u_idx) * resolution) + u;
            const u64 global_v = (static_cast<u64>(index.v_idx) * resolution) + v;

            // How deep the cell lies in an encounter area and in a meadow, 1 inside and 0 outside, their rims pushed
            // in and out by noise so a patch is no disc.
            f64 encounter = 0.0;
            f64 bloom = 0.0;
            const FieldArea *meadow = nullptr;
            const bool blocked = weight_of(TerrainLayerKind::Pavement) + weight_of(TerrainLayerKind::Sand) +
                                     weight_of(TerrainLayerKind::Water) >=
                                 tall_blocked_weight;
            if (!blocked) {
                const Eigen::Vector2d at(static_cast<f64>(global_u), static_cast<f64>(global_v));
                const f64 ragged =
                    0.75 + (0.4 * valueNoise(noise_seed + 2, at.x() * cell_side / 4.0, at.y() * cell_side / 4.0));
                for (const FieldArea &area : areas) {
                    const f64 rim = area.radius * ragged;
                    const f64 depth = 1.0 - smoothstep(rim - (tall_rim / cell_side), rim, area.distance(at));
                    if (area.encounter) {
                        encounter = std::max(encounter, depth);
                    } else if (depth > bloom) {
                        bloom = depth;
                        meadow = &area;
                    }
                }
            }
            const f64 wild = smoothstep(wild_weight, 255.0, weight) * (1.0 - encounter);
            if (tall ? encounter == 0.0 && bloom == 0.0 && wild == 0.0
                     : weight < cover_min_weight || encounter == 1.0) {
                continue;
            }

            // Flowers draw from a stream of their own, so the lawn and tall grass draw the same with or without
            // them; they grow among the lawn but not in tall grass.
            u64 flower_state = mix64((static_cast<u64>(fid) << 58U) ^ (global_u << 29U) ^ global_v ^ 0xf10e);
            const auto flower_random = [&flower_state] {
                flower_state = mix64(flower_state + 0x9e3779b97f4a7c15ULL);
                return static_cast<f64>(flower_state >> 11U) * 0x1.0p-53;
            };
            if (tall && meadow != nullptr && encounter < 1.0) {
                const f64 amount = meadow->density * cell_side * cell_side * bloom * (1.0 - encounter);
                const auto count = static_cast<u32>(amount + flower_random());
                for (u32 flower = 0; flower < count; ++flower) {
                    const f64 du = flower_random() - 0.5;
                    const f64 dv = flower_random() - 0.5;
                    f64 pick = flower_random();
                    usize mesh = 0;
                    while (mesh + 1 < cover_meshes.size() && pick >= meadow->weights[mesh]) {
                        pick -= meadow->weights[mesh];
                        ++mesh;
                    }
                    const CoverMesh &spec = cover_meshes[mesh];
                    const f64 yaw = flower_random() * 2.0 * EIGEN_PI;
                    const f64 scale = (0.8 + (0.2 * bloom)) *
                                      (spec.scale_min + ((spec.scale_max - spec.scale_min) * flower_random()));
                    place(mesh, u, v, du, dv, yaw, scale);
                }
            }
            if (tall && wild > 0.0) {
                // A pocket's square picks one color for most of its flowers.
                const u64 square = mix64(
                    noise_seed ^ (static_cast<u64>(static_cast<f64>(global_u) * cell_side / wild_color_scale) << 32U) ^
                    static_cast<u64>(static_cast<f64>(global_v) * cell_side / wild_color_scale));
                const usize dominant = FlowerRed + (square % 3U);
                const auto count = static_cast<u32>((wild_density * cell_side * cell_side * wild) + flower_random());
                for (u32 flower = 0; flower < count; ++flower) {
                    const f64 du = flower_random() - 0.5;
                    const f64 dv = flower_random() - 0.5;
                    const usize mesh = flower_random() < wild_dominance
                                           ? dominant
                                           : FlowerRed + static_cast<usize>(3.0 * flower_random());
                    const CoverMesh &spec = cover_meshes[mesh];
                    const f64 yaw = flower_random() * 2.0 * EIGEN_PI;
                    const f64 scale = (0.75 + (0.25 * wild)) *
                                      (spec.scale_min + ((spec.scale_max - spec.scale_min) * flower_random()));
                    place(mesh, u, v, du, dv, yaw, scale);
                }
            }

            u64 state = mix64((static_cast<u64>(fid) << 58U) ^ (global_u << 29U) ^ global_v);
            const auto random = [&state] {
                state = mix64(state + 0x9e3779b97f4a7c15ULL);
                return static_cast<f64>(state >> 11U) * 0x1.0p-53;
            };
            // The lawn follows the grass weight, whose clearings and lush pockets the server shapes, rather than an
            // even carpet, as the density maps of open-world foliage placement shape it.
            const f64 thick = smoothstep(cover_min_weight, lawn_full_weight, weight);
            const f64 lush = smoothstep(lawn_full_weight - 20.0, lush_weight, weight);
            // Both tiers draw from one stream per cell, so a cell's clumps are the same whichever tier spawns first.
            // A meadow, and less so a pocket of wildflowers, thins the lawn so its flowers stand above it.
            const f64 lawn = weight < cover_min_weight ? 0.0
                                                       : clumps_per_cell * thick * (1.0 - encounter) *
                                                             (1.0 - (meadow_thinning * std::max(bloom, 0.5 * wild)));
            const auto lawn_count = static_cast<u32>(lawn + random());
            const auto tall_count = static_cast<u32>((tall_per_cell * encounter) + random());
            const f64 long_share = 0.1 + (0.55 * lush);
            for (u32 clump = 0; clump < lawn_count + tall_count; ++clump) {
                const f64 du = random() - 0.5;
                const f64 dv = random() - 0.5;
                const usize mesh = clump >= lawn_count ? Tall : (random() < long_share ? LawnLong : LawnShort);
                const f64 yaw = random() * 2.0 * EIGEN_PI;
                const CoverMesh &spec = cover_meshes[mesh];
                const f64 grown = mesh == Tall ? 0.75 + (0.25 * smoothstep(0.0, 1.0, encounter)) : 0.85 + (0.3 * lush);
                const f64 scale = grown * (spec.scale_min + ((spec.scale_max - spec.scale_min) * random()));
                if ((mesh == Tall) == tall) {
                    place(mesh, u, v, du, dv, yaw, scale);
                }
            }
        }
    }

    CoverChunk cover;
    for (usize mesh = 0; mesh < cover_meshes.size(); ++mesh) {
        const SiteMesh *site = clumps[mesh].empty() ? nullptr : siteMesh(cover_meshes[mesh].label, 0);
        if (site == nullptr) {
            continue;
        }
        const world::Entity part = spawnPart(*world_, cover_meshes[mesh].label, entry.entity, Rigid{});
        const SpawnedPrefab spawned =
            vernon::spawn(*world_, *site->prefab, site->resources, part).expect("a loaded clump asset spawns");
        instance(*world_, part, spawned, std::vector<SpaceTransform>(clumps[mesh].begin(), clumps[mesh].end()));
        cover.entities.push_back(part);
        cover.instances += clumps[mesh].size();
    }
    return cover;
}

const PlanetActor::SiteMesh *PlanetActor::siteMesh(const std::string &label, u64 variant) {
    if (label.empty()) {
        return nullptr;
    }
    const std::string path = vernon_base_dir + "applications/robot/assets/props/meshes/" + terrainMeshFileName(label);
    const auto [found, inserted] = site_meshes_.try_emplace(path);
    if (inserted) {
        auto site = loadSiteMesh(path, label);
        if (!site) {
            VLogging.getLogger("Planet").VError("cannot load {}: {}", path, site.unwrap_err());
            return nullptr;
        }
        found->second = std::move(site).unwrap();
    }
    // A pointer, not the iterator: emplacing the variant may rehash, which keeps elements but not iterators.
    const SiteMesh *base = found->second ? &*found->second : nullptr;
    const auto *spec = terrainMeshAssetSpec(label);
    if (base == nullptr || spec == nullptr || spec->leaf_tints.empty()) {
        return base;
    }
    return tintedSiteMesh(path, base, "leaves", spec->leaf_tints[variant % spec->leaf_tints.size()]);
}

const PlanetActor::SiteMesh *PlanetActor::paintedSiteMesh(const std::string &label, u32 tint) {
    const SiteMesh *base = siteMesh(label, 0);
    if (base == nullptr) {
        return nullptr;
    }
    const std::string path = vernon_base_dir + "applications/robot/assets/props/meshes/" + terrainMeshFileName(label);
    return tintedSiteMesh(path, base, "paint", unpackTint(tint));
}

const PlanetActor::SiteMesh *PlanetActor::tintedSiteMesh(const std::string &path, const SiteMesh *base,
                                                         const char *node, const Eigen::Vector3f &tint) {
    const std::string key = utils::format("{}#{} {} {} {}", path, node, tint.x(), tint.y(), tint.z());
    const auto [tinted, made] = site_meshes_.try_emplace(key);
    if (made) {
        const nlohmann::json overrides = {
            {"params",
             {{"base_color", {srgbToLinear(tint.x()), srgbToLinear(tint.y()), srgbToLinear(tint.z()), 1.0F}}}}};
        auto resources = deriveMaterials(*world_, *base->prefab, base->resources, node, overrides, root_);
        if (!resources) {
            VLogging.getLogger("Planet").VError("cannot tint the {} of {}: {}", node, path, resources.unwrap_err());
        } else {
            tinted->second = SiteMesh{base->prefab, std::move(resources).unwrap(), base->base_scale};
        }
    }
    return tinted->second ? &*tinted->second : base;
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
