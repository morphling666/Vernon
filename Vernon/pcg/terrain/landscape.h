#ifndef VERNON_LANDSCAPE_H
#define VERNON_LANDSCAPE_H

#include "geometry/common/frustum.hpp"
#include "utils/format.hpp"
#include "utils/parallel.h"
#include "utils/quad_tree.h"
#include "utils/serialization.h"
#include "utils/typed_transform.hpp"
#include "utils/types.h"
#include <algorithm>
#include <array>
#include <filesystem>
#include <map>
#include <queue>
#include <set>
#include <string>
#include <system_error>
#include <unordered_map>
#include <unordered_set>
#include <vector>

namespace vernon {

inline constexpr u32 k_max_meshes_per_terrain_tile = 2000;
using SpawnFieldId = u64;

enum class TerrainLayerKind : u8 {
    Dirt = 0,     // earth, dirt track, land, path — bare soil (your old "Ground")
    Pavement = 1, // road, sidewalk, runway, bridge, floor — hard man-made
    Grass = 2,    // grass, field — green vegetation
    Sand = 3,     // sand — beach / dry granular
    Water = 4,    // water — river, lake, sea, swimming pool
    Size = 5
};

constexpr u32 terrain_layer_num = static_cast<u32>(TerrainLayerKind::Size);

/// A cell's water is `terrain_water_channels` bytes: its flow along the face's a and b axes, each coded
/// `terrain_still_flow` + 127 * speed / `terrain_max_flow_speed` with speed in meters per second, then the depth of
/// its bed below the water's surface, coded 255 * depth / `terrain_max_water_depth` in meters. The ground under water
/// lies at the surface, so the water draws level; the depth only shades it.
constexpr u32 terrain_water_channels = 3;
constexpr u8 terrain_still_flow = 128;
constexpr f32 terrain_max_flow_speed = 2.0F;
constexpr f32 terrain_max_water_depth = 4.0F;
/// The water of a cell no water covers: still, no depth.
constexpr std::array<u8, terrain_water_channels> terrain_dry_water{terrain_still_flow, terrain_still_flow, 0};

// heightmap based terrain

// Placement supplies meshes as 2D footprints only: the cell key gives the
// (east, north) position, and `label`/`size`/`yaw` describe the instance. The
// vertical position is NOT stored here — the renderer drops each mesh onto the
// depth-rebuilt heightmap surface at its cell (see PlanetActor::spawnMeshes),
// so there is no fabricated global height to go stale when depth refines.
struct ObjectPayloadMetaData {
    void serialize(BinarySerializer &serialier) const;
    void deserialize(BinaryDeserializer &deserializer);
    std::string archetype;
    std::string data; // opaque binary payload; not UTF-8 text
};

struct MeshMetaData {
    void serialize(BinarySerializer &serialier) const;
    void deserialize(BinaryDeserializer &deserializer);
    std::string label;
    f32 size_scale;
    f32 yaw;
    ObjectPayloadMetaData payload;
};

struct SpawnTypeMetaData {
    void serialize(BinarySerializer &serialier) const;
    void deserialize(BinaryDeserializer &deserializer);
    std::string label;
    f32 weight;
    f32 scale_min;
    f32 scale_max;
    ObjectPayloadMetaData payload;
};

struct SpawnFieldPoint {
    void serialize(BinarySerializer &serialier) const;
    void deserialize(BinaryDeserializer &deserializer);
    u32 fid;
    u32 u;
    u32 v;
};

struct SpawnFieldMetaData {
    void serialize(BinarySerializer &serialier) const;
    void deserialize(BinaryDeserializer &deserializer);
    SpawnFieldId field_id{0};
    std::string category;
    std::string region_kind;
    std::vector<SpawnFieldPoint> points; // fid + finest-grid cells
    f32 radius_m;
    u32 seed;
    std::vector<SpawnTypeMetaData> spawn_types;
    f32 density;
    i32 max_count;
    f32 min_spacing;
};

struct TerrainSurfaceCell {
    f32 height{0};
    f32 confidence{0};
    TerrainLayerKind kind{TerrainLayerKind::Dirt};
};

using TerrainCell = std::pair<std::vector<TerrainSurfaceCell>, std::vector<MeshMetaData>>;

struct TerrainTileMeta {
    geometry::SphereBound3d sp_bound;
    f32 geometric_error{0};
};

struct TerrainTile {
    void serialize(BinarySerializer &serialier) const;
    void deserialize(BinaryDeserializer &deserializer);
    // For leaves: monotone tick count, incremented once per touch in
    // inferTouchedTerrainTiles.
    // For ancestors: set to sum(children.version) at bake time, so the
    // field itself encodes "the bake reflects exactly this children-sum".
    // Any subsequent child increment makes current_sum != ancestor.version
    // and triggers a rebake; the new version is strictly greater
    // (because under monotone-only updates current_sum can only grow),
    // which is all the iOS client needs for its
    // `client_version >= tile_version` cache-invalidation check.
    // No separate source_version field to keep in sync, no sidecar
    // file to maintain.
    u32 version{0};
    // Ordered so a tile serializes to the same bytes however its entries were inserted: the cache writes every tile
    // it evicts, and in hash order an unchanged tile read back would re-save to different bytes.
    std::map<std::pair<u32, u32>, std::vector<MeshMetaData>> meshes;
    std::set<SpawnFieldId> field_ids;
    Eigen::MatrixXf height_map;
    Eigen::MatrixXf confidence;
    // [terrain_layer_num, resolution * resolution], each col store weight
    Eigen::MatrixX<u8> layer_weight;
    // [terrain_water_channels, resolution * resolution] coded like `terrain_dry_water`, or empty where every cell is
    // dry. Serialized last and optional, so tiles baked before it still load.
    Eigen::MatrixX<u8> water;
    TerrainTileMeta meta_data;
};

/// The height at tile uv (u, v) in [0, 1]^2 of per-cell `heights`, indexed (u, v): bilinear between cell centers and
/// clamped to the edge cells, as a linear clamp-to-edge texture fetch would. Terrain patches draw a tile so.
f32 sampleTileHeight(const Eigen::MatrixXf &heights, f64 u, f64 v);

using TerrainTileId = u64;
using LandscapeTileIndex = utils::QuadNodeIndex;

struct PlanetTileIndex {
    u32 fid{0};
    LandscapeTileIndex index;
};

/// \brief gps data
struct GlobalPosition {
    /// \brief ECEF(Earth-centered Earth-fixed)
    static Eigen::Vector3d gpsToUnit(f64 latitude, f64 longitude);
    Eigen::Vector3d gpsToUnit() const;
    /// \brief ENU(East-North-Up (local tangent))
    Eigen::Matrix3d getENUBasis() const;
    Eigen::Vector3d localToEcef(f64 radius, const Eigen::Vector3d &local_pos) const;
    static Eigen::Matrix3d getENUBasisFromDirection(const Eigen::Vector3d &dir);
    // 纬度
    f64 latitude{0};
    // 经度
    f64 longitude{0};
    // 海拔
    f64 altitude{0};
};

struct TerrainCameraParam {
    // Global precise
    Eigen::Vector3d position_ecef; // f64
    Eigen::Matrix3d rotation_ecef; // f64

    f32 screen_height;
    f32 screen_width;
    f32 fov;
};

/// A perspective camera in an anchor's east-north-up frame, in meters, looking down its local -z with +y up.
struct TerrainCamera {
    utils::RigidTransform<f64, 3> anchor_from_camera;
    /// Vertical field of view in radians.
    f64 vertical_fov{EIGEN_PI / 4};
    f64 z_near{0.1};
    f64 z_far{1000.0};
    /// The image size in pixels; the height sets the screen-space error tiles are refined to.
    f64 width{1920.0};
    f64 height{1080.0};
};

TerrainCameraParam calculateTerrainCameraParam(const TerrainCamera &camera, const Eigen::Vector3d &anchor_ecef,
                                               const Eigen::Matrix3d &enu_basis);

enum class TileReside : u8 { None, InMemory, InStorage };

/// \brief Landscape node on uv space
template <typename PNode> class LandscapeNode {
public:
    LandscapeNode(PNode *parent, u32 id = 0) : id_(id), parent_(parent), quad_tree_(parent->lodNum()) {}

    void addTile(u32 lod, u32 u_idx, u32 v_idx, Eigen::MatrixXf height_map) {
        u32 leaf_lod = quad_tree_.lodNum() - 1;
        u32 resolution_power = parent_->resolutionPower();
        u32 resolution = 1 << resolution_power;
        utils::QuadNodeIndex index{leaf_lod, u_idx, v_idx};
        auto reside = hasTile(index);
        TerrainTileId flatten_id = quad_tree_.indexToFlattenId(index);
        if (reside == TileReside::None) {
            // insert node
            TerrainTile tile;
            tile.height_map = std::move(height_map);
            tile.confidence = Eigen::MatrixXf::Ones(resolution, resolution);
            tile.layer_weight = Eigen::MatrixX<u8>::Zero(terrain_layer_num, resolution * resolution);
            tile.layer_weight.row(static_cast<u8>(TerrainLayerKind::Dirt)).setConstant(k_dirt_default_weight);
            tile.meta_data = parent_->estimateTileMeta(id_, index);
            quad_tree_.insert(index, std::move(tile));
            // update lru
            lruUpdate(flatten_id);
        }
    }
    const TerrainTile &loadTile(const utils::QuadNodeIndex &index) {
        auto reside = hasTile(index);
        u32 resolution_power = parent_->resolutionPower();
        u32 leaf_res = 1 << resolution_power;
        u32 leaf_lod = quad_tree_.lodNum() - 1;
        TerrainTileId flatten_id = quad_tree_.indexToFlattenId(index);
        if (reside == TileReside::None) {
            // VERNON_PANIC("terrain tile (lod{},u{},v{}) not exist", index.lod, index.u_idx, index.v_idx);
            u32 lod_res = leaf_res >> (leaf_lod - index.lod);
            TerrainTile tile;
            tile.height_map = parent_->unbakedHeights(lod_res);
            tile.confidence = Eigen::MatrixXf::Zero(lod_res, lod_res);
            tile.layer_weight = Eigen::MatrixX<u8>::Zero(terrain_layer_num, lod_res * lod_res);
            // use dirt as default
            tile.layer_weight.row(static_cast<u8>(TerrainLayerKind::Dirt)).setConstant(k_dirt_default_weight);
            tile.meta_data = parent_->estimateTileMeta(id_, index);
            quad_tree_.insert(index, std::move(tile));
            lruUpdate(flatten_id);
        } else if (reside == TileReside::InStorage) {
            loadTileFromStorage(index);
            lruUpdate(flatten_id);
        }
        return quad_tree_.node(index).data;
    }

    utils::QuadNodeIndex getTileIndex(TerrainTileId flatten_id) const {
        return quad_tree_.flattenIdToIndex(flatten_id);
    }

    TerrainTileId getTileFlattenId(const utils::QuadNodeIndex &index) const {
        return quad_tree_.indexToFlattenId(index);
    }

    /// \brief Bake a frame's worth of per-cell terrain samples into the
    /// landscape's leaf tiles. Updates the height map, confidence, and layer
    /// weight at each touched cell, and records every touched tile in
    /// \p indices for later flush.
    ///
    /// PERF NOTE: avoid (re)introducing scratch unordered_maps keyed on the
    /// per-cell grid here. Each pixel from a 1080p depth frame can produce its
    /// own grid cell, so any per-cell heap allocation explodes the cold-heap
    /// cost on Windows. The accumulators below are intentionally stack-local.
    /// See `doc/terrain_perf.md` for the full breakdown.
    void fromTerrainCells(const std::unordered_map<std::pair<u32, u32>, TerrainCell> &cells,
                          std::unordered_set<TerrainTileId> &indices) {
        u32 leaf_lod = quad_tree_.lodNum() - 1;
        u32 resolution_power = parent_->resolutionPower();
        u32 resolution = 1 << resolution_power;

        for (const auto &[grid, cell] : cells) {
            const auto &points = cell.first;
            const auto &meshes = cell.second;

            // Per-cell weight totals — stack only, no heap, no map.
            f32 total_weight = 0.0f;
            Eigen::VectorXf layer_weight = Eigen::VectorXf::Zero(terrain_layer_num);
            for (const auto &point : points) {
                total_weight += point.confidence;
                layer_weight(static_cast<i32>(point.kind)) += point.confidence;
            }
            const bool has_terrain = !points.empty() && total_weight > 1e-6f;

            u32 u_idx = grid.first / resolution;
            u32 v_idx = grid.second / resolution;
            u32 u_internal_idx = grid.first % resolution;
            u32 v_internal_idx = grid.second % resolution;
            // `grid` is in global cell coordinates at the finest level
            // (max_lod = leaf_lod + resolution_power). Keep that as the
            // mesh-map key so the value is location-unambiguous across
            // tiles — that's what makes ancestor-bake's mesh merge a
            // trivial per-cell concat (see bakeAncestorTile). Renderers
            // (planet_actor::spawnMeshes) can position a mesh directly
            // from its key without needing to know which tile it
            // belongs to.
            utils::QuadNodeIndex index{leaf_lod, u_idx, v_idx};

            bool update_terrain = has_terrain;
            bool update_mesh = !meshes.empty();
            auto reside = hasTile(index);
            TerrainTileId flatten_id = quad_tree_.indexToFlattenId(index);
            if (reside == TileReside::None) {
                TerrainTile tile;
                tile.height_map = Eigen::MatrixXf::Zero(resolution, resolution);
                tile.confidence = Eigen::MatrixXf::Zero(resolution, resolution);
                tile.layer_weight = Eigen::MatrixX<u8>::Zero(terrain_layer_num, resolution * resolution);
                tile.layer_weight.row(static_cast<u8>(TerrainLayerKind::Dirt)).setConstant(k_dirt_default_weight);
                tile.meta_data = parent_->estimateTileMeta(id_, index);
                quad_tree_.insert(index, std::move(tile));
                // update lru
                lruUpdate(flatten_id);
            } else {
                if (reside == TileReside::InStorage) {
                    loadTileFromStorage(index);
                    // update lru
                    lruUpdate(flatten_id);
                } else {
                    auto iter = id_to_iter_[flatten_id];
                    lru_list_.splice(lru_list_.begin(), lru_list_, iter);
                }
                TerrainTile &tile = quad_tree_.getNodeData(index);
                if (tile.confidence(u_internal_idx, v_internal_idx) > 0.8f) {
                    // exceeded confidence bound, skip update height
                    update_terrain = false;
                }
                if (update_mesh) {
                    auto mesh_iter = tile.meshes.find(grid);
                    if (mesh_iter != tile.meshes.end() && mesh_iter->second.size() > 2) {
                        // exceeded mesh bound, skip update mesh
                        update_mesh = false;
                    }
                }
            }
            TerrainTile &tile = quad_tree_.getNodeData(index);
            // indice only update when mesh/terrain is updated
            if (update_terrain) {
                indices.insert(flatten_id);
                f32 height = points[0].height;
                f32 conf = points[0].confidence;
                f32 acc = 0.0f;
                for (u32 k = 0; k < points.size(); ++k) {
                    acc += points[k].confidence;
                    if (acc >= 0.5f * total_weight) {
                        height = points[k].height;
                        conf = points[k].confidence;
                        break;
                    }
                }
                tile.height_map(u_internal_idx, v_internal_idx) = height;
                tile.confidence(u_internal_idx, v_internal_idx) = conf;
                Eigen::VectorXf normalized_layer_weight = layer_weight / total_weight;
                u32 col_idx = (v_internal_idx * resolution) + u_internal_idx;
                // std::cout << "internal u:" << u_internal_idx << " v:" << v_internal_idx << std::endl;
                // std::cout << "total_weight:" << total_weight << std::endl;
                // std::cout << "layer_weight:" << layer_weight.transpose() << std::endl;
                for (u32 row = 0; row < terrain_layer_num; ++row) {
                    tile.layer_weight(row, col_idx) = static_cast<u8>(255 * normalized_layer_weight(row));
                }
            }
            // Mesh writes are driven by OSM placement now (deterministic,
            // already deduped per kind upstream), so this path is live again.
            // It used to be hard-disabled while image-reconstructed meshes
            // were too noisy to keep; OSM-sourced meshes don't have that
            // problem. The per-cell dedupe + slot cap below still bound the
            // count so a dense scatter can't blow up a tile.
            if (update_mesh) {
                // Only touch tile.meshes when there is something to add — this
                // avoids millions of empty-vector insertions on terrain-only
                // frames. Key is the global cell index (`grid`), not the
                // tile-internal index — see the comment near the index
                // computation above.
                auto &dst = tile.meshes[grid];
                u32 remaining_mesh_slots = remainingMeshSlots(tile);
                bool inserted_mesh = remaining_mesh_slots > 0 && appendUniqueMeshes(dst, meshes, remaining_mesh_slots);
                if (inserted_mesh) {
                    indices.insert(flatten_id);
                }
            }
        }
    }
    void assignTileData(const utils::QuadNodeIndex &index, const Eigen::MatrixX<u8> &weights,
                        const Eigen::MatrixXf &height, const Eigen::MatrixX<u8> &water,
                        std::unordered_set<TerrainTileId> &indices) {
        const u32 leaf_lod = quad_tree_.lodNum() - 1;
        const u32 resolution = 1U << parent_->resolutionPower();
        if (index.lod != leaf_lod || weights.rows() != terrain_layer_num || weights.cols() != resolution * resolution) {
            return;
        }
        if (water.size() > 0 && (water.rows() != terrain_water_channels || water.cols() != weights.cols())) {
            return;
        }
        const bool has_height = height.size() > 0;
        if (has_height && (height.rows() != resolution || height.cols() != resolution)) {
            return;
        }
        TerrainTileId flatten_id = quad_tree_.indexToFlattenId(index);
        auto reside = hasTile(index);
        if (reside == TileReside::None) {
            TerrainTile tile;
            tile.height_map = has_height ? height : Eigen::MatrixXf::Zero(resolution, resolution);
            tile.confidence = has_height ? Eigen::MatrixXf::Ones(resolution, resolution)
                                         : Eigen::MatrixXf::Zero(resolution, resolution);
            tile.layer_weight = weights;
            tile.water = water;
            tile.meta_data = parent_->estimateTileMeta(id_, index);
            quad_tree_.insert(index, std::move(tile));
            lruUpdate(flatten_id);
        } else if (reside == TileReside::InStorage) {
            loadTileFromStorage(index);
            lruUpdate(flatten_id);
            TerrainTile &tile = quad_tree_.getNodeData(index);
            tile.layer_weight = weights;
            tile.water = water;
            if (has_height) {
                tile.height_map = height;
                tile.confidence = Eigen::MatrixXf::Ones(resolution, resolution);
            }
        } else {
            lruUpdate(flatten_id);
            TerrainTile &tile = quad_tree_.getNodeData(index);
            tile.layer_weight = weights;
            tile.water = water;
            if (has_height) {
                tile.height_map = height;
                tile.confidence = Eigen::MatrixXf::Ones(resolution, resolution);
            }
        }
        indices.insert(flatten_id);
    }

    void addSpawnField(const utils::QuadNodeIndex &index, SpawnFieldId field_id,
                       std::unordered_set<TerrainTileId> &indices) {
        const u32 leaf_lod = quad_tree_.lodNum() - 1;
        const u32 resolution = 1U << parent_->resolutionPower();
        if (index.lod != leaf_lod || field_id == 0) {
            return;
        }
        TerrainTileId flatten_id = quad_tree_.indexToFlattenId(index);
        auto reside = hasTile(index);
        if (reside == TileReside::None) {
            TerrainTile tile;
            tile.height_map = Eigen::MatrixXf::Zero(resolution, resolution);
            tile.confidence = Eigen::MatrixXf::Zero(resolution, resolution);
            tile.layer_weight = Eigen::MatrixX<u8>::Zero(terrain_layer_num, resolution * resolution);
            tile.layer_weight.row(static_cast<u8>(TerrainLayerKind::Dirt)).setConstant(k_dirt_default_weight);
            tile.meta_data = parent_->estimateTileMeta(id_, index);
            quad_tree_.insert(index, std::move(tile));
        } else if (reside == TileReside::InStorage) {
            loadTileFromStorage(index);
        }
        lruUpdate(flatten_id);

        TerrainTile &tile = quad_tree_.getNodeData(index);
        const auto insert_result = tile.field_ids.insert(field_id);
        if (!insert_result.second) {
            return;
        }
        indices.insert(flatten_id);
    }

    void inferTouchedTerrainTiles(const std::unordered_set<TerrainTileId> &touched_tile_ids) {
        for (const TerrainTileId flatten_id : touched_tile_ids) {
            const utils::QuadNodeIndex index = quad_tree_.flattenIdToIndex(flatten_id);
            if (!quad_tree_.hasNode(index)) {
                loadTileFromStorage(index);
                lruUpdate(flatten_id);
            }
            TerrainTile &tile = quad_tree_.getNodeData(index);
            ++tile.version;
            // Height only: OSM rasterization already authored layer_weight for
            // every covered leaf cell, so layers must not be flood-filled here.
            inferUnobservedTerrain(tile, /*infer_layers=*/false);
        }
    }

    void flush(const std::vector<utils::QuadNodeIndex> &indices) {
        // write to storage
        // std::cout << "flush fid=" << id_ << std::endl;
        // for (const auto &index : indices) {
        //     if (quad_tree_.hasNode(index)) {
        //         writeTileToStorage(index, quad_tree_.getNodeData(index));
        //     }
        // }
        utils::parallelIndexFor(0, indices.size(), [&indices, this](int i) {
            if (quad_tree_.hasNode(indices[i])) {
                writeTileToStorage(indices[i], quad_tree_.getNodeData(indices[i]));
            }
        });
    }

    /// \brief Demand-driven ancestor LOD baking.
    ///
    /// For each visible tile index at lod < leaf_lod, walk down to the
    /// leaves, then rebake on the way back up any ancestor whose
    /// children's current version-sum has caught up with the value the
    /// ancestor's own `version` was set to at the last bake. That
    /// signal lives directly in `ancestor.version` (which is already
    /// in data.bin), so the freshness check survives LRU eviction and
    /// process restarts with no auxiliary state — no separate
    /// source_version field, no sidecar file, no in-memory tracking
    /// map that would have grown unbounded at earth scale. See
    /// ensureFresh for the full rule.
    ///
    /// Per-cell aggregation is a 4x4 box filter from one child quadrant
    /// under the per-LOD halving rule (R_child = 2 * R_parent).
    /// Returns the indices that were rebaked + flushed.
    ///
    /// Cost model (per call):
    ///   - CPU per stale ancestor: O(R_p^2) box filter, ~1 ms at R_p=128.
    ///   - Recursion: O(visible_count * 4^(leaf_lod - min_visible_lod))
    ///     in hashmap lookups + sum compares. Tiny in practice.
    ///   - Disk I/O: one `writeTileToStorage` per stale ancestor
    ///     (~256 KB data.bin + ~64 KB conf.bin + atomic rename on
    ///     data.bin). This is the bottleneck on Windows. Fully
    ///     up-to-date ancestors hit the version-vs-sum early-out and
    ///     pay zero write I/O. An async writeback thread (see the
    ///     commented-out task in the ctor) would relax this further
    ///     once the dead-lock TODO is fixed.
    std::vector<utils::QuadNodeIndex> bakeAncestors(const std::vector<utils::QuadNodeIndex> &visible) {
        std::vector<utils::QuadNodeIndex> baked;
        std::unordered_set<TerrainTileId> visited;
        u32 leaf_lod = quad_tree_.lodNum() - 1;
        u32 res_pow = parent_->resolutionPower();
        // Ancestor at lod L has resolution leaf_res >> (leaf_lod - L). We
        // require R >= 2 so the 4x4 box filter has a non-degenerate child
        // quadrant to read; this is L >= leaf_lod + 1 - res_pow. The
        // checked subtraction avoids unsigned wrap-around when the test
        // config has leaf_lod < res_pow (e.g. tiny synthetic planets).
        u32 min_lod = (leaf_lod + 1 > res_pow) ? (leaf_lod + 1 - res_pow) : 0;
        for (const auto &index : visible) {
            if (index.lod >= leaf_lod || index.lod < min_lod) {
                continue;
            }
            ensureFresh(index, min_lod, visited, baked);
        }
        return baked;
    }

    void regionSelection(const TerrainCameraParam &camera, std::vector<TerrainTileId> &tiles) const {
        recursiveVisitNode(utils::QuadNodeIndex{0, 0, 0}, camera, tiles);
    }
    ~LandscapeNode() {
        if (handle_ != -1) {
            // make thread exist
            // parent_ = nullptr;
            finished_ = true;
            utils::TaskGraphManager::complete(handle_);
        }
    }

private:
    static bool appendUniqueMeshes(std::vector<MeshMetaData> &dst, const std::vector<MeshMetaData> &meshes) {
        return appendUniqueMeshes(dst, meshes, k_max_meshes_per_terrain_tile);
    }

    static bool appendUniqueMeshes(std::vector<MeshMetaData> &dst, const std::vector<MeshMetaData> &meshes,
                                   u32 max_insertions) {
        bool inserted_mesh = false;
        for (const auto &mesh : meshes) {
            if (max_insertions == 0) {
                break;
            }
            auto iter = std::find_if(dst.begin(), dst.end(),
                                     [&mesh](const MeshMetaData &existing) { return existing.label == mesh.label; });
            if (iter != dst.end()) {
                continue;
            }
            dst.emplace_back(mesh);
            inserted_mesh = true;
            --max_insertions;
        }
        return inserted_mesh;
    }

    static u32 meshCount(const TerrainTile &tile) {
        u32 count = 0;
        for (const auto &entry : tile.meshes) {
            count += static_cast<u32>(entry.second.size());
        }
        return count;
    }

    static u32 remainingMeshSlots(const TerrainTile &tile) {
        u32 count = meshCount(tile);
        return count < k_max_meshes_per_terrain_tile ? k_max_meshes_per_terrain_tile - count : 0;
    }

    // Flood unobserved cells (confidence == 0) from their nearest observed
    // neighbour. `infer_layers` selects what gets propagated:
    //
    //   * Leaf commit (inferTouchedTerrainTiles) passes false — height only.
    //     layer_weight is authored densely up front by Python placement via
    //     assignTileData, so flooding layers would overwrite that authored
    //     data. Depth supplies height; Python placement supplies layers — the
    //     two are decoupled at the leaf level.
    //
    //   * Ancestor downsample (bakeAncestorTile) passes true — a parent cell
    //     covered by a MISSING child quadrant is stamped Dirt/zero-confidence,
    //     then this pass copies the layer (and height) of the nearest present
    //     quadrant so a partially-resident parent has no Dirt seams.
    static void inferUnobservedTerrain(TerrainTile &tile, bool infer_layers = true) {
        const u32 resolution = static_cast<u32>(tile.height_map.rows());
        if (resolution == 0 || tile.height_map.cols() != tile.height_map.rows()) {
            return;
        }

        std::queue<std::pair<u32, u32>> pending;
        Eigen::MatrixX<u8> visited = Eigen::MatrixX<u8>::Zero(resolution, resolution);
        for (u32 v_idx = 0; v_idx < resolution; ++v_idx) {
            for (u32 u_idx = 0; u_idx < resolution; ++u_idx) {
                if (tile.confidence(u_idx, v_idx) > 0.0F) {
                    pending.emplace(u_idx, v_idx);
                    visited(u_idx, v_idx) = 1;
                }
            }
        }
        if (pending.empty()) {
            return;
        }

        constexpr std::array<std::pair<i32, i32>, 4> k_neighbor_offsets{
            std::pair<i32, i32>{1, 0},
            std::pair<i32, i32>{-1, 0},
            std::pair<i32, i32>{0, 1},
            std::pair<i32, i32>{0, -1},
        };
        while (!pending.empty()) {
            const auto [src_u, src_v] = pending.front();
            pending.pop();
            const u32 src_col = (src_v * resolution) + src_u;
            for (const auto &[offset_u, offset_v] : k_neighbor_offsets) {
                const i32 neighbor_u = static_cast<i32>(src_u) + offset_u;
                const i32 neighbor_v = static_cast<i32>(src_v) + offset_v;
                if (neighbor_u < 0 || neighbor_v < 0 || neighbor_u >= static_cast<i32>(resolution) ||
                    neighbor_v >= static_cast<i32>(resolution)) {
                    continue;
                }
                const u32 dst_u = static_cast<u32>(neighbor_u);
                const u32 dst_v = static_cast<u32>(neighbor_v);
                if (visited(dst_u, dst_v) != 0 || tile.confidence(dst_u, dst_v) > 0.0F) {
                    continue;
                }
                tile.height_map(dst_u, dst_v) = tile.height_map(src_u, src_v);
                if (infer_layers) {
                    const u32 dst_col = (dst_v * resolution) + dst_u;
                    tile.layer_weight.col(dst_col) = tile.layer_weight.col(src_col);
                    if (tile.water.size() > 0) {
                        tile.water.col(dst_col) = tile.water.col(src_col);
                    }
                }
                visited(dst_u, dst_v) = 1;
                pending.emplace(dst_u, dst_v);
            }
        }
    }

    void lruUpdate(TerrainTileId flatten_id) {
        // Idempotent: if the id is already tracked, just splice its
        // existing list entry to the front (no occupy, no evict). This
        // is the standard LRU "move to front" operation. The previous
        // implementation always emplaced + always called occupy, which:
        //   - left orphaned duplicate entries in lru_list_ when an
        //     in-memory tile was lruUpdate'd more than once,
        //   - double-counted occupied_num_, causing lruEvict to fire
        //     too eagerly,
        //   - caused lruEvict to pick a stale duplicate from the back
        //     and erase the corresponding tile from quad_tree_ even
        //     though callers might still hold raw pointers into it.
        //     The bake path collects child_data[i] = &child before
        //     calling ensureAncestorResident; without this fix, the
        //     subsequent eviction can destroy a live child and the
        //     next deref in bakeAncestorTile hits an access violation.
        auto iter = id_to_iter_.find(flatten_id);
        if (iter != id_to_iter_.end()) {
            // splice doesn't invalidate iterators, so id_to_iter_'s
            // stored iterator stays valid after the move.
            lru_list_.splice(lru_list_.begin(), lru_list_, iter->second);
            return;
        }
        parent_->occupyTileMemory();
        lru_list_.emplace_front(flatten_id);
        id_to_iter_[flatten_id] = lru_list_.begin();
        // lru evict
        lruEvict();
    }
    void lruEvict() {
        while (parent_->exceedCapacity() && !lru_list_.empty()) {
            // evict last tile
            TerrainTileId id = lru_list_.back();
            // write to bin
            const auto &index = quad_tree_.flattenIdToIndex(id);
            TerrainTile &tile = quad_tree_.getNodeData(index);

            writeTileToStorage(index, tile);

            parent_->releaseTileMemory();
            quad_tree_.erase(index);
            id_to_iter_.erase(id);
            lru_list_.pop_back();
        }
    }

    /// Recurse into the visibility tree, rebaking any stale ancestor.
    ///
    /// Freshness is encoded directly in `ancestor.version`: at every
    /// bake we set it to `sum(children.version)`. The skip check is
    /// then plain equality — if `current_sum == ancestor.version`,
    /// every child still matches what we baked from. Under our
    /// monotone-only update rule a child increment of +N grows
    /// current_sum by exactly +N, so the new ancestor.version is
    /// strictly greater than the old one — the iOS client's
    /// `client_version >= tile_version` re-fetch check fires
    /// naturally.
    ///
    /// This avoids a separate source_version field and src.bin
    /// sidecar that would otherwise need to be persisted alongside
    /// every ancestor; the tile's own `version` field (already in
    /// data.bin) carries the entire freshness signal, so the state
    /// survives LRU eviction and process restarts for free. The
    /// trade-off is that ancestor versions jump by larger steps than
    /// leaf versions — which client doesn't care about because it
    /// treats version as an opaque monotone token.
    void ensureFresh(const utils::QuadNodeIndex &index, u32 min_lod, std::unordered_set<TerrainTileId> &visited,
                     std::vector<utils::QuadNodeIndex> &baked) {
        u32 leaf_lod = quad_tree_.lodNum() - 1;
        if (index.lod >= leaf_lod) {
            // leaves are refreshed by commit(); nothing to recompute.
            return;
        }
        TerrainTileId flatten_id = quad_tree_.indexToFlattenId(index);
        if (!visited.insert(flatten_id).second) {
            return;
        }
        auto children = quad_tree_.children(index);
        // Recurse into non-leaf children first so the versions we read
        // below already reflect any chain-deeper rebakes from this call.
        // (If every grandchild was also a hole, the recursive call below
        // also skipped its bake, so the child stays absent and propagates
        // the "nothing to derive from" decision back up to us here.)
        if (index.lod + 1 < leaf_lod) {
            for (const auto &child : children) {
                ensureFresh(child, min_lod, visited, baked);
            }
        }
        if (index.lod < min_lod) {
            return;
        }

        // Cheap pre-flight: read JUST the version u32 for each child and
        // the ancestor itself, without paying for full tile loads.
        // This is the steady-state fast path — when no child has
        // changed, the sum matches the ancestor's recorded version and
        // we return without ever touching the bake/disk-write path.
        // (Cold path pays one extra ~16-byte read per evicted child
        // on top of the full load it would have done anyway, which is
        // in the noise compared to the ~256 KB per-leaf load + box
        // filter + writeback.)
        std::array<u32, 4> current_versions{0, 0, 0, 0};
        bool any_present = false;
        for (u32 i = 0; i < 4; ++i) {
            current_versions[i] = readTileVersion(children[i]);
            // version == 0 doesn't necessarily mean "missing" (a
            // brand-new leaf has version 0 until inferTouched bumps
            // it), so confirm with hasTile before claiming any child
            // is present.
            if (current_versions[i] != 0 || hasTile(children[i]) != TileReside::None) {
                any_present = true;
            }
        }
        if (!any_present) {
            // No child exists anywhere — nothing to derive from. Skip
            // the bake entirely so we don't fill the LRU and the disk
            // with empty Dirt placeholders.
            return;
        }

        // Sum is u32 — under monotone-only updates the only failure
        // mode is overflow past 2^32, which on a real-world planet
        // (leaves bumped only when in active vision view) takes years
        // of continuous activity and would also break the leaf
        // ++version itself, so we treat it as out of scope.
        const u32 current_sum = current_versions[0] + current_versions[1] + current_versions[2] + current_versions[3];

        if (current_sum == readTileVersion(index)) {
            // Already reflects every child as-is — fast skip, zero
            // full tile load and zero in-memory materialization.
            return;
        }

        // We're definitely going to bake. Now pay the full I/O: bring
        // every present child fully into memory, pin to LRU front so
        // ensureAncestorResident's eviction can't pull them out from
        // under our raw child_data pointers, then materialize the
        // ancestor itself.
        std::array<const TerrainTile *, 4> child_data{nullptr, nullptr, nullptr, nullptr};
        for (u32 i = 0; i < 4; ++i) {
            auto reside = hasTile(children[i]);
            if (reside == TileReside::None) {
                continue;
            }
            if (reside == TileReside::InStorage) {
                loadTileFromStorage(children[i]);
            }
            // Safe to call unconditionally now that lruUpdate is
            // idempotent (splices in place if already tracked).
            lruUpdate(quad_tree_.indexToFlattenId(children[i]));
            child_data[i] = &quad_tree_.getNodeData(children[i]);
        }

        ensureAncestorResident(index);
        TerrainTile &ancestor = quad_tree_.getNodeData(index);
        bakeAncestorTile(index, child_data);
        // version IS the children-sum at last bake. We only ever land
        // here when current_sum differs from the recorded value, and
        // under monotone-only updates that means it grew — so version
        // also strictly grows, which is all the iOS client needs for
        // its `client_version >= tile_version` re-download check.
        ancestor.version = current_sum;
        writeTileToStorage(index, ancestor);
        baked.emplace_back(index);
    }

    /// Make sure an ancestor tile exists in memory at the right resolution
    /// for its LOD. Brand-new tiles are zero-initialized with the Dirt
    /// default layer (matching the loadTile fallback policy, but without
    /// the random-noise heightmap which would pollute the bake).
    void ensureAncestorResident(const utils::QuadNodeIndex &index) {
        auto reside = hasTile(index);
        TerrainTileId flatten_id = quad_tree_.indexToFlattenId(index);
        if (reside == TileReside::InMemory) {
            return;
        }
        if (reside == TileReside::InStorage) {
            loadTileFromStorage(index);
            lruUpdate(flatten_id);
            return;
        }
        u32 leaf_lod = quad_tree_.lodNum() - 1;
        u32 res_pow = parent_->resolutionPower();
        u32 lod_res = (1U << res_pow) >> (leaf_lod - index.lod);
        TerrainTile tile;
        tile.height_map = Eigen::MatrixXf::Zero(lod_res, lod_res);
        tile.confidence = Eigen::MatrixXf::Zero(lod_res, lod_res);
        tile.layer_weight = Eigen::MatrixX<u8>::Zero(terrain_layer_num, lod_res * lod_res);
        tile.layer_weight.row(static_cast<u8>(TerrainLayerKind::Dirt)).setConstant(k_dirt_default_weight);
        tile.meta_data = parent_->estimateTileMeta(id_, index);
        quad_tree_.insert(index, std::move(tile));
        lruUpdate(flatten_id);
    }

    /// 4x4 box filter from one child quadrant per parent cell.
    ///
    /// Under the halving rule R_c = 2 * R_p, every parent cell sits entirely
    /// inside ONE child's 4x4 block — no inter-child blending. Missing
    /// children stamp Dirt default + zero confidence into their quadrant;
    /// the `inferUnobservedTerrain` post-pass then flood-fills those
    /// zero-confidence cells from the valid quadrants, so a partially
    /// observed ancestor gets a smooth heightmap and propagated layer
    /// weights instead of a hard zero-step at the missing-child border.
    /// (If ALL 4 children are missing the post-pass is a no-op — the
    /// ancestor stays at Dirt default everywhere, which is correct.)
    ///
    /// Ancestor meshes are AGGREGATED from the children with no per-tile
    /// cap (the `k_max_meshes_per_terrain_tile` limit is a per-leaf
    /// transmission/rendering budget; ancestors are the union of their
    /// leaves' contributions and naturally grow with area). Because the
    /// mesh map is keyed by global cell index at max_lod, the four
    /// children own disjoint key sets — a per-cell merge is a straight
    /// move, no dedupe, no conflicts.
    void bakeAncestorTile(const utils::QuadNodeIndex &index, const std::array<const TerrainTile *, 4> &child_data) {
        TerrainTile &parent_tile = quad_tree_.getNodeData(index);
        const u32 r_p = static_cast<u32>(parent_tile.height_map.rows());
        if (r_p == 0) {
            return;
        }
        const u32 half = r_p / 2; // parent cells per child quadrant
        // Reset to drop any payload left over from a previous bake whose
        // source children may have since lost some content. We'll re-fill
        // from the current children below.
        parent_tile.meshes.clear();
        parent_tile.field_ids.clear();
        const bool wet = std::any_of(child_data.begin(), child_data.end(), [](const TerrainTile *child) {
            return child != nullptr && child->water.size() > 0;
        });
        if (wet) {
            parent_tile.water.resize(terrain_water_channels, r_p * r_p);
            for (u32 channel = 0; channel < terrain_water_channels; ++channel) {
                parent_tile.water.row(channel).setConstant(terrain_dry_water.at(channel));
            }
        } else {
            parent_tile.water.resize(0, 0);
        }
        for (u32 par_v = 0; par_v < r_p; ++par_v) {
            for (u32 par_u = 0; par_u < r_p; ++par_u) {
                bakeAncestorCell(parent_tile, child_data, r_p, half, par_u, par_v);
            }
        }
        // Fill the holes left by missing children using the same flood-fill
        // used for leaves. Confidence is the BFS gate: cells where we got
        // real data above have confidence > 0 and seed the fill; cells we
        // stamped with the default have confidence == 0 and act as targets.
        inferUnobservedTerrain(parent_tile);
        // Merge child meshes (keys are global cell indices → disjoint
        // across children → straight insert with no cap and no dedupe).
        for (const TerrainTile *child : child_data) {
            if (child == nullptr) {
                continue;
            }
            parent_tile.meshes.insert(child->meshes.begin(), child->meshes.end());
            parent_tile.field_ids.insert(child->field_ids.begin(), child->field_ids.end());
        }
    }

    static constexpr u8 k_dirt_default_weight = 255;
    static constexpr u32 k_box_filter_factor = 4;

    static void stampDefaultCell(TerrainTile &tile, u32 par_u, u32 par_v, u32 r_p) {
        tile.height_map(par_u, par_v) = 0.0F;
        tile.confidence(par_u, par_v) = 0.0F;
        const u32 col = (par_v * r_p) + par_u;
        tile.layer_weight.col(col).setZero();
        tile.layer_weight(static_cast<u8>(TerrainLayerKind::Dirt), col) = k_dirt_default_weight;
    }

    /// Aggregate one parent cell from its source child. Split out to keep
    /// the outer loop short enough for clang-tidy cognitive-complexity.
    static void bakeAncestorCell(TerrainTile &parent_tile, const std::array<const TerrainTile *, 4> &child_data,
                                 u32 r_p, u32 half, u32 par_u, u32 par_v) {
        // half == 0 only if r_p == 1, which is excluded by min_lod.
        const u32 quad_u = (half == 0) ? 0 : (par_u / half);
        const u32 quad_v = (half == 0) ? 0 : (par_v / half);
        // children[] ordering from QuadTree::children:
        //   [0]=(2u, 2v)   [1]=(2u, 2v+1)
        //   [2]=(2u+1, 2v) [3]=(2u+1, 2v+1)
        const u32 child_idx = (quad_u * 2) + quad_v;
        const TerrainTile *child = child_data.at(child_idx);
        if (child == nullptr) {
            stampDefaultCell(parent_tile, par_u, par_v, r_p);
            return;
        }
        const u32 par_u_local = par_u - (quad_u * half);
        const u32 par_v_local = par_v - (quad_v * half);
        const u32 start_u = par_u_local * k_box_filter_factor;
        const u32 start_v = par_v_local * k_box_filter_factor;
        const u32 r_c = static_cast<u32>(child->height_map.rows());
        f32 sum_h = 0.0F;
        f32 sum_c = 0.0F;
        std::array<u32, terrain_layer_num> sum_w{};
        std::array<u32, terrain_water_channels> sum_water{};
        const bool child_wet = child->water.size() > 0;
        u32 count = 0;
        for (u32 d_v = 0; d_v < k_box_filter_factor; ++d_v) {
            const u32 child_v = start_v + d_v;
            if (child_v >= r_c) {
                break;
            }
            for (u32 d_u = 0; d_u < k_box_filter_factor; ++d_u) {
                const u32 child_u = start_u + d_u;
                if (child_u >= r_c) {
                    break;
                }
                sum_h += child->height_map(child_u, child_v);
                sum_c += child->confidence(child_u, child_v);
                const u32 child_col = (child_v * r_c) + child_u;
                for (u32 k = 0; k < terrain_layer_num; ++k) {
                    sum_w.at(k) += child->layer_weight(k, child_col);
                }
                for (u32 channel = 0; channel < terrain_water_channels; ++channel) {
                    sum_water.at(channel) +=
                        child_wet ? child->water(channel, child_col) : terrain_dry_water.at(channel);
                }
                ++count;
            }
        }
        if (count == 0) {
            stampDefaultCell(parent_tile, par_u, par_v, r_p);
            return;
        }
        const f32 inv = 1.0F / static_cast<f32>(count);
        parent_tile.height_map(par_u, par_v) = sum_h * inv;
        parent_tile.confidence(par_u, par_v) = sum_c * inv;
        const u32 col = (par_v * r_p) + par_u;
        for (u32 k = 0; k < terrain_layer_num; ++k) {
            parent_tile.layer_weight(k, col) = static_cast<u8>(sum_w.at(k) / count);
        }
        if (parent_tile.water.size() > 0) {
            for (u32 channel = 0; channel < terrain_water_channels; ++channel) {
                parent_tile.water(channel, col) = static_cast<u8>((sum_water.at(channel) + (count / 2)) / count);
            }
        }
    }
    void writeTileToStorage(const utils::QuadNodeIndex &index, const TerrainTile &tile) {
        namespace fs = std::filesystem;
        auto folder = parent_->getStorageFolder(id_);
        auto data_path = folder / utils::format("lod{}_u{}_v{}.data.bin", index.lod, index.u_idx, index.v_idx);
        auto conf_path = folder / utils::format("lod{}_u{}_v{}.conf.bin", index.lod, index.u_idx, index.v_idx);
        // only data need to have lock
        auto data_tmp_path = data_path;
        data_tmp_path += ".tmp";
        // write data which should send to client
        StableSerializer serializer;
        serializer.write(data_tmp_path.string(), tile);
        // write confidence
        serializer.reset();
        serializer.write(conf_path.string(), tile.confidence);
        // Windows quirk: if a reader currently holds data_path open
        // without FILE_SHARE_DELETE (which is Python open()'s default),
        // MoveFileEx with MOVEFILE_REPLACE_EXISTING fails with
        // ERROR_ACCESS_DENIED. Readers hold the file for microseconds, so
        // a tight retry loop with short backoff almost always recovers.
        // On POSIX the first attempt always succeeds and the retries are
        // dead code.
        constexpr int max_attemps = 5;
        std::error_code ec;
        for (int attempt = 0; attempt < max_attemps; ++attempt) {
            ec.clear();
            fs::rename(data_tmp_path, data_path, ec);
            if (!ec) {
                parent_->recordTileFieldIds(id_, index, tile.field_ids);
                return;
            }
            if (attempt + 1 < max_attemps) {
                // 1ms, 2ms, 4ms, 8ms backoff -> 15 ms worst case.
                std::this_thread::sleep_for(std::chrono::milliseconds(1 << attempt));
            }
        }
        std::cerr << "writeTileToStorage: rename failed " << data_tmp_path << " -> " << data_path << ": "
                  << ec.message() << std::endl;
        std::error_code rm_ec;
        fs::remove(data_tmp_path, rm_ec);
    }
    TileReside hasTile(const utils::QuadNodeIndex &index) const {
        if (quad_tree_.hasNode(index)) {
            return TileReside::InMemory;
        }
        auto folder = parent_->getStorageFolder(id_);
        bool in_storage = std::filesystem::exists(
            folder / utils::format("lod{}_u{}_v{}.data.bin", index.lod, index.u_idx, index.v_idx));
        return in_storage ? TileReside::InStorage : TileReside::None;
    }

    /// Read just the tile's `version` field without paying for a full
    /// load. Returns 0 if the tile doesn't exist anywhere.
    ///
    /// The freshness check in ensureFresh only needs the four children's
    /// versions and the ancestor's version (4 u32s + 1 u32 per call).
    /// A full loadTileFromStorage on each evicted tile would cost
    /// ~256 KB of I/O per leaf and ~144 KB per lod-15 ancestor — which
    /// is what dominates the steady-state "nothing changed" path.
    /// This helper costs ~16 bytes per tile instead (BinaryHeader + 4
    /// bytes for the u32 version that's the first serialized field of
    /// TerrainTile; see TerrainTile::serialize in landscape.cpp).
    u32 readTileVersion(const utils::QuadNodeIndex &index) const {
        if (quad_tree_.hasNode(index)) {
            return quad_tree_.node(index).data.version;
        }
        auto folder = parent_->getStorageFolder(id_);
        auto data_path = folder / utils::format("lod{}_u{}_v{}.data.bin", index.lod, index.u_idx, index.v_idx);
        std::ifstream stream(data_path, std::ios::binary);
        if (!stream) {
            return 0;
        }
        // Skip BinaryHeader (magic + format-version + endian + size) so
        // the next 4 bytes are TerrainTile::version. The serializer
        // writes everything little-endian via toLittleEndian; on
        // Windows-x64 (the only target that hits this path today) the
        // host is also little-endian so a direct memcpy is correct.
        stream.seekg(static_cast<std::streamoff>(sizeof(BinaryHeader)));
        u32 version_le = 0;
        stream.read(reinterpret_cast<char *>(&version_le), sizeof(u32));
        if (!stream.good()) {
            return 0;
        }
        return fromLittleEndian(version_le, !hostIsLittleEndian());
    }
    void recursiveVisitNode(const utils::QuadNodeIndex &index, const TerrainCameraParam &camera,
                            std::vector<TerrainTileId> &tiles) const {
        u32 leaf_lod = quad_tree_.lodNum() - 1;
        // Only the metadata: a resident tile's maps are far too large to copy per visited node.
        const TerrainTileMeta meta =
            quad_tree_.hasNode(index) ? quad_tree_.node(index).data.meta_data : parent_->estimateTileMeta(id_, index);
        constexpr f32 base_sse = 4.0f;

        f32 sse_threshold = base_sse * (camera.screen_height / 1080.0f);

        // Selection ignores the view direction: a tile behind the camera stays resident, so turning around rebuilds
        // nothing, and instance culling keeps what is off screen from drawing.
        constexpr f64 near_distance = 1000.0;
        f64 distance = (meta.sp_bound.center() - camera.position_ecef).norm();
        // A descendant's bound centers inside this tile's patch, which lies within the bound's diameter of its center,
        // so no descendant of a tile this far is near enough to draw.
        if (distance - (2.0 * meta.sp_bound.radius()) >= near_distance) {
            return;
        }
        bool distance_near = distance < near_distance && index.lod >= leaf_lod - 1;
        if (distance < 300) {
            sse_threshold = sse_threshold * 0.1f;
        }

        if ((computeSSE(meta, camera) < sse_threshold || index.lod == leaf_lod) && distance_near) {
            tiles.emplace_back(quad_tree_.indexToFlattenId(index));
            return;
        }
        for (const auto &child : quad_tree_.children(index)) {
            recursiveVisitNode(child, camera, tiles);
        }
    }
    f32 computeSSE(const TerrainTileMeta &meta, const TerrainCameraParam &camera) const {
        f32 distance = (meta.sp_bound.center() - camera.position_ecef).norm();
        f32 sse = (meta.geometric_error * camera.screen_height) / (distance * std::tan(camera.fov * 0.5f));
        return sse;
    }

    TerrainTile &loadTileFromStorage(const utils::QuadNodeIndex &index) {
        TerrainTile tile;
        // write tile to file
        StableDeserializer deserializer;
        auto folder = parent_->getStorageFolder(id_);
        auto data_path = folder / utils::format("lod{}_u{}_v{}.data.bin", index.lod, index.u_idx, index.v_idx);
        auto conf_path = folder / utils::format("lod{}_u{}_v{}.conf.bin", index.lod, index.u_idx, index.v_idx);
        deserializer.read(data_path.string(), tile);
        deserializer.read(conf_path.string(), tile.confidence);
        tile.meta_data = parent_->estimateTileMeta(id_, index);
        // update quadtree
        quad_tree_.insert(index, std::move(tile));
        return quad_tree_.getNodeData(index);
    }

    u32 id_;
    PNode *parent_;
    std::atomic_bool finished_{false};
    utils::QuadTree<TerrainTile> quad_tree_;
    // for async write back data
    utils::TaskHandle handle_{-1};
    std::queue<utils::QuadNodeIndex> index_queue_;
    std::mutex node_mutex_;
    std::unordered_map<TerrainTileId, std::list<TerrainTileId>::const_iterator> id_to_iter_;
    std::list<TerrainTileId> lru_list_;
};

/// A world's spawn fields, stored apart from its tiles: a tile keeps only the ids of the fields over it, a field's data
/// is written once under `storage_path/spawn_fields`, and ids stay unique across sessions through `planet_ids.bin`.
class SpawnFieldStore {
public:
    explicit SpawnFieldStore(std::filesystem::path storage_path);

    /// Stores `field` under a fresh id when it has none. A field already stored under its id keeps what was stored,
    /// so a rebake does not rewrite a field others may have read. Returns the field's id.
    SpawnFieldId store(const SpawnFieldMetaData &field);

    Option<SpawnFieldMetaData> load(SpawnFieldId field_id) const;

    std::filesystem::path folder() const;

    std::filesystem::path path(SpawnFieldId field_id) const;

private:
    void loadIds();
    void writeIds() const;
    void write(const SpawnFieldMetaData &field) const;

    std::filesystem::path storage_path_;
    SpawnFieldId next_field_id_{1};
};

/// \brief heightmap based flatten terrian
/// A square terrain `length` meters across on the plane z = 0 of its own frame, centered on its origin: tile (lod, u,
/// v) covers x from -length / 2 + u * getTileSize(lod) and y likewise from v. A tile never baked is flat.
class Landscape {
public:
    /// \brief length is square length, lod_num means terrain support LOD0-LOD_{lod_num-1}, resolution is the heightmap
    /// resoltion will be 1<<resolution_power
    Landscape(f64 length, u32 lod_num = 17, u32 resolution_power = 8, std::filesystem::path storage_path = "./");

    const TerrainTile &loadTile(const utils::QuadNodeIndex &index) const;

    LandscapeNode<Landscape> *getLandscape();

    /// The heights of a tile of `resolution` cells per side that was never baked.
    Eigen::MatrixXf unbakedHeights(u32 resolution) const;

    /// The terrain height at point (x, y) of the landscape's frame, clamped to its square: the leaf tile there sampled
    /// by `sampleTileHeight`, as its patch draws it.
    f64 sampleHeight(f64 x, f64 y) const;

    /// The cell (u, v) of lod `level`'s grid at point (x, y) of the landscape's frame, clamped to its square.
    std::pair<u32, u32> mapToCell(f64 x, f64 y, u32 level) const;

    /// `water` is a leaf's `TerrainTile::water`; empty leaves all its cells dry.
    void assignTileData(const utils::QuadNodeIndex &index, const Eigen::MatrixX<u8> &weights,
                        const Eigen::MatrixXf &height, const Eigen::MatrixX<u8> &water,
                        std::unordered_set<TerrainTileId> &indices);

    /// Stores `field` and lists it on the leaves holding `touched_global_cells`, cells of the finest grid.
    SpawnFieldId addSpawnField(const SpawnFieldMetaData &field,
                               const std::unordered_set<std::pair<u32, u32>> &touched_global_cells,
                               std::unordered_set<TerrainTileId> &indices);

    Option<SpawnFieldMetaData> loadSpawnField(SpawnFieldId field_id) const;

    const SpawnFieldStore &spawnFields() const;

    void flush(const std::vector<utils::QuadNodeIndex> &indices);

    f64 length() const;
    u32 lodNum() const;
    u32 resolutionPower() const;

    bool exceedCapacity() const;

    /// \brief consume memory
    void occupyTileMemory(u32 num = 1);

    /// \brief release memory
    void releaseTileMemory(u32 num = 1);

    TerrainTileMeta estimateTileMeta(u32 id, const utils::QuadNodeIndex &index) const;

    std::filesystem::path getStorageFolder(u32 id) const;

    void recordTileFieldIds(u32 fid, const utils::QuadNodeIndex &index, const std::set<SpawnFieldId> &field_ids) {
        (void)fid;
        (void)index;
        (void)field_ids;
    }

    f64 getTileSize(u32 lod) const;

    utils::QuadNodeIndex getTileIndex(TerrainTileId flatten_id) const;

    TerrainTileId getTileFlattenId(const utils::QuadNodeIndex &index) const;

    void regionSelection(const TerrainCameraParam &camera, std::vector<TerrainTileId> &tiles) const;

private:
    // length x length square
    f64 length_;
    u32 lod_num_;
    u32 resolution_power_;
    u32 capacity_{96};
    u32 occupied_num_{0};
    std::filesystem::path storage_path_;
    SpawnFieldStore spawn_fields_;
    std::unique_ptr<LandscapeNode<Landscape>> landscape_;
};

/// \brief sphere-based planet
/// This is the most common right-handed convention (used by Cesium-like systems):
/// Face    Id	 Normal	   u direction	v direction
/// +X      0   (1,0,0)	        +Y	        +Z
/// -X      1   (-1,0,0)	    -Y	        +Z
/// +Y	    2   (0,1,0)	        -X	        +Z
/// -Y	    3   (0,-1,0)	    +X	        +Z
/// +Z	    4   (0,0,1)	        +Y	        -X
/// -Z	    5   (0,0,-1)	    +Y	        +X
class Planet {
public:
    Planet(f64 radius, u32 lod_num = 17, u32 resolution_power = 8, std::filesystem::path storage_path = "./");

    void generateTile(const GlobalPosition &gps);
    const TerrainTile &loadTile(u32 fid, const utils::QuadNodeIndex &index) const;

    /// The heights of a tile of `resolution` cells per side that was never generated: noise of a few meters.
    Eigen::MatrixXf unbakedHeights(u32 resolution) const;

    /// `water` is a leaf's `TerrainTile::water`; empty leaves all its cells dry.
    void assignTileData(u32 fid, const utils::QuadNodeIndex &index, const Eigen::MatrixX<u8> &weights,
                        const Eigen::MatrixXf &height, const Eigen::MatrixX<u8> &water,
                        std::unordered_map<u32, std::unordered_set<TerrainTileId>> &indices);
    SpawnFieldId addSpawnField(u32 fid, const SpawnFieldMetaData &field,
                               const std::unordered_set<std::pair<u32, u32>> &touched_global_cells,
                               std::unordered_map<u32, std::unordered_set<TerrainTileId>> &indices);

    bool exceedCapacity() const;

    /// \brief consume memory
    void occupyTileMemory(u32 num = 1);

    /// \brief release memory
    void releaseTileMemory(u32 num = 1);

    u32 lodNum() const;

    u32 resolutionPower() const;

    /// The mean side in meters of a tile at `lod`: a face spans a quarter great circle. The cube projection makes
    /// tiles at a face's corners smaller, down to about 0.6 of it.
    f64 getTileSize(u32 lod) const;

    f64 radius() const;

    TerrainTileMeta estimateTileMeta(u32 id, const utils::QuadNodeIndex &index) const;

    std::filesystem::path getStorageFolder(u32 id) const;

    std::filesystem::path getSpawnFieldsStorageFolder() const;

    std::filesystem::path getSpawnFieldStoragePath(SpawnFieldId field_id) const;

    bool loadSpawnField(SpawnFieldId field_id, SpawnFieldMetaData &field) const;

    void recordTileFieldIds(u32 fid, const utils::QuadNodeIndex &index, const std::set<SpawnFieldId> &field_ids);

    utils::QuadNodeIndex getTileIndex(u32 fid, TerrainTileId flatten_id) const;

    TerrainTileId getTileFlattenId(u32 fid, const utils::QuadNodeIndex &index) const;

    Eigen::Vector3d getTileCenter(u32 fid, const utils::QuadNodeIndex &index) const;

    LandscapeNode<Planet> *getLandscape(u32 idx);

    /// \brief cube coordinators a,b is [-1,1]x[-1,1]
    template <typename T> Eigen::Vector3<T> cubeFaceToXYZ(u32 face, f64 a, f64 b) const {
        static_assert(is_any_same_v<T, f32, f64>, "type should only be f32 or f64");
        return permutation_matrix_[face].cast<T>() * Eigen::Vector3<T>(a, b, 1);
    }

    void flush(u32 fid, const std::vector<utils::QuadNodeIndex> &indices);

    void regionSelection(const TerrainCameraParam &camera,
                         std::unordered_map<u32, std::vector<TerrainTileId>> &tiles) const;

    /// The terrain height above the sphere toward ECEF `direction` (unit or not): the leaf tile there sampled by
    /// `sampleTileHeight`, as its patch draws it. A leaf that was never generated loads as `loadTile` makes it.
    f64 sampleHeight(const Eigen::Vector3d &direction) const;

    static u32 directionToFace(const Eigen::Vector3d &direction);

    static std::tuple<u32, u32, u32> mapToTile(const Eigen::Vector3d &direction, u32 level);

    /// \brief Fractional counterpart of mapToTile: returns the face plus the
    /// continuous cell coordinates (u, v) in [0, 2^level], where a cell's
    /// center sits at integer+0.5. This is the exact inverse of the
    /// cubeFaceToXYZ-based cell-center map, used to rasterize polygons in
    /// cell-index space (no per-cell projection).
    static std::tuple<u32, f64, f64> mapToTileFractional(const Eigen::Vector3d &direction, u32 level);

private:
    static Eigen::Vector3d directionToCubeFaceLocal(u32 face, const Eigen::Vector3d &direction);
    static Eigen::Vector2d directionToCubeFaceUV(u32 face, const Eigen::Vector3d &direction);
    /// \brief [a, b] to [u, v]
    std::pair<f64, f64> tangentWarpFunction(f64 a, f64 b) const;
    /// \brief [u, v] to [a, b]
    std::pair<f64, f64> inverseTangentWarpFunction(f64 u, f64 v) const;
    f64 radius_;
    u32 lod_num_;
    u32 resolution_power_;
    u32 capacity_{96};
    u32 occupied_num_{0};
    std::filesystem::path storage_path_;
    SpawnFieldStore spawn_fields_;
    // cube-sphere
    std::array<std::unique_ptr<LandscapeNode<Planet>>, 6> landscapes_;
    static const std::array<Eigen::Matrix3i, 6> permutation_matrix_;
};

} // namespace vernon
#endif // DIVIDETREE_H
