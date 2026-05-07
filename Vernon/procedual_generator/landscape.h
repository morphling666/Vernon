#ifndef VERNON_LANDSCAPE_H
#define VERNON_LANDSCAPE_H

#include "render/camera.h"
#include "utils/parallel.h"
#include "utils/quad_tree.h"
#include "utils/serialization.h"
#include "utils/types.h"
#include <filesystem>
#include <queue>
#include <system_error>

namespace vernon {

constexpr u32 k_max_meshes_per_terrain_chunk = 15;
constexpr f32 k_mesh_only_terrain_confidence = 0.05F;

enum class TerrainLayerKind : u8 {
    Dirt = 0,     // earth, dirt track, land, path — bare soil (your old "Ground")
    Pavement = 1, // road, sidewalk, runway, bridge, floor — hard man-made
    Grass = 2,    // grass, field — green vegetation
    Sand = 3,     // sand — beach / dry granular
    Water = 4,    // water — river, lake, sea, swimming pool
    Size
};

// IMPORTANT: ordinals are persisted in MeshMetaData via a u8 cast. Keep the
// existing entries (Building=0, Car=1, Tree=2) at their slots and append new
// kinds before `Size`, otherwise old terrain_data/*.bin chunks will load with
// the wrong kind.
//
// `Car` is a misnomer kept for backwards compatibility — it covers every
// wheeled/flying/floating vehicle (bus, truck, van, boat, airplane, bicycle,
// motorbike, tank, ...). The mesh chosen on the UE side picks a variant
// based on the `MeshMetaData::size` AABB.
//
// `Fallback` is the catch-all for ADE20K labels that don't cleanly fit any
// specific kind (mostly indoor furniture seen by accident in outdoor
// scenes). The UE app should resolve `Fallback` to a generic placeholder
// mesh — usually a low-poly box scaled to the metadata AABB.
enum class TerrainMeshKind : u8 {
    Building = 0,
    Car = 1,
    Tree = 2,
    Pole = 3,
    StreetProp = 4,
    Fence = 5,
    Rock = 6,
    Person = 7,
    Fallback = 8
};

using LayerWeight = Eigen::Vector<f32, static_cast<int>(TerrainLayerKind::Size)>;

/// \brief for multi-layer terrain
struct TerrainVolumeLayer {
    // height_min_max
    Eigen::Vector2f height_range{Eigen::Vector2f::Zero()};
    TerrainLayerKind lyr_type{TerrainLayerKind::Dirt};
    f32 confidence{0};
};

/// \brief for multi-layer terrain
struct TerrainVolumCell {
    i32 u_idx;
    i32 v_idx;
    std::vector<TerrainVolumeLayer> layers;
};

// heightmap based terrain

struct MeshMetaData {
    void serialize(BinarySerializer &serialier) const;
    void deserialize(BinaryDeserializer &deserializer);
    TerrainMeshKind kind;
    f32 center_height;
    f32 yaw;
    Eigen::Vector3f size;
};

struct TerrainSurfaceCell {
    f32 height{0};
    f32 confidence{0};
    TerrainLayerKind kind{TerrainLayerKind::Dirt};
};

using TerrainCell = std::pair<std::vector<TerrainSurfaceCell>, std::vector<MeshMetaData>>;

struct TerrainChunkMeta {
    SphereBound3d sp_bound;
    f32 geometric_error{0};
};

struct TerrainChunk {
    void serialize(BinarySerializer &serialier) const;
    void deserialize(BinaryDeserializer &deserializer);
    std::unordered_map<std::pair<u32, u32>, std::vector<MeshMetaData>> meshes;
    Eigen::MatrixXf height_map;
    Eigen::MatrixXf confidence;
    std::vector<LayerWeight> layer_weight;
    TerrainChunkMeta meta_data;
};

using TerrainChunkId = u64;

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
    Frustum3d frustum;
    // Global precise
    Eigen::Vector3d position_ecef; // f64
    Eigen::Matrix3d rotation_ecef; // f64

    f32 screen_height;
    f32 screen_width;
    f32 fov;
};

TerrainCameraParam calculateTerrainCameraParam(const PerspectiveCamera &camera, const Eigen::Vector3d &anchor_ecef,
                                               const Eigen::Matrix3d &enu_basis);

enum class ChunkReside : u8 { None, InMemory, InStorage };

/// \brief Landscape node on uv space
template <typename PNode> class LandscapeNode {
public:
    LandscapeNode(PNode *parent, u32 id = 0) : id_(id), parent_(parent), quad_tree_(parent->lodNum()) {
        // create thread to write back data
        /// TODO: fix dead-lock bug
        // handle_ = utils::TaskGraphManager::createTask(utils::ExecThreadKind::WorkerThread, [this]() {
        //     while (!finished_) {
        //         bool empty = true;
        //         {
        //             std::lock_guard<std::mutex> lock(node_mutex_);
        //             empty = index_queue_.empty();
        //         }
        //         if (!empty) {
        //             const auto &index = index_queue_.front();
        //             TerrainChunk &chunk = quad_tree_.getNodeData(index);
        //             StableSerializer serializer;
        //             auto path = parent_->getStorageFolder(id_);
        //             path.append(utils::format("lod{}_u{}_v{}.bin", index.lod, index.u_idx, index.v_idx));
        //             serializer.write(path.string(), chunk);
        //             // remove from queue
        //             std::lock_guard<std::mutex> lock(node_mutex_);
        //             index_queue_.pop();
        //         }
        //     }
        // });
        // std::cout << "storage path:" << std::filesystem::absolute(parent_->getStorageFolder(id_)) << std::endl;
    }

    void addChunk(u32 lod, u32 u_idx, u32 v_idx, Eigen::MatrixXf height_map) {
        u32 leaf_lod = quad_tree_.lodNum() - 1;
        u32 resolution_power = parent_->resolutionPower();
        u32 resolution = 1 << resolution_power;
        utils::QuadNodeIndex index{leaf_lod, u_idx, v_idx};
        bool is_exist = quad_tree_.hasNode(index);
        auto reside = hasChunk(index);
        TerrainChunkId flatten_id = quad_tree_.indexToFlattenId(index);
        if (reside == ChunkReside::None) {
            // write back to binary if memory is high
            lruEvict();
            // insert node
            TerrainChunk chunk;
            chunk.height_map = std::move(height_map);
            chunk.confidence = Eigen::MatrixXf::Ones(resolution, resolution);
            chunk.layer_weight.resize(resolution * resolution, LayerWeight::Zero());
            chunk.meta_data = parent_->estimateChunkMeta(id_, index);
            quad_tree_.insert(index, std::move(chunk));
            // insert front
            lru_list_.emplace_front(flatten_id);
            id_to_iter_[flatten_id] = lru_list_.begin();
        }
    }
    const TerrainChunk &loadChunk(const utils::QuadNodeIndex &index) {
        auto reside = hasChunk(index);
        u32 resolution_power = parent_->resolutionPower();
        u32 leaf_res = 1 << resolution_power;
        u32 leaf_lod = quad_tree_.lodNum() - 1;
        if (reside == ChunkReside::None) {
            // VERNON_PANIC("terrain chunk (lod{},u{},v{}) not exist", index.lod, index.u_idx, index.v_idx);
            u32 lod_res = leaf_res >> (leaf_lod - index.lod);
            TerrainChunk chunk;
            chunk.height_map = Eigen::MatrixXf::Random(lod_res, lod_res) * 4;
            chunk.meta_data = parent_->estimateChunkMeta(id_, index);
            quad_tree_.insert(index, std::move(chunk));
        } else if (reside == ChunkReside::InStorage) {
            lruEvict();
            loadChunkFromStorage(index);
        }
        return quad_tree_.node(index).data;
    }

    utils::QuadNodeIndex getChunkIndex(TerrainChunkId flatten_id) const {
        return quad_tree_.flattenIdToIndex(flatten_id);
    }

    TerrainChunkId getChunkFlattenId(const utils::QuadNodeIndex &index) const {
        return quad_tree_.indexToFlattenId(index);
    }

    /// \brief Bake a frame's worth of per-cell terrain samples into the
    /// landscape's leaf chunks. Updates the height map, confidence, and layer
    /// weight at each touched cell, and records every touched chunk in
    /// \p indices for later flush.
    ///
    /// PERF NOTE: avoid (re)introducing scratch unordered_maps keyed on the
    /// per-cell grid here. Each pixel from a 1080p depth frame can produce its
    /// own grid cell, so any per-cell heap allocation explodes the cold-heap
    /// cost on Windows. The accumulators below are intentionally stack-local.
    /// See `doc/terrain_perf.md` for the full breakdown.
    void fromTerrainCells(const std::unordered_map<std::pair<u32, u32>, TerrainCell> &cells,
                          std::unordered_set<TerrainChunkId> &indices) {
        u32 leaf_lod = quad_tree_.lodNum() - 1;
        u32 resolution_power = parent_->resolutionPower();
        u32 resolution = 1 << resolution_power;

        for (const auto &[grid, cell] : cells) {
            const auto &points = cell.first;
            const auto &meshes = cell.second;

            // Per-cell weight totals — stack only, no heap, no map.
            f32 total_weight = 0.0f;
            LayerWeight layer_weight = LayerWeight::Zero();
            for (const auto &point : points) {
                total_weight += point.confidence;
                layer_weight(static_cast<i32>(point.kind)) += point.confidence;
            }
            const bool has_terrain = !points.empty() && total_weight > 1e-6f;

            u32 u_idx = grid.first / resolution;
            u32 v_idx = grid.second / resolution;
            u32 u_internal_idx = grid.first % resolution;
            u32 v_internal_idx = grid.second % resolution;
            std::pair<u32, u32> internal_grid(u_internal_idx, v_internal_idx);
            utils::QuadNodeIndex index{leaf_lod, u_idx, v_idx};

            bool update_terrain = has_terrain;
            bool update_mesh = !meshes.empty();
            auto reside = hasChunk(index);
            TerrainChunkId flatten_id = quad_tree_.indexToFlattenId(index);
            if (reside == ChunkReside::None) {
                lruEvict();
                TerrainChunk chunk;
                chunk.height_map = Eigen::MatrixXf::Zero(resolution, resolution);
                chunk.confidence = Eigen::MatrixXf::Zero(resolution, resolution);
                chunk.layer_weight.assign(resolution * resolution, LayerWeight::Zero());
                chunk.meta_data = parent_->estimateChunkMeta(id_, index);
                quad_tree_.insert(index, std::move(chunk));
                lru_list_.emplace_front(flatten_id);
                id_to_iter_[flatten_id] = lru_list_.begin();
            } else {
                if (reside == ChunkReside::InStorage) {
                    lruEvict();
                    loadChunkFromStorage(index);
                } else {
                    auto iter = id_to_iter_[flatten_id];
                    lru_list_.splice(lru_list_.begin(), lru_list_, iter);
                }
                TerrainChunk &chunk = quad_tree_.getNodeData(index);
                if (chunk.confidence(u_internal_idx, v_internal_idx) > 0.6f) {
                    // exceeded confidence bound, skip update height
                    update_terrain = false;
                }
                if (update_mesh) {
                    auto mesh_iter = chunk.meshes.find(internal_grid);
                    if (mesh_iter != chunk.meshes.end() && mesh_iter->second.size() > 2) {
                        // exceeded mesh bound, skip update mesh
                        update_mesh = false;
                    }
                }
            }
            TerrainChunk &chunk = quad_tree_.getNodeData(index);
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
                chunk.height_map(u_internal_idx, v_internal_idx) = height;
                chunk.confidence(u_internal_idx, v_internal_idx) = conf;
                chunk.layer_weight[(u_internal_idx * resolution) + v_internal_idx] = layer_weight / total_weight;
            }
            if (update_mesh) {
                // Only touch chunk.meshes when there is something to add — this
                // avoids millions of empty-vector insertions on terrain-only
                // frames.
                auto &dst = chunk.meshes[internal_grid];
                u32 remaining_mesh_slots = remainingMeshSlots(chunk);
                bool inserted_mesh = remaining_mesh_slots > 0 && appendUniqueMeshes(dst, meshes, remaining_mesh_slots);
                if (inserted_mesh) {
                    if (!has_terrain && chunk.confidence(u_internal_idx, v_internal_idx) < 1e-6) {
                        chunk.height_map(u_internal_idx, v_internal_idx) = meshBottomHeight(dst.back());
                        chunk.confidence(u_internal_idx, v_internal_idx) = k_mesh_only_terrain_confidence;
                    }
                    indices.insert(flatten_id);
                }
            }
        }
    }

    void flush(const std::vector<utils::QuadNodeIndex> &indices) {
        // write to storage
        // std::cout << "flush fid=" << id_ << std::endl;
        for (const auto &index : indices) {
            writeChunkToStorage(index, quad_tree_.getNodeData(index));
        }
    }

    void regionSelection(const TerrainCameraParam &camera, std::vector<TerrainChunkId> &chunks) const {
        recursiveVisitNode(utils::QuadNodeIndex{0, 0, 0}, camera, chunks);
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
        return appendUniqueMeshes(dst, meshes, k_max_meshes_per_terrain_chunk);
    }

    static bool appendUniqueMeshes(std::vector<MeshMetaData> &dst, const std::vector<MeshMetaData> &meshes,
                                   u32 max_insertions) {
        bool inserted_mesh = false;
        for (const auto &mesh : meshes) {
            if (max_insertions == 0) {
                break;
            }
            auto iter = std::find_if(dst.begin(), dst.end(),
                                     [&mesh](const MeshMetaData &existing) { return existing.kind == mesh.kind; });
            if (iter != dst.end()) {
                continue;
            }
            dst.emplace_back(mesh);
            inserted_mesh = true;
            --max_insertions;
        }
        return inserted_mesh;
    }

    static u32 meshCount(const TerrainChunk &chunk) {
        u32 count = 0;
        for (const auto &entry : chunk.meshes) {
            count += static_cast<u32>(entry.second.size());
        }
        return count;
    }

    static u32 remainingMeshSlots(const TerrainChunk &chunk) {
        u32 count = meshCount(chunk);
        return count < k_max_meshes_per_terrain_chunk ? k_max_meshes_per_terrain_chunk - count : 0;
    }

    static f32 meshBottomHeight(const MeshMetaData &mesh) { return mesh.center_height - (mesh.size.z() * 0.5F); }

    void lruEvict() {
        while (parent_->exceedCapacity() && !lru_list_.empty()) {
            // evict last chunk
            TerrainChunkId id = lru_list_.back();
            // write to bin
            const auto &index = quad_tree_.flattenIdToIndex(id);
            TerrainChunk &chunk = quad_tree_.getNodeData(index);

            writeChunkToStorage(index, chunk);

            parent_->releaseChunkMemory();
            quad_tree_.erase(index);
            id_to_iter_.erase(id);
            lru_list_.pop_back();
        }
    }
    void writeChunkToStorage(const utils::QuadNodeIndex &index, const TerrainChunk &chunk) {
        namespace fs = std::filesystem;
        auto final_path = parent_->getStorageFolder(id_);
        final_path.append(utils::format("lod{}_u{}_v{}.bin", index.lod, index.u_idx, index.v_idx));
        // u32 rows = chunk.height_map.rows();
        // u32 cols = chunk.height_map.cols();
        // for (u32 i = 0; i < rows; ++i) {
        //     for (u32 j = 0; j < cols; ++j) {
        //         std::cout << "internal (" << i << ", " << j << "): confidence: " << chunk.confidence(i, j)
        //                   << " height: " << chunk.height_map(i, j) << std::endl;
        //     }
        // }
        // for (const auto &[uv, meshes] : chunk.meshes) {
        //     for (const auto &mesh : meshes) {
        //         std::cout << "mesh (" << uv.first << ", " << uv.second << "): " << static_cast<int>(mesh.kind)
        //                   << " center: " << mesh.center_height << " size: " << mesh.size.transpose()
        //                   << " orient: " << mesh.orient.transpose() << std::endl;
        //     }
        // }
        // Atomic publish: serialize into a sibling .tmp on the SAME
        // directory (intra-filesystem rename is atomic, cross-filesystem
        // rename is not), then rename it over the final path. fs::rename
        // lowers to rename(2) on POSIX and MoveFileExW with
        // MOVEFILE_REPLACE_EXISTING on Windows; both atomically swap the
        // directory entry, so a concurrent reader sees either the previous
        // complete file or the new complete file -- never a half-written
        // one. No fsync(): we want race-safety vs concurrent readers, not
        // crash-durability (chunks are regenerable from source frames).
        //
        // Plain `.tmp` is fine because writes to the same chunk are
        // serialized on a single thread today (the worker-thread variant
        // in this class's constructor is commented out). If you ever
        // re-enable concurrent writers to the same chunk, switch to a
        // unique suffix to avoid two writers clobbering the same .tmp.
        auto tmp_path = final_path;
        tmp_path += ".tmp";

        StableSerializer serializer;
        serializer.write(tmp_path.string(), chunk);

        // Windows quirk: if a reader currently holds final_path open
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
            fs::rename(tmp_path, final_path, ec);
            if (!ec) {
                return;
            }
            if (attempt + 1 < max_attemps) {
                // 1ms, 2ms, 4ms, 8ms backoff -> 15 ms worst case.
                std::this_thread::sleep_for(std::chrono::milliseconds(1 << attempt));
            }
        }
        std::cerr << "writeChunkToStorage: rename failed " << tmp_path << " -> " << final_path << ": " << ec.message()
                  << std::endl;
        std::error_code rm_ec;
        fs::remove(tmp_path, rm_ec);
    }
    ChunkReside hasChunk(const utils::QuadNodeIndex &index) const {
        if (quad_tree_.hasNode(index)) {
            return ChunkReside::InMemory;
        }
        auto path = parent_->getStorageFolder(id_);
        bool in_storage = std::filesystem::exists(
            path.append(utils::format("lod{}_u{}_v{}.bin", index.lod, index.u_idx, index.v_idx)));
        return in_storage ? ChunkReside::InStorage : ChunkReside::None;
    }
    void recursiveVisitNode(const utils::QuadNodeIndex &index, const TerrainCameraParam &camera,
                            std::vector<TerrainChunkId> &chunks) const {
        u32 leaf_lod = quad_tree_.lodNum() - 1;
        TerrainChunk chunk;
        if (quad_tree_.hasNode(index)) {
            chunk = quad_tree_.node(index).data;
        } else {
            // Use default value, only need meta_data here
            chunk.meta_data = parent_->estimateChunkMeta(id_, index);
        }
        constexpr f32 base_sse = 8.0f;

        f32 sse_threshold = base_sse * (camera.screen_height / 1080.0f);

        if (camera.frustum.checkRelation(chunk.meta_data.sp_bound) == ShapeRelation::Disjoint) {
            return;
        }
        f64 distance = (chunk.meta_data.sp_bound.center() - camera.position_ecef).norm();
        bool distance_near = distance < 4000 && index.lod >= leaf_lod - 1;
        // bool distance_near = distance < 4000 && index.lod >= leaf_lod - resolution_power_;
        if ((computeSSE(chunk, camera) < sse_threshold || index.lod == leaf_lod) && distance_near) {
            // push chunk id
            chunks.emplace_back(quad_tree_.indexToFlattenId(index));
            return;
        }
        for (const auto &child : quad_tree_.children(index)) {
            recursiveVisitNode(child, camera, chunks);
        }
    }
    f32 computeSSE(const TerrainChunk &chunk, const TerrainCameraParam &camera) const {
        f32 distance = (chunk.meta_data.sp_bound.center() - camera.position_ecef).norm();
        f32 sse = (chunk.meta_data.geometric_error * camera.screen_height) / (distance * std::tan(camera.fov * 0.5f));
        return sse;
    }

    void loadChunkFromStorage(const utils::QuadNodeIndex &index) {
        TerrainChunkId flatten_id = quad_tree_.indexToFlattenId(index);
        TerrainChunk chunk;
        // write chunk to file
        StableDeserializer deserializer;
        auto path = parent_->getStorageFolder(id_);
        path.append(utils::format("lod{}_u{}_v{}.bin", index.lod, index.u_idx, index.v_idx));
        deserializer.read(path.string(), chunk);
        // update quadtree
        parent_->occupyChunkMemory();
        quad_tree_.insert(index, std::move(chunk));

        lru_list_.emplace_front(flatten_id);
        id_to_iter_[flatten_id] = lru_list_.begin();
    }

    u32 id_;
    PNode *parent_;
    std::atomic_bool finished_{false};
    utils::QuadTree<TerrainChunk> quad_tree_;
    // for async write back data
    utils::TaskHandle handle_{-1};
    std::queue<utils::QuadNodeIndex> index_queue_;
    std::mutex node_mutex_;
    std::unordered_map<TerrainChunkId, std::list<TerrainChunkId>::const_iterator> id_to_iter_;
    std::list<TerrainChunkId> lru_list_;
};

/// \brief heightmap based flatten terrian
class Landscape {
public:
    /// \brief length is square length, lod_num means terrain support LOD0-LOD_{lod_num-1}, resolution is the heightmap
    /// resoltion will be 1<<resolution_power
    Landscape(f64 length, u32 lod_num = 17, u32 resolution_power = 8, Eigen::Vector3d normal = Eigen::Vector3d(0, 0, 1),
              std::filesystem::path storage_path = "./");

    f64 length() const;
    u32 lodNum() const;
    u32 resolutionPower() const;

    bool exceedCapacity() const;

    /// \brief consume memory
    void occupyChunkMemory(u32 num = 1);

    /// \brief release memory
    void releaseChunkMemory(u32 num = 1);

    TerrainChunkMeta estimateChunkMeta(u32 id, const utils::QuadNodeIndex &index) const;

    std::filesystem::path getStorageFolder(u32 id) const;

    f64 getChunkSize(u32 lod) const;

    utils::QuadNodeIndex getChunkIndex(TerrainChunkId flatten_id) const;

    TerrainChunkId getChunkFlattenId(const utils::QuadNodeIndex &index) const;

    void regionSelection(const TerrainCameraParam &camera, std::vector<TerrainChunkId> &chunks) const;

private:
    // length x length square
    f64 length_;
    u32 lod_num_;
    u32 resolution_power_;
    u32 capacity_{36};
    u32 occupied_num_{0};
    Eigen::Vector3d normal_;
    std::filesystem::path storage_path_;
    LandscapeNode<Landscape> landscape_;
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

    void generateChunk(const GlobalPosition &gps);
    const TerrainChunk &loadChunk(u32 fid, const utils::QuadNodeIndex &index) const;

    bool exceedCapacity() const;

    /// \brief consume memory
    void occupyChunkMemory(u32 num = 1);

    /// \brief release memory
    void releaseChunkMemory(u32 num = 1);

    u32 lodNum() const;

    u32 resolutionPower() const;

    f64 getChunkSize(u32 lod) const;

    f64 radius() const;

    TerrainChunkMeta estimateChunkMeta(u32 id, const utils::QuadNodeIndex &index) const;

    std::filesystem::path getStorageFolder(u32 id) const;

    utils::QuadNodeIndex getChunkIndex(u32 fid, TerrainChunkId flatten_id) const;

    TerrainChunkId getChunkFlattenId(u32 fid, const utils::QuadNodeIndex &index) const;

    Eigen::Vector3d getChunkCenter(u32 fid, const utils::QuadNodeIndex &index) const;

    LandscapeNode<Planet> *getLandscape(u32 idx);
    /// \brief cube coordinators a,b is [-1,1]x[-1,1]
    template <typename T> Eigen::Vector3<T> cubeFaceToXYZ(u32 face, f64 a, f64 b) const {
        static_assert(is_any_same_v<T, f32, f64>, "type should only be f32 or f64");
        return permutation_matrix_[face].cast<T>() * Eigen::Vector3<T>(a, b, 1);
    }

    void flush(u32 fid, const std::vector<utils::QuadNodeIndex> &indices);

    void regionSelection(const TerrainCameraParam &camera,
                         std::unordered_map<u32, std::vector<TerrainChunkId>> &chunks) const;

    /// Bilinear-interpolate the heightmap at a given ECEF direction (unit or non-unit).
    /// Returns raw terrain height (same unit as heightmap values stored in chunks).
    /// If the chunk hasn't been generated, loadChunk creates one with random data.
    f64 sampleHeight(const Eigen::Vector3d &direction) const;

    static u32 directionToFace(const Eigen::Vector3d &direction);

    static std::tuple<u32, u32, u32> mapToTile(const Eigen::Vector3d &direction, u32 level);

private:
    /// \brief [a, b] to [u, v]
    std::pair<f64, f64> tangentWarpFunction(f64 a, f64 b) const;
    /// \brief [u, v] to [a, b]
    std::pair<f64, f64> inverseTangentWarpFunction(f64 u, f64 v) const;
    f64 radius_;
    u32 lod_num_;
    u32 resolution_power_;
    u32 capacity_{36};
    u32 occupied_num_{0};
    std::filesystem::path storage_path_;
    // cube-sphere
    std::array<std::unique_ptr<LandscapeNode<Planet>>, 6> landscapes_;
    std::array<Eigen::Matrix3i, 6> permutation_matrix_;
};

} // namespace vernon
#endif // DIVIDETREE_H
