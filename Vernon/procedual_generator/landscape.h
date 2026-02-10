#ifndef DIVIDETREE_H
#define DIVIDETREE_H

#include "geometry/common/frustum.hpp"
#include "reflection/serialization.h"
#include "scene/object.h"
#include "utils/quad_tree.h"
#include "utils/types.h"
#include <filesystem>
#include <list>
#include <unordered_map>

namespace vernon {

enum class TerrainLayerKind : u8 { Ground, Grass, Rock, Sand, Ice, Size };

enum class TerrainMeshKind : u8 { Building, Car, Tree, Size };

using LayerWeight = Eigen::Vector<f32, static_cast<int>(TerrainLayerKind::Size)>;

/// \brief for multi-layer terrain
struct TerrainVolumeLayer {
    // height_min_max
    Eigen::Vector2f height_range{Eigen::Vector2f::Zero()};
    TerrainLayerKind lyr_type{TerrainLayerKind::Ground};
    f32 confidence{0};
};

/// \brief for multi-layer terrain
struct TerrainVolumCell {
    i32 m_idx;
    i32 n_idx;
    std::vector<TerrainVolumeLayer> layers;
};

// heightmap based terrain

struct TerrainSurfaceCell {
    f32 height{0};
    f32 confidence{0};
    LayerWeight lyr_weight{LayerWeight::Zero()};
};

struct MeshMetaData {
    void serialize(BinarySerializer &serialier) const;
    void deserialize(BinaryDeserializer &deserializer);
    TerrainMeshKind kind;
    Eigen::Vector3f size;
    Eigen::Vector3f center;
    Eigen::Matrix3f orient;
};

struct TerrainChunk {
    void serialize(BinarySerializer &serialier) const;
    void deserialize(BinaryDeserializer &deserializer);
    std::unordered_map<std::pair<u32, u32>, std::vector<MeshMetaData>> meshes;
    Eigen::MatrixXf height_map;
    Eigen::MatrixXf confidence;
    std::vector<LayerWeight> layer_weight;
    SphereBound3d sp_bound;
    f32 geometric_error{0};
};

struct TerrainChunkNew {
    std::unordered_map<std::pair<u32, u32>, std::vector<MeshMetaData>> meshes;
    Eigen::MatrixX<u8> height_map;
    Eigen::MatrixX<u8> confidence;
    std::vector<Eigen::Vector<u8, static_cast<int>(TerrainLayerKind::Size)>> layer_weight;
    SphereBound3d sp_bound;
    f32 height_min;
    f32 height_max;
    f32 geometric_error{0};
};

using TerrainChunkId = u64;

/// \brief gps data
struct GlobalPosition {
    /// \brief ECEF(Earth-centered Earth-fixed)
    static Eigen::Vector3d gpsToUnit(f64 latitude, f64 longitude);
    Eigen::Vector3d gpsToUnit() const;
    /// \brief ENU(East-North-Up (local tangent))
    Eigen::Matrix3d getENUBasis() const;
    // 纬度
    f64 latitude{0};
    // 经度
    f64 longitude{0};
    // 海拔
    f64 altitude{0};
};

/// \brief heightmap based terrian
class Landscape : public Primitive3f {
public:
    /// \brief length is square length, lod_num means terrain support LOD0-LOD_{lod_num-1}, resolution is the heightmap
    /// resoltion will be 1<<resolution_power
    Landscape(f64 length, u32 lod_num = 17, u32 resolution_power = 8, std::filesystem::path storage_path = "./");

    void addChunk(u32 lod, u32 m_idx, u32 n_idx, Eigen::MatrixXf height_map);
    const TerrainChunk &loadChunk(u32 lod, u32 m_idx, u32 n_idx) const;

    u32 lodNum() const;
    u32 resolutionPower() const;

    f64 getChunkSize(u32 lod) const;

    bool spawnMeshes(const std::unordered_map<std::pair<u32, u32>, std::vector<MeshMetaData>> &meshes);

    void fromPointsCloud(std::unordered_map<std::pair<u32, u32>, std::vector<TerrainSurfaceCell>> &points_cloud);

    void regionSelection(const Frustum3d &frustum) const;

private:
    void lruEvict();
    void recursiveVisitNode(const utils::QuadNode<TerrainChunkId> &node, const Frustum3d &frustum,
                            std::vector<TerrainChunkId> &chunks) const;
    f32 computeSSE(const TerrainChunk &chunk, const Eigen::Vector3f &view_point, f32 screen_height, f32 fov_y) const;

    void loadChunkFromStorage(TerrainChunkId flatten_id);
    // should support incremental build
    void buildMeshData(const std::unordered_set<std::pair<i32, i32>> &cells);
    // length x length square
    f64 length_;
    u32 resolution_power_;
    std::filesystem::path storage_path_;
    std::unordered_map<TerrainChunkId, TerrainChunk> chunk_data_;
    std::unordered_map<TerrainChunkId, std::list<TerrainChunkId>::const_iterator> id_to_iter_;
    std::list<TerrainChunkId> lru_list_;
    utils::QuadTree<TerrainChunkId> quad_tree_;
};

/// \brief sphere-based planet
class Planet {
public:
    Planet(f64 radius, u32 lod_num = 17, u32 resolution_power = 8, std::filesystem::path storage_path = "./");

    void generateChunk(const GlobalPosition &gps);
    const TerrainChunk &loadChunk(u32 fid, u32 lod, u32 m_idx, u32 n_idx) const;

    u32 lodNum() const;
    u32 resolutionPower() const;

    f64 getChunkSize(u32 lod) const;

    f64 radius() const;

    Landscape *getLandscape(u32 idx);

    void regionSelection(const Frustum3d &frustum) const;

    static u32 directionToFace(const Eigen::Vector3d &direction);

    static std::tuple<u32, u32, u32> mapToTile(const Eigen::Vector3d &direction, u32 level);

private:
    f64 radius_;
    u32 lod_num_;
    // cube-sphere
    std::array<std::unique_ptr<Landscape>, 6> landscapes_;
};

} // namespace vernon
#endif // DIVIDETREE_H
