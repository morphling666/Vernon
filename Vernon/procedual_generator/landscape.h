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
    i32 u_idx;
    i32 v_idx;
    std::vector<TerrainVolumeLayer> layers;
};

// heightmap based terrain

struct MeshMetaData {
    void serialize(BinarySerializer &serialier) const;
    void deserialize(BinaryDeserializer &deserializer);
    TerrainMeshKind kind;
    Eigen::Vector3f size;
    Eigen::Vector3f center;
    Eigen::Matrix3f orient;
};

struct TerrainSurfaceCell {
    f32 height{0};
    f32 confidence{0};
    TerrainLayerKind kind{TerrainLayerKind::Ground};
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

struct TerrainChunkNew {
    std::unordered_map<std::pair<u32, u32>, std::vector<MeshMetaData>> meshes;
    Eigen::MatrixX<u8> height_map;
    Eigen::MatrixX<u8> confidence;
    std::vector<Eigen::Vector<u8, static_cast<int>(TerrainLayerKind::Size)>> layer_weight;
    f32 height_min;
    f32 height_max;
};

using TerrainChunkId = u64;

/// \brief gps data
struct GlobalPosition {
    /// \brief ECEF(Earth-centered Earth-fixed)
    static Eigen::Vector3d gpsToUnit(f64 latitude, f64 longitude);
    Eigen::Vector3d gpsToUnit() const;
    /// \brief ENU(East-North-Up (local tangent))
    Eigen::Matrix3d getENUBasis() const;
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

enum class ChunkReside : u8 { None, InMemory, InStorage };

using TerrainChunkMetaEstimator = std::function<TerrainChunkMeta(u32, u32, u32)>;

/// \brief heightmap based terrian
class Landscape : public Primitive3f {
public:
    /// \brief length is square length, lod_num means terrain support LOD0-LOD_{lod_num-1}, resolution is the heightmap
    /// resoltion will be 1<<resolution_power
    Landscape(f64 length, TerrainChunkMetaEstimator estimator, u32 lod_num = 17, u32 resolution_power = 8,
              std::filesystem::path storage_path = "./");

    void addChunk(u32 lod, u32 u_idx, u32 v_idx, Eigen::MatrixXf height_map);
    const TerrainChunk &loadChunk(const utils::QuadNodeIndex &index);

    u32 lodNum() const;
    u32 resolutionPower() const;

    f64 getChunkSize(u32 lod) const;

    utils::QuadNodeIndex getChunkIndex(TerrainChunkId flatten_id) const;

    TerrainChunkId getChunkFlattenId(const utils::QuadNodeIndex &index) const;

    void fromTerrainCells(std::unordered_map<std::pair<u32, u32>, TerrainCell> &cells);

    void regionSelection(const TerrainCameraParam &camera, std::vector<TerrainChunkId> &chunks) const;

private:
    void lruEvict();
    ChunkReside hasChunk(const utils::QuadNodeIndex &index) const;
    void recursiveVisitNode(const utils::QuadNodeIndex &index, const TerrainCameraParam &camera,
                            std::vector<TerrainChunkId> &chunks) const;
    f32 computeSSE(const TerrainChunk &chunk, const TerrainCameraParam &camera) const;

    void loadChunkFromStorage(const utils::QuadNodeIndex &index);

    // length x length square
    f64 length_;
    u32 resolution_power_;
    TerrainChunkMetaEstimator estimator_;
    std::filesystem::path storage_path_;
    // std::unordered_map<TerrainChunkId, TerrainChunk> chunk_data_;
    std::unordered_map<TerrainChunkId, std::list<TerrainChunkId>::const_iterator> id_to_iter_;
    std::list<TerrainChunkId> lru_list_;
    utils::QuadTree<TerrainChunk> quad_tree_;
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

    u32 lodNum() const;
    u32 resolutionPower() const;

    f64 getChunkSize(u32 lod) const;

    f64 radius() const;

    utils::QuadNodeIndex getChunkIndex(u32 fid, TerrainChunkId flatten_id) const;

    TerrainChunkId getChunkFlattenId(u32 fid, const utils::QuadNodeIndex &index) const;

    Eigen::Vector3d getChunkCenter(u32 fid, const utils::QuadNodeIndex &index) const;

    Landscape *getLandscape(u32 idx);
    /// \brief cube coordinators a,b is [-1,1]x[-1,1]
    template <typename T> Eigen::Vector3<T> cubeFaceToXYZ(u32 face, f64 a, f64 b) const {
        static_assert(is_any_same_v<T, f32, f64>, "type should only be f32 or f64");
        return permutation_matrix_[face].cast<T>() * Eigen::Vector3<T>(a, b, 1);
    }

    void regionSelection(const TerrainCameraParam &camera,
                         std::unordered_map<u32, std::vector<TerrainChunkId>> &chunks) const;

    static u32 directionToFace(const Eigen::Vector3d &direction);

    static std::tuple<u32, u32, u32> mapToTile(const Eigen::Vector3d &direction, u32 level);

private:
    /// \brief [a, b] to [u, v]
    std::pair<f64, f64> tangentWarpFunction(f64 a, f64 b) const;
    /// \brief [u, v] to [a, b]
    std::pair<f64, f64> inverseTangentWarpFunction(f64 u, f64 v) const;
    f64 radius_;
    u32 lod_num_;
    // cube-sphere
    std::array<std::unique_ptr<Landscape>, 6> landscapes_;
    std::array<Eigen::Matrix3i, 6> permutation_matrix_;
};

} // namespace vernon
#endif // DIVIDETREE_H
