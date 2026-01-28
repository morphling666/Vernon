#ifndef DIVIDETREE_H
#define DIVIDETREE_H

#include "geometry/surface_mesh/mesh_manager.h"
#include "scene/object.h"
#include "utils/quad_tree.h"
#include "utils/types.h"

namespace vernon {

class DivideTree : public Graph {
public:
    DivideTree();
    std::vector<float> height_map;
    std::vector<Eigen::Vector3f> nodes_position;
};

enum class TerrainLayerKind : u8 { Ground, Rock, Sand, Ice };

struct TerrainLayer {
    // height_min_max
    Eigen::Vector2f height_range{Eigen::Vector2f::Zero()};
    TerrainLayerKind lyr_type{TerrainLayerKind::Ground};
    f32 confidence{0};
    f32 traversibility{1};
};

struct TerrainVertex {
    f32 height{0};
    f32 confidence{0};
    TerrainLayerKind lyr_type{TerrainLayerKind::Ground};
};

struct TerrianCell {
    i32 m_idx;
    i32 n_idx;
    std::vector<TerrainLayer> layers;
};

struct TerrianChunk {
    u32 m_idx;
    u32 n_idx;
    std::vector<f32> height_map;
};

std::unordered_map<std::pair<i32, i32>, TerrianCell> buildFromPointCloud(const std::vector<Eigen::Vector3f> &points,
                                                                         f32 grid_size = 2.0f);

// +-------+-------+
// | (0,0) | (0,1) |
// +-------+-------+
// | (1,0) | (1,1) |
// +-------+-------+

class MultilayerTerrian : public Object {
public:
    MultilayerTerrian(f32 grid_size = 10.0f);
    template <typename IterTy, typename Func> void buildTerrianCells(IterTy begin, IterTy end, Func &&func) {
        std::unordered_set<std::pair<i32, i32>> new_cells;
        for (auto iter = begin; iter != end; ++iter) {
            TerrianCell cell = std::forward<Func>(func)(*iter);
            if (insertTerrianCell(cell)) {
                // new cell
                new_cells.insert({cell.m_idx, cell.n_idx});
            }
        }
        buildMeshData(new_cells);
    }
    const geometry::SurfaceMeshAttrBuffer &attributeBuffer() const;

private:
    bool insertTerrianCell(const TerrianCell &cell);
    // should support incremental build
    void buildMeshData(const std::unordered_set<std::pair<i32, i32>> &cells);
    // x coord
    u32 width_;
    // y coord
    u32 height_;
    f32 grid_size_;
    std::unordered_map<std::pair<i32, i32>, TerrianCell> cells_;
    geometry::SurfaceMeshProxy proxy_;
    NonDeformableMeshComponent *comp_{nullptr};
    utils::QuadTree quad_tree_;
};

struct GlobalPosition {
    // 纬度
    f32 latitude{0};
    // 经度
    f32 longitude{0};
    // 海拔
    f32 altitude{0};
};

/// \brief heightmap based terrian
class Landscape : public Object {
public:
    Landscape(f32 grid_size = 10.0f);
    template <typename IterTy, typename Func> void buildTerrianCells(IterTy begin, IterTy end, Func &&func) {
        std::unordered_set<std::pair<i32, i32>> new_cells;
        for (auto iter = begin; iter != end; ++iter) {
            TerrianCell cell = std::forward<Func>(func)(*iter);
            if (insertTerrianCell(cell)) {
                // new cell
                new_cells.insert({cell.m_idx, cell.n_idx});
            }
        }
        buildMeshData(new_cells);
    }
    std::unordered_map<std::pair<i32, i32>, TerrianCell>
    buildFromPointCloud(const std::vector<Eigen::Vector3f> &points);

private:
    bool insertTerrianCell(const TerrianCell &cell);
    // should support incremental build
    void buildMeshData(const std::unordered_set<std::pair<i32, i32>> &cells);
    // x coord
    u32 width_;
    // y coord
    u32 height_;
    f32 grid_size_;
    std::unordered_map<std::pair<i32, i32>, TerrianCell> cells_;
    NonDeformableMeshComponent *comp_{nullptr};
    utils::QuadTree quad_tree_;
};

class Planet {
public:
    Planet(f64 radius, u32 chunk_lod = 12, u32 max_lod = 20);
    void fromPointsCloud(const std::string &label, const Eigen::Ref<const Eigen::MatrixXd> &world_pos,
                         const Eigen::Ref<const Eigen::VectorXd> &confidence);

private:
    static Eigen::Vector3d gpsToUnit(f64 latitude, f64 longitude);

    static u32 directionToFace(const Eigen::Vector3d &direction);

    static std::tuple<u32, u32, u32> mapToTile(const Eigen::Vector3d &direction, u32 level);

    f64 radius_;
    u32 chunk_lod_;
    u32 max_lod_;
    // cube-sphere
    std::array<std::unique_ptr<Landscape>, 6> landscapes_;
};

} // namespace vernon
#endif // DIVIDETREE_H
