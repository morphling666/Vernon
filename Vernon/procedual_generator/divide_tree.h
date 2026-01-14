#ifndef DIVIDETREE_H
#define DIVIDETREE_H

#include "geometry/surface_mesh/mesh_manager.h"
#include "scene/object.h"
#include "utils/graph.h"
#include "utils/quad_tree.h"
#include "utils/types.h"
#include <unordered_map>
#include <utility>
#include <vector>

namespace vernon {

class DivideTree : public Graph {
public:
    DivideTree();
    std::vector<float> height_map;
    std::vector<Eigen::Vector3f> nodes_position;
};

enum class TerrianLayerType : u8 { Ground, Rock, Sand, Ice };

struct TerrianLayer {
    // top 4 corner
    Eigen::Vector4f height_max{Eigen::Vector4f::Zero()};
    // bottom 4 corner
    Eigen::Vector4f height_min{Eigen::Vector4f::Zero()};
    TerrianLayerType lyr_type{TerrianLayerType::Ground};
    f32 traversibility{1};
};
struct TerrianCell {
    i32 m_idx;
    i32 n_idx;
    std::vector<TerrianLayer> layers;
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

    usize uniqueCellIndex(u32 m, u32 n) const;
    usize uniqueVertexIndex(u32 m, u32 n) const;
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

} // namespace vernon
#endif // DIVIDETREE_H
