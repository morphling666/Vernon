#include "divide_tree.h"
#include "geometry/common.h"
#include "geometry/common/common.hpp"
#include "geometry/surface_mesh/mesh_manager.h"
#include "geometry/surface_mesh/surface_mesh.h"
#include "render/material/material.h"
#include "scene/component/mesh_component.h"
#include "utils/copy_on_write.hpp"
#include "utils/format.hpp"
#include <array>
#include <limits>
#include <memory>
#include <unordered_map>
#include <utility>
#include <vector>
using namespace vernon::geometry;

namespace vernon {

DivideTree::DivideTree() {}

std::unordered_map<std::pair<i32, i32>, TerrianCell> buildFromPointCloud(const std::vector<Eigen::Vector3f> &points,
                                                                         f32 grid_size) {
    std::unordered_map<std::pair<i32, i32>, TerrianCell> cells;
    std::unordered_map<std::pair<i32, i32>, std::vector<Eigen::Vector3f>> cell_heights;
    for (const auto &point : points) {
        i32 m_idx = static_cast<i32>(point.x() / grid_size);
        i32 n_idx = static_cast<i32>(point.z() / grid_size);
        cell_heights[{m_idx, n_idx}].emplace_back(point);
    }
    f32 gap = 1.0;
    for (const auto &grid : cell_heights) {
        auto &height_stack = cell_heights[grid.first];
        std::sort(height_stack.begin(), height_stack.end(),
                  [](const auto left, const auto right) { return left.y() < right.y(); });
        Eigen::Vector4f height_min = Eigen::Vector4f::Constant(height_stack[0].y());
        Eigen::Vector4f height_max = Eigen::Vector4f::Constant(height_stack[0].y());
        TerrianLayer layer{height_max, height_min};
        for (usize i = 1; i < height_stack.size(); ++i) {
            if (height_stack[i].y() > (height_stack[i - 1].y() + gap)) {
                // new layer if gap is large than
                layer.height_max = height_max;
                layer.height_min = height_min;
                cells[grid.first].layers.emplace_back(layer);
                utils::println("gap height min={}, height max={}", layer.height_min, layer.height_max);
                // reset layer
                height_min = Eigen::Vector4f::Constant(height_stack[i].y());
                height_max = Eigen::Vector4f::Constant(height_stack[i].y());
                layer = TerrianLayer{height_max, height_min};
            } else {
                // bottom    top
                // 0 - 3    4 - 7
                // |   |    |   |
                // 1 - 2    5 - 6
                i32 corner_idx = -1;
                if (height_stack[i].x() > (0.5 + grid.first.first) * grid_size) {
                    // right part
                    if (height_stack[i].z() > (0.5 + grid.first.second) * grid_size) {
                        corner_idx = 2;
                    } else {
                        corner_idx = 3;
                    }
                } else {
                    if (height_stack[i].z() > (0.5 + grid.first.second) * grid_size) {
                        corner_idx = 1;
                    } else {
                        corner_idx = 0;
                    }
                }
                height_max(corner_idx) = std::max(height_max(corner_idx), height_stack[i].y());
                height_min(corner_idx) = std::min(height_min(corner_idx), height_stack[i].y());
            }
        }
        utils::println("last height min={}, height max={}", layer.height_min, layer.height_max);
        cells[grid.first].layers.emplace_back(layer);
        cells[grid.first].m_idx = grid.first.first;
        cells[grid.first].n_idx = grid.first.second;
    }
    return cells;
}

MultilayerTerrian::MultilayerTerrian(f32 grid_size)
    : Object("Terrian"), grid_size_(grid_size), proxy_(nullptr),
      comp_(addGeometryComponent<NonDeformableMeshComponent>("Terrian Mesh")) {

    comp_->setMesh(std::make_shared<NonDeformableMesh>());
}

bool MultilayerTerrian::insertTerrianCell(const TerrianCell &cell) {
    std::pair<i32, i32> mn_idx{cell.m_idx, cell.n_idx};
    if (!cells_.count(mn_idx)) {
        cells_[mn_idx] = cell;
        return true;
    }
    return false;
}

void MultilayerTerrian::buildMeshData(const std::unordered_set<std::pair<i32, i32>> &cells) {
    NonDeformableMesh *mesh = comp_->getMesh();
    auto *desc = mesh->getDescriptor();
    std::array<Eigen::Vector2f, 4> offsets{
        Eigen::Vector2f(-grid_size_ / 2, -grid_size_ / 2), Eigen::Vector2f(-grid_size_ / 2, grid_size_ / 2),
        Eigen::Vector2f(grid_size_ / 2, grid_size_ / 2), Eigen::Vector2f(grid_size_ / 2, -grid_size_ / 2)};
    for (const auto &grid : cells) {
        // each cell is uneven box
        usize cell_idx = uniqueCellIndex(grid.first, grid.second);
        // 0       3
        // +-------+
        // | (0,0) |
        // +-------+
        // 1       2
        auto &cell = cells_[{grid.first, grid.second}];
        Eigen::Vector2f center_pos(cell.m_idx * grid_size_, cell.n_idx * grid_size_);
        for (const auto &layer : cell.layers) {
            std::array<VertexId, 8> vids;
            for (i32 i = 0; i < 8; ++i) {
                Eigen::Vector4f height = (i / 4 == 0) ? layer.height_min : layer.height_max;
                i32 idx = i % 4;
                const Eigen::Vector2f &offset = offsets[idx];
                Eigen::Vector3f pos(center_pos.x() + offset.x(), height(idx), center_pos.y() + offset.y());
                vids[i] = desc->addVertex(pos);
            }
            std::vector<std::vector<VertexId>> boundries(1);
            f32 area = grid_size_ * grid_size_ / 2;
            IndexFace face;
            // bottom
            // FaceId fid = proxy_.addFace();
            // boundries[0] = {vids[0], vids[3], vids[2], vids[1]};
            // face.fid = fid;
            // face.boundries = boundries;
            // face.triangles.emplace_back(IndexTriangle{vids[2], vids[1], vids[0], area, Eigen::Vector3f(0, -1, 0)});
            // face.triangles.emplace_back(IndexTriangle{vids[0], vids[3], vids[2], area, Eigen::Vector3f(0, -1, 0)});
            // proxy_.addFace(face, {});
            desc->addFace({vids[0], vids[3], vids[2], vids[1]});
            // top
            // fid = proxy_.addFace();
            // boundries[0] = {vids[4], vids[5], vids[6], vids[7]};
            // face.fid = fid;
            // face.boundries = boundries;
            // face.triangles.emplace_back(IndexTriangle{vids[4], vids[5], vids[6], area, Eigen::Vector3f(0, 1, 0)});
            // face.triangles.emplace_back(IndexTriangle{vids[4], vids[6], vids[7], area, Eigen::Vector3f(0, 1, 0)});
            // proxy_.addFace(face, {});
            desc->addFace({vids[4], vids[5], vids[6], vids[7]});
            // left
            // fid = proxy_.addFace();
            // boundries[0] = {vids[0], vids[1], vids[5], vids[4]};
            // face.fid = fid;
            // face.boundries = boundries;
            // face.triangles.emplace_back(IndexTriangle{vids[0], vids[1], vids[5], area, Eigen::Vector3f(-1, 0, 0)});
            // face.triangles.emplace_back(IndexTriangle{vids[5], vids[4], vids[0], area, Eigen::Vector3f(-1, 0, 0)});
            // proxy_.addFace(face, {});
            // desc->addFace({vids[0], vids[1], vids[5], vids[4]});
            // right
            // fid = proxy_.addFace();
            // boundries[0] = {vids[2], vids[3], vids[7], vids[6]};
            // face.fid = fid;
            // face.boundries = boundries;
            // face.triangles.emplace_back(IndexTriangle{vids[2], vids[3], vids[7], area, Eigen::Vector3f(1, 0, 0)});
            // face.triangles.emplace_back(IndexTriangle{vids[7], vids[6], vids[2], area, Eigen::Vector3f(1, 0, 0)});
            // proxy_.addFace(face, {});
            // desc->addFace({vids[2], vids[3], vids[7], vids[6]});
            // front
            // fid = proxy_.addFace();
            // boundries[0] = {vids[1], vids[2], vids[6], vids[5]};
            // face.fid = fid;
            // face.boundries = boundries;
            // face.triangles.emplace_back(IndexTriangle{vids[1], vids[2], vids[6], area, Eigen::Vector3f(0, 0, 1)});
            // face.triangles.emplace_back(IndexTriangle{vids[6], vids[5], vids[1], area, Eigen::Vector3f(0, 0, 1)});
            // proxy_.addFace(face, {});
            // desc->addFace({vids[1], vids[2], vids[6], vids[5]});
            // back
            // fid = proxy_.addFace();
            // boundries[0] = {vids[3], vids[0], vids[4], vids[7]};
            // face.fid = fid;
            // face.boundries = boundries;
            // face.triangles.emplace_back(IndexTriangle{vids[3], vids[0], vids[4], area, Eigen::Vector3f(0, 0, -1)});
            // face.triangles.emplace_back(IndexTriangle{vids[4], vids[7], vids[3], area, Eigen::Vector3f(0, 0, -1)});
            // proxy_.addFace(face, {});
            // desc->addFace({vids[3], vids[0], vids[4], vids[7]});
        }
    }
    mesh->commitDescriptor();
    mesh->build();
    comp_->setMaterial(utils::makeCopyOnWrite<render::BlinnPhongMaterial>());
}

const geometry::SurfaceMeshAttrBuffer &MultilayerTerrian::attributeBuffer() const { return proxy_.attributeBuffer(); }

usize MultilayerTerrian::uniqueCellIndex(u32 m, u32 n) const {
    return m * ((width_ + grid_size_ - 1) / grid_size_) + n;
}

usize MultilayerTerrian::uniqueVertexIndex(u32 m, u32 n) const {
    i32 m_dim = (width_ + grid_size_ - 1) / grid_size_ + 1;
    return m * m_dim + n;
}

} // namespace vernon
