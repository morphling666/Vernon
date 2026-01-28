#include "divide_tree.h"
#include "geometry/common.h"
#include "geometry/surface_mesh/mesh_manager.h"
#include "geometry/surface_mesh/surface_mesh.h"
#include "render/material/material.h"
#include "scene/component/mesh_component.h"
#include "utils/copy_on_write.hpp"
#include "utils/format.hpp"
#include "utils/transform.hpp"
#include <algorithm>
#include <unordered_map>

using namespace vernon::geometry;

namespace vernon {

DivideTree::DivideTree() {}

std::unordered_map<std::pair<i32, i32>, TerrianCell> buildFromPointCloud(const std::vector<Eigen::Vector3f> &points,
                                                                         f32 grid_size) {
    std::unordered_map<std::pair<i32, i32>, TerrianCell> cells;
    std::unordered_map<std::pair<i32, i32>, std::vector<Eigen::Vector3f>> cell_heights;
    for (const auto &point : points) {
        i32 m_idx = std::round(point.x() / grid_size);
        i32 n_idx = std::round(point.z() / grid_size);
        cell_heights[{m_idx, n_idx}].emplace_back(point);
    }
    f32 gap = 1.0;
    for (const auto &grid : cell_heights) {
        auto &height_stack = cell_heights[grid.first];
        std::sort(height_stack.begin(), height_stack.end(),
                  [](const auto left, const auto right) { return left.y() < right.y(); });
        Eigen::Vector2f height_range = Eigen::Vector2f::Constant(height_stack[0].y());
        TerrainLayer layer{height_range};
        for (usize i = 1; i < height_stack.size(); ++i) {
            if (height_stack[i].y() > (height_stack[i - 1].y() + gap)) {
                // new layer if gap is large than
                layer.height_range = height_range;
                cells[grid.first].layers.emplace_back(layer);
                utils::println("gap height range={}", layer.height_range);
                // reset layer
                height_range = Eigen::Vector2f::Constant(height_stack[i].y());
                layer = TerrainLayer{height_range};
            } else {
                // min
                height_range(0) = std::min(height_range(0), height_stack[i].y());
                // max
                height_range(1) = std::max(height_range(0), height_stack[i].y());
            }
        }
        utils::println("last height range={}", layer.height_range);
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
    auto add_vertex = [](const TerrainLayer &layer,
                         const std::vector<TerrainLayer> &adj_layers) -> Option<TerrainLayer> {
        for (const auto &adj_layer : adj_layers) {
            // range should have intersection
            //              height_max
            //  height_max ------------
            //  -----------
            //             ------------
            //  ----------- height_min
            //  height_min
            if (layer.height_range(0) < adj_layer.height_range(1) &&
                layer.height_range(1) > adj_layer.height_range(0)) {
                // edge
                if (std::abs(layer.height_range(0) - adj_layer.height_range(0)) < 0.3 &&
                    std::abs(layer.height_range(1) - adj_layer.height_range(1)) < 0.3) {
                    // similar height
                    return adj_layer;
                }
            }
            if (std::abs(layer.height_range(0) - adj_layer.height_range(0)) < 0.3 &&
                std::abs(layer.height_range(1) - adj_layer.height_range(1)) < 0.3) {
                // similar height
                return adj_layer;
            }
        }
        return std::nullopt;
    };
    f32 thickness = 0.01;
    for (const auto &grid : cells) {
        // each cell is uneven box
        std::pair<i32, i32> cell_idx0(grid.first, grid.second);
        std::pair<i32, i32> cell_idx1(grid.first, grid.second + 1);
        std::pair<i32, i32> cell_idx2(grid.first + 1, grid.second + 1);
        std::pair<i32, i32> cell_idx3(grid.first + 1, grid.second);
        // 0       3
        // +-------+
        // | (0,0) |
        // +-------+
        // 1       2
        auto &cell = cells_[{grid.first, grid.second}];
        Eigen::Vector2f center_pos(cell.m_idx * grid_size_, cell.n_idx * grid_size_);
        for (const auto &layer : cell.layers) {
            Eigen::Vector<VertexId, 8> vids = Eigen::Vector<VertexId, 8>::Constant(-1);
            vids(0) = desc->addVertex(
                Eigen::Vector3f(cell_idx0.first * grid_size_, layer.height_range(1), cell_idx0.second * grid_size_));
            if (layer.height_range(1) > layer.height_range(0) + thickness) {
                // add bottom vertex
                vids(4) = desc->addVertex(Eigen::Vector3f(cell_idx0.first * grid_size_, layer.height_range(0),
                                                          cell_idx0.second * grid_size_));
            }
            if (cells_.count(cell_idx1)) {
                // check the connected
                auto adj_layer = add_vertex(layer, cells_[cell_idx1].layers);
                if (adj_layer.has_value()) {
                    vids(1) = desc->addVertex(Eigen::Vector3f(cell_idx1.first * grid_size_, adj_layer->height_range(1),
                                                              cell_idx1.second * grid_size_));
                    if (adj_layer->height_range(1) > adj_layer->height_range(0) + thickness) {
                        vids(5) = desc->addVertex(Eigen::Vector3f(
                            cell_idx1.first * grid_size_, adj_layer->height_range(0), cell_idx1.second * grid_size_));
                    }
                }
            }
            if (vids(1) == -1) {
                vids(1) = desc->addVertex(Eigen::Vector3f(cell_idx1.first * grid_size_, layer.height_range(1),
                                                          cell_idx1.second * grid_size_));
            }
            if (cells_.count(cell_idx2)) {
                // check the connected
                auto adj_layer = add_vertex(layer, cells_[cell_idx2].layers);
                if (adj_layer.has_value()) {
                    vids(2) = desc->addVertex(Eigen::Vector3f(cell_idx2.first * grid_size_, adj_layer->height_range(1),
                                                              cell_idx2.second * grid_size_));
                    if (adj_layer->height_range(1) > adj_layer->height_range(0) + thickness) {
                        vids(6) = desc->addVertex(Eigen::Vector3f(
                            cell_idx2.first * grid_size_, adj_layer->height_range(0), cell_idx2.second * grid_size_));
                    }
                }
            }
            if (vids(2) == -1) {
                vids(2) = desc->addVertex(Eigen::Vector3f(cell_idx2.first * grid_size_, layer.height_range(1),
                                                          cell_idx2.second * grid_size_));
            }
            if (cells_.count(cell_idx3)) {
                // check the connected
                auto adj_layer = add_vertex(layer, cells_[cell_idx3].layers);
                if (adj_layer.has_value()) {
                    vids(3) = desc->addVertex(Eigen::Vector3f(cell_idx3.first * grid_size_, adj_layer->height_range(1),
                                                              cell_idx3.second * grid_size_));
                    if (adj_layer->height_range(1) > adj_layer->height_range(0) + thickness) {
                        vids(7) = desc->addVertex(Eigen::Vector3f(
                            cell_idx3.first * grid_size_, adj_layer->height_range(0), cell_idx3.second * grid_size_));
                    }
                }
            }
            if (vids(3) == -1) {
                vids(3) = desc->addVertex(Eigen::Vector3f(cell_idx3.first * grid_size_, layer.height_range(1),
                                                          cell_idx3.second * grid_size_));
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
            i32 counter = 0;
            std::vector<VertexId> bottom_ids;
            if (vids(4) == -1) {
                bottom_ids.emplace_back(vids[0]);
                ++counter;
            } else {
                bottom_ids.emplace_back(vids[4]);
            }
            if (vids(7) == -1) {
                bottom_ids.emplace_back(vids[3]);
                ++counter;
            } else {
                bottom_ids.emplace_back(vids[7]);
            }
            if (vids(6) == -1) {
                bottom_ids.emplace_back(vids[2]);
                ++counter;
            } else {
                bottom_ids.emplace_back(vids[6]);
            }
            if (vids(5) == -1) {
                bottom_ids.emplace_back(vids[1]);
                ++counter;
            } else {
                bottom_ids.emplace_back(vids[5]);
            }
            if (counter < 4) {
                // if all unset, need not add bottom face keeop top face only
                desc->addFace(bottom_ids);
            }
            // top
            // fid = proxy_.addFace();
            // boundries[0] = {vids[4], vids[5], vids[6], vids[7]};
            // face.fid = fid;
            // face.boundries = boundries;
            // face.triangles.emplace_back(IndexTriangle{vids[4], vids[5], vids[6], area, Eigen::Vector3f(0, 1, 0)});
            // face.triangles.emplace_back(IndexTriangle{vids[4], vids[6], vids[7], area, Eigen::Vector3f(0, 1, 0)});
            // proxy_.addFace(face, {});
            desc->addFace({vids[0], vids[1], vids[2], vids[3]});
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

Landscape::Landscape(f32 grid_size)
    : Object("Terrian"), comp_(addGeometryComponent<NonDeformableMeshComponent>("Terrian Mesh")),
      grid_size_(grid_size) {
    comp_->setMesh(std::make_shared<NonDeformableMesh>());
}

bool Landscape::insertTerrianCell(const TerrianCell &cell) {
    std::pair<i32, i32> mn_idx{cell.m_idx, cell.n_idx};
    if (!cells_.count(mn_idx)) {
        cells_[mn_idx] = cell;
        return true;
    }
    return false;
}

std::unordered_map<std::pair<i32, i32>, TerrianCell>
Landscape::buildFromPointCloud(const std::vector<Eigen::Vector3f> &points) {
    std::unordered_map<std::pair<i32, i32>, TerrianCell> cells;
    std::unordered_map<std::pair<i32, i32>, std::vector<Eigen::Vector3f>> cell_heights;
    i32 m_min = std::numeric_limits<i32>::max();
    i32 m_max = std::numeric_limits<i32>::lowest();
    i32 n_min = std::numeric_limits<i32>::max();
    i32 n_max = std::numeric_limits<i32>::lowest();
    for (const auto &point : points) {
        i32 m_idx = std::round(point.x() / grid_size_);
        i32 n_idx = std::round(point.z() / grid_size_);
        cell_heights[{m_idx, n_idx}].emplace_back(point);
        // min
        m_min = std::min(m_min, m_idx);
        n_min = std::min(n_min, n_idx);
        // max
        m_max = std::max(m_max, m_idx);
        n_max = std::max(n_max, n_idx);
    }

    for (const auto &grid : cell_heights) {
        auto &height_stack = cell_heights[grid.first];
        std::sort(height_stack.begin(), height_stack.end(),
                  [](const auto left, const auto right) { return left.y() < right.y(); });
        // median
        Eigen::Vector2f height_range = Eigen::Vector2f::Constant(height_stack[height_stack.size() / 2].y());
        TerrainLayer layer{height_range};
        // utils::println("last height range={}", layer.height_range);
        cells[grid.first].layers.emplace_back(layer);
        cells[grid.first].m_idx = grid.first.first;
        cells[grid.first].n_idx = grid.first.second;
    }
    utils::println("m_min={}, m_max={}, n_min={}, n_max={}", m_min, m_max, n_min, n_max);
    return cells;
}
// should support incremental build
void Landscape::buildMeshData(const std::unordered_set<std::pair<i32, i32>> &cells) {
    NonDeformableMesh *mesh = comp_->getMesh();
    auto *desc = mesh->getDescriptor();
    f32 width = 80.f;
    f32 height = 80.f;
    i32 m_size = static_cast<i32>(width / grid_size_);
    i32 n_size = static_cast<i32>(height / grid_size_);
    f32 x_min = -width / 2.0f;
    f32 z_min = -height / 2.0f;
    VertexId vertex_index = 0;
    for (i32 i = 0; i <= n_size; ++i) {
        for (i32 j = 0; j <= m_size; ++j) {
            f32 height = -1.0;
            std::pair<i32, i32> cell_idx(j - m_size / 2, i - n_size / 2);
            if (cells.count(cell_idx)) {
                height = cells_[cell_idx].layers[0].height_range(0);
            }
            Eigen::Vector3f point(x_min + j * grid_size_, height, z_min + i * grid_size_);
            desc->addVertex(vertex_index++, point);
        }
    }
    for (i32 i = 0; i < n_size; ++i) {
        for (i32 j = 0; j < m_size; ++j) {
            /// i-th row, j-th col, uv mapping
            /// (1, 0)+-----+ (1, 1)
            ///       |     |
            /// (0, 0)+-----+ (1, 0)
            std::vector<VertexId> ids{i * (n_size + 1) + j, (i + 1) * (n_size + 1) + j, (i + 1) * (n_size + 1) + j + 1,
                                      i * (n_size + 1) + j + 1};

            desc->addFace(ids);
        }
    }
    mesh->commitDescriptor();
    mesh->build();
    comp_->setMaterial(utils::makeCopyOnWrite<render::BlinnPhongMaterial>());
}

Planet::Planet(f64 radius, u32 chunk_lod, u32 max_lod) : radius_(radius), chunk_lod_(chunk_lod), max_lod_(max_lod) {
    for (i32 i = 0; i < 6; ++i) {
        landscapes_[i] = std::make_unique<Landscape>();
    }
}

void Planet::fromPointsCloud(const std::string &label, const Eigen::Ref<const Eigen::MatrixXd> &world_pos,
                             const Eigen::Ref<const Eigen::VectorXd> &confidence) {
    u32 point_num = confidence.size();
    std::unordered_map<u32, std::unordered_map<std::pair<u32, u32>, std::vector<TerrainVertex>>> saturated_land;
    std::unordered_map<u32, std::unordered_map<std::pair<u32, u32>, f32>> acc_weight;
    for (u32 i = 0; i < point_num; ++i) {
        Eigen::Vector3d pos = world_pos.col(i);
        f64 conf = confidence(i);
        f64 height = pos.norm() - radius_;
        auto [fid, m, n] = Planet::mapToTile(pos, max_lod_);
        TerrainVertex tv{static_cast<f32>(height), static_cast<f32>(conf), TerrainLayerKind::Ground};
        // u32 chunk_tile = (1 << chunk_lod_);
        // u32 local_m_idx = m % chunk_tile;
        // u32 local_n_idx = n % chunk_tile;
        // u32 chunk_m_idx = m / chunk_tile;
        // u32 chunk_n_idx = n / chunk_tile;
        std::pair<u32, u32> grid{m, n};
        saturated_land[fid][grid].emplace_back(tv);
        auto iter = acc_weight[fid].find(grid);
        if (iter != acc_weight[fid].end()) {
            acc_weight[fid][grid] += conf;
        } else {
            TerrainVertex v; // = landscapes_[fid]->getTerrainCell(grid);
            saturated_land[fid][grid].emplace_back(v);
            acc_weight[fid][grid] = v.confidence;
        }
    }
    for (auto &[fid, points] : saturated_land) {
        std::unordered_map<std::pair<u32, u32>, TerrainVertex> height_map;
        for (auto &[index, vertices] : points) {
            std::sort(vertices.begin(), vertices.end(),
                      [](const auto &left, const auto &right) { return left.height < right.height; });
            // default val
            f32 height = vertices[0].height;
            f32 conf = vertices[0].confidence;
            f32 acc = 0;
            f32 total_weight = acc_weight[fid][index];
            for (u32 k = 0; k < vertices.size(); ++k) {
                acc += vertices[k].confidence;
                if (acc >= 0.5f * total_weight) {
                    height = vertices[k].height;
                    conf = vertices[k].confidence;
                    break;
                }
            }
            height_map[index] = TerrainVertex{height, conf, TerrainLayerKind::Ground};
        }
        // landscapes_[fid]->updateTerrain(height_map);
    }
}

Eigen::Vector3d Planet::gpsToUnit(f64 latitude, f64 longitude) {
    f64 lat = utils::radians(latitude);
    f64 lon = utils::radians(longitude);
    f64 x = std::cos(lat) * std::cos(lon);
    f64 y = std::cos(lat) * std::sin(lon);
    f64 z = std::sin(lat);
    return Eigen::Vector3d(x, y, z);
}

u32 Planet::directionToFace(const Eigen::Vector3d &direction) {
    f64 ax = std::abs(direction.x());
    f64 ay = std::abs(direction.y());
    f64 az = std::abs(direction.z());
    if (ax >= ay && ax >= az) {
        return direction.x() > 0 ? 0 : 1;
    } else if (ay >= ax && ay >= az) {
        return direction.y() > 0 ? 2 : 3;
    }
    return direction.z() > 0 ? 4 : 5;
}

std::tuple<u32, u32, u32> Planet::mapToTile(const Eigen::Vector3d &direction, u32 level) {
    u32 face = Planet::directionToFace(direction);
    f64 x = direction.x();
    f64 y = direction.y();
    f64 z = direction.z();
    // get face (u,v) in cube param space
    f64 u = 0;
    f64 v = 0;
    if (face == 0) {
        u = y / x;
        v = z / x;
    } else if (face == 1) {
        u = -y / -x;
        v = z / -x;
    } else if (face == 2) {
        u = -x / y;
        v = z / y;
    } else if (face == 3) {
        u = x / -y;
        v = z / -y;
    } else if (face == 4) {
        u = y / z;
        v = -x / z;
    } else {
        u = y / -z;
        v = x / -z;
    }

    // normalize [-1,1] to [0,1]
    f64 u_norm = (u + 1) / 2;
    f64 v_norm = (v + 1) / 2;
    u32 tiles = 1 << level;
    u32 i = std::clamp<u32>(std::floor(u_norm * tiles), 0, tiles - 1);
    u32 j = std::clamp<u32>(std::floor(v_norm * tiles), 0, tiles - 1);
    return {face, i, j};
}

} // namespace vernon
