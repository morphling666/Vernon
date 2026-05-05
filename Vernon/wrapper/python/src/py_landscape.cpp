#include "py_landscape.h"

namespace vernon {

const std::unordered_map<std::string, TerrainLayerKind> layer_kind_map = {
    {"ground", TerrainLayerKind::Ground}, {"earth", TerrainLayerKind::Ground},  {"floor", TerrainLayerKind::Ground},
    {"road", TerrainLayerKind::Ground},   {"bridge", TerrainLayerKind::Ground}, {"grass", TerrainLayerKind::Grass}};

const std::unordered_map<std::string, TerrainMeshKind> mesh_kind_map = {{"car", TerrainMeshKind::Car},
                                                                        {"tree", TerrainMeshKind::Tree},
                                                                        {"plant", TerrainMeshKind::Tree},
                                                                        {"building", TerrainMeshKind::Building}};

PyLandscape::PyLandscape(f64 length, u32 lod_num, u32 resolution_power)
    : landscape_(length, lod_num, resolution_power) {}

void PyLandscape::addPointsCloud(const std::string &label, const Eigen::Ref<const Eigen::MatrixXd> &world_pos,
                                 const Eigen::Ref<const Eigen::VectorXd> &confidence) {
    // u32 point_num = confidence.size();
    // u32 lod_num = landscape_.lodNum();
    // u32 res_pow = landscape_.resolutionPower();
    // u32 max_lod = lod_num + res_pow;
    // for (u32 i = 0; i < point_num; ++i) {
    //     Eigen::Vector3d pos = world_pos.col(i);
    //     f64 conf = confidence(i);
    //     f64 height = pos.norm() - radius;
    //     auto [fid, m, n] = Planet::mapToTile(pos, max_lod);
    //     TerrainLayerKind kind = layer_kind_map.at(label);
    //     LayerWeight weight(LayerWeight::Zero());
    //     weight(static_cast<i32>(kind)) = 1.0;
    //     TerrainSurfaceCell tv{static_cast<f32>(height), static_cast<f32>(conf), std::move(weight)};
    //     std::pair<u32, u32> grid(m, n);
    //     points_cloud_[grid].emplace_back(std::move(tv));
    // }
}

void PyLandscape::addMesh(const std::string &label, const Eigen::Ref<const Eigen::VectorXd> &center, f64 length,
                          f64 width, f64 height, f64 yaw) {
    // u32 lod_num = landscape_.lodNum();
    // u32 res_pow = landscape_.resolutionPower();
    // u32 max_lod = lod_num + res_pow;
    // TerrainMeshKind kind = mesh_kind_map.at(label);
    // auto [fid, m, n] = Planet::mapToTile(center, max_lod);
    // f64 center_height = center.norm() - radius;
    // std::pair<u32, u32> grid(m, n);
    // Eigen::Matrix3f orient = Eigen::Matrix3f::Identity();
    // orient(0, 0) = std::sin(yaw);
    // orient(0, 1) = std::cos(yaw);
    // orient(1, 0) = -std::cos(yaw);
    // orient(1, 1) = std::sin(yaw);
    // Box3f box(Eigen::Vector3f(length, width, height), Eigen::Vector3f(0, 0, center_height), std::move(orient));

    // meshes_[grid].emplace_back(MeshMetaData{kind, std::move(box)});
}

void PyLandscape::commit() {
    // landscape_.fromTerrainCells(cells_);
    cells_.clear();
}

PyPlanet::PyPlanet(f64 raduis, u32 lod_num, u32 resolution_power, std::string storage_path)
    : planet_(raduis, lod_num, resolution_power, storage_path) {}

void PyPlanet::addPointsCloud(const std::string &label, const Eigen::Ref<const Eigen::MatrixXd> &local_pos,
                              const Eigen::Ref<const Eigen::VectorXd> &confidence) {
    auto iter = layer_kind_map.find(label);
    if (iter == layer_kind_map.end()) {
        std::cout << "Warning: terrain " << label << " is not supported yet\n";
        return;
    }
    if (local_pos.rows() != 3) {
        std::cout << "Warning: PyPlanet::addPointsCloud expects local_pos with shape (3, N)\n";
        return;
    }
    if (confidence.size() != local_pos.cols()) {
        std::cout << "Warning: PyPlanet::addPointsCloud expects one confidence value per point\n";
        return;
    }
    points_data_.emplace_back(PointsData{iter->second, local_pos, confidence});
}

void PyPlanet::addMesh(const std::string &label, const Eigen::Ref<const Eigen::VectorXd> &center, f64 length, f64 width,
                       f64 height, f64 yaw) {
    auto iter = mesh_kind_map.find(label);
    if (iter == mesh_kind_map.end()) {
        std::cout << "Warning: mesh " << label << " is not supported yet\n";
        return;
    }
    if (center.size() != 3) {
        std::cout << "Warning: PyPlanet::addMesh expects center with 3 elements\n";
        return;
    }
    Eigen::Matrix3f orient = Eigen::Matrix3f::Identity();
    orient(0, 0) = static_cast<f32>(std::cos(yaw));
    orient(0, 1) = static_cast<f32>(std::sin(yaw));
    orient(1, 0) = static_cast<f32>(-std::sin(yaw));
    orient(1, 1) = static_cast<f32>(std::cos(yaw));

    mesh_data_.emplace_back(
        MeshData{iter->second, center,
                 Eigen::Vector3f(static_cast<f32>(length), static_cast<f32>(width), static_cast<f32>(height)),
                 std::move(orient)});
}

std::vector<std::tuple<u32, u32, u32, u32>> PyPlanet::commit(f64 lat, f64 lon, f64 alt,
                                                             const Eigen::Ref<const Eigen::VectorXd> &local_origin,
                                                             const Eigen::Ref<const Eigen::MatrixXd> &local_rotation) {
    if (local_origin.size() != 3) {
        std::cout << "Warning: PyPlanet::commit expects local_origin with 3 elements\n";
        return {};
    }
    if (local_rotation.rows() != 3 || local_rotation.cols() != 3) {
        std::cout << "Warning: PyPlanet::commit expects local_rotation with shape (3, 3)\n";
        return {};
    }
    // build cells
    std::unordered_map<u32, std::unordered_map<std::pair<u32, u32>, TerrainCell>> cells;

    u32 leaf_lod = planet_.lodNum() - 1;
    u32 res_pow = planet_.resolutionPower();
    u32 max_lod = leaf_lod + res_pow;
    f64 radius = planet_.radius();

    GlobalPosition anchor{lat, lon, alt};
    // calculate global camera pose here
    Eigen::Matrix3d enu_basis = anchor.getENUBasis();
    Eigen::Vector3d unit = anchor.gpsToUnit();
    Eigen::Vector3d anchor_ecef = unit * (planet_.radius() + anchor.altitude);

    Eigen::Vector3d camera_offset_ecef = enu_basis * local_origin;
    Eigen::Vector3d camera_pos_ecef = anchor_ecef + camera_offset_ecef;
    Eigen::Matrix3d camera_global_rotation = enu_basis * local_rotation;

    // build surface
    for (const auto &points : points_data_) {
        u32 point_num = points.confidence.size();
        for (u32 i = 0; i < point_num; ++i) {
            Eigen::Vector3d world_pos = camera_pos_ecef + camera_global_rotation * points.local_pos.col(i);
            f64 conf = points.confidence(i);
            f64 height = world_pos.norm() - radius;
            auto [fid, u_idx, v_idx] = Planet::mapToTile(world_pos, max_lod);
            TerrainSurfaceCell terrain_cell{static_cast<f32>(height), static_cast<f32>(conf), points.kind};
            std::pair<u32, u32> grid(u_idx, v_idx);
            cells[fid][grid].first.emplace_back(terrain_cell);
        }
    }
    // build mesh
    for (const auto &mesh : mesh_data_) {
        Eigen::Vector3d center = camera_pos_ecef + camera_global_rotation * mesh.center;
        auto [fid, u_idx, v_idx] = Planet::mapToTile(center, max_lod);
        f64 center_height = center.norm() - radius;
        std::pair<u32, u32> grid(u_idx, v_idx);
        cells[fid][grid].second.emplace_back(
            MeshMetaData{mesh.kind, static_cast<f32>(center_height), mesh.size, mesh.orient});
    }

    // build planet
    std::unordered_map<u32, std::unordered_set<TerrainChunkId>> fid_to_indices;
    for (auto &[fid, terrain_cells] : cells) {
        // sort cell samples by height
        for (auto &[grid, cell] : terrain_cells) {
            auto &points = cell.first;
            std::sort(points.begin(), points.end(),
                      [](const auto left, const auto right) { return left.height < right.height; });
        }
        planet_.getLandscape(fid)->fromTerrainCells(terrain_cells, fid_to_indices[fid]);
    }

    // involved chunks
    std::vector<std::tuple<u32, u32, u32, u32>> data;
    for (const auto &[fid, chunk_ids] : fid_to_indices) {
        std::vector<utils::QuadNodeIndex> indices;
        for (const auto &flatten_id : chunk_ids) {
            auto index = planet_.getChunkIndex(fid, flatten_id);
            data.emplace_back(std::tuple{fid, index.lod, index.u_idx, index.v_idx});
            indices.emplace_back(index);
        }
        planet_.flush(fid, indices);
    }

    points_data_.clear();
    mesh_data_.clear();

    return data;
}

} // namespace vernon