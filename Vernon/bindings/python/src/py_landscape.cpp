#include "py_landscape.h"

#include <array>
#include <chrono>
#include <cstdlib>
#include <iostream>
#include <unordered_set>

namespace vernon {

// 1:1 routing table for terrain labels produced by Mask2Former-ADE20K-panoptic.
// Mesh labels are now canonical strings and are accepted directly by addMesh.
// The Python caller should look up labels in this order:
//
//   1. layer_kind_map   -> point contributes to terrain heightmap/splat
//   2. otherwise call addMesh for placement-authored mesh labels
//   3. skip_set drops labels that intentionally produce no terrain
//
// Anything not routed by the caller is unsupported and should be logged there.

const std::unordered_map<std::string, TerrainLayerKind> layer_kind_map = {
    // --- Pavement: hard man-made surfaces ---
    {"floor", TerrainLayerKind::Pavement},
    {"path", TerrainLayerKind::Pavement},
    {"sidewalk", TerrainLayerKind::Pavement},
    {"runway", TerrainLayerKind::Pavement},
    {"bridge", TerrainLayerKind::Pavement},
    {"stairs", TerrainLayerKind::Pavement},
    // --- Dirt: bare exposed soil ---
    {"road", TerrainLayerKind::Dirt},
    {"earth", TerrainLayerKind::Dirt},
    {"dirt track", TerrainLayerKind::Dirt},
    {"land", TerrainLayerKind::Dirt},
    // --- Grass / vegetation ground ---
    {"grass", TerrainLayerKind::Grass},
    {"field", TerrainLayerKind::Grass},
    // --- Sand ---
    {"sand", TerrainLayerKind::Sand},
    // --- Water: cells flagged here are skipped by the splat shader and
    //     handed to the water-pass renderer (planar surface + animated
    //     normals). The Y-coordinate of these cells is used as the water
    //     plane height. ---
    {"water", TerrainLayerKind::Water},
    {"sea", TerrainLayerKind::Water},
    {"river", TerrainLayerKind::Water},
    {"lake", TerrainLayerKind::Water},
    {"swimming pool", TerrainLayerKind::Water},
    // (Gravel has no ADE20K source label — it's generated procedurally by
    //  the tile finalizer at Pavement<->Grass borders, under Water cells
    //  that border Dirt, and around Rock-mesh footprints.)
};

// Labels that intentionally produce neither a terrain layer nor a mesh.
// Sky/water surfaces and overhead structures fall here — there's nothing
// useful to spawn for them in an outdoor AR scene.
const std::unordered_set<std::string> skip_set = {
    "sky",
    "ceiling",
    "waterfall",
    "pier",
};

const std::array<Eigen::Vector2d, 9> PyTerrainRecords::k_radius_offsets = {
    Eigen::Vector2d{0.0, 0.0},  Eigen::Vector2d{1.0, 0.0},  Eigen::Vector2d{-1.0, 0.0},
    Eigen::Vector2d{0.0, 1.0},  Eigen::Vector2d{0.0, -1.0}, Eigen::Vector2d{1.0, 1.0},
    Eigen::Vector2d{1.0, -1.0}, Eigen::Vector2d{-1.0, 1.0}, Eigen::Vector2d{-1.0, -1.0},
};

PyTerrainRecords::PyTerrainRecords(u32 resolution_power) : resolution_power_(resolution_power) {}

void PyTerrainRecords::clearRecords() {
    mesh_data_.clear();
    tile_data_.clear();
    spawn_field_data_.clear();
}

PyPlanet::PyPlanet(f64 raduis, u32 lod_num, u32 resolution_power, std::string storage_path)
    : PyTerrainRecords(resolution_power), planet_(raduis, lod_num, resolution_power, storage_path) {}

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

void PyTerrainRecords::addMesh(const std::string &label, const Eigen::Ref<const Eigen::VectorXd> &center,
                               f64 size_scale, f64 yaw) {
    if (label.empty()) {
        std::cout << "Warning: addMesh expects a non-empty label\n";
        return;
    }
    if (center.size() != 2) {
        std::cout << "Warning: addMesh expects center with 2 elements\n";
        return;
    }

    mesh_data_.emplace_back(MeshData{label, Eigen::Vector3d(center(0), center(1), 0), static_cast<f32>(size_scale),
                                     static_cast<f32>(yaw), ObjectPayloadMetaData{}});
}

void PyTerrainRecords::addMeshWithPayload(const std::string &label, const std::string &archetype,
                                          const Eigen::Ref<const Eigen::VectorXd> &center, f64 size_scale, f64 yaw,
                                          const std::string &payload_data) {
    if (label.empty()) {
        std::cout << "Warning: addMeshWithPayload expects a non-empty label\n";
        return;
    }
    if (center.size() != 2) {
        std::cout << "Warning: addMeshWithPayload expects center with 2 elements\n";
        return;
    }

    ObjectPayloadMetaData payload;
    payload.archetype = archetype;
    payload.data = payload_data;
    mesh_data_.emplace_back(MeshData{label, Eigen::Vector3d(center(0), center(1), 0), static_cast<f32>(size_scale),
                                     static_cast<f32>(yaw), std::move(payload)});
}

void PyTerrainRecords::addSpawnField(
    const std::string &category, const std::string &region_kind, const Eigen::Ref<const Eigen::MatrixXd> &points,
    f64 radius_m, u32 seed, f64 density, i32 max_count, f64 min_spacing,
    const std::vector<std::tuple<std::string, f64, f64, f64, std::string, std::string>> &spawn_types) {
    if (points.cols() != 2) {
        std::cout << "Warning: addSpawnField expects points with shape (N, 2)\n";
        return;
    }
    std::vector<SpawnTypeMetaData> spawn_type_data;
    spawn_type_data.reserve(spawn_types.size());
    for (const auto &[label, weight, scale_min, scale_max, archetype, payload_data] : spawn_types) {
        if (label.empty()) {
            continue;
        }
        ObjectPayloadMetaData payload;
        payload.archetype = archetype;
        payload.data = payload_data;
        spawn_type_data.emplace_back(SpawnTypeMetaData{label, static_cast<f32>(weight), static_cast<f32>(scale_min),
                                                       static_cast<f32>(scale_max), std::move(payload)});
    }
    spawn_field_data_.emplace_back(SpawnFieldData{
        category, region_kind, Eigen::MatrixXd(points), static_cast<f32>(radius_m), seed, static_cast<f32>(density),
        max_count, static_cast<f32>(min_spacing), std::move(spawn_type_data)});
}

void PyTerrainRecords::assignTileData(u32 fid, u32 lod, u32 u_idx, u32 v_idx,
                                      const Eigen::Ref<const Eigen::MatrixX<u8>> &weights,
                                      const Eigen::Ref<const Eigen::MatrixXf> &height,
                                      const Eigen::Ref<const Eigen::MatrixX<u8>> &water) {
    u32 resolution = 1U << resolution_power_;
    if (weights.rows() != terrain_layer_num || weights.cols() != resolution * resolution) {
        std::cout << "Warning: assignTileData expects weights shape (terrain_layer_num, resolution^2)\n";
        return;
    }
    if (height.size() != 0 && (height.rows() != resolution || height.cols() != resolution)) {
        std::cout << "Warning: assignTileData expects height shape (resolution, resolution) or empty\n";
        return;
    }
    if (water.size() != 0 && (water.rows() != terrain_water_channels || water.cols() != resolution * resolution)) {
        std::cout << "Warning: assignTileData expects water shape (3, resolution^2) or empty\n";
        return;
    }
    tile_data_.emplace_back(TileData{fid, utils::QuadNodeIndex{lod, u_idx, v_idx}, Eigen::MatrixX<u8>(weights),
                                     Eigen::MatrixXf(height), Eigen::MatrixX<u8>(water)});
}

std::vector<std::tuple<u32, u32, u32, u32>> PyPlanet::commit(f64 lat, f64 lon, f64 alt) {
    return commitImpl(GlobalPosition{lat, lon, alt});
}

std::vector<std::tuple<u32, u32, u32, u32>> PyPlanet::commitTile(f64 lat, f64 lon, f64 alt, u32 fid, u32 lod, u32 u_idx,
                                                                 u32 v_idx) {
    return commitImpl(GlobalPosition{lat, lon, alt}, PlanetTileIndex{fid, utils::QuadNodeIndex{lod, u_idx, v_idx}});
}

std::vector<std::tuple<u32, u32, u32, u32>> PyPlanet::commitImpl(const GlobalPosition &anchor,
                                                                 const Option<PlanetTileIndex> &tile_index) {
    const bool profile_commit = std::getenv("VERNON_PROFILE_PLANET_COMMIT") != nullptr;
    const auto commit_t0 = std::chrono::steady_clock::now();
    auto last_phase = commit_t0;
    auto log_phase = [&](const char *name) {
        if (!profile_commit) {
            return;
        }
        const auto now = std::chrono::steady_clock::now();
        const auto phase_ms = std::chrono::duration<double, std::milli>(now - last_phase).count();
        const auto total_ms = std::chrono::duration<double, std::milli>(now - commit_t0).count();
        std::cout << "[planet.commit] " << name << " phase=" << phase_ms << " ms total=" << total_ms << " ms\n";
        last_phase = now;
    };

    // build cells
    std::unordered_map<u32, std::unordered_map<std::pair<u32, u32>, TerrainCell>> cells;

    u32 leaf_lod = planet_.lodNum() - 1;
    u32 res_pow = planet_.resolutionPower();
    u32 max_lod = leaf_lod + res_pow;
    f64 radius = planet_.radius();

    // Python backprojection already applies the camera pose and converts
    // points to anchor-local ENU. Only the ENU-to-ECEF anchor transform
    // belongs here; applying the camera pose again shifts terrain and meshes.
    // build surface
    Eigen::Vector3d anchor_ecef = anchor.gpsToUnit() * (radius + anchor.altitude);
    Eigen::Matrix3d enu_basis = anchor.getENUBasis();
    for (const auto &points : points_data_) {
        u32 point_num = points.confidence.size();
        for (u32 i = 0; i < point_num; ++i) {
            Eigen::Vector3d world_pos = anchor_ecef + enu_basis * points.local_pos.col(i);
            f64 conf = points.confidence(i);
            f64 height = world_pos.norm() - radius;
            auto [fid, u_idx, v_idx] = Planet::mapToTile(world_pos, max_lod);
            TerrainSurfaceCell terrain_cell{static_cast<f32>(height), static_cast<f32>(conf), points.kind};
            std::pair<u32, u32> grid(u_idx, v_idx);
            cells[fid][grid].first.emplace_back(terrain_cell);
        }
    }
    log_phase("points");
    // build mesh
    for (const auto &mesh : mesh_data_) {
        Eigen::Vector3d center = anchor_ecef + enu_basis * mesh.center;
        auto [fid, u_idx, v_idx] = Planet::mapToTile(center, max_lod);
        std::pair<u32, u32> grid(u_idx, v_idx);
        cells[fid][grid].second.emplace_back(MeshMetaData{mesh.label, mesh.size_scale, mesh.yaw, mesh.payload});
    }
    log_phase("meshes");

    // build planet
    std::unordered_map<u32, std::unordered_set<TerrainTileId>> fid_to_indices;
    for (auto &[fid, terrain_cells] : cells) {
        // sort cell samples by height
        for (auto &[grid, cell] : terrain_cells) {
            auto &points = cell.first;
            std::sort(points.begin(), points.end(),
                      [](const auto left, const auto right) { return left.height < right.height; });
        }
        planet_.getLandscape(fid)->fromTerrainCells(terrain_cells, fid_to_indices[fid]);
    }
    log_phase("fromTerrainCells");

    for (const auto &tile : tile_data_) {
        planet_.assignTileData(tile.fid, tile.index, tile.weights, tile.height, tile.water, fid_to_indices);
    }
    log_phase("tileData");

    for (const auto &field : spawn_field_data_) {
        std::vector<SpawnFieldPoint> source_points;
        std::unordered_map<u32, std::unordered_set<std::pair<u32, u32>>> touched_by_fid;
        for (Eigen::Index row = 0; row < field.points.rows(); ++row) {
            const Eigen::Vector3d local_point(field.points(row, 0), field.points(row, 1), 0.0);
            const Eigen::Vector3d center = anchor_ecef + enu_basis * local_point;
            auto [fid, u_idx, v_idx] = Planet::mapToTile(center, max_lod);
            source_points.emplace_back(SpawnFieldPoint{fid, u_idx, v_idx});
            for (const auto &offset : k_radius_offsets) {
                const Eigen::Vector3d local_sample(local_point.x() + (offset.x() * field.radius_m),
                                                   local_point.y() + (offset.y() * field.radius_m), 0.0);
                const Eigen::Vector3d sample = anchor_ecef + enu_basis * local_sample;
                auto [sample_fid, sample_u_idx, sample_v_idx] = Planet::mapToTile(sample, max_lod);
                touched_by_fid[sample_fid].emplace(sample_u_idx, sample_v_idx);
            }
        }
        SpawnFieldMetaData payload{
            0,          field.category,    field.region_kind, std::move(source_points), field.radius_m,
            field.seed, field.spawn_types, field.density,     field.max_count,          field.min_spacing};
        for (const auto &[fid, touched_cells] : touched_by_fid) {
            payload.field_id = planet_.addSpawnField(fid, payload, touched_cells, fid_to_indices);
        }
    }
    log_phase("spawnFields");

    // involved tiles
    std::vector<std::tuple<u32, u32, u32, u32>> data;
    for (const auto &[fid, tile_ids] : fid_to_indices) {
        std::vector<utils::QuadNodeIndex> indices;
        // smooth unobserved data
        planet_.getLandscape(fid)->inferTouchedTerrainTiles(tile_ids);
        log_phase("inferTouchedTerrainTiles");
        for (const auto &flatten_id : tile_ids) {
            auto index = planet_.getTileIndex(fid, flatten_id);
            data.emplace_back(std::tuple{fid, index.lod, index.u_idx, index.v_idx});
            indices.emplace_back(index);
        }
        planet_.flush(fid, indices);
        log_phase("flush");
    }

    points_data_.clear();
    clearRecords();
    log_phase("clear");

    return data;
}

std::vector<std::tuple<u32, u32, u32, u32>>
PyPlanet::bakeAncestors(const std::vector<std::tuple<u32, u32, u32, u32>> &visible) {
    // Bucket visible indices by face. Each face's LandscapeNode owns its
    // own quad-tree + source_versions cache, so the bake is per-face.
    std::unordered_map<u32, std::vector<utils::QuadNodeIndex>> per_face;
    for (const auto &[fid, lod, u_idx, v_idx] : visible) {
        per_face[fid].emplace_back(utils::QuadNodeIndex{lod, u_idx, v_idx});
    }
    std::vector<std::tuple<u32, u32, u32, u32>> baked;
    for (auto &[fid, indices] : per_face) {
        auto *landscape = planet_.getLandscape(fid);
        if (landscape == nullptr) {
            continue;
        }
        auto fid_baked = landscape->bakeAncestors(indices);
        for (const auto &index : fid_baked) {
            baked.emplace_back(fid, index.lod, index.u_idx, index.v_idx);
        }
    }
    return baked;
}

PyLandscape::PyLandscape(f64 length, u32 lod_num, u32 resolution_power, std::string storage_path)
    : PyTerrainRecords(resolution_power), landscape_(length, lod_num, resolution_power, storage_path) {}

std::vector<std::tuple<u32, u32, u32, u32>> PyLandscape::commit(f64 origin_x, f64 origin_y) {
    const u32 max_lod = landscape_.lodNum() - 1 + landscape_.resolutionPower();
    const Eigen::Vector2d origin(origin_x, origin_y);
    auto cell_of = [&](const Eigen::Vector2d &local) {
        const Eigen::Vector2d point = origin + local;
        return landscape_.mapToCell(point.x(), point.y(), max_lod);
    };

    std::unordered_map<std::pair<u32, u32>, TerrainCell> cells;
    for (const auto &mesh : mesh_data_) {
        cells[cell_of(mesh.center.head<2>())].second.emplace_back(
            MeshMetaData{mesh.label, mesh.size_scale, mesh.yaw, mesh.payload});
    }
    std::unordered_set<TerrainTileId> indices;
    landscape_.getLandscape()->fromTerrainCells(cells, indices);

    for (const auto &tile : tile_data_) {
        if (tile.fid != 0) {
            std::cout << "Warning: PyLandscape drops tile data of chart " << tile.fid << "\n";
            continue;
        }
        landscape_.assignTileData(tile.index, tile.weights, tile.height, tile.water, indices);
    }

    for (const auto &field : spawn_field_data_) {
        std::vector<SpawnFieldPoint> source_points;
        std::unordered_set<std::pair<u32, u32>> touched;
        for (Eigen::Index row = 0; row < field.points.rows(); ++row) {
            const Eigen::Vector2d point = field.points.row(row).transpose();
            const auto [u_idx, v_idx] = cell_of(point);
            source_points.emplace_back(SpawnFieldPoint{0, u_idx, v_idx});
            for (const auto &offset : k_radius_offsets) {
                touched.emplace(cell_of(point + (offset * field.radius_m)));
            }
        }
        landscape_.addSpawnField(SpawnFieldMetaData{0, field.category, field.region_kind, std::move(source_points),
                                                    field.radius_m, field.seed, field.spawn_types, field.density,
                                                    field.max_count, field.min_spacing},
                                 touched, indices);
    }

    landscape_.getLandscape()->inferTouchedTerrainTiles(indices);
    std::vector<std::tuple<u32, u32, u32, u32>> data;
    std::vector<utils::QuadNodeIndex> changed;
    for (const TerrainTileId flatten_id : indices) {
        const utils::QuadNodeIndex index = landscape_.getTileIndex(flatten_id);
        data.emplace_back(0U, index.lod, index.u_idx, index.v_idx);
        changed.emplace_back(index);
    }
    landscape_.flush(changed);
    clearRecords();
    return data;
}

std::vector<std::tuple<u32, u32, u32, u32>>
PyLandscape::bakeAncestors(const std::vector<std::tuple<u32, u32, u32, u32>> &visible) {
    std::vector<utils::QuadNodeIndex> indices;
    for (const auto &[fid, lod, u_idx, v_idx] : visible) {
        if (fid == 0) {
            indices.emplace_back(utils::QuadNodeIndex{lod, u_idx, v_idx});
        }
    }
    std::vector<std::tuple<u32, u32, u32, u32>> baked;
    for (const auto &index : landscape_.getLandscape()->bakeAncestors(indices)) {
        baked.emplace_back(0U, index.lod, index.u_idx, index.v_idx);
    }
    return baked;
}

} // namespace vernon