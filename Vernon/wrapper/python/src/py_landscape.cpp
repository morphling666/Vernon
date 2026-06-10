#include "py_landscape.h"

#include <chrono>
#include <cstdlib>
#include <iostream>
#include <unordered_set>

namespace vernon {

// 1:1 routing table for every label produced by Mask2Former-ADE20K-panoptic
// (150 classes). Every label appears exactly once across `layer_kind_map`,
// `mesh_kind_map`, or `skip_set`. The Python caller should look up labels in
// that order:
//
//   1. layer_kind_map   -> point contributes to terrain heightmap/splat
//   2. mesh_kind_map    -> segment becomes an instanced 3D mesh
//   3. skip_set         -> drop the segment (sky / water / non-renderable)
//
// Anything not found in any of the three is a labeling drift from the model
// (new label introduced upstream) and should be logged + treated as
// `TerrainMeshKind::Fallback` by the caller.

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
    //  the chunk finalizer at Pavement<->Grass borders, under Water cells
    //  that border Dirt, and around Rock-mesh footprints.)
};

const std::unordered_map<std::string, TerrainMeshKind> mesh_kind_map = {
    // --- Building: structures with walls/roof ---
    {"building", TerrainMeshKind::Building},
    {"house", TerrainMeshKind::Building},
    {"skyscraper", TerrainMeshKind::Building},
    {"hovel", TerrainMeshKind::Building},
    {"tower", TerrainMeshKind::Building},
    {"grandstand", TerrainMeshKind::Building},
    // --- Hero/landmark beacons (OSM POI layer, see placement.py). Aliased
    //     to existing kinds until dedicated landmark art exists; the Python
    //     side scales them tall so they read as sightline beacons. ---
    {"hero_shrine", TerrainMeshKind::Building},
    {"hero_tower", TerrainMeshKind::Building},
    {"hero_monument", TerrainMeshKind::Building},
    // --- Tree: tall vegetation ---
    {"tree", TerrainMeshKind::Tree},
    {"plant", TerrainMeshKind::Plant},
    {"hero_tree", TerrainMeshKind::Tree},
    {"palm", TerrainMeshKind::Tree},
    {"flower", TerrainMeshKind::Plant},
    // --- Car (vehicle): anything with wheels/wings/hull ---
    {"car", TerrainMeshKind::Car},
    {"bus", TerrainMeshKind::Car},
    {"truck", TerrainMeshKind::Car},
    {"van", TerrainMeshKind::Car},
    {"minibike", TerrainMeshKind::Car},
    {"bicycle", TerrainMeshKind::Car},
    {"boat", TerrainMeshKind::Car},
    {"ship", TerrainMeshKind::Car},
    {"airplane", TerrainMeshKind::Car},
    {"tank", TerrainMeshKind::Car},
    // --- Pole: thin vertical fixtures ---
    {"column", TerrainMeshKind::Pole},
    {"pole", TerrainMeshKind::Pole},
    {"streetlight", TerrainMeshKind::Pole},
    {"light", TerrainMeshKind::Pole},
    {"lamp", TerrainMeshKind::Pole},
    {"sconce", TerrainMeshKind::Pole},
    {"signboard", TerrainMeshKind::Pole},
    {"bulletin board", TerrainMeshKind::Pole},
    {"traffic light", TerrainMeshKind::Pole},
    {"flag", TerrainMeshKind::Pole},
    // --- Fence: linear barriers ---
    {"fence", TerrainMeshKind::Fence},
    {"railing", TerrainMeshKind::Fence},
    {"bannister", TerrainMeshKind::Fence},
    // --- Rock: natural irregular masses ---
    {"mountain", TerrainMeshKind::Rock},
    {"hill", TerrainMeshKind::Rock},
    {"rock", TerrainMeshKind::Rock},
    // --- Person: animated dynamic ---
    {"person", TerrainMeshKind::Fallback},
    {"animal", TerrainMeshKind::Fallback},
    // --- StreetProp: ground-level small objects ---
    {"table", TerrainMeshKind::StreetProp},
    {"chair", TerrainMeshKind::StreetProp},
    {"armchair", TerrainMeshKind::StreetProp},
    {"seat", TerrainMeshKind::StreetProp},
    {"swivel chair", TerrainMeshKind::StreetProp},
    {"stool", TerrainMeshKind::StreetProp},
    {"bench", TerrainMeshKind::StreetProp},
    {"coffee table", TerrainMeshKind::StreetProp},
    {"box", TerrainMeshKind::StreetProp},
    {"barrel", TerrainMeshKind::StreetProp},
    {"basket", TerrainMeshKind::StreetProp},
    {"booth", TerrainMeshKind::StreetProp},
    {"tent", TerrainMeshKind::StreetProp},
    {"fountain", TerrainMeshKind::StreetProp},
    {"sculpture", TerrainMeshKind::StreetProp},
    {"vase", TerrainMeshKind::StreetProp},
    {"ashcan", TerrainMeshKind::StreetProp},
    // --- Fallback: indoor furniture / odds & ends.
    //     UE picks a generic placeholder mesh and scales it to the AABB.
    //     Listed individually (not collapsed) so future kinds can promote
    //     specific labels out of Fallback without touching the caller.
    {"wall", TerrainMeshKind::Fallback},
    {"bed", TerrainMeshKind::Fallback},
    {"windowpane", TerrainMeshKind::Fallback},
    {"cabinet", TerrainMeshKind::Fallback},
    {"door", TerrainMeshKind::Fallback},
    {"curtain", TerrainMeshKind::Fallback},
    {"painting", TerrainMeshKind::Fallback},
    {"sofa", TerrainMeshKind::Fallback},
    {"shelf", TerrainMeshKind::Fallback},
    {"mirror", TerrainMeshKind::Fallback},
    {"rug", TerrainMeshKind::Fallback},
    {"desk", TerrainMeshKind::Fallback},
    {"wardrobe", TerrainMeshKind::Fallback},
    {"bathtub", TerrainMeshKind::Fallback},
    {"cushion", TerrainMeshKind::Fallback},
    {"base", TerrainMeshKind::Fallback},
    {"chest of drawers", TerrainMeshKind::Fallback},
    {"counter", TerrainMeshKind::Fallback},
    {"sink", TerrainMeshKind::Fallback},
    {"fireplace", TerrainMeshKind::Fallback},
    {"refrigerator", TerrainMeshKind::Fallback},
    {"case", TerrainMeshKind::Fallback},
    {"pool table", TerrainMeshKind::Fallback},
    {"pillow", TerrainMeshKind::Fallback},
    {"screen door", TerrainMeshKind::Fallback},
    {"stairway", TerrainMeshKind::Fallback},
    {"bookcase", TerrainMeshKind::Fallback},
    {"blind", TerrainMeshKind::Fallback},
    {"toilet", TerrainMeshKind::Fallback},
    {"book", TerrainMeshKind::Fallback},
    {"countertop", TerrainMeshKind::Fallback},
    {"stove", TerrainMeshKind::Fallback},
    {"kitchen island", TerrainMeshKind::Fallback},
    {"computer", TerrainMeshKind::Fallback},
    {"bar", TerrainMeshKind::Fallback},
    {"arcade machine", TerrainMeshKind::Fallback},
    {"towel", TerrainMeshKind::Fallback},
    {"chandelier", TerrainMeshKind::Fallback},
    {"awning", TerrainMeshKind::Fallback},
    {"television receiver", TerrainMeshKind::Fallback},
    {"apparel", TerrainMeshKind::Fallback},
    {"escalator", TerrainMeshKind::Fallback},
    {"ottoman", TerrainMeshKind::Fallback},
    {"bottle", TerrainMeshKind::Fallback},
    {"buffet", TerrainMeshKind::Fallback},
    {"poster", TerrainMeshKind::Fallback},
    {"stage", TerrainMeshKind::Fallback},
    {"conveyer belt", TerrainMeshKind::Fallback},
    {"canopy", TerrainMeshKind::Fallback},
    {"washer", TerrainMeshKind::Fallback},
    {"plaything", TerrainMeshKind::Fallback},
    {"bag", TerrainMeshKind::Fallback},
    {"cradle", TerrainMeshKind::Fallback},
    {"oven", TerrainMeshKind::Fallback},
    {"ball", TerrainMeshKind::Fallback},
    {"food", TerrainMeshKind::Fallback},
    {"step", TerrainMeshKind::Fallback},
    {"trade name", TerrainMeshKind::Fallback},
    {"microwave", TerrainMeshKind::Fallback},
    {"pot", TerrainMeshKind::Fallback},
    {"dishwasher", TerrainMeshKind::Fallback},
    {"screen", TerrainMeshKind::Fallback},
    {"blanket", TerrainMeshKind::Fallback},
    {"hood", TerrainMeshKind::Fallback},
    {"tray", TerrainMeshKind::Fallback},
    {"fan", TerrainMeshKind::Fallback},
    {"crt screen", TerrainMeshKind::Fallback},
    {"plate", TerrainMeshKind::Fallback},
    {"monitor", TerrainMeshKind::Fallback},
    {"shower", TerrainMeshKind::Fallback},
    {"radiator", TerrainMeshKind::Fallback},
    {"glass", TerrainMeshKind::Fallback},
    {"clock", TerrainMeshKind::Fallback},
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

void PyPlanet::addMesh(const std::string &label, const Eigen::Ref<const Eigen::VectorXd> &center, f64 size_scale,
                       f64 yaw) {
    auto iter = mesh_kind_map.find(label);
    if (iter == mesh_kind_map.end()) {
        std::cout << "Warning: mesh " << label << " is not supported yet\n";
        return;
    }
    if (center.size() != 2) {
        std::cout << "Warning: PyPlanet::addMesh expects center with 2 elements\n";
        return;
    }

    mesh_data_.emplace_back(MeshData{iter->second, Eigen::Vector3d(center(0), center(1), 0),
                                     static_cast<f32>(size_scale), static_cast<f32>(yaw)});
}

void PyPlanet::addLayerPolygon(const std::string &label, i32 priority, const Eigen::Ref<const Eigen::MatrixXd> &ring) {
    auto iter = layer_kind_map.find(label);
    if (iter == layer_kind_map.end()) {
        std::cout << "Warning: terrain " << label << " is not supported yet\n";
        return;
    }
    if (ring.rows() != 2) {
        std::cout << "Warning: PyPlanet::addLayerPolygon expects ring with shape (2, N)\n";
        return;
    }
    if (ring.cols() < 3) {
        return;
    }
    std::vector<Eigen::Vector2d> verts;
    verts.reserve(static_cast<std::size_t>(ring.cols()));
    for (u32 i = 0; i < static_cast<u32>(ring.cols()); ++i) {
        verts.emplace_back(ring(0, i), ring(1, i));
    }
    layer_polys_.emplace_back(LayerPolyData{iter->second, priority, std::move(verts)});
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
        cells[fid][grid].second.emplace_back(MeshMetaData{mesh.kind, mesh.size_scale, mesh.yaw});
    }
    log_phase("meshes");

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
    log_phase("fromTerrainCells");

    // Rasterize OSM layer polygons directly into the leaf-chunk layer grid.
    // Sorted ascending by priority so higher-priority fills (road > water >
    // grass) overwrite lower ones where they overlap. Polygons are lifted
    // into ECEF here; Planet clips/rasterizes them per cube face.
    if (!layer_polys_.empty()) {
        std::stable_sort(layer_polys_.begin(), layer_polys_.end(),
                         [](const LayerPolyData &a, const LayerPolyData &b) { return a.priority < b.priority; });
        for (const auto &poly : layer_polys_) {
            Eigen::MatrixXd ring(3, poly.ring.size());
            for (u32 i = 0; i < poly.ring.size(); ++i) {
                ring.col(i) = anchor_ecef + enu_basis * Eigen::Vector3d(poly.ring[i].x(), poly.ring[i].y(), 0);
            }
            planet_.rasterizeLayerPolygon(poly.kind, ring, fid_to_indices, tile_index);
        }
    }
    log_phase("rasterizeLayerPolygons");

    // involved chunks
    std::vector<std::tuple<u32, u32, u32, u32>> data;
    for (const auto &[fid, chunk_ids] : fid_to_indices) {
        std::vector<utils::QuadNodeIndex> indices;
        // smooth unobserved data
        planet_.getLandscape(fid)->inferTouchedTerrainChunks(chunk_ids);
        log_phase("inferTouchedTerrainChunks");
        for (const auto &flatten_id : chunk_ids) {
            auto index = planet_.getChunkIndex(fid, flatten_id);
            data.emplace_back(std::tuple{fid, index.lod, index.u_idx, index.v_idx});
            indices.emplace_back(index);
        }
        planet_.flush(fid, indices);
        log_phase("flush");
    }

    points_data_.clear();
    mesh_data_.clear();
    layer_polys_.clear();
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

} // namespace vernon