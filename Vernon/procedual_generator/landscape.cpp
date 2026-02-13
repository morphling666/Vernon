#include "landscape.h"
#include "utils/format.hpp"
#include "utils/noise.h"
#include <algorithm>

using namespace vernon::geometry;

namespace vernon {

void MeshMetaData::serialize(BinarySerializer &serialier) const {
    serialier << static_cast<u8>(kind);
    serialier << size;
    serialier << center;
    serialier << orient;
}

void MeshMetaData::deserialize(BinaryDeserializer &deserializer) {
    u8 raw_kind = 0;
    deserializer >> raw_kind;
    kind = static_cast<TerrainMeshKind>(raw_kind);
    deserializer >> size;
    deserializer >> center;
    deserializer >> orient;
}

void TerrainChunk::serialize(BinarySerializer &serialier) const {
    serialier << height_map;
    serialier << confidence;
    serialier << layer_weight;
    serialier << meshes;
}

void TerrainChunk::deserialize(BinaryDeserializer &deserializer) {
    deserializer >> height_map;
    deserializer >> confidence;
    deserializer >> layer_weight;
    deserializer >> meshes;
}

Landscape::Landscape(f64 length, TerrainChunkMetaEstimator estimator, u32 lod_num, u32 resolution_power,
                     std::filesystem::path storage_path)
    : Primitive3f("Terrian"), length_(length), estimator_(std::move(estimator)), resolution_power_(resolution_power),
      storage_path_(std::move(storage_path)), quad_tree_(lod_num) {}

u32 Landscape::lodNum() const { return quad_tree_.lodNum(); }

u32 Landscape::resolutionPower() const { return resolution_power_; }

f64 Landscape::getChunkSize(u32 lod) const { return length_ / (1 << lod); }

utils::QuadNodeIndex Landscape::getChunkIndex(TerrainChunkId flatten_id) const {
    return quad_tree_.flattenIdToIndex(flatten_id);
}

TerrainChunkId Landscape::getChunkFlattenId(const utils::QuadNodeIndex &index) const {
    return quad_tree_.indexToFlattenId(index);
}

void Landscape::addChunk(u32 lod, u32 m_idx, u32 n_idx, Eigen::MatrixXf height_map) {
    u32 leaf_lod = quad_tree_.lodNum() - 1;
    u32 resolution = 1 << resolution_power_;
    utils::QuadNodeIndex index{leaf_lod, m_idx, n_idx};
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
        chunk.meta_data = estimator_(index.lod, index.m_idx, index.n_idx);
        quad_tree_.insert(index, std::move(chunk));
        // insert front
        lru_list_.emplace_front(flatten_id);
        id_to_iter_[flatten_id] = lru_list_.begin();
    }
}

const TerrainChunk &Landscape::loadChunk(const utils::QuadNodeIndex &index) {
    auto reside = hasChunk(index);
    u32 leaf_res = 1 << resolution_power_;
    u32 leaf_lod = lodNum() - 1;
    if (reside == ChunkReside::None) {
        // VERNON_PANIC("terrain chunk (lod{},m{},n{}) not exist", index.lod, index.m_idx, index.n_idx);
        u32 lod_res = leaf_res >> (leaf_lod - index.lod);
        TerrainChunk chunk;
        chunk.height_map = Eigen::MatrixXf::Random(lod_res, lod_res) * 2;
        chunk.meta_data = estimator_(index.lod, index.m_idx, index.n_idx);
        quad_tree_.insert(index, std::move(chunk));
    } else if (reside == ChunkReside::InStorage) {
        lruEvict();
        loadChunkFromStorage(index);
    }
    return quad_tree_.node(index).data;
}

ChunkReside Landscape::hasChunk(const utils::QuadNodeIndex &index) const {
    bool in_memory = quad_tree_.hasNode(index);
    auto path = storage_path_;
    // check if in disk or memory
    bool in_storage =
        std::filesystem::exists(path.append(utils::format("lod{}_m{}_n{}.bin", index.lod, index.m_idx, index.n_idx)));

    return in_memory ? ChunkReside::InMemory : (in_storage ? ChunkReside::InStorage : ChunkReside::None);
}

void Landscape::fromTerrainCells(std::unordered_map<std::pair<u32, u32>, TerrainCell> &cells) {
    u32 leaf_lod = quad_tree_.lodNum() - 1;
    u32 chunk_tiles = 1 << leaf_lod;
    u32 resolution = 1 << resolution_power_;
    std::unordered_map<std::pair<u32, u32>, f32> acc_weight;
    std::unordered_map<std::pair<u32, u32>, LayerWeight> layer_weight;

    for (auto &[grid, cell] : cells) {
        auto &points = cell.first;
        std::sort(points.begin(), points.end(),
                  [](const auto left, const auto right) { return left.height < right.height; });
        auto iter = acc_weight.find(grid);
        if (iter == acc_weight.end()) {
            acc_weight[grid] = 0;
            layer_weight[grid].setZero();
        }
        for (const auto &point : points) {
            acc_weight[grid] += point.confidence;
            LayerWeight weight = LayerWeight::Zero();
            weight(static_cast<i32>(point.kind)) = point.confidence;
            layer_weight[grid] += weight;
        }
        u32 m_idx = grid.first / chunk_tiles;
        u32 n_idx = grid.second / chunk_tiles;
        u32 m_internal_idx = grid.first % resolution;
        u32 n_internal_idx = grid.second % resolution;
        std::pair<u32, u32> internal_grid(m_internal_idx, n_internal_idx);
        utils::QuadNodeIndex index{leaf_lod, m_idx, n_idx};
        // std::cout << "lod=" << leaf_lod << ",m=" << m_idx << ",n=" << n_idx << std::endl;
        bool update_terrain = true;
        bool update_mesh = true;
        auto reside = hasChunk(index);
        TerrainChunkId flatten_id = quad_tree_.indexToFlattenId(index);
        if (reside == ChunkReside::None) {
            // write back to binary if memory is high
            lruEvict();
            // insert node
            TerrainChunk chunk;
            chunk.height_map = Eigen::MatrixXf::Zero(resolution, resolution);
            chunk.confidence = Eigen::MatrixXf::Zero(resolution, resolution);
            chunk.layer_weight.resize(resolution * resolution, LayerWeight::Zero());
            chunk.meta_data = estimator_(index.lod, index.m_idx, index.n_idx);
            quad_tree_.insert(index, std::move(chunk));
            // insert front
            lru_list_.emplace_front(flatten_id);
            id_to_iter_[flatten_id] = lru_list_.begin();
        } else {
            // see if chunk in memory or storage
            if (reside == ChunkReside::InStorage) {
                // in storage, lru evict then update chunk data
                lruEvict();
                loadChunkFromStorage(index);
            } else {
                // in memory, update lru list
                auto iter = id_to_iter_[flatten_id];
                lru_list_.splice(lru_list_.begin(), // destination
                                 lru_list_,         // source list
                                 iter               // iterator to move
                );
            }
            TerrainChunk &chunk = quad_tree_.getNodeData(index);
            if (chunk.confidence(m_internal_idx, n_internal_idx) > 0.1) {
                // excceed confidence bound, skip update height
                update_terrain = false;
            }
            if (chunk.meshes.count(internal_grid) && chunk.meshes.at(internal_grid).size() > 2) {
                // excceed mesh bound, skip update mesh
                update_mesh = false;
            }
        }
        // must exist in memory here
        TerrainChunk &chunk = quad_tree_.getNodeData(index);
        if (update_terrain) {
            // default val
            f32 height = points[0].height;
            f32 conf = points[0].confidence;
            f32 acc = 0;
            f32 total_weight = acc_weight[grid];
            for (u32 k = 0; k < points.size(); ++k) {
                acc += points[k].confidence;
                if (acc >= 0.5f * total_weight) {
                    height = points[k].height;
                    conf = points[k].confidence;
                    break;
                }
            }
            // std::cout << "height=" << height << ",conf=" << conf << ",weight=" << layer_weight[grid] /
            // total_weight
            //           << std::endl;
            // update chunk data
            chunk.height_map(m_internal_idx, n_internal_idx) = height;
            chunk.confidence(m_internal_idx, n_internal_idx) = conf;
            chunk.layer_weight[m_internal_idx * resolution + n_internal_idx] = layer_weight[grid] / total_weight;
        }
        if (update_mesh) {
            chunk.meshes[internal_grid].insert(chunk.meshes[internal_grid].end(), cell.second.begin(),
                                               cell.second.end());
        }
    }
}

void Landscape::lruEvict() {
    while (lru_list_.size() > 6) {
        // evict last chunk
        TerrainChunkId id = lru_list_.back();
        // write to bin
        const auto &index = quad_tree_.flattenIdToIndex(id);
        TerrainChunk &chunk = quad_tree_.getNodeData(index);
        // const auto &chunk_data = chunk_data_[id];
        StableSerializer serializer;
        auto bin_path = storage_path_;
        bin_path.append(utils::format("lod{}_m{}_n{}.bin", index.lod, index.m_idx, index.n_idx));
        serializer.write(bin_path.string(), chunk);
        quad_tree_.erase(index);
        id_to_iter_.erase(id);
        lru_list_.pop_back();
        // std::cout << "evict=" << id << std::endl;
    }
}

void Landscape::loadChunkFromStorage(const utils::QuadNodeIndex &index) {
    TerrainChunkId flatten_id = quad_tree_.indexToFlattenId(index);
    TerrainChunk chunk;

    StableDeserializer deserializer;
    auto bin_path = storage_path_;
    bin_path.append(utils::format("lod{}_m{}_n{}.bin", index.lod, index.m_idx, index.n_idx));
    deserializer.read(bin_path.string(), chunk);

    quad_tree_.insert(index, std::move(chunk));
    // write to chunk
    /// TODO:replace fake data to real data
    // u32 resolution = 1 << resolution_power_;
    // chunk.height_map = Eigen::MatrixXf::Zero(resolution, resolution);
    // chunk.confidence = Eigen::MatrixXf::Ones(resolution, resolution);
    // chunk.layer_weight.resize(resolution * resolution, LayerWeight::Zero());
    lru_list_.emplace_front(flatten_id);
    id_to_iter_[flatten_id] = lru_list_.begin();
}

void Landscape::regionSelection(const TerrainCameraParam &camera, std::vector<TerrainChunkId> &chunks) const {
    recursiveVisitNode(utils::QuadNodeIndex{0, 0, 0}, camera, chunks);
}

void Landscape::recursiveVisitNode(const utils::QuadNodeIndex &index, const TerrainCameraParam &camera,
                                   std::vector<TerrainChunkId> &chunks) const {
    u32 leaf_lod = lodNum() - 1;
    TerrainChunk chunk;
    if (quad_tree_.hasNode(index)) {
        chunk = quad_tree_.node(index).data;
    } else {
        // Use default value, only need meta_data here
        chunk.meta_data = estimator_(index.lod, index.m_idx, index.n_idx);
    }
    constexpr f32 base_sse = 8.0f;

    f32 sse_threshold = base_sse * (camera.screen_height / 1080.0f);

    if (camera.frustum.checkRelation(chunk.meta_data.sp_bound) == ShapeRelation::Disjoint) {
        // std::cout << "chunk lod=" << index.lod << std::endl;
        // std::cout << "chunk m=" << index.m_idx << std::endl;
        // std::cout << "chunk n=" << index.n_idx << std::endl;
        // std::cout << "sp bound radius=" << chunk.meta_data.sp_bound.radius() << std::endl;
        // std::cout << "sp bound center=" << chunk.meta_data.sp_bound.center() << std::endl;
        return;
    }
    if ((computeSSE(chunk, camera) < sse_threshold || index.lod == leaf_lod) &&
        index.lod >= leaf_lod - resolution_power_) {
        // push chunk id
        chunks.emplace_back(quad_tree_.indexToFlattenId(index));
        // std::cout << "intersection" << std::endl;
        // std::cout << "sse_threshold=" << sse_threshold << std::endl;
        // std::cout << "chunk lod=" << index.lod << std::endl;
        // std::cout << "chunk m=" << index.m_idx << std::endl;
        // std::cout << "chunk n=" << index.n_idx << std::endl;
        return;
    }
    for (const auto &child : quad_tree_.children(index)) {
        recursiveVisitNode(child, camera, chunks);
    }
}

f32 Landscape::computeSSE(const TerrainChunk &chunk, const TerrainCameraParam &camera) const {
    f32 distance = (chunk.meta_data.sp_bound.center() - camera.position_ecef).norm();
    f32 sse = (chunk.meta_data.geometric_error * camera.screen_height) / (distance * std::tan(camera.fov * 0.5f));
    // std::cout << "sp_bound center=" << chunk.meta_data.sp_bound.center() << std::endl;
    // std::cout << "camera position_ecef=" << camera.position_ecef << std::endl;
    // std::cout << "sse=" << sse << std::endl;
    return sse;
}

Eigen::Vector3d GlobalPosition::gpsToUnit(f64 latitude, f64 longitude) {
    f64 lat = utils::radians(latitude);
    f64 lon = utils::radians(longitude);
    f64 x = std::cos(lat) * std::cos(lon);
    f64 y = std::cos(lat) * std::sin(lon);
    f64 z = std::sin(lat);
    return Eigen::Vector3d(x, y, z);
}

Eigen::Vector3d GlobalPosition::gpsToUnit() const { return GlobalPosition::gpsToUnit(latitude, longitude); }

Eigen::Matrix3d GlobalPosition::getENUBasis() const {
    Eigen::Vector3d up = gpsToUnit(); // already normalized
    f64 lat = utils::radians(latitude);
    f64 lon = utils::radians(longitude);

    Eigen::Vector3d east(-sin(lon), cos(lat), 0);

    Eigen::Vector3d north = up.cross(east).normalized();
    east = east.normalized();
    // get basis
    Eigen::Matrix3d basis;
    basis.col(0) = east.normalized();
    basis.col(1) = up.cross(east).normalized();
    basis.col(2) = up;
    return basis;
}

Eigen::Matrix3d GlobalPosition::getENUBasisFromDirection(const Eigen::Vector3d &dir) {
    Eigen::Vector3d up = dir.normalized();

    Eigen::Vector3d ref = std::abs(up.z()) < 0.99 ? Eigen::Vector3d::UnitZ() : Eigen::Vector3d::UnitX();

    Eigen::Vector3d east = ref.cross(up).normalized();

    Eigen::Vector3d north = up.cross(east);

    Eigen::Matrix3d basis;
    basis.col(0) = east;
    basis.col(1) = north;
    basis.col(2) = up;

    return basis;
}

template <typename T> Eigen::Vector3<T> cubeFaceToXYZ(u32 face, f64 u, f64 v) {
    static_assert(is_any_same_v<T, f32, f64>, "type should only be f32 or f64");
    f64 x = 0;
    f64 y = 0;
    f64 z = 0;
    f64 uc = 2 * u - 1; // map [0,1] -> [-1,1]
    f64 vc = 2 * v - 1;

    switch (face) {
    case 0:
        x = 1;
        y = vc;
        z = -uc;
        break; // +X face
    case 1:
        x = -1;
        y = vc;
        z = uc;
        break; // -X face
    case 2:
        x = uc;
        y = 1;
        z = -vc;
        break; // +Y face
    case 3:
        x = uc;
        y = -1;
        z = vc;
        break; // -Y face
    case 4:
        x = uc;
        y = vc;
        z = 1;
        break; // +Z face
    case 5:
        x = -uc;
        y = vc;
        z = -1;
        break; // -Z face
    }
    return Eigen::Vector3<T>(x, y, z);
}

Planet::Planet(f64 radius, u32 lod_num, u32 resolution_power, std::filesystem::path storage_path)
    : radius_(radius), lod_num_(lod_num) {
    f64 arc_length = 2 * M_PI * radius / 4;

    f64 min_height = -1000.0;
    f64 max_height = 9000.0;
    f64 base_error = 9000.0; // Everest scale

    for (i32 i = 0; i < 6; ++i) {
        auto prefix = utils::format("face{}", i);
        landscapes_[i] = std::make_unique<Landscape>(
            arc_length,
            [this, i, arc_length, min_height, max_height, base_error](u32 lod, u32 m_idx, u32 n_idx) {
                TerrainChunkMeta meta;
                u32 tiles = (1 << lod);
                // f64 arc_len = arc_length / (1 << lod);
                // f64 sphere_radius = Eigen::Vector3d(arc_len, arc_len, (max_height - min_height)).norm() / 2;
                // f64 u = static_cast<f64>(n_idx + 0.5) / tiles;
                // f64 v = static_cast<f64>(m_idx + 0.5) /tiles;
                // Eigen::Vector3d center_dir = cubeFaceToXYZ<f64>(i, u, v).normalized();
                // Eigen::Vector3d center = center_dir * (radius_ + (min_height + max_height) / 2);
                // meta.sp_bound = SphereBound3d(sphere_radius, std::move(center));

                f64 u0 = static_cast<f64>(n_idx) / tiles;
                f64 v0 = static_cast<f64>(m_idx) / tiles;
                f64 u1 = static_cast<f64>(n_idx + 1) / tiles;
                f64 v1 = static_cast<f64>(m_idx + 1) / tiles;
                std::vector<Eigen::Vector3d> points;
                Eigen::Vector3d center(0, 0, 0);
                Eigen::Vector3d dir00 = cubeFaceToXYZ<f64>(i, u0, v0).normalized();
                Eigen::Vector3d dir01 = cubeFaceToXYZ<f64>(i, u0, v1).normalized();
                Eigen::Vector3d dir10 = cubeFaceToXYZ<f64>(i, u1, v0).normalized();
                Eigen::Vector3d dir11 = cubeFaceToXYZ<f64>(i, u1, v1).normalized();
                points.emplace_back(dir00 * (radius_ + min_height));
                points.emplace_back(dir00 * (radius_ + max_height));

                points.emplace_back(dir01 * (radius_ + min_height));
                points.emplace_back(dir01 * (radius_ + max_height));

                points.emplace_back(dir10 * (radius_ + min_height));
                points.emplace_back(dir10 * (radius_ + max_height));

                points.emplace_back(dir11 * (radius_ + min_height));
                points.emplace_back(dir11 * (radius_ + max_height));
                for (u32 i = 0; i < points.size(); ++i) {
                    center += points[i];
                }
                center /= points.size();
                f64 radius = 0;
                for (u32 i = 0; i < points.size(); ++i) {
                    f64 dist = (points[i] - center).norm();
                    radius = dist > radius ? dist : radius;
                }
                meta.sp_bound = SphereBound3d(radius, std::move(center));
                meta.geometric_error = base_error / (1 << lod);
                return meta;
            },
            lod_num, resolution_power, storage_path.append(prefix));
    }
}

void Planet::generateChunk(const GlobalPosition &gps) {
    u32 leaf_lod = lodNum() - 1;
    u32 max_lod = leaf_lod + resolutionPower();
    u32 resolution = 1 << resolutionPower();
    auto [face, m_idx, n_idx] = Planet::mapToTile(gps.gpsToUnit(), leaf_lod);
    auto *landscape = getLandscape(face);
    f64 step = 1.0 / resolution;           // pixel step in local UV
    f64 tile_size = 1.0 / (1 << leaf_lod); // size of one tile in UV
    f64 tile_u0 = m_idx * tile_size;
    f64 tile_v0 = n_idx * tile_size;
    // utils::QuadNodeIndex index{leaf_lod, m_idx, n_idx};
    Eigen::MatrixXf height_map(resolution, resolution);

    std::mt19937 rng{std::random_device{}()};
    std::uniform_real_distribution<f32> height_dist(-0.5, 2.0);
    for (u32 i = 0; i < resolution; ++i) {
        for (u32 j = 0; j < resolution; ++j) {
            // UV inside this tile
            f64 u = tile_u0 + (i + 0.5) * tile_size / resolution;
            f64 v = tile_v0 + (j + 0.5) * tile_size / resolution;

            // map u,v to cube face
            Eigen::Vector3f pos_on_face = cubeFaceToXYZ<f32>(face, u, v);

            // normalize to unit sphere
            Eigen::Vector3f unit_pos = pos_on_face.normalized();

            // evaluate noise
            // height_map(i, j) = fractalNoise<f32, 3>(unit_pos * 100.0, OpenSimplex2<f32>, 5);
            height_map(i, j) = height_dist(rng);
        }
    }
    landscape[face].addChunk(leaf_lod, m_idx, n_idx, std::move(height_map));
}

const TerrainChunk &Planet::loadChunk(u32 fid, const utils::QuadNodeIndex &index) const {
    return landscapes_[fid]->loadChunk(index);
}

u32 Planet::lodNum() const { return landscapes_[0]->lodNum(); }

u32 Planet::resolutionPower() const { return landscapes_[0]->resolutionPower(); }

f64 Planet::radius() const { return radius_; }

f64 Planet::getChunkSize(u32 lod) const { return landscapes_[0]->getChunkSize(lod); }

utils::QuadNodeIndex Planet::getChunkIndex(u32 fid, TerrainChunkId flatten_id) const {
    return landscapes_[fid]->getChunkIndex(flatten_id);
}

TerrainChunkId Planet::getChunkFlattenId(u32 fid, const utils::QuadNodeIndex &index) const {
    return landscapes_[fid]->getChunkFlattenId(index);
}

Eigen::Vector3d Planet::getChunkCenter(u32 fid, const utils::QuadNodeIndex &index) const {
    u32 tiles = (1 << index.lod);

    f64 u = static_cast<f64>(index.n_idx + 0.5) / tiles;
    f64 v = static_cast<f64>(index.m_idx + 0.5) / tiles;
    Eigen::Vector3d dir = cubeFaceToXYZ<f64>(fid, u, v).normalized();
    return dir * radius_;
}

Landscape *Planet::getLandscape(u32 idx) {
    if (idx >= 6) {
        return nullptr;
    }
    return landscapes_[idx].get();
}

void Planet::regionSelection(const TerrainCameraParam &camera,
                             std::unordered_map<u32, std::vector<TerrainChunkId>> &chunks) const {
    for (u32 i = 0; i < 6; ++i) {
        std::cout << "check fid=" << i << std::endl;
        landscapes_[i]->regionSelection(camera, chunks[i]);
    }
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
