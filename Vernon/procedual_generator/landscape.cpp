#include "landscape.h"
#include "utils/format.hpp"
#include <algorithm>

using namespace vernon::geometry;

namespace vernon {
// record shader
// float2 uv = in_uv;

// float local_x = (uv.x - 0.5) * chunk_size;
// float local_y = (uv.y - 0.5) * chunk_size;

// float height = texture(heightmap, uv).r * height_scale;

// float3 pos =
//     chunk_center_rel +
//     face_u * local_x +
//     face_v * local_y +
//     face_n * height;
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

Landscape::Landscape(f64 length, u32 lod_num, u32 resolution_power, std::filesystem::path storage_path)
    : Primitive3f("Terrian"), length_(length), resolution_power_(resolution_power),
      storage_path_(std::move(storage_path)), quad_tree_(lod_num) {}

u32 Landscape::lodNum() const { return quad_tree_.lodNum(); }

u32 Landscape::resolutionPower() const { return resolution_power_; }

void Landscape::fromPointsCloud(
    std::unordered_map<std::pair<u32, u32>, std::vector<TerrainSurfaceCell>> &points_cloud) {
    u32 leaf_lod = quad_tree_.lodNum() - 1;
    u32 chunk_tiles = 1 << leaf_lod;
    u32 resolution = 1 << resolution_power_;
    std::unordered_map<std::pair<u32, u32>, f32> acc_weight;
    std::unordered_map<std::pair<u32, u32>, LayerWeight> layer_weight;

    for (auto &[grid, points] : points_cloud) {
        std::sort(points.begin(), points.end(),
                  [](const auto left, const auto right) { return left.height < right.height; });
        auto iter = acc_weight.find(grid);
        if (iter == acc_weight.end()) {
            acc_weight[grid] = 0;
            layer_weight[grid].setZero();
        }
        for (const auto &point : points) {
            acc_weight[grid] += point.confidence;
            layer_weight[grid] += point.lyr_weight * point.confidence;
        }
        u32 m_idx = grid.first / chunk_tiles;
        u32 n_idx = grid.second / chunk_tiles;
        u32 m_internal_idx = grid.first % resolution;
        u32 n_internal_idx = grid.second % resolution;
        utils::QuadNodeIndex index{leaf_lod, m_idx, n_idx};
        // std::cout << "lod=" << leaf_lod << ",m=" << m_idx << ",n=" << n_idx << std::endl;
        bool is_exist = quad_tree_.hasNode(index);
        TerrainChunkId flatten_id = quad_tree_.indexToFlattenId(index);
        if (!is_exist) {
            // write back to binary if memory is high
            lruEvict();
            // insert node
            chunk_data_[flatten_id].height_map = Eigen::MatrixXf::Zero(resolution, resolution);
            chunk_data_[flatten_id].confidence = Eigen::MatrixXf::Zero(resolution, resolution);
            chunk_data_[flatten_id].layer_weight.resize(resolution * resolution, LayerWeight::Zero());
            quad_tree_.insert(index, flatten_id);
            // insert front
            lru_list_.emplace_front(flatten_id);
            id_to_iter_[flatten_id] = lru_list_.begin();
        } else {
            // see if chunk in memory or storage
            auto iter = chunk_data_.find(flatten_id);
            if (iter == chunk_data_.end()) {
                // in storage, lru evict then update chunk data
                lruEvict();
                loadChunkFromStorage(flatten_id);
            } else {
                // in memory, update lru list
                auto iter = id_to_iter_[flatten_id];
                lru_list_.splice(lru_list_.begin(), // destination
                                 lru_list_,         // source list
                                 iter               // iterator to move
                );
            }
            if (chunk_data_[flatten_id].confidence(m_internal_idx, n_internal_idx) > 0.1) {
                // excceed confidence bound, skip update
                continue;
            }
        }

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
        // std::cout << "height=" << height << ",conf=" << conf << ",weight=" << layer_weight[grid] / total_weight
        //           << std::endl;
        // update chunk data
        chunk_data_[flatten_id].height_map(m_internal_idx, n_internal_idx) = height;
        chunk_data_[flatten_id].confidence(m_internal_idx, n_internal_idx) = conf;
        chunk_data_[flatten_id].layer_weight[m_internal_idx * resolution + n_internal_idx] =
            layer_weight[grid] / total_weight;
    }
}

bool Landscape::spawnMeshes(const std::unordered_map<std::pair<u32, u32>, std::vector<MeshMetaData>> &meshes) {
    u32 leaf_lod = quad_tree_.lodNum() - 1;
    u32 chunk_tiles = 1 << leaf_lod;
    u32 resolution = 1 << resolution_power_;
    for (const auto &[grid, mesh] : meshes) {
        u32 m_idx = grid.first / chunk_tiles;
        u32 n_idx = grid.second / chunk_tiles;
        u32 m_internal_idx = grid.first % resolution;
        u32 n_internal_idx = grid.second % resolution;
        std::pair<u32, u32> internal_grid(m_internal_idx, n_internal_idx);
        utils::QuadNodeIndex index{leaf_lod, m_idx, n_idx};
        bool is_exist = quad_tree_.hasNode(index);
        TerrainChunkId flatten_id = quad_tree_.indexToFlattenId(index);
        if (!is_exist) {
            // write back to binary if memory is high
            lruEvict();
            // insert node
            chunk_data_[flatten_id].height_map = Eigen::MatrixXf::Zero(resolution, resolution);
            chunk_data_[flatten_id].confidence = Eigen::MatrixXf::Zero(resolution, resolution);
            chunk_data_[flatten_id].layer_weight.resize(resolution * resolution, LayerWeight::Zero());
            quad_tree_.insert(index, flatten_id);
            // insert front
            lru_list_.emplace_front(flatten_id);
            id_to_iter_[flatten_id] = lru_list_.begin();
        } else {
            // see if chunk in memory or storage
            auto iter = chunk_data_.find(flatten_id);
            if (iter == chunk_data_.end()) {
                // in storage, lru evict then update chunk data
                lruEvict();
                loadChunkFromStorage(flatten_id);
            } else {
                // in memory, update lru list
                auto iter = id_to_iter_[flatten_id];
                lru_list_.splice(lru_list_.begin(), // destination
                                 lru_list_,         // source list
                                 iter               // iterator to move
                );
            }
            const auto &msh = chunk_data_[flatten_id].meshes;
            if (msh.count(internal_grid) && msh.at(internal_grid).size() > 2) {
                // excceed mesh bound, skip update
                continue;
            }
        }
        // update chunk data
        chunk_data_[flatten_id].meshes[internal_grid].insert(chunk_data_[flatten_id].meshes[internal_grid].end(),
                                                             mesh.begin(), mesh.end());
    }
    return true;
}

void Landscape::lruEvict() {
    while (lru_list_.size() > 6) {
        // evict last chunk
        TerrainChunkId id = lru_list_.back();
        // write to bin
        const auto &index = quad_tree_.flattenIdToIndex(id);
        // const auto &chunk_data = chunk_data_[id];
        StableSerializer serializer;
        auto bin_path = storage_path_;
        bin_path.append(utils::format("lod{}_m{}_n{}.bin", index.lod, index.m_idx, index.n_idx));
        serializer.write(bin_path.string(), chunk_data_[id]);

        chunk_data_.erase(id);
        id_to_iter_.erase(id);
        lru_list_.pop_back();
        // std::cout << "evict=" << id << std::endl;
    }
}

void Landscape::loadChunkFromStorage(TerrainChunkId flatten_id) {
    const auto &index = quad_tree_.flattenIdToIndex(flatten_id);

    // StableDeserializer deserializer;
    // auto bin_path = storage_path_;
    // bin_path.append(utils::format("lod{}_m{}_n{}.bin", index.lod, index.m_idx, index.n_idx));
    // deserializer.read(bin_path.string(), chunk_data_[flatten_id]);
    // write to chunk
    /// TODO:replace fake data to real data
    u32 resolution = 1 << resolution_power_;
    chunk_data_[flatten_id].height_map = Eigen::MatrixXf::Zero(resolution, resolution);
    chunk_data_[flatten_id].confidence = Eigen::MatrixXf::Ones(resolution, resolution);
    chunk_data_[flatten_id].layer_weight.resize(resolution * resolution, LayerWeight::Zero());
    lru_list_.emplace_front(flatten_id);
    id_to_iter_[flatten_id] = lru_list_.begin();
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

    Eigen::Vector3d east(-sin(longitude), cos(longitude), 0);

    Eigen::Vector3d north = up.cross(east).normalized();
    east = east.normalized();
    // get basis
    Eigen::Matrix3d basis;
    basis.col(0) = east.normalized();
    basis.col(1) = up.cross(east).normalized();
    basis.col(2) = up;
    return basis;
}

Planet::Planet(f64 radius, u32 lod_num, u32 resolution_power, std::filesystem::path storage_path)
    : radius_(radius), lod_num_(lod_num) {
    f64 arc_length = 2 * M_PI * radius / 4;
    for (i32 i = 0; i < 6; ++i) {
        auto prefix = utils::format("face{}", i);
        landscapes_[i] =
            std::make_unique<Landscape>(arc_length, lod_num, resolution_power, storage_path.append(prefix));
    }
}

u32 Planet::lodNum() const { return landscapes_[0]->lodNum(); }

u32 Planet::resolutionPower() const { return landscapes_[0]->resolutionPower(); }

f64 Planet::radius() const { return radius_; }

Landscape *Planet::getLandscape(u32 idx) {
    if (idx >= 6) {
        return nullptr;
    }
    return landscapes_[idx].get();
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
