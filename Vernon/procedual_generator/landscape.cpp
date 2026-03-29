#include "landscape.h"
#include "utils/format.hpp"
#include "utils/noise.h"
#include <algorithm>

using namespace vernon::geometry;

namespace vernon {

void MeshMetaData::serialize(BinarySerializer &serialier) const {
    serialier << static_cast<u8>(kind);
    serialier << center_height;
    serialier << size;
    serialier << orient;
}

void MeshMetaData::deserialize(BinaryDeserializer &deserializer) {
    u8 raw_kind = 0;
    deserializer >> raw_kind;
    kind = static_cast<TerrainMeshKind>(raw_kind);
    deserializer >> center_height;
    deserializer >> size;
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

    Eigen::Vector3d east(-sin(lon), cos(lon), 0);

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

TerrainCameraParam calculateTerrainCameraParam(const PerspectiveCamera &camera, const Eigen::Vector3d &anchor_ecef,
                                               const Eigen::Matrix3d &enu_basis) {
    TerrainCameraParam param;
    Frustum3d region;
    f64 fov = camera.fov();
    f64 near_z = camera.zNear();
    f64 far_z = camera.zFar();
    f64 half_h = far_z * std::tan(fov * 0.5);
    f64 aspect = camera.width() / camera.height();
    f64 half_w = half_h * aspect;
    // camera local frame
    const auto &local_offset = camera.relativeOrigin();
    // make sure it already align with ENU basis (often transform from slam to enu)
    const auto &local_rotation = camera.relativeAxis();
    // calculate global camera pose here
    Eigen::Vector3d camera_offset_ecef = enu_basis * local_offset.cast<double>();
    Eigen::Vector3d camera_pos_ecef = anchor_ecef + camera_offset_ecef;
    Eigen::Matrix3d camera_global_rotation = enu_basis * local_rotation.cast<double>();

    Eigen::Vector3d dir = -camera_global_rotation.col(2);
    Eigen::Vector3d u = -camera_global_rotation.col(0);
    Eigen::Vector3d v = camera_global_rotation.col(1);

    Eigen::Vector3d far_dist = far_z * dir;
    const Eigen::Vector3d &position = camera_pos_ecef;

    region.near_plane = {position + near_z * dir, -dir};
    region.far_plane = {position + far_z * dir, dir};
    region.right_plane = {position, -v.cross(far_dist - half_w * u)};
    region.left_plane = {position, v.cross(far_dist + half_w * u)};
    region.top_plane = {position, -u.cross(far_dist + half_h * v)};
    region.bottom_plane = {position, u.cross(far_dist - half_h * v)};
    // corner position
    f64 near_half_h = near_z * std::tan(fov * 0.5);
    f64 near_half_w = near_half_h * aspect;
    // near 4 corner position
    Eigen::Vector3d near_middle = position + near_z * dir;
    Eigen::Vector3d near_left_middle = near_middle + near_half_w * u;
    Eigen::Vector3d near_right_middle = near_middle - near_half_w * u;
    region.near_left_bottom = near_left_middle - near_half_h * v;
    region.near_left_top = near_left_middle + near_half_h * v;
    region.near_right_bottom = near_right_middle - near_half_h * v;
    region.near_right_top = near_right_middle + near_half_h * v;
    // far 4 corner position
    Eigen::Vector3d far_middle = position + far_z * dir;
    Eigen::Vector3d far_left_middle = far_middle + half_w * u;
    Eigen::Vector3d far_right_middle = far_middle - half_w * u;
    region.far_left_bottom = far_left_middle - half_h * v;
    region.far_left_top = far_left_middle + half_h * v;
    region.far_right_bottom = far_right_middle - half_h * v;
    region.far_right_top = far_right_middle + half_h * v;

    param.frustum = std::move(region);
    param.fov = fov;
    param.position_ecef = std::move(camera_pos_ecef);
    param.rotation_ecef = std::move(camera_global_rotation);
    param.screen_width = camera.width();
    param.screen_height = camera.height();
    // std::cout << "fov=" << param.fov << std::endl;
    // std::cout << "local rot=" << local_rotation << std::endl;
    // std::cout << "position_ecef=" << param.position_ecef << std::endl;
    // std::cout << "rotation_ecef=" << param.rotation_ecef << std::endl;
    // std::cout << "screen_width=" << param.screen_width << std::endl;
    // std::cout << "screen_height=" << param.screen_height << std::endl;
    return param;
}

Landscape::Landscape(f64 length, u32 lod_num, u32 resolution_power, Eigen::Vector3d normal,
                     std::filesystem::path storage_path)
    : length_(length), normal_(std::move(normal)), lod_num_(lod_num), resolution_power_(resolution_power),
      storage_path_(std::move(storage_path)), landscape_(this) {}

f64 Landscape::length() const { return length_; }

u32 Landscape::lodNum() const { return lod_num_; }

u32 Landscape::resolutionPower() const { return resolution_power_; }

bool Landscape::exceedCapacity() const { return occupied_num_ > capacity_; }

/// \brief consume memory
void Landscape::occupyChunkMemory(u32 num) { occupied_num_ += num; }

/// \brief release memory
void Landscape::releaseChunkMemory(u32 num) {
    if (num >= occupied_num_) {
        occupied_num_ = 0;
    } else {
        occupied_num_ -= num;
    }
}

TerrainChunkMeta Landscape::estimateChunkMeta(u32 id, const utils::QuadNodeIndex &index) const {
    /// TODO: add correct estimate logic
    TerrainChunkMeta meta;
    return meta;
}

std::filesystem::path Landscape::getStorageFolder(u32 id) const {
    return storage_path_ / utils::format("surface{}", id);
}

f64 Landscape::getChunkSize(u32 lod) const { return length_ / (1 << lod); }

utils::QuadNodeIndex Landscape::getChunkIndex(TerrainChunkId flatten_id) const {
    return landscape_.getChunkIndex(flatten_id);
}

TerrainChunkId Landscape::getChunkFlattenId(const utils::QuadNodeIndex &index) const {
    return landscape_.getChunkFlattenId(index);
}

void Landscape::fromTerrainCells(std::unordered_map<std::pair<u32, u32>, TerrainCell> &cells) {
    landscape_.fromTerrainCells(cells);
}

void Landscape::regionSelection(const TerrainCameraParam &camera, std::vector<TerrainChunkId> &chunks) const {
    landscape_.regionSelection(camera, chunks);
}

Planet::Planet(f64 radius, u32 lod_num, u32 resolution_power, std::filesystem::path storage_path)
    : radius_(radius), lod_num_(lod_num), resolution_power_(resolution_power), storage_path_(std::move(storage_path)) {

    for (i32 i = 0; i < 6; ++i) {
        landscapes_[i] = std::make_unique<LandscapeNode<Planet>>(this, i);
    }
    /// Face    Id	 Normal	   u direction	v direction
    /// +X      0   (1,0,0)	        +Y	        +Z
    /// [1, y, z].T = P*[u v 1].T
    permutation_matrix_[0] << 0, 0, 1, 1, 0, 0, 0, 1, 0;
    /// Face    Id	 Normal	   u direction	v direction
    /// -X      1   (-1,0,0)	    -Y	        +Z
    /// [-1, y, z].T = P*[u v 1].T
    permutation_matrix_[1] << 0, 0, -1, -1, 0, 0, 0, 1, 0;
    /// Face    Id	 Normal	   u direction	v direction
    /// +Y	    2   (0,1,0)	        -X	        +Z
    /// [x, 1, z].T = P*[u v 1].T
    permutation_matrix_[2] << -1, 0, 0, 0, 0, 1, 0, 1, 0;
    /// Face    Id	 Normal	   u direction	v direction
    /// -Y	    3   (0,-1,0)	    +X	        +Z
    /// [x, -1, z].T = P*[u v 1].T
    permutation_matrix_[3] << 1, 0, 0, 0, 0, -1, 0, 1, 0;
    /// Face    Id	 Normal	   u direction	v direction
    /// +Z	    4   (0,0,1)	        +Y	        -X
    /// [x, y, 1].T = P*[u v 1].T
    permutation_matrix_[4] << 0, -1, 0, 1, 0, 0, 0, 0, 1;
    /// Face    Id	 Normal	   u direction	v direction
    /// -Z	    5   (0,0,-1)	    +Y	        +X
    /// [x, y, -1].T = P*[u v 1].T
    permutation_matrix_[5] << 0, 1, 0, 1, 0, 0, 0, 0, -1;
    /// NOTE: Take cube face u,v as a,b, [-1,1]x[-1,1],
    /// sphere as uv, q is a direction of sphere, w is unit direction
    /// q = P*[u v 1] = P*[f_u(a, b), f_v(a, b), 1]
    /// w = q.normalized()
}

TerrainChunkMeta Planet::estimateChunkMeta(u32 id, const utils::QuadNodeIndex &index) const {
    // expose as config
    f64 min_height = -1000.0;
    f64 max_height = 9000.0;
    f64 base_error = 9000.0; // Everest scale

    TerrainChunkMeta meta;
    u32 tiles = (1 << index.lod);

    f64 u0 = static_cast<f64>(index.u_idx) / tiles;
    f64 v0 = static_cast<f64>(index.v_idx) / tiles;
    f64 u1 = static_cast<f64>(index.u_idx + 1) / tiles;
    f64 v1 = static_cast<f64>(index.v_idx + 1) / tiles;
    std::vector<Eigen::Vector3d> points;
    Eigen::Vector3d center(0, 0, 0);
    Eigen::Vector3d dir00 = cubeFaceToXYZ<f64>(id, 2 * u0 - 1, 2 * v0 - 1).normalized();
    Eigen::Vector3d dir01 = cubeFaceToXYZ<f64>(id, 2 * u0 - 1, 2 * v1 - 1).normalized();
    Eigen::Vector3d dir10 = cubeFaceToXYZ<f64>(id, 2 * u1 - 1, 2 * v0 - 1).normalized();
    Eigen::Vector3d dir11 = cubeFaceToXYZ<f64>(id, 2 * u1 - 1, 2 * v1 - 1).normalized();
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
    meta.geometric_error = base_error / (1 << index.lod);
    return meta;
}

std::filesystem::path Planet::getStorageFolder(u32 id) const { return storage_path_ / utils::format("face{}", id); }

void Planet::generateChunk(const GlobalPosition &gps) {
    u32 leaf_lod = lodNum() - 1;
    u32 max_lod = leaf_lod + resolutionPower();
    u32 resolution = 1 << resolutionPower();
    auto [face, u_idx, v_idx] = Planet::mapToTile(gps.gpsToUnit(), leaf_lod);
    auto *landscape = getLandscape(face);
    f64 tile_size = 2.0 / (1 << leaf_lod); // size of one tile in UV
    Eigen::MatrixXf height_map(resolution, resolution);

    std::mt19937 rng{std::random_device{}()};
    std::uniform_real_distribution<f32> height_dist(-0.5, 2.0);
    for (u32 i = 0; i < resolution; ++i) {
        for (u32 j = 0; j < resolution; ++j) {
            // UV inside this tile, [-1, 1]
            f64 u = (u_idx + (i + 0.5) / resolution) * tile_size;
            f64 v = (v_idx + (j + 0.5) / resolution) * tile_size;
            // map u,v to cube face
            Eigen::Vector3f pos_on_face = cubeFaceToXYZ<f32>(face, 2 * u - 1, 2 * v - 1);

            // normalize to unit sphere
            Eigen::Vector3f unit_pos = pos_on_face.normalized();

            // evaluate noise
            // height_map(i, j) = fractalNoise<f32, 3>(unit_pos * 100.0, OpenSimplex2<f32>, 5);
            height_map(i, j) = height_dist(rng);
        }
    }
    landscape->addChunk(leaf_lod, u_idx, v_idx, std::move(height_map));
}

const TerrainChunk &Planet::loadChunk(u32 fid, const utils::QuadNodeIndex &index) const {
    return landscapes_[fid]->loadChunk(index);
}

u32 Planet::lodNum() const { return lod_num_; }

u32 Planet::resolutionPower() const { return resolution_power_; }

f64 Planet::radius() const { return radius_; }

bool Planet::exceedCapacity() const { return occupied_num_ > capacity_; }

void Planet::occupyChunkMemory(u32 num) { occupied_num_ += num; }

/// \brief release memory
void Planet::releaseChunkMemory(u32 num) {
    if (num >= occupied_num_) {
        occupied_num_ = 0;
    } else {
        occupied_num_ -= num;
    }
}

utils::QuadNodeIndex Planet::getChunkIndex(u32 fid, TerrainChunkId flatten_id) const {
    return landscapes_[fid]->getChunkIndex(flatten_id);
}

TerrainChunkId Planet::getChunkFlattenId(u32 fid, const utils::QuadNodeIndex &index) const {
    return landscapes_[fid]->getChunkFlattenId(index);
}

Eigen::Vector3d Planet::getChunkCenter(u32 fid, const utils::QuadNodeIndex &index) const {
    u32 tiles = (1 << index.lod);

    f64 u = static_cast<f64>(index.u_idx + 0.5) / tiles;
    f64 v = static_cast<f64>(index.v_idx + 0.5) / tiles;
    Eigen::Vector3d dir = cubeFaceToXYZ<f64>(fid, 2 * u - 1, 2 * v - 1).normalized();
    return dir * radius_;
}

std::pair<f64, f64> Planet::tangentWarpFunction(f64 a, f64 b) const {
    constexpr f64 theta = 0.8687; // optimal
    f64 u = std::tan(a * theta) / std::tan(theta);
    f64 v = std::tan(b * theta) / std::tan(theta);
    return {u, v};
}

std::pair<f64, f64> Planet::inverseTangentWarpFunction(f64 u, f64 v) const {
    constexpr f64 theta = 0.8687; // optimal
    f64 a = std::atan(u * std::tan(theta)) / theta;
    f64 b = std::atan(v * std::tan(theta)) / theta;
    return {a, b};
}

LandscapeNode<Planet> *Planet::getLandscape(u32 idx) {
    if (idx >= 6) {
        return nullptr;
    }
    return landscapes_[idx].get();
}

void Planet::regionSelection(const TerrainCameraParam &camera,
                             std::unordered_map<u32, std::vector<TerrainChunkId>> &chunks) const {
    for (u32 i = 0; i < 6; ++i) {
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
