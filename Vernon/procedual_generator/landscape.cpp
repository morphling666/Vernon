#include "landscape.h"
#include "utils/format.hpp"
#include "utils/noise.h"
#include <algorithm>
#include <iomanip>
#include <sstream>
#include <unordered_map>

using namespace vernon::geometry;

namespace vernon {

namespace {

constexpr const char *k_spawn_fields_folder = "spawn_fields";
constexpr const char *k_planet_ids_file = "planet_ids.bin";

std::string fieldFilename(SpawnFieldId field_id) {
    std::ostringstream out;
    out << std::setw(16) << std::setfill('0') << field_id;
    out << ".bin";
    return out.str();
}

} // namespace

const std::array<Eigen::Matrix3i, 6> Planet::permutation_matrix_ = [] {
    std::array<Eigen::Matrix3i, 6> matrices;
    /// Face    Id	 Normal	   u direction	v direction
    /// +X      0   (1,0,0)	        +Y	        +Z
    /// [1, y, z].T = P*[u v 1].T
    matrices[0] << 0, 0, 1, 1, 0, 0, 0, 1, 0;
    /// Face    Id	 Normal	   u direction	v direction
    /// -X      1   (-1,0,0)	    -Y	        +Z
    /// [-1, y, z].T = P*[u v 1].T
    matrices[1] << 0, 0, -1, -1, 0, 0, 0, 1, 0;
    /// Face    Id	 Normal	   u direction	v direction
    /// +Y	    2   (0,1,0)	        -X	        +Z
    /// [x, 1, z].T = P*[u v 1].T
    matrices[2] << -1, 0, 0, 0, 0, 1, 0, 1, 0;
    /// Face    Id	 Normal	   u direction	v direction
    /// -Y	    3   (0,-1,0)	    +X	        +Z
    /// [x, -1, z].T = P*[u v 1].T
    matrices[3] << 1, 0, 0, 0, 0, -1, 0, 1, 0;
    /// Face    Id	 Normal	   u direction	v direction
    /// +Z	    4   (0,0,1)	        +Y	        -X
    /// [x, y, 1].T = P*[u v 1].T
    matrices[4] << 0, -1, 0, 1, 0, 0, 0, 0, 1;
    /// Face    Id	 Normal	   u direction	v direction
    /// -Z	    5   (0,0,-1)	    +Y	        +X
    /// [x, y, -1].T = P*[u v 1].T
    matrices[5] << 0, 1, 0, 1, 0, 0, 0, 0, -1;
    return matrices;
}();

void ObjectPayloadMetaData::serialize(BinarySerializer &serialier) const {
    serialier << archetype;
    serialier << data;
}

void ObjectPayloadMetaData::deserialize(BinaryDeserializer &deserializer) {
    deserializer >> archetype;
    deserializer >> data;
}

void MeshMetaData::serialize(BinarySerializer &serialier) const {
    serialier << label;
    serialier << size_scale;
    serialier << yaw;
    serialier << payload;
}

void MeshMetaData::deserialize(BinaryDeserializer &deserializer) {
    deserializer >> label;
    deserializer >> size_scale;
    deserializer >> yaw;
    deserializer >> payload;
}

void SpawnTypeMetaData::serialize(BinarySerializer &serialier) const {
    serialier << label;
    serialier << weight;
    serialier << scale_min;
    serialier << scale_max;
    serialier << payload;
}

void SpawnTypeMetaData::deserialize(BinaryDeserializer &deserializer) {
    deserializer >> label;
    deserializer >> weight;
    deserializer >> scale_min;
    deserializer >> scale_max;
    deserializer >> payload;
}

void SpawnFieldPoint::serialize(BinarySerializer &serialier) const {
    serialier << fid;
    serialier << u;
    serialier << v;
}

void SpawnFieldPoint::deserialize(BinaryDeserializer &deserializer) {
    deserializer >> fid;
    deserializer >> u;
    deserializer >> v;
}

void SpawnFieldMetaData::serialize(BinarySerializer &serialier) const {
    serialier << field_id;
    serialier << category;
    serialier << region_kind;
    serialier << points;
    serialier << radius_m;
    serialier << seed;
    serialier << spawn_types;
    serialier << density;
    serialier << max_count;
    serialier << min_spacing;
}

void SpawnFieldMetaData::deserialize(BinaryDeserializer &deserializer) {
    deserializer >> field_id;
    deserializer >> category;
    deserializer >> region_kind;
    deserializer >> points;
    deserializer >> radius_m;
    deserializer >> seed;
    deserializer >> spawn_types;
    deserializer >> density;
    deserializer >> max_count;
    deserializer >> min_spacing;
}

void TerrainChunk::serialize(BinarySerializer &serialier) const {
    serialier << version;
    serialier << height_map;
    serialier << layer_weight;
    serialier << meshes;
    serialier << field_ids;
}

void TerrainChunk::deserialize(BinaryDeserializer &deserializer) {
    deserializer >> version;
    deserializer >> height_map;
    deserializer >> layer_weight;
    deserializer >> meshes;
    deserializer >> field_ids;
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

Eigen::Vector3d GlobalPosition::localToEcef(f64 radius, const Eigen::Vector3d &local_pos) const {
    return gpsToUnit() * (radius + altitude) + getENUBasis() * local_pos;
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

void Landscape::regionSelection(const TerrainCameraParam &camera, std::vector<TerrainChunkId> &chunks) const {
    landscape_.regionSelection(camera, chunks);
}

Planet::Planet(f64 radius, u32 lod_num, u32 resolution_power, std::filesystem::path storage_path)
    : radius_(radius), lod_num_(lod_num), resolution_power_(resolution_power), storage_path_(std::move(storage_path)) {

    for (i32 i = 0; i < 6; ++i) {
        landscapes_[i] = std::make_unique<LandscapeNode<Planet>>(this, i);
    }
    loadPlanetIdsFromStorage();
    /// NOTE: Take cube face u,v as a,b, [-1,1]x[-1,1],
    /// sphere as uv, q is a direction of sphere, w is unit direction
    /// q = P*[u v 1] = P*[f_u(a, b), f_v(a, b), 1]
    /// w = q.normalized()
}

TerrainChunkMeta Planet::estimateChunkMeta(u32 id, const utils::QuadNodeIndex &index) const {
    // Conservative fallback for unloaded robot-terrain chunks. Real chunk
    // metadata should eventually be stored beside terrain data and used here.
    f64 min_height = -100.0;
    f64 max_height = 500.0;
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

std::filesystem::path Planet::getSpawnFieldsStorageFolder() const { return storage_path_ / k_spawn_fields_folder; }

std::filesystem::path Planet::getSpawnFieldStoragePath(SpawnFieldId field_id) const {
    return getSpawnFieldsStorageFolder() / fieldFilename(field_id);
}

void Planet::loadPlanetIdsFromStorage() {
    const auto path = storage_path_ / k_planet_ids_file;
    if (!std::filesystem::exists(path)) {
        return;
    }
    StableDeserializer deserializer;
    deserializer.read(path.string(), next_field_id_);
    if (next_field_id_ == 0) {
        next_field_id_ = 1;
    }
}

void Planet::writePlanetIdsToStorage() const {
    namespace fs = std::filesystem;
    std::error_code ec;
    fs::create_directories(storage_path_, ec);
    const auto path = storage_path_ / k_planet_ids_file;
    const auto tmp_path = path.string() + ".tmp";
    StableSerializer serializer;
    serializer.write(tmp_path, next_field_id_);
    fs::rename(tmp_path, path, ec);
    if (ec) {
        fs::remove(path, ec);
        ec.clear();
        fs::rename(tmp_path, path, ec);
    }
}

SpawnFieldId Planet::allocateSpawnFieldId() {
    const SpawnFieldId field_id = next_field_id_;
    ++next_field_id_;
    writePlanetIdsToStorage();
    return field_id;
}

bool Planet::readSpawnFieldFromStorage(SpawnFieldId field_id, SpawnFieldMetaData &field) const {
    if (field_id == 0) {
        return false;
    }
    const auto path = getSpawnFieldStoragePath(field_id);
    if (!std::filesystem::exists(path)) {
        return false;
    }
    StableDeserializer deserializer;
    deserializer.read(path.string(), field);
    if (field.field_id != field_id) {
        return false;
    }
    return true;
}

bool Planet::loadSpawnField(SpawnFieldId field_id, SpawnFieldMetaData &field) const {
    return readSpawnFieldFromStorage(field_id, field);
}

void Planet::writeSpawnFieldToStorage(const SpawnFieldMetaData &field) const {
    namespace fs = std::filesystem;
    if (field.field_id == 0) {
        return;
    }
    const auto path = getSpawnFieldStoragePath(field.field_id);
    std::error_code ec;
    fs::create_directories(path.parent_path(), ec);
    const auto tmp_path = path.string() + ".tmp";
    StableSerializer serializer;
    serializer.write(tmp_path, field);
    fs::rename(tmp_path, path, ec);
    if (ec) {
        fs::remove(path, ec);
        ec.clear();
        fs::rename(tmp_path, path, ec);
    }
}

void Planet::generateChunk(const GlobalPosition &gps) {
    u32 leaf_lod = lodNum() - 1;
    u32 resolution = 1 << resolutionPower();
    auto [face, u_idx, v_idx] = Planet::mapToTile(gps.gpsToUnit(), leaf_lod);
    auto *landscape = getLandscape(face);
    f64 tile_size = 2.0 / (1 << leaf_lod);
    Eigen::MatrixXf height_map(resolution, resolution);

    auto noise = OpenSimplex2<f32>;

    // --- Terrain generation via domain warping ---
    //
    // Plain fractal noise produces repetitive blob patterns. Domain warping
    // feeds noise back into itself to distort the sampling position, creating
    // organic, flowing landforms similar to real erosion/tectonic patterns.
    //
    // Pipeline:
    //   1. Compute a 3D warp offset from low-frequency noise (breaks up regularity)
    //   2. Sample the warped position for broad elevation
    //   3. Add one gentle detail layer on top
    //
    // Tuning:
    //   warp_strength: higher → more distortion, more organic (0.0 = no warp)
    //   base_amp / detail_amp: overall height scale
    //   min_h / max_h: hard clamp on output height

    constexpr f32 warp_freq = 1.5f;      // frequency of the warping noise
    constexpr f32 warp_strength = 0.25f; // how much to distort (fraction of unit sphere)
    constexpr f32 base_freq = 2.0f;      // broad terrain shape after warping
    constexpr f32 detail_freq = 10.0f;   // gentle rolling detail

    constexpr f32 base_amp = 2000.0f;  // meters
    constexpr f32 detail_amp = 400.0f; // meters

    constexpr f32 min_h = -500.0f;
    constexpr f32 max_h = 6000.0f;

    // Offsets to decorrelate the three warp axes (arbitrary constants)
    const Eigen::Vector3f warp_off_x(5.2f, 1.3f, 2.8f);
    const Eigen::Vector3f warp_off_y(9.1f, 4.7f, 3.2f);
    const Eigen::Vector3f warp_off_z(1.7f, 8.3f, 6.5f);

    for (u32 i = 0; i < resolution; ++i) {
        for (u32 j = 0; j < resolution; ++j) {
            f64 u = (u_idx + (i + 0.5) / resolution) * tile_size;
            f64 v = (v_idx + (j + 0.5) / resolution) * tile_size;
            Eigen::Vector3f unit_pos = cubeFaceToXYZ<f32>(face, 2 * u - 1, 2 * v - 1).normalized();

            // Domain warp: offset the sample position with low-freq noise
            Eigen::Vector3f warp;
            warp.x() = fractalNoise<f32, 3>((unit_pos + warp_off_x) * warp_freq, noise, 2, 1.0f, 2.0f, 0.4f);
            warp.y() = fractalNoise<f32, 3>((unit_pos + warp_off_y) * warp_freq, noise, 2, 1.0f, 2.0f, 0.4f);
            warp.z() = fractalNoise<f32, 3>((unit_pos + warp_off_z) * warp_freq, noise, 2, 1.0f, 2.0f, 0.4f);
            Eigen::Vector3f warped = unit_pos + warp * warp_strength;

            // Broad elevation from warped position (3 octaves, low gain → smooth)
            f32 elevation = fractalNoise<f32, 3>(warped * base_freq, noise, 3, 1.0f, 2.0f, 0.35f);

            // Gentle detail (2 octaves, low gain)
            f32 detail = fractalNoise<f32, 3>(warped * detail_freq, noise, 2, 1.0f, 2.0f, 0.3f);

            f32 h = elevation * base_amp + detail * detail_amp;
            height_map(i, j) = std::clamp(h, min_h, max_h);
        }
    }
    landscape->addChunk(leaf_lod, u_idx, v_idx, std::move(height_map));
}

const TerrainChunk &Planet::loadChunk(u32 fid, const utils::QuadNodeIndex &index) const {
    return landscapes_.at(fid)->loadChunk(index);
}

void Planet::assignTileData(u32 fid, const utils::QuadNodeIndex &index, const Eigen::MatrixX<u8> &weights,
                            const Eigen::MatrixXf &height,
                            std::unordered_map<u32, std::unordered_set<TerrainChunkId>> &indices) {
    if (fid >= landscapes_.size()) {
        return;
    }
    landscapes_.at(fid)->assignTileData(index, weights, height, indices[fid]);
}

SpawnFieldId Planet::addSpawnField(u32 fid, const SpawnFieldMetaData &field,
                                   const std::unordered_set<std::pair<u32, u32>> &touched_global_cells,
                                   std::unordered_map<u32, std::unordered_set<TerrainChunkId>> &indices) {
    if (fid >= landscapes_.size() || touched_global_cells.empty()) {
        return 0;
    }
    SpawnFieldMetaData stored_field = field;
    if (stored_field.field_id == 0) {
        stored_field.field_id = allocateSpawnFieldId();
    }
    SpawnFieldMetaData existing_field;
    if (readSpawnFieldFromStorage(stored_field.field_id, existing_field)) {
        stored_field = std::move(existing_field);
    }
    writeSpawnFieldToStorage(stored_field);
    const u32 leaf_lod = lod_num_ - 1;
    const u32 resolution = 1U << resolution_power_;
    std::unordered_set<std::pair<u32, u32>> touched_leaf_chunks;
    for (const auto &[global_u, global_v] : touched_global_cells) {
        touched_leaf_chunks.emplace(global_u / resolution, global_v / resolution);
    }
    for (const auto &[leaf_u, leaf_v] : touched_leaf_chunks) {
        landscapes_.at(fid)->addSpawnField(utils::QuadNodeIndex{leaf_lod, leaf_u, leaf_v}, stored_field.field_id,
                                           indices[fid]);
    }
    return stored_field.field_id;
}

void Planet::recordChunkFieldIds(u32 fid, const utils::QuadNodeIndex &index,
                                 const std::unordered_set<SpawnFieldId> &field_ids) {
    (void)fid;
    (void)index;
    (void)field_ids;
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
    return landscapes_.at(fid)->getChunkIndex(flatten_id);
}

TerrainChunkId Planet::getChunkFlattenId(u32 fid, const utils::QuadNodeIndex &index) const {
    return landscapes_.at(fid)->getChunkFlattenId(index);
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
    return landscapes_.at(idx).get();
}

void Planet::flush(u32 fid, const std::vector<utils::QuadNodeIndex> &indices) { landscapes_.at(fid)->flush(indices); }

void Planet::regionSelection(const TerrainCameraParam &camera,
                             std::unordered_map<u32, std::vector<TerrainChunkId>> &chunks) const {
    for (u32 i = 0; i < 6; ++i) {
        landscapes_.at(i)->regionSelection(camera, chunks[i]);
    }
}

f64 Planet::sampleHeight(const Eigen::Vector3d &direction) const {
    u32 face = directionToFace(direction);
    const Eigen::Vector2d cube_uv = directionToCubeFaceUV(face, direction);
    const f64 cu = cube_uv.x();
    const f64 cv = cube_uv.y();

    f64 u_norm = (cu + 1.0) * 0.5;
    f64 v_norm = (cv + 1.0) * 0.5;

    u32 leaf_lod = lodNum() - 1;
    u32 tiles = 1 << leaf_lod;

    f64 u_tile = u_norm * tiles;
    f64 v_tile = v_norm * tiles;
    u32 u_idx = std::clamp<u32>(static_cast<u32>(std::floor(u_tile)), 0, tiles - 1);
    u32 v_idx = std::clamp<u32>(static_cast<u32>(std::floor(v_tile)), 0, tiles - 1);

    utils::QuadNodeIndex index{leaf_lod, u_idx, v_idx};
    const TerrainChunk &chunk = loadChunk(face, index);

    f64 sub_u = u_tile - u_idx;
    f64 sub_v = v_tile - v_idx;
    sub_u = std::clamp(sub_u, 0.0, 1.0);
    sub_v = std::clamp(sub_v, 0.0, 1.0);

    u32 rows = chunk.height_map.rows();
    u32 cols = chunk.height_map.cols();
    if (rows < 2 || cols < 2) {
        return rows > 0 && cols > 0 ? chunk.height_map(0, 0) : 0.0;
    }

    f64 fi = sub_u * (rows - 1);
    f64 fj = sub_v * (cols - 1);
    u32 i0 = std::min<u32>(static_cast<u32>(std::floor(fi)), rows - 2);
    u32 j0 = std::min<u32>(static_cast<u32>(std::floor(fj)), cols - 2);
    f64 du = fi - i0;
    f64 dv = fj - j0;

    f64 h00 = chunk.height_map(i0, j0);
    f64 h10 = chunk.height_map(i0 + 1, j0);
    f64 h01 = chunk.height_map(i0, j0 + 1);
    f64 h11 = chunk.height_map(i0 + 1, j0 + 1);

    return (h00 * (1 - du) * (1 - dv)) + (h10 * du * (1 - dv)) + (h01 * (1 - du) * dv) + (h11 * du * dv);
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

Eigen::Vector3d Planet::directionToCubeFaceLocal(u32 face, const Eigen::Vector3d &direction) {
    return permutation_matrix_[face].cast<f64>().transpose() * direction;
}

Eigen::Vector2d Planet::directionToCubeFaceUV(u32 face, const Eigen::Vector3d &direction) {
    const Eigen::Vector3d local = directionToCubeFaceLocal(face, direction);
    return {local.x() / local.z(), local.y() / local.z()};
}

std::tuple<u32, u32, u32> Planet::mapToTile(const Eigen::Vector3d &direction, u32 level) {
    u32 face = Planet::directionToFace(direction);
    const Eigen::Vector2d cube_uv = directionToCubeFaceUV(face, direction);
    const f64 u = cube_uv.x();
    const f64 v = cube_uv.y();

    // normalize [-1,1] to [0,1]
    f64 u_norm = (u + 1) / 2;
    f64 v_norm = (v + 1) / 2;
    u32 tiles = 1 << level;
    u32 i = std::clamp<u32>(std::floor(u_norm * tiles), 0, tiles - 1);
    u32 j = std::clamp<u32>(std::floor(v_norm * tiles), 0, tiles - 1);
    return {face, i, j};
}

std::tuple<u32, f64, f64> Planet::mapToTileFractional(const Eigen::Vector3d &direction, u32 level) {
    u32 face = Planet::directionToFace(direction);
    const Eigen::Vector2d cube_uv = directionToCubeFaceUV(face, direction);
    const f64 u = cube_uv.x();
    const f64 v = cube_uv.y();
    f64 tiles = static_cast<f64>(1ull << level);
    return {face, ((u + 1) / 2) * tiles, ((v + 1) / 2) * tiles};
}

} // namespace vernon
