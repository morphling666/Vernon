#include "landscape.h"
#include "utils/noise.h"
#include "utils/typed_transform.hpp"
#include <algorithm>
#include <iomanip>
#include <sstream>
#include <tuple>
#include <unordered_map>
#include <utility>

using namespace vernon::geometry;

namespace vernon {

namespace {

constexpr const char *k_spawn_fields_folder = "spawn_fields";
constexpr const char *k_planet_ids_file = "planet_ids.bin";

// Conservative bounds of a tile not loaded yet. Real tile metadata should eventually be stored beside terrain data and
// used instead.
constexpr f64 k_unloaded_min_height = -100.0;
constexpr f64 k_unloaded_max_height = 500.0;
constexpr f64 k_unloaded_base_error = 9000.0; // Everest scale

/// The leaf tile, of `tiles` per side, at `fraction` in [0, 1] of its axis, and the point's fraction across it.
std::pair<u32, f64> leafTileOf(f64 fraction, u32 tiles) {
    const f64 cell = fraction * tiles;
    const u32 index = std::min(static_cast<u32>(std::max(std::floor(cell), 0.0)), tiles - 1);
    return {index, std::clamp(cell - index, 0.0, 1.0)};
}

std::string fieldFilename(SpawnFieldId field_id) {
    std::ostringstream out;
    out << std::setw(16) << std::setfill('0') << field_id;
    out << ".bin";
    return out.str();
}

/// Writes through a temporary file, so a reader never sees half a file.
template <typename T> void writeAtomically(const std::filesystem::path &path, const T &value) {
    namespace fs = std::filesystem;
    std::error_code ec;
    fs::create_directories(path.parent_path(), ec);
    const auto tmp_path = path.string() + ".tmp";
    StableSerializer serializer;
    serializer.write(tmp_path, value);
    fs::rename(tmp_path, path, ec);
    if (ec) {
        fs::remove(path, ec);
        ec.clear();
        fs::rename(tmp_path, path, ec);
    }
}

/// The leaves, of `resolution` cells across, holding finest-grid `cells`.
std::unordered_set<std::pair<u32, u32>> leavesOf(const std::unordered_set<std::pair<u32, u32>> &cells, u32 resolution) {
    std::unordered_set<std::pair<u32, u32>> leaves;
    for (const auto &[global_u, global_v] : cells) {
        leaves.emplace(global_u / resolution, global_v / resolution);
    }
    return leaves;
}

} // namespace

SpawnFieldStore::SpawnFieldStore(std::filesystem::path storage_path) : storage_path_(std::move(storage_path)) {
    loadIds();
}

SpawnFieldId SpawnFieldStore::store(const SpawnFieldMetaData &field) {
    SpawnFieldMetaData stored_field = field;
    if (stored_field.field_id == 0) {
        stored_field.field_id = next_field_id_;
        ++next_field_id_;
        writeIds();
    }
    if (auto existing = load(stored_field.field_id)) {
        stored_field = std::move(*existing);
    }
    write(stored_field);
    return stored_field.field_id;
}

Option<SpawnFieldMetaData> SpawnFieldStore::load(SpawnFieldId field_id) const {
    if (field_id == 0) {
        return none;
    }
    const auto field_path = path(field_id);
    if (!std::filesystem::exists(field_path)) {
        return none;
    }
    SpawnFieldMetaData field;
    StableDeserializer deserializer;
    deserializer.read(field_path.string(), field);
    if (field.field_id != field_id) {
        return none;
    }
    return field;
}

std::filesystem::path SpawnFieldStore::folder() const { return storage_path_ / k_spawn_fields_folder; }

std::filesystem::path SpawnFieldStore::path(SpawnFieldId field_id) const { return folder() / fieldFilename(field_id); }

void SpawnFieldStore::loadIds() {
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

void SpawnFieldStore::writeIds() const { writeAtomically(storage_path_ / k_planet_ids_file, next_field_id_); }

void SpawnFieldStore::write(const SpawnFieldMetaData &field) const {
    if (field.field_id != 0) {
        writeAtomically(path(field.field_id), field);
    }
}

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

void TerrainTile::serialize(BinarySerializer &serialier) const {
    serialier << version;
    serialier << height_map;
    serialier << layer_weight;
    serialier << meshes;
    serialier << field_ids;
    serialier << water;
}

void TerrainTile::deserialize(BinaryDeserializer &deserializer) {
    deserializer >> version;
    deserializer >> height_map;
    deserializer >> layer_weight;
    deserializer >> meshes;
    deserializer >> field_ids;
    water.resize(0, 0);
    if (deserializer.remaining() > 0) {
        deserializer >> water;
    }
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

TerrainCameraParam calculateTerrainCameraParam(const TerrainCamera &camera, const Eigen::Vector3d &anchor_ecef,
                                               const Eigen::Matrix3d &enu_basis) {
    TerrainCameraParam param;
    geometry::Frustum3d region;
    f64 fov = camera.vertical_fov;
    f64 near_z = camera.z_near;
    f64 far_z = camera.z_far;
    f64 half_h = far_z * std::tan(fov * 0.5);
    f64 aspect = camera.width / camera.height;
    f64 half_w = half_h * aspect;
    Eigen::Vector3d camera_pos_ecef = anchor_ecef + (enu_basis * camera.anchor_from_camera.translation());
    Eigen::Matrix3d camera_global_rotation = enu_basis * camera.anchor_from_camera.rotation().matrix();

    Eigen::Vector3d dir = -camera_global_rotation.col(2);
    Eigen::Vector3d u = -camera_global_rotation.col(0);
    Eigen::Vector3d v = camera_global_rotation.col(1);

    Eigen::Vector3d far_dist = far_z * dir;
    const Eigen::Vector3d &position = camera_pos_ecef;

    region.planes = {geometry::PlaneSurface3d(position, v.cross(far_dist + half_w * u)),
                     geometry::PlaneSurface3d(position, -v.cross(far_dist - half_w * u)),
                     geometry::PlaneSurface3d(position, u.cross(far_dist - half_h * v)),
                     geometry::PlaneSurface3d(position, -u.cross(far_dist + half_h * v)),
                     geometry::PlaneSurface3d(position + near_z * dir, -dir),
                     geometry::PlaneSurface3d(position + far_z * dir, dir)};
    param.frustum = std::move(region);
    param.fov = static_cast<f32>(fov);
    param.position_ecef = std::move(camera_pos_ecef);
    param.rotation_ecef = std::move(camera_global_rotation);
    param.screen_width = static_cast<f32>(camera.width);
    param.screen_height = static_cast<f32>(camera.height);
    return param;
}

Landscape::Landscape(f64 length, u32 lod_num, u32 resolution_power, std::filesystem::path storage_path)
    : length_(length), lod_num_(lod_num), resolution_power_(resolution_power), storage_path_(std::move(storage_path)),
      spawn_fields_(storage_path_), landscape_(std::make_unique<LandscapeNode<Landscape>>(this)) {}

const TerrainTile &Landscape::loadTile(const utils::QuadNodeIndex &index) const { return landscape_->loadTile(index); }

LandscapeNode<Landscape> *Landscape::getLandscape() { return landscape_.get(); }

Eigen::MatrixXf Landscape::unbakedHeights(u32 resolution) const {
    return Eigen::MatrixXf::Zero(resolution, resolution);
}

f64 Landscape::sampleHeight(f64 x, f64 y) const {
    const u32 leaf_lod = lodNum() - 1;
    const u32 tiles = 1U << leaf_lod;
    const auto [u_idx, u] = leafTileOf((x / length_) + 0.5, tiles);
    const auto [v_idx, v] = leafTileOf((y / length_) + 0.5, tiles);
    const TerrainTile &tile = loadTile(utils::QuadNodeIndex{leaf_lod, u_idx, v_idx});
    if (tile.height_map.size() == 0) {
        return 0.0;
    }
    return sampleTileHeight(tile.height_map, u, v);
}

std::pair<u32, u32> Landscape::mapToCell(f64 x, f64 y, u32 level) const {
    const u32 cells = 1U << level;
    return {leafTileOf((x / length_) + 0.5, cells).first, leafTileOf((y / length_) + 0.5, cells).first};
}

void Landscape::assignTileData(const utils::QuadNodeIndex &index, const Eigen::MatrixX<u8> &weights,
                               const Eigen::MatrixXf &height, const Eigen::MatrixX<u8> &water,
                               std::unordered_set<TerrainTileId> &indices) {
    landscape_->assignTileData(index, weights, height, water, indices);
}

SpawnFieldId Landscape::addSpawnField(const SpawnFieldMetaData &field,
                                      const std::unordered_set<std::pair<u32, u32>> &touched_global_cells,
                                      std::unordered_set<TerrainTileId> &indices) {
    if (touched_global_cells.empty()) {
        return 0;
    }
    const SpawnFieldId field_id = spawn_fields_.store(field);
    const u32 leaf_lod = lod_num_ - 1;
    for (const auto &[leaf_u, leaf_v] : leavesOf(touched_global_cells, 1U << resolution_power_)) {
        landscape_->addSpawnField(utils::QuadNodeIndex{leaf_lod, leaf_u, leaf_v}, field_id, indices);
    }
    return field_id;
}

Option<SpawnFieldMetaData> Landscape::loadSpawnField(SpawnFieldId field_id) const {
    return spawn_fields_.load(field_id);
}

const SpawnFieldStore &Landscape::spawnFields() const { return spawn_fields_; }

void Landscape::flush(const std::vector<utils::QuadNodeIndex> &indices) { landscape_->flush(indices); }

f64 Landscape::length() const { return length_; }

u32 Landscape::lodNum() const { return lod_num_; }

u32 Landscape::resolutionPower() const { return resolution_power_; }

bool Landscape::exceedCapacity() const { return occupied_num_ > capacity_; }

/// \brief consume memory
void Landscape::occupyTileMemory(u32 num) { occupied_num_ += num; }

/// \brief release memory
void Landscape::releaseTileMemory(u32 num) {
    if (num >= occupied_num_) {
        occupied_num_ = 0;
    } else {
        occupied_num_ -= num;
    }
}

TerrainTileMeta Landscape::estimateTileMeta(u32 /*id*/, const utils::QuadNodeIndex &index) const {
    const f64 side = getTileSize(index.lod);
    const Eigen::Vector3d low((-length_ / 2.0) + (index.u_idx * side), (-length_ / 2.0) + (index.v_idx * side),
                              k_unloaded_min_height);
    const Eigen::Vector3d high = low + Eigen::Vector3d(side, side, k_unloaded_max_height - k_unloaded_min_height);
    TerrainTileMeta meta;
    meta.sp_bound = geometry::SphereBound3d((high - low).norm() / 2.0, (low + high) / 2.0);
    meta.geometric_error = k_unloaded_base_error / (1 << index.lod);
    return meta;
}

std::filesystem::path Landscape::getStorageFolder(u32 id) const {
    return storage_path_ / utils::format("surface{}", id);
}

f64 Landscape::getTileSize(u32 lod) const { return length_ / (1 << lod); }

utils::QuadNodeIndex Landscape::getTileIndex(TerrainTileId flatten_id) const {
    return landscape_->getTileIndex(flatten_id);
}

TerrainTileId Landscape::getTileFlattenId(const utils::QuadNodeIndex &index) const {
    return landscape_->getTileFlattenId(index);
}

void Landscape::regionSelection(const TerrainCameraParam &camera, std::vector<TerrainTileId> &tiles) const {
    landscape_->regionSelection(camera, tiles);
}

Planet::Planet(f64 radius, u32 lod_num, u32 resolution_power, std::filesystem::path storage_path)
    : radius_(radius), lod_num_(lod_num), resolution_power_(resolution_power), storage_path_(std::move(storage_path)),
      spawn_fields_(storage_path_) {

    for (i32 i = 0; i < 6; ++i) {
        landscapes_[i] = std::make_unique<LandscapeNode<Planet>>(this, i);
    }
    /// NOTE: Take cube face u,v as a,b, [-1,1]x[-1,1],
    /// sphere as uv, q is a direction of sphere, w is unit direction
    /// q = P*[u v 1] = P*[f_u(a, b), f_v(a, b), 1]
    /// w = q.normalized()
}

TerrainTileMeta Planet::estimateTileMeta(u32 id, const utils::QuadNodeIndex &index) const {
    const f64 min_height = k_unloaded_min_height;
    const f64 max_height = k_unloaded_max_height;
    const f64 base_error = k_unloaded_base_error;

    TerrainTileMeta meta;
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
    meta.sp_bound = geometry::SphereBound3d(radius, std::move(center));
    meta.geometric_error = base_error / (1 << index.lod);
    return meta;
}

std::filesystem::path Planet::getStorageFolder(u32 id) const { return storage_path_ / utils::format("face{}", id); }

std::filesystem::path Planet::getSpawnFieldsStorageFolder() const { return spawn_fields_.folder(); }

std::filesystem::path Planet::getSpawnFieldStoragePath(SpawnFieldId field_id) const {
    return spawn_fields_.path(field_id);
}

bool Planet::loadSpawnField(SpawnFieldId field_id, SpawnFieldMetaData &field) const {
    auto stored = spawn_fields_.load(field_id);
    if (!stored) {
        return false;
    }
    field = std::move(*stored);
    return true;
}

void Planet::generateTile(const GlobalPosition &gps) {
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
    landscape->addTile(leaf_lod, u_idx, v_idx, std::move(height_map));
}

const TerrainTile &Planet::loadTile(u32 fid, const utils::QuadNodeIndex &index) const {
    return landscapes_.at(fid)->loadTile(index);
}

Eigen::MatrixXf Planet::unbakedHeights(u32 resolution) const {
    return Eigen::MatrixXf::Random(resolution, resolution) * 4;
}

void Planet::assignTileData(u32 fid, const utils::QuadNodeIndex &index, const Eigen::MatrixX<u8> &weights,
                            const Eigen::MatrixXf &height, const Eigen::MatrixX<u8> &water,
                            std::unordered_map<u32, std::unordered_set<TerrainTileId>> &indices) {
    if (fid >= landscapes_.size()) {
        return;
    }
    landscapes_.at(fid)->assignTileData(index, weights, height, water, indices[fid]);
}

SpawnFieldId Planet::addSpawnField(u32 fid, const SpawnFieldMetaData &field,
                                   const std::unordered_set<std::pair<u32, u32>> &touched_global_cells,
                                   std::unordered_map<u32, std::unordered_set<TerrainTileId>> &indices) {
    if (fid >= landscapes_.size() || touched_global_cells.empty()) {
        return 0;
    }
    const SpawnFieldId field_id = spawn_fields_.store(field);
    const u32 leaf_lod = lod_num_ - 1;
    for (const auto &[leaf_u, leaf_v] : leavesOf(touched_global_cells, 1U << resolution_power_)) {
        landscapes_.at(fid)->addSpawnField(utils::QuadNodeIndex{leaf_lod, leaf_u, leaf_v}, field_id, indices[fid]);
    }
    return field_id;
}

void Planet::recordTileFieldIds(u32 fid, const utils::QuadNodeIndex &index, const std::set<SpawnFieldId> &field_ids) {
    (void)fid;
    (void)index;
    (void)field_ids;
}

u32 Planet::lodNum() const { return lod_num_; }

u32 Planet::resolutionPower() const { return resolution_power_; }

f64 Planet::radius() const { return radius_; }

f64 Planet::getTileSize(u32 lod) const { return radius_ * (EIGEN_PI / 2.0) / static_cast<f64>(1ULL << lod); }

bool Planet::exceedCapacity() const { return occupied_num_ > capacity_; }

void Planet::occupyTileMemory(u32 num) { occupied_num_ += num; }

/// \brief release memory
void Planet::releaseTileMemory(u32 num) {
    if (num >= occupied_num_) {
        occupied_num_ = 0;
    } else {
        occupied_num_ -= num;
    }
}

utils::QuadNodeIndex Planet::getTileIndex(u32 fid, TerrainTileId flatten_id) const {
    return landscapes_.at(fid)->getTileIndex(flatten_id);
}

TerrainTileId Planet::getTileFlattenId(u32 fid, const utils::QuadNodeIndex &index) const {
    return landscapes_.at(fid)->getTileFlattenId(index);
}

Eigen::Vector3d Planet::getTileCenter(u32 fid, const utils::QuadNodeIndex &index) const {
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
                             std::unordered_map<u32, std::vector<TerrainTileId>> &tiles) const {
    for (u32 i = 0; i < 6; ++i) {
        landscapes_.at(i)->regionSelection(camera, tiles[i]);
    }
}

f32 sampleTileHeight(const Eigen::MatrixXf &heights, f64 u, f64 v) {
    const auto axis = [](f64 coordinate, Eigen::Index cells) {
        const f64 texel = std::clamp((coordinate * static_cast<f64>(cells)) - 0.5, 0.0, static_cast<f64>(cells - 1));
        const auto first = static_cast<Eigen::Index>(std::floor(texel));
        return std::tuple{first, std::min<Eigen::Index>(first + 1, cells - 1), texel - static_cast<f64>(first)};
    };
    const auto [u0, u1, s] = axis(u, heights.rows());
    const auto [v0, v1, t] = axis(v, heights.cols());
    const f64 near = ((1.0 - s) * heights(u0, v0)) + (s * heights(u1, v0));
    const f64 far = ((1.0 - s) * heights(u0, v1)) + (s * heights(u1, v1));
    return static_cast<f32>(((1.0 - t) * near) + (t * far));
}

f64 Planet::sampleHeight(const Eigen::Vector3d &direction) const {
    const u32 face = directionToFace(direction);
    const Eigen::Vector2d cube_uv = directionToCubeFaceUV(face, direction);
    const u32 leaf_lod = lodNum() - 1;
    const u32 tiles = 1U << leaf_lod;
    const auto [u_idx, u] = leafTileOf((cube_uv.x() + 1.0) * 0.5, tiles);
    const auto [v_idx, v] = leafTileOf((cube_uv.y() + 1.0) * 0.5, tiles);
    const TerrainTile &tile = loadTile(face, utils::QuadNodeIndex{leaf_lod, u_idx, v_idx});
    if (tile.height_map.size() == 0) {
        return 0.0;
    }
    return sampleTileHeight(tile.height_map, u, v);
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
