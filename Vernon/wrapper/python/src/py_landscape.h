#ifndef VERNON_PYTHON_LANDSCAPE_H
#define VERNON_PYTHON_LANDSCAPE_H

#include "procedual_generator/landscape.h"

#include <tuple>

namespace vernon {

/// The records of one bake, in the local frame its commit is given, held until the commit maps them onto the world.
class PyTerrainRecords {
public:
    explicit PyTerrainRecords(u32 resolution_power);

    void addMesh(const std::string &label, const Eigen::Ref<const Eigen::VectorXd> &center, f64 size_scale, f64 yaw);
    void addMeshWithPayload(const std::string &label, const std::string &archetype,
                            const Eigen::Ref<const Eigen::VectorXd> &center, f64 size_scale, f64 yaw,
                            const std::string &payload_data);
    void
    addSpawnField(const std::string &category, const std::string &region_kind,
                  const Eigen::Ref<const Eigen::MatrixXd> &points, f64 radius_m, u32 seed, f64 density, i32 max_count,
                  f64 min_spacing,
                  const std::vector<std::tuple<std::string, f64, f64, f64, std::string, std::string>> &spawn_types);
    /// `water` is (terrain_water_channels, resolution^2) like `TerrainTile::water`, or empty where every cell is dry.
    void assignTileData(u32 fid, u32 lod, u32 u_idx, u32 v_idx, const Eigen::Ref<const Eigen::MatrixX<u8>> &weights,
                        const Eigen::Ref<const Eigen::MatrixXf> &height,
                        const Eigen::Ref<const Eigen::MatrixX<u8>> &water);

protected:
    struct MeshData {
        std::string label;
        Eigen::Vector3d center;
        f32 size_scale;
        f32 yaw;
        ObjectPayloadMetaData payload;
    };
    struct TileData {
        u32 fid;
        utils::QuadNodeIndex index;
        Eigen::MatrixX<u8> weights;
        Eigen::MatrixXf height;
        Eigen::MatrixX<u8> water;
    };
    struct SpawnFieldData {
        std::string category;
        std::string region_kind;
        Eigen::MatrixXd points;
        f32 radius_m;
        u32 seed;
        f32 density;
        i32 max_count;
        f32 min_spacing;
        std::vector<SpawnTypeMetaData> spawn_types;
    };

    /// A field's footprint is its points and the 8 points `radius_m` around each, so a field reaching into a
    /// neighbouring leaf is listed there too.
    static const std::array<Eigen::Vector2d, 9> k_radius_offsets;

    void clearRecords();

    std::vector<MeshData> mesh_data_;
    std::vector<TileData> tile_data_;
    std::vector<SpawnFieldData> spawn_field_data_;

private:
    u32 resolution_power_;
};

class PyPlanet : public PyTerrainRecords {
public:
    PyPlanet(f64 raduis, u32 lod_num, u32 resolution_power, std::string storage_path);

    void addPointsCloud(const std::string &label, const Eigen::Ref<const Eigen::MatrixXd> &local_pos,
                        const Eigen::Ref<const Eigen::VectorXd> &confidence);
    /// \brief get the tiles which need to be rendered [fid, lod, u_idx, v_idx]
    std::vector<std::tuple<u32, u32, u32, u32>> commit(f64 lat, f64 lon, f64 alt);
    std::vector<std::tuple<u32, u32, u32, u32>> commitTile(f64 lat, f64 lon, f64 alt, u32 fid, u32 lod, u32 u_idx,
                                                           u32 v_idx);

    /// \brief Demand-driven bake of ancestor LOD tiles the client wants.
    ///
    /// `visible` lists (fid, lod, u_idx, v_idx) for tiles the client
    /// currently has in its visibility set. Leaf entries (lod == leaf_lod)
    /// and entries below the resolution floor are ignored. For everything
    /// else, walk down to the leaves and rebake any ancestor whose source
    /// child versions have changed since its last bake. Bakes are
    /// synchronous; newly written ancestor files appear under the same
    /// `lod{}_u{}_v{}.data.bin` naming as leaves.
    ///
    /// Returns the (fid, lod, u_idx, v_idx) of every ancestor that was
    /// rebaked + flushed in this call (useful for logging / metrics).
    std::vector<std::tuple<u32, u32, u32, u32>>
    bakeAncestors(const std::vector<std::tuple<u32, u32, u32, u32>> &visible);

private:
    struct PointsData {
        TerrainLayerKind kind;
        Eigen::MatrixXd local_pos;
        Eigen::VectorXd confidence;
    };

    std::vector<std::tuple<u32, u32, u32, u32>> commitImpl(const GlobalPosition &anchor,
                                                           const Option<PlanetTileIndex> &tile_index = std::nullopt);

    Planet planet_;
    std::vector<PointsData> points_data_;
};

/// A flat `Landscape`'s bakes. It is a single chart, so its tiles are (0, lod, u_idx, v_idx), as a planet face's are
/// (fid, lod, u_idx, v_idx), and records for any other chart are dropped.
class PyLandscape : public PyTerrainRecords {
public:
    PyLandscape(f64 length, u32 lod_num, u32 resolution_power, std::string storage_path);

    /// Maps the records onto the landscape, their local (x, y) offset by (`origin_x`, `origin_y`) of the landscape's
    /// frame, and returns the tiles they touched.
    std::vector<std::tuple<u32, u32, u32, u32>> commit(f64 origin_x, f64 origin_y);

    /// `PyPlanet::bakeAncestors` over the landscape's single chart.
    std::vector<std::tuple<u32, u32, u32, u32>>
    bakeAncestors(const std::vector<std::tuple<u32, u32, u32, u32>> &visible);

private:
    Landscape landscape_;
};

} // namespace vernon

#endif
