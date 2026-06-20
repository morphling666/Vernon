#ifndef VERNON_PYTHON_LANDSCAPE_H
#define VERNON_PYTHON_LANDSCAPE_H

#include "procedual_generator/landscape.h"

namespace vernon {

class PyLandscape {
public:
    PyLandscape(f64 length, u32 lod_num, u32 resolution_power);
    void addPointsCloud(const std::string &label, const Eigen::Ref<const Eigen::MatrixXd> &world_pos,
                        const Eigen::Ref<const Eigen::VectorXd> &confidence);
    void addMesh(const std::string &label, const Eigen::Ref<const Eigen::VectorXd> &center, f64 length, f64 width,
                 f64 height, f64 yaw);
    void commit();

private:
    Landscape landscape_;
    std::unordered_map<std::pair<u32, u32>, TerrainCell> cells_;
};

class PyPlanet {
public:
    PyPlanet(f64 raduis, u32 lod_num, u32 resolution_power, std::string storage_path);

    Planet &getPlanet() { return planet_; }
    void addPointsCloud(const std::string &label, const Eigen::Ref<const Eigen::MatrixXd> &local_pos,
                        const Eigen::Ref<const Eigen::VectorXd> &confidence);
    void addMesh(const std::string &label, const Eigen::Ref<const Eigen::VectorXd> &center, f64 size_scale, f64 yaw);
    void assignTileData(u32 fid, u32 lod, u32 u_idx, u32 v_idx, const Eigen::Ref<const Eigen::MatrixX<u8>> &weights,
                        const Eigen::Ref<const Eigen::MatrixXf> &height);
    /// \brief get the chunks which need to be rendered [fid, lod, u_idx, v_idx]
    std::vector<std::tuple<u32, u32, u32, u32>> commit(f64 lat, f64 lon, f64 alt);
    std::vector<std::tuple<u32, u32, u32, u32>> commitTile(f64 lat, f64 lon, f64 alt, u32 fid, u32 lod, u32 u_idx,
                                                           u32 v_idx);

    /// \brief Demand-driven bake of ancestor LOD chunks the client wants.
    ///
    /// `visible` lists (fid, lod, u_idx, v_idx) for chunks the client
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
    struct MeshData {
        TerrainMeshKind kind;
        Eigen::Vector3d center;
        f32 size_scale;
        f32 yaw;
    };
    struct TileData {
        u32 fid;
        utils::QuadNodeIndex index;
        Eigen::MatrixX<u8> weights;
        Eigen::MatrixXf height;
    };

    std::vector<std::tuple<u32, u32, u32, u32>> commitImpl(const GlobalPosition &anchor,
                                                           const Option<PlanetTileIndex> &tile_index = std::nullopt);

    Planet planet_;
    std::vector<PointsData> points_data_;
    std::vector<MeshData> mesh_data_;
    std::vector<TileData> tile_data_;
};

} // namespace vernon

#endif