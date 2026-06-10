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
    /// \brief Stash an OSM layer polygon for direct rasterization into the
    /// leaf-chunk layer grid at commit. `ring` is (2, N) anchor-local ENU
    /// (east, north) meters; `label` routes through layer_kind_map (e.g.
    /// "grass", "water", "sidewalk"); `priority` orders overlapping fills
    /// (higher wins — grass < water < road).
    void addLayerPolygon(const std::string &label, i32 priority, const Eigen::Ref<const Eigen::MatrixXd> &ring);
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
    struct LayerPolyData {
        TerrainLayerKind kind;
        i32 priority;
        std::vector<Eigen::Vector2d> ring;
    };

    std::vector<std::tuple<u32, u32, u32, u32>> commitImpl(const GlobalPosition &anchor,
                                                           const Option<PlanetTileIndex> &tile_index = std::nullopt);

    Planet planet_;
    std::vector<PointsData> points_data_;
    std::vector<MeshData> mesh_data_;
    std::vector<LayerPolyData> layer_polys_;
};

} // namespace vernon

#endif