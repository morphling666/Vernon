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
    PyPlanet(f64 raduis, u32 lod_num, u32 resolution_power);
    void addPointsCloud(const std::string &label, const Eigen::Ref<const Eigen::MatrixXd> &world_pos,
                        const Eigen::Ref<const Eigen::VectorXd> &confidence);
    void addMesh(const std::string &label, const Eigen::Ref<const Eigen::VectorXd> &center, f64 length, f64 width,
                 f64 height, f64 yaw);
    /// \brief get the chunks which need to be rendered [fid, lod, u_idx, v_idx]
    std::vector<std::tuple<u32, u32, u32, u32>> commit(f64 lat, f64 lon, f64 alt, f64 cx, f64 cy, f64 focus_x,
                                                       f64 focus_y,
                                                       const Eigen::Ref<const Eigen::VectorXd> &local_origin,
                                                       const Eigen::Ref<const Eigen::MatrixXd> &local_rotation);

private:
    struct PointsData {
        TerrainLayerKind kind;
        const Eigen::Ref<const Eigen::MatrixXd> pos;
        const Eigen::Ref<const Eigen::VectorXd> confidence;
    };
    struct MeshData {
        TerrainMeshKind kind;
        const Eigen::Ref<const Eigen::VectorXd> center;
        Eigen::Vector3f size;
        Eigen::Matrix3f orient;
    };
    Planet planet_;
    std::vector<PointsData> points_data_;
    std::vector<MeshData> mesh_data_;
};

} // namespace vernon

#endif