#ifndef VERNON_PYTHON_LANDSCAPE_H
#define VERNON_PYTHON_LANDSCAPE_H

#include "procedual_generator/divide_tree.h"
#include "py_object.h"
#include "utils/common.hpp"
#include <unordered_map>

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
    std::unordered_map<std::pair<u32, u32>, std::vector<MeshMetaData>> meshes_;
    std::unordered_map<std::pair<u32, u32>, std::vector<TerrainSurfaceCell>> points_cloud_;
};

class PyPlanet {
public:
    PyPlanet(f64 raduis, u32 lod_num, u32 resolution_power);
    void addPointsCloud(const std::string &label, const Eigen::Ref<const Eigen::MatrixXd> &world_pos,
                        const Eigen::Ref<const Eigen::VectorXd> &confidence);
    void addMesh(const std::string &label, const Eigen::Ref<const Eigen::VectorXd> &center, f64 length, f64 width,
                 f64 height, f64 yaw);
    void commit();

private:
    Planet planet_;
    std::unordered_map<u32, std::unordered_map<std::pair<u32, u32>, std::vector<MeshMetaData>>> meshes_;
    std::unordered_map<u32, std::unordered_map<std::pair<u32, u32>, std::vector<TerrainSurfaceCell>>> points_cloud_;
};

} // namespace vernon

#endif