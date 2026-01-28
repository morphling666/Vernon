#ifndef VERNON_PYTHON_LANDSCAPE_H
#define VERNON_PYTHON_LANDSCAPE_H

#include "py_object.h"

namespace vernon {

class PyLandscape : public PyObject {
public:
    PyLandscape(std::string name, f64 width, f64 height);
    void generateTerrain(const std::string &label, const Eigen::Ref<const Eigen::MatrixXd> &world_pos,
                         const Eigen::Ref<const Eigen::VectorXd> &confidence);
};

class PyPlanet : public PyObject {
public:
    PyPlanet(f64 raduis, u32 chunk_lod, u32 max_lod);
    void generateTerrain(const std::string &label, const Eigen::Ref<const Eigen::MatrixXd> &world_pos,
                         const Eigen::Ref<const Eigen::VectorXd> &confidence);
};

} // namespace vernon

#endif