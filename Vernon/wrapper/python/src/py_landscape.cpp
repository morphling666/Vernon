#include "py_landscape.h"
#include "procedual_generator/divide_tree.h"

namespace vernon {

PyLandscape::PyLandscape(std::string name, f64 width, f64 height) : PyObject(std::move(name)) {
    object_ = std::make_shared<Landscape>(object_->name(), width, height);
}

void PyLandscape::generateTerrain(const std::string &label, const Eigen::Ref<const Eigen::MatrixXd> &world_pos,
                                  const Eigen::Ref<const Eigen::VectorXd> &confidence) {
    auto *lanscape = static_cast<Landscape *>(object_.get());
    u32 point_num = confidence.size();
    // lanscape->buildFromPointCloud();
}

PyPlanet::PyPlanet(f64 raduis, u32 chunk_lod, u32 max_lod) : PyObject("Planet") {}

void PyPlanet::generateTerrain(const std::string &label, const Eigen::Ref<const Eigen::MatrixXd> &world_pos,
                               const Eigen::Ref<const Eigen::VectorXd> &confidence) {}

} // namespace vernon