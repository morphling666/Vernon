#ifndef VERNON_UV_GEN_H
#define VERNON_UV_GEN_H

#include "geometry/common.h"

namespace Vernon {
namespace Geometry {

class PolygonMesh;
/// \brief siggraph paper: Efficient Bijective Parameterizations
class UVGen {
public:
    UVGen(PolygonMesh *mesh);
    void generate();

private:
    Boundry getLongestBoundry();
    /// \brief update Hessian and gradient
    void updateGradientAndHessian(Eigen::MatrixXf &Hessian, Eigen::VectorXf &gradient, float &total_energy, int size,
                                  bool Hessain_mask = false);
    void firstOrderSolver(Eigen::MatrixXf &Hessian, Eigen::VectorXf &gradient, Eigen::VectorXf &uv_coord,
                          float total_energy, int size);
    void secondOrderSolver(Eigen::MatrixXf &Hessian, Eigen::VectorXf &gradient, Eigen::VectorXf &uv_coord,
                           float total_energy, int size);

    UVInfo uv_map;
    std::unique_ptr<PolygonMesh> uv_mapping;
    PolygonMesh *_mesh;
};

} // namespace Geometry
} // namespace Vernon

#endif