#ifndef VERNON_GEOMETRY_OPERATOR_H
#define VERNON_GEOMETRY_OPERATOR_H

#include "geometry/surface_mesh/surface_mesh.h"

#include <Eigen/Sparse>
#include <string>

namespace vernon::geometry {

/// \brief Discrete exterior calculus operators of a triangle mesh. Rows and columns are the mesh's point, edge and
/// face indices. Each edge is oriented from its first point to its second; each face by its corner order.
class DifferentialOperator {
public:
    static Result<DifferentialOperator, std::string> build(const SurfaceMesh &mesh);

    /// \brief exterior derivative of 0-forms, |E| x |V|
    const Eigen::SparseMatrix<f64> &d0() const { return d0_; }
    /// \brief exterior derivative of 1-forms, |F| x |E|
    const Eigen::SparseMatrix<f64> &d1() const { return d1_; }
    /// \brief Hodge star of 0-forms: barycentric dual area of each vertex
    const Eigen::SparseMatrix<f64> &h0() const { return h0_; }
    /// \brief Hodge star of 1-forms: cotan weight (cot a + cot b) / 2 of each edge
    const Eigen::SparseMatrix<f64> &h1() const { return h1_; }
    /// \brief Hodge star of 2-forms: inverse area of each face
    const Eigen::SparseMatrix<f64> &h2() const { return h2_; }

private:
    DifferentialOperator() = default;

    Eigen::SparseMatrix<f64> d0_;
    Eigen::SparseMatrix<f64> d1_;
    Eigen::SparseMatrix<f64> h0_;
    Eigen::SparseMatrix<f64> h1_;
    Eigen::SparseMatrix<f64> h2_;
};

} // namespace vernon::geometry

#endif
