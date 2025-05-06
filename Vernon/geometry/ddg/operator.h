#ifndef VERNON_GEOMETRY_OPERATOR_H
#define VERNON_GEOMETRY_OPERATOR_H

#include <Eigen/Eigen>

#include "geometry/common.h"

namespace vernon::geometry {

class SurfaceMesh;

class DifferentialOperator {
public:
    DifferentialOperator(SurfaceMesh *mesh);

    [[nodiscard]] static Eigen::SparseMatrix<double>
    buildExteriorDerivative0Form(SurfaceMesh *mesh, const std::unordered_map<VertexId, size_t> &vertex_indices,
                                 const std::unordered_map<DirectedEdge, size_t> &edge_indices);
    [[nodiscard]] static Eigen::SparseMatrix<double>
    buildExteriorDerivative1Form(SurfaceMesh *mesh, const std::unordered_map<DirectedEdge, size_t> &edge_indices,
                                 const std::unordered_map<FaceId, size_t> &face_indices);
    [[nodiscard]] static Eigen::SparseMatrix<double>
    buildHodgeStar0Form(SurfaceMesh *mesh, const std::unordered_map<VertexId, size_t> &vertex_indices);
    [[nodiscard]] static Eigen::SparseMatrix<double>
    buildHodgeStar1Form(SurfaceMesh *mesh, const std::unordered_map<DirectedEdge, size_t> &edge_indices);
    [[nodiscard]] static Eigen::SparseMatrix<double>
    buildHodgeStar2Form(SurfaceMesh *mesh, const std::unordered_map<FaceId, size_t> &face_indices);

private:
    // derivative of 0-form
    Eigen::SparseMatrix<double> d0_;
    // derivative of 1-form
    Eigen::SparseMatrix<double> d1_;
    // hodge star of 0-form
    Eigen::SparseMatrix<double> h0_;
    // hodge star  of 1-form
    Eigen::SparseMatrix<double> h1_;
    // hodge star  of 1-form
    Eigen::SparseMatrix<double> h2_;
};

} // namespace vernon::geometry

#endif