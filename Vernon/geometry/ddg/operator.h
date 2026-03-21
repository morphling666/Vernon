#ifndef VERNON_GEOMETRY_OPERATOR_H
#define VERNON_GEOMETRY_OPERATOR_H

#include <Eigen/Eigen>

#include "geometry/common.h"

namespace vernon::geometry {

class SurfaceMeshDescriptor;

class DifferentialOperator {
public:
    DifferentialOperator(const SurfaceMeshDescriptor *desc);

    [[nodiscard]] static Eigen::SparseMatrix<double>
    buildExteriorDerivative0Form(const SurfaceMeshDescriptor *desc,
                                 const std::unordered_map<VertexId, size_t> &vertex_indices,
                                 const std::unordered_map<DirectedEdge, size_t> &edge_indices);
    [[nodiscard]] static Eigen::SparseMatrix<double>
    buildExteriorDerivative1Form(const SurfaceMeshDescriptor *desc,
                                 const std::unordered_map<DirectedEdge, size_t> &edge_indices,
                                 const std::unordered_map<FaceId, size_t> &face_indices);
    [[nodiscard]] static Eigen::SparseMatrix<double>
    buildHodgeStar0Form(const SurfaceMeshDescriptor *desc, const std::unordered_map<VertexId, size_t> &vertex_indices);
    [[nodiscard]] static Eigen::SparseMatrix<double>
    buildHodgeStar1Form(const SurfaceMeshDescriptor *desc,
                        const std::unordered_map<DirectedEdge, size_t> &edge_indices);
    [[nodiscard]] static Eigen::SparseMatrix<double>
    buildHodgeStar2Form(const SurfaceMeshDescriptor *desc, const std::unordered_map<FaceId, size_t> &face_indices);

private:
    /// \brief make vertex id to 0,1,2,3,...
    [[nodiscard]] std::unordered_map<VertexId, size_t> flattenVertexIndex(const SurfaceMeshDescriptor *desc) const;

    /// \brief make edge id to 0,1,2,3,..., assume key as positive direction
    [[nodiscard]] std::unordered_map<DirectedEdge, size_t> flattenEdgeIndex(const SurfaceMeshDescriptor *desc) const;

    /// \brief make face id to 0,1,2,3,...
    [[nodiscard]] std::unordered_map<FaceId, size_t> flattenFaceIndex(const SurfaceMeshDescriptor *desc) const;

    // derivative of 0-form
    Eigen::SparseMatrix<double> d0_;
    // derivative of 1-form
    Eigen::SparseMatrix<double> d1_;
    // hodge star of 0-form
    Eigen::SparseMatrix<double> h0_;
    // hodge star  of 1-form
    Eigen::SparseMatrix<double> h1_;
    // hodge star  of 2-form
    Eigen::SparseMatrix<double> h2_;
};

} // namespace vernon::geometry

#endif