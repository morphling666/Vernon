#include "operator.h"

#include <Eigen/Dense>
#include <vector>

namespace vernon::geometry {

namespace {

using Triplets = std::vector<Eigen::Triplet<f64>>;

Eigen::SparseMatrix<f64> sparse(usize rows, usize cols, const Triplets &triplets) {
    Eigen::SparseMatrix<f64> matrix(static_cast<Eigen::Index>(rows), static_cast<Eigen::Index>(cols));
    matrix.setFromTriplets(triplets.begin(), triplets.end());
    return matrix;
}

} // namespace

// reference here:
// https://brickisland.net/DDGSpring2024/wp-content/uploads/2019/02/DDG_458_SP19_Lecture09_DiscreteExteriorCalculus.pdf
Result<DifferentialOperator, std::string> DifferentialOperator::build(const SurfaceMesh &mesh) {
    const usize vertex_count = mesh.pointCount();
    const usize edge_count = mesh.edgeCount();
    const usize face_count = mesh.faceCount();
    const auto &positions = mesh.positions();
    auto position = [&](CornerIndex corner) { return positions[mesh.cornerPoint(corner).value].cast<f64>().eval(); };

    Triplets d0;
    for (const EdgeIndex edge : mesh.edges()) {
        const auto &ends = mesh.edgePoints(edge);
        d0.emplace_back(edge.value, ends[0].value, -1.0);
        d0.emplace_back(edge.value, ends[1].value, 1.0);
    }

    Triplets d1;
    Triplets h2;
    std::vector<f64> dual_area(vertex_count, 0.0);
    std::vector<f64> cotan_weight(edge_count, 0.0);
    for (FaceIndex face : mesh.faces()) {
        if (mesh.faceSize(face) != 3) {
            return Err("face " + std::to_string(face.value) + " is not a triangle");
        }
        const std::vector<CornerIndex> corners = mesh.faceCorners(face).collect();
        const f64 area =
            0.5 *
            (position(corners[1]) - position(corners[0])).cross(position(corners[2]) - position(corners[0])).norm();
        if (area == 0.0) {
            return Err("face " + std::to_string(face.value) + " has no area");
        }
        h2.emplace_back(face.value, face.value, 1.0 / area);
        for (usize i = 0; i < 3; ++i) {
            const CornerIndex corner = corners[i];
            const EdgeIndex edge = mesh.cornerEdge(corner);
            const f64 orientation = mesh.edgePoints(edge)[0] == mesh.cornerPoint(corner) ? 1.0 : -1.0;
            d1.emplace_back(face.value, edge.value, orientation);
            dual_area[mesh.cornerPoint(corner).value] += area / 3.0;
            // The corner opposite this corner's edge is the previous corner.
            const CornerIndex prev = corners[(i + 2) % 3];
            const CornerIndex next = corners[(i + 1) % 3];
            Eigen::Vector3d a = position(corner) - position(prev);
            Eigen::Vector3d b = position(next) - position(prev);
            cotan_weight[edge.value] += 0.5 * a.dot(b) / a.cross(b).norm();
        }
    }

    Triplets h0;
    for (usize vertex = 0; vertex < vertex_count; ++vertex) {
        h0.emplace_back(vertex, vertex, dual_area[vertex]);
    }
    Triplets h1;
    for (usize edge = 0; edge < edge_count; ++edge) {
        h1.emplace_back(edge, edge, cotan_weight[edge]);
    }

    DifferentialOperator op;
    op.d0_ = sparse(edge_count, vertex_count, d0);
    op.d1_ = sparse(face_count, edge_count, d1);
    op.h0_ = sparse(vertex_count, vertex_count, h0);
    op.h1_ = sparse(edge_count, edge_count, h1);
    op.h2_ = sparse(face_count, face_count, h2);
    return Ok(std::move(op));
}

} // namespace vernon::geometry
