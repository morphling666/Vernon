#include "operator.h"
#include "geometry/surface_mesh/surface_mesh.h"

namespace vernon::geometry {

// reference here:
// https://brickisland.net/DDGSpring2024/wp-content/uploads/2019/02/DDG_458_SP19_Lecture09_DiscreteExteriorCalculus.pdf
DifferentialOperator::DifferentialOperator(SurfaceMesh *mesh) {
    const BMesh &topo = mesh->topology();
    auto vertex_indices = topo.flattenVertexIndex();
    auto edge_indices = topo.flattenEdgeIndex();
    auto face_indices = topo.flattenFaceIndex();
    d0_ = buildExteriorDerivative0Form(mesh, vertex_indices, edge_indices);
    d1_ = buildExteriorDerivative1Form(mesh, edge_indices, face_indices);
    h0_ = buildHodgeStar0Form(mesh, vertex_indices);
    h1_ = buildHodgeStar1Form(mesh, edge_indices);
    h2_ = buildHodgeStar2Form(mesh, face_indices);
}

// only triangle and manifold mesh works
Eigen::SparseMatrix<double>
DifferentialOperator::buildExteriorDerivative0Form(SurfaceMesh *mesh,
                                                   const std::unordered_map<VertexId, size_t> &vertex_indices,
                                                   const std::unordered_map<DirectedEdge, size_t> &edge_indices) {
    // d{\phi} = \integtal_{e}d{\phi} =  \integtal_{v}\phi = phi(v1) - phi(v2)
    Eigen::SparseMatrix<double> d0;
    const BMesh &topo = mesh->topology();
    for (const auto &face : mesh->faces()) {
        const BMeshFace *f = topo.face(face.first);
        for (auto *pe : f->loops.front()->faceCircle()) {
            auto index = pe->edgeIndex();

            size_t edge_id = 0;
            if (!edge_indices.count(index)) {
                // neg dir must exist
                edge_id = edge_indices.at(DirectedEdge{index.v, index.u});
            } else {
                edge_id = edge_indices.at(index);
            }
            // d\phi = phi(v) - phi(u)
            d0.coeffRef(edge_id, vertex_indices.at(index.v)) = 1;
            d0.coeffRef(edge_id, vertex_indices.at(index.u)) = -1;
        }
    }
    return d0;
}

Eigen::SparseMatrix<double>
DifferentialOperator::buildExteriorDerivative1Form(SurfaceMesh *mesh,
                                                   const std::unordered_map<DirectedEdge, size_t> &edge_indices,
                                                   const std::unordered_map<FaceId, size_t> &face_indices) {
    // d{\alpha} = \integtal_{\delta}d{\alpha} = \integtal_{e}\alpha
    Eigen::SparseMatrix<double> d1;
    const BMesh &topo = mesh->topology();

    for (auto &face : mesh->faces()) {
        const BMeshFace *f = topo.face(face.first);
        // d{\alpha} =\alpha(e1) + \alpha(e2) + \alpha(e3)
        for (auto *pe : f->loops.front()->faceCircle()) {
            auto index = pe->edgeIndex();

            int positive_dir = 1;
            size_t edge_id = 0;
            if (!edge_indices.count(index)) {
                positive_dir = -1;
                // neg dir must exist
                edge_id = edge_indices.at(DirectedEdge{index.v, index.u});
            } else {
                edge_id = edge_indices.at(index);
            }
            // d\phi = phi(v) - phi(u)
            d1.coeffRef(face_indices.at(face.first), edge_id) = positive_dir;
        }
    }
    return d1;
}

Eigen::SparseMatrix<double>
DifferentialOperator::buildHodgeStar0Form(SurfaceMesh *mesh,
                                          const std::unordered_map<VertexId, size_t> &vertex_indices) {
    // dual of vertex(0-form) is face(2-form), \delta = dual_A/1
    Eigen::SparseMatrix<double> h0;
    const BMesh &topo = mesh->topology();
    for (const auto &vertex : topo.vertices()) {
        VertexId vid = vertex->vertex_id;
        /// TODO: impl dual area of vertex
        // h0.coeffRef(vertex_indices.at(vid), vertex_indices.at(vid)) = mesh->dualArea(vertex);
    }
    return h0;
}

Eigen::SparseMatrix<double>
DifferentialOperator::buildHodgeStar1Form(SurfaceMesh *mesh,
                                          const std::unordered_map<DirectedEdge, size_t> &edge_indices) {
    // dual of edge(1-form) is edge(1-form), \delta = l/l_ij
    Eigen::SparseMatrix<double> h1;
    const BMesh &topo = mesh->topology();
    for (const auto &edge : topo.edges()) {
        DirectedEdge de{edge.first.u, edge.first.v};
        size_t edge_id = 0;
        if (!edge_indices.count(de)) {
            // neg dir must exist
            edge_id = edge_indices.at(DirectedEdge{de.v, de.u});
        } else {
            edge_id = edge_indices.at(de);
        }
        /// TODO: impl dual area of edge
        // h1.coeffRef(edge_id, edge_id) = mesh->dualEdgeLength(vertex) / edge->length();
    }
    return h1;
}

Eigen::SparseMatrix<double>
DifferentialOperator::buildHodgeStar2Form(SurfaceMesh *mesh, const std::unordered_map<FaceId, size_t> &face_indices) {
    // dual of face(2-form) is vertex(0-form), \delta = 1/A_ijk
    Eigen::SparseMatrix<double> h2;
    const BMesh &topo = mesh->topology();
    for (const auto &face : mesh->faces()) {
        FaceId fid = face.first;
        /// TODO: impl face area
        // h2.coeffRef(face_indices.at(fid), face_indices.at(fid)) = 1.0 / face->area();
    }
    return h2;
}

} // namespace vernon::geometry