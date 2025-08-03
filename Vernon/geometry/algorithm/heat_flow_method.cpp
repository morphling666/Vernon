#include "heat_flow_method.h"
#include "geometry/volume_mesh/polygon_mesh.h"
// #include "geometry/surface_mesh/surface_mesh.h"

namespace vernon {
namespace geometry {

HeatFlowMethod::HeatFlowMethod(PolygonMesh *mesh) : _mesh(mesh) {}

void HeatFlowMethod::geodesicDistance(int vertex_id) {
    float m = 1.0f;
    float h = 0.1f;
    float t = m * h * h;
    std::vector<Eigen::Triplet<float>> A_coefficients;
    std::vector<Eigen::Triplet<float>> Lc_coefficients;

    auto &vertex_map = _mesh->getVertices();
    auto &face_map = _mesh->getFaces();
    /// FIXME: should not direct use vertex map size, change to surface mesh without worry this
    size_t max_vert_idx = vertex_map.size();

    Eigen::SparseMatrix<float> A(max_vert_idx, max_vert_idx);
    Eigen::SparseMatrix<float> Lc(max_vert_idx, max_vert_idx);
    // SparseMatrix<float> K = A - Lc;
    Eigen::VectorXf delta = Eigen::VectorXf::Zero(max_vert_idx);
    delta(vertex_id) = 1.0;
    // step I compute per vertex miu
    for (auto it = vertex_map.begin(); it != vertex_map.end(); ++it) {
        int i = it->first;
        HeatFlowBasedMethod hfbm;
        std::vector<HalfEdgeEdge *> edge_set = _mesh->getAdjacentEdge(i);
        float Ai = 0;
        // float h = 0;
        int degree = edge_set.size();
        for (int k = 0; k < degree; ++k) {
            if (edge_set.at(k)->face) {
                Eigen::Vector3f e0 = edge_set.at(k)->vertex->position - it->second->position;
                Eigen::Vector3f e1 = edge_set.at(k)->next->vertex->position - it->second->position;
                float area = e0.cross(e1).norm() / 2.0;
                Ai += area;
            }
        }
        // h /= degree;
        hfbm.time_step = m * h * h;
        Ai /= 3;
        A_coefficients.emplace_back(i, i, Ai);
        float sum = 0.0;
        for (int k = 0; k < degree; ++k) {
            float cot_alpha = 0.0;
            float cot_beta = 0.0;
            HalfEdgeEdge *neighbor = edge_set.at(k)->pair->next;
            if (edge_set.at(k)->face) {
                Eigen::Vector3f left_vec =
                    (vertex_map[i]->position - edge_set.at(k)->next->vertex->position).normalized();
                Eigen::Vector3f left_pair_vec =
                    (edge_set.at(k)->vertex->position - edge_set.at(k)->next->vertex->position).normalized();
                float cos_alpha = left_vec.dot(left_pair_vec);
                float sin_alpha = left_vec.cross(left_pair_vec).norm();
                // cout<<"cos_alpha="<<cos_alpha<<",sin_alpha="<<sin_alpha<<endl;
                cot_alpha = cos_alpha / sin_alpha;
            }
            if (edge_set.at(k)->pair->face) {
                Eigen::Vector3f right_vec = (vertex_map[i]->position - neighbor->vertex->position).normalized();
                Eigen::Vector3f right_vec_pair =
                    (edge_set.at(k)->vertex->position - neighbor->vertex->position).normalized();
                float cos_beta = right_vec.dot(right_vec_pair);
                float sin_beta = right_vec.cross(right_vec_pair).norm();
                // cout<<"cos_beta="<<cos_beta<<",sin_beta="<<sin_beta<<endl;
                cot_beta = cos_beta / sin_beta;
            }
            int j = edge_set.at(k)->vertex->vertex_id;
            float cot_val = (cot_alpha + cot_beta) / 2.0;
            if (std::isnan(cot_val)) {
                // cout<<"nan value"<<endl;
                cot_val = 0.0;
            }
            const float eps = 1e-6f;
            const float cotan_max = cos(eps) / sin(eps);
            cot_val = std::clamp(cot_val, -cotan_max, cotan_max);

            sum += cot_val;
            Lc_coefficients.emplace_back(i, j, cot_val);
        }
        Lc_coefficients.emplace_back(i, i, -sum);
        heat[i] = hfbm;
        // if(it->second->isBoundary)
        //     delta(i) = 1.0;
    }
    A.setFromTriplets(A_coefficients.begin(), A_coefficients.end());
    Lc.setFromTriplets(Lc_coefficients.begin(), Lc_coefficients.end());
    // delta = A * delta;
    // cout<<Lc<<endl;
    Eigen::SparseMatrix<float> L = A - t * Lc;
    // <<L<<endl;
    Eigen::SparseLU<Eigen::SparseMatrix<float>> LinearSolver;
    // ConjugateGradient<SparseMatrix<float>> LinearSolver;
    LinearSolver.compute(L);
    Eigen::VectorXf miu = LinearSolver.solve(delta);
    // <<"miu="<<miu<<endl;
    // step II, compute per face X and per vertex divergence of X
    std::unordered_map<int, Eigen::Vector3f> X;
    for (auto it = face_map.begin(); it != face_map.end(); ++it) {
        int index = it->first;
        Eigen::Vector3f gradient(0.0, 0.0, 0.0);
        HalfEdgeEdge *edge = it->second->edge;
        int v0 = edge->vertex->vertex_id;
        int v1 = edge->next->vertex->vertex_id;
        int v2 = edge->pair->vertex->vertex_id;
        Eigen::Vector3f e0 = vertex_map[v2]->position - vertex_map[v1]->position;
        Eigen::Vector3f e1 = vertex_map[v0]->position - vertex_map[v2]->position;
        Eigen::Vector3f e2 = vertex_map[v1]->position - vertex_map[v0]->position;
        float Af = e2.cross(-e1).norm() / 2.0;

        gradient += miu(v0) * it->second->normal.cross(e0);
        gradient += miu(v1) * it->second->normal.cross(e1);
        gradient += miu(v2) * it->second->normal.cross(e2);
        gradient /= (2.0 * Af);
        X[index] = -gradient.normalized();
    }
    Eigen::VectorXf divergence_X = Eigen::VectorXf::Zero(max_vert_idx);
    for (auto it = vertex_map.begin(); it != vertex_map.end(); ++it) {
        int index = it->first;
        std::vector<HalfEdgeEdge *> edge_set = _mesh->getAdjacentEdge(index);
        int size = edge_set.size();
        for (int i = 0; i < size; ++i) {
            if (edge_set.at(i)->pair->face) {
                int v0 = edge_set.at(i)->pair->vertex->vertex_id;
                int v1 = edge_set.at(i)->vertex->vertex_id;
                int v2 = edge_set.at(i)->pair->next->vertex->vertex_id;
                Eigen::Vector3f e0 = vertex_map[v2]->position - vertex_map[v1]->position;
                Eigen::Vector3f e1 = vertex_map[v2]->position - vertex_map[v0]->position;
                Eigen::Vector3f e2 = vertex_map[v1]->position - vertex_map[v0]->position;
                float cos_theta1 = e0.normalized().dot(-e2.normalized());
                float sin_theta1 = e0.normalized().cross(-e2.normalized()).norm();
                float cot_theta1 = cos_theta1 / sin_theta1;
                float cos_theta2 = e0.normalized().dot(e1.normalized());
                float sin_theta2 = e0.normalized().cross(e1.normalized()).norm();
                float cot_theta2 = cos_theta2 / sin_theta2;
                if (std::isnan(cot_theta1))
                    cot_theta1 = 0.0;
                if (std::isnan(cot_theta2))
                    cot_theta2 = 0.0;
                const float eps = 1e-6f;
                const float cotan_max = cos(eps) / sin(eps);
                // <<"e0="<<e0<<",e1="<<e1<<",e2="<<e2<<endl;
                cot_theta1 = std::clamp(cot_theta1, -cotan_max, cotan_max);
                cot_theta2 = std::clamp(cot_theta2, -cotan_max, cotan_max);
                int face_id = edge_set.at(i)->pair->face->face_id;
                // <<"X="<<X[face_id]<<endl;
                divergence_X(index) += cot_theta1 * e1.dot(X[face_id]) + cot_theta2 * e2.dot(X[face_id]);
            }
        }
        divergence_X(index) /= 2.0;
    }
    // step III, compute per vertex geodesic distance
    // ConjugateGradient<SparseMatrix<float>> LinearSolverIII;
    Eigen::SparseLU<Eigen::SparseMatrix<float>> LinearSolverIII;
    // <<"Lc="<<Lc<<endl;
    LinearSolverIII.compute(Lc);
    // <<"divergence_X="<<divergence_X<<endl;
    Eigen::VectorXf phi = LinearSolverIII.solve(divergence_X);
    float min_coff = phi.minCoeff();
    // <<"phi="<<phi<<endl;
    for (auto it = vertex_map.begin(); it != vertex_map.end(); ++it) {
        int index = it->first;
        heat[index].distance = phi(index) - min_coff;
        heat[index].heat_miu = miu(index);
        // <<"index="<<index<<", heat="<<miu(index)<<",
        // dist="<<heat[index].distance<<endl;
    }
}

} // namespace geometry
} // namespace vernon