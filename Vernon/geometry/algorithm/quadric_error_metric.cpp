#include "quadric_error_metric.h"
#include "geometry/volume_mesh/polygon_mesh.h"
// #include "geometry/surface_mesh/surface_mesh.h"

namespace vernon {
namespace geometry {

QuadricErrorMetric::QuadricErrorMetric(PolygonMesh *mesh) : _mesh(mesh) {
    // calculate qem error metric
    auto &vertex_map = _mesh->getVertices();
    auto &undirected_edge_map = _mesh->getUndirectedEdges();
    for (auto it = vertex_map.begin(); it != vertex_map.end(); ++it) {
        int i = it->first;
        std::vector<HalfEdgeEdge *> adj_edges = _mesh->getAdjacentEdge(i);

        updateErrorMap(i, adj_edges);
    }
    qem_edge_pairs.clear();
    for (auto it = undirected_edge_map.begin(); it != undirected_edge_map.end(); ++it) {
        std::pair<int, int> uv = MeshEdge::getEdgeEndPoint(it->first);
        int u = uv.first;
        int v = uv.second;
        QEMEdgePair edge_pair;
        edge_pair.u = u;
        edge_pair.v = v;

        updateQEMEdgePair(edge_pair);
        std::vector<int> adjacent_vert = _mesh->getAdjacentVertexOfEdge(u, v);
        quadric_error[edge_pair] = adjacent_vert;
    }
}

void QuadricErrorMetric::simplify(int level) {
    // int n = vertex_map.size();
    // if (level >= n)
    //     return;
    for (int k = 0; k < level; ++k) {
        auto it = quadric_error.begin();
        if (it == quadric_error.end())
            break;
        Eigen::Vector3f newPos = it->first.newPos;
        int u = it->first.u;
        int v = it->first.v;
        std::cout << "u=" << it->first.u << ",v=" << it->first.v << std::endl;
        std::vector<int> &adjacent_vert = it->second;
        _mesh->edgeContraction(u, v, newPos, adjacent_vert);

        for (size_t i = 0; i < adjacent_vert.size(); ++i) {
            int tmp_u = adjacent_vert[i];
            updateQuadricError(tmp_u);
        }
        updateQuadricError(u);
        deleteQuadricError(v, _mesh->getAdjacentEdge(v));
    }
}

void QuadricErrorMetric::updateErrorMap(int idx, const std::vector<HalfEdgeEdge *> &edge_set) {
    Eigen::Matrix4f Q = Eigen::Matrix4f::Zero();
    Eigen::Vector3f pos = _mesh->getVertices()[idx]->position;
    int m = edge_set.size();
    for (int j = m - 1; j >= 0; --j) {
        if (edge_set.at(j)->face != NULL) {
            Eigen::Vector3f normal = edge_set.at(j)->face->normal;
            float d = -(normal.x() * pos.x() + normal.y() * pos.y() + normal.z() * pos.z());
            Eigen::Vector4f p(normal.x(), normal.y(), normal.z(), d);
            // cout << "a, b, c, d = " << normal.x() <<", "<< normal.y() << ", "
            // << normal.z() << "," << d << endl;
            Q += p * p.transpose();
        }
    }
    error_map[idx] = Q;
}

void QuadricErrorMetric::updateQEMEdgePair(QEMEdgePair &ep) {
    Eigen::Matrix4f Q = error_map[ep.u] + error_map[ep.v];
    Eigen::Vector4f b(0.0f, 0.0f, 0.0f, 1.0f);
    Eigen::Matrix4f Q_differential = Q;
    Q_differential(3, 0) = 0.0f;
    Q_differential(3, 1) = 0.0f;
    Q_differential(3, 2) = 0.0f;
    Q_differential(3, 3) = 1.0f;
    Eigen::Vector4f v_bar = Q_differential.householderQr().solve(b);
    float error = v_bar.transpose() * Q * v_bar;
    ep.error = error;
    ep.newPos = Eigen::Vector3f(v_bar.x(), v_bar.y(), v_bar.z());
}

void QuadricErrorMetric::updateQuadricError(int idx) {
    std::vector<HalfEdgeEdge *> edge_set = _mesh->getAdjacentEdge(idx);
    for (size_t i = 0; i < edge_set.size(); ++i) {
        auto it = qem_edge_pairs.find(QEMEdgePair(idx, edge_set.at(i)->vertex->vertex_id));
        std::vector<int> adjacent_vert = _mesh->getAdjacentVertexOfEdge(idx, edge_set.at(i)->vertex->vertex_id);
        if (it == qem_edge_pairs.end()) {
            QEMEdgePair ep(idx, edge_set.at(i)->vertex->vertex_id);
            updateErrorMap(idx, std::move(edge_set));
            updateQEMEdgePair(ep);
            // cout<<"new ep, u="<<ep.u<<",v="<<ep.v<<",error="<<ep.error<<endl;
            quadric_error.insert({ep, adjacent_vert});
            qem_edge_pairs.insert(ep);
        } else {
            QEMEdgePair ep = *it;
            // cout<<"ep, u="<<ep.u<<",v="<<ep.v<<",error="<<ep.error<<endl;
            auto quadric_it = quadric_error.find(ep);
            updateErrorMap(idx, std::move(edge_set));
            updateQEMEdgePair(ep);
            // cout<<"after ep,
            // u="<<ep.u<<",v="<<ep.v<<",error="<<ep.error<<endl;
            if (quadric_it != quadric_error.end()) {
                quadric_error.erase(quadric_it);
            }
            quadric_error.insert({ep, adjacent_vert});
            qem_edge_pairs.erase(it);
            qem_edge_pairs.insert(ep);
        }
    }
}

void QuadricErrorMetric::deleteQuadricError(int idx, const std::vector<HalfEdgeEdge *> &edge_set) {
    for (size_t i = 0; i < edge_set.size(); ++i) {
        auto it = qem_edge_pairs.find(QEMEdgePair(idx, edge_set.at(i)->vertex->vertex_id));
        QEMEdgePair ep = *it;
        quadric_error.erase(ep);
        qem_edge_pairs.erase(it);
    }
}

} // namespace geometry
} // namespace vernon