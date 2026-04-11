#include "quadric_error_metric.h"
#include "geometry/surface_mesh/surface_mesh.h"

namespace vernon::geometry {

void QuadricErrorMetric::simplify(int num_contractions) {
    if (desc_ == nullptr) {
        return;
    }
    for (int i = 0; i < num_contractions; ++i) {
        if (!contractMinCostPair()) {
            break;
        }
    }
}

// --- SurfaceMesh-based QEM ---

QuadricErrorMetric::QuadricErrorMetric(SurfaceMeshDescriptor *desc) : desc_(desc) {
    initQuadrics();
    buildValidPairs();
}

QuadricErrorMetric::QuadricErrorMetric(SurfaceMeshDescriptor *desc, float aggregation_threshold)
    : desc_(desc), aggregation_threshold_(aggregation_threshold) {
    initQuadrics();
    buildValidPairs();
}

void QuadricErrorMetric::initQuadrics() {

    for (const auto &vertex : desc_->topo().vertices()) {
        VertexId vid = vertex->vertex_id;
        Eigen::Matrix4f Q = Eigen::Matrix4f::Zero();
        Eigen::Vector3f pos = desc_->vertex(vid);

        for (FaceId fid : desc_->adjacentFaceIndice(vid)) {
            const IndexFace &face = desc_->indexFace(fid);
            Eigen::Vector3f n = face.normal();
            float d = -n.dot(pos);
            Eigen::Vector4f p(n.x(), n.y(), n.z(), d);
            Q += p * p.transpose();
        }
        quadrics_[vid] = Q;
    }
}

void QuadricErrorMetric::buildValidPairs() {

    for (const auto &[edge, _] : desc_->topo().edges()) {
        QEMEdgePair pair(edge.u, edge.v);
        computePairCost(pair);
        pair_heap_.insert(pair);
        pair_lookup_[edge] = pair;
    }

    if (aggregation_threshold_ > 0) {
        const auto &verts = desc_->vertexIndice();
        std::vector<VertexId> vert_list(verts.begin(), verts.end());
        for (size_t i = 0; i < vert_list.size(); ++i) {
            for (size_t j = i + 1; j < vert_list.size(); ++j) {
                UndirectedEdge edge(vert_list[i], vert_list[j]);
                if (pair_lookup_.count(edge))
                    continue;
                float dist = (desc_->vertex(vert_list[i]) - desc_->vertex(vert_list[j])).norm();
                if (dist <= aggregation_threshold_) {
                    QEMEdgePair pair(vert_list[i], vert_list[j]);
                    computePairCost(pair);
                    pair_heap_.insert(pair);
                    pair_lookup_[edge] = pair;
                }
            }
        }
    }
}

void QuadricErrorMetric::computePairCost(QEMEdgePair &pair) {
    Eigen::Matrix4f Q = quadrics_[pair.u] + quadrics_[pair.v];

    Eigen::Matrix4f Q_bar = Q;
    Q_bar(3, 0) = 0.0f;
    Q_bar(3, 1) = 0.0f;
    Q_bar(3, 2) = 0.0f;
    Q_bar(3, 3) = 1.0f;

    Eigen::Vector4f b(0.0f, 0.0f, 0.0f, 1.0f);
    Eigen::Vector4f v_bar;

    float det = Q_bar.determinant();
    if (std::abs(det) > 1e-10f) {
        v_bar = Q_bar.householderQr().solve(b);
    } else {
        Eigen::Vector3f p1 = desc_->vertex(pair.u);
        Eigen::Vector3f p2 = desc_->vertex(pair.v);
        Eigen::Vector3f mid = (p1 + p2) * 0.5f;

        Eigen::Vector4f v1h(p1.x(), p1.y(), p1.z(), 1.0f);
        Eigen::Vector4f v2h(p2.x(), p2.y(), p2.z(), 1.0f);
        Eigen::Vector4f vmh(mid.x(), mid.y(), mid.z(), 1.0f);

        float c1 = (v1h.transpose() * Q * v1h)(0, 0);
        float c2 = (v2h.transpose() * Q * v2h)(0, 0);
        float cm = (vmh.transpose() * Q * vmh)(0, 0);

        if (c1 <= c2 && c1 <= cm)
            v_bar = v1h;
        else if (c2 <= c1 && c2 <= cm)
            v_bar = v2h;
        else
            v_bar = vmh;
    }

    pair.new_pos = Eigen::Vector3f(v_bar.x(), v_bar.y(), v_bar.z());
    pair.error = (v_bar.transpose() * Q * v_bar)(0, 0);

    pair.error = std::max(pair.error, 0.0f);
}

bool QuadricErrorMetric::contractMinCostPair() {
    if (pair_heap_.empty())
        return false;

    QEMEdgePair pair = *pair_heap_.begin();
    pair_heap_.erase(pair_heap_.begin());
    pair_lookup_.erase(UndirectedEdge(pair.u, pair.v));

    const BMeshVertex *remove_vtx = desc_->topo().vertex(pair.v);
    if (remove_vtx != nullptr) {
        for (const auto &[neighbor, _] : remove_vtx->disk_link.nodes()) {
            UndirectedEdge edge(pair.v, neighbor->vertex_id);
            auto it = pair_lookup_.find(edge);
            if (it != pair_lookup_.end()) {
                pair_heap_.erase(it->second);
                pair_lookup_.erase(it);
            }
        }
    }

    const BMeshVertex *keep_vtx = desc_->topo().vertex(pair.u);
    if (keep_vtx != nullptr) {
        for (const auto &[neighbor, _] : keep_vtx->disk_link.nodes()) {
            if (neighbor->vertex_id == pair.v)
                continue;
            UndirectedEdge edge(pair.u, neighbor->vertex_id);
            auto it = pair_lookup_.find(edge);
            if (it != pair_lookup_.end()) {
                pair_heap_.erase(it->second);
                pair_lookup_.erase(it);
            }
        }
    }

    Eigen::Matrix4f Q = quadrics_[pair.u] + quadrics_[pair.v];

    desc_->contractPair(pair.u, pair.v, pair.new_pos);

    quadrics_[pair.u] = Q;
    quadrics_.erase(pair.v);

    keep_vtx = desc_->topo().vertex(pair.u);
    if (keep_vtx != nullptr) {
        for (const auto &[neighbor, _] : keep_vtx->disk_link.nodes()) {
            QEMEdgePair new_pair(pair.u, neighbor->vertex_id);
            computePairCost(new_pair);
            pair_heap_.insert(new_pair);
            pair_lookup_[UndirectedEdge(pair.u, neighbor->vertex_id)] = new_pair;
        }
    }

    return true;
}

void QuadricErrorMetric::simplifyToFaceCount(size_t target_face_count) {
    if (desc_ == nullptr) {
        return;
    }
    while (desc_->faceNum() > target_face_count) {
        if (!contractMinCostPair()) {
            break;
        }
    }
}

void QuadricErrorMetric::simplifyToError(float max_error) {
    if (desc_ == nullptr) {
        return;
    }
    while (!pair_heap_.empty()) {
        if (pair_heap_.begin()->error > max_error) {
            break;
        }
        if (!contractMinCostPair()) {
            break;
        }
    }
}

} // namespace vernon::geometry
