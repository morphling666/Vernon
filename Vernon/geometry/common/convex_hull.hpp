#ifndef VERNON_CONVEX_HULL_H
#define VERNON_CONVEX_HULL_H

#include "geometry/surface_mesh/surface_mesh.h"

namespace vernon::geometry {

/// TODO: fix collider implementation
template <typename T, int DIM> class ConvexHull {
public:
    ConvexHull(EditableMesh *convex_mesh = nullptr) : mesh_(convex_mesh) {}
    /// \brief hx(dir) = max {x.dot(dir), x \in X}
    SupportVertex<DIM> getSupportVertex(const Eigen::Vector<T, DIM> &dir) const {
        const BMesh &topo = mesh_->getDescriptor()->topo();
        const BMeshVertex *vertex = topo.vertices().begin()->get();
        if (last_support_vid_ != -1) {
            vertex = topo.vertex(last_support_vid_);
        }
        // Hill-Climbing algorithm
        T best = dir.dot(mesh_->vertex(vertex->vertex_id).template cast<T>());
        bool improved = true;
        VertexId vid = vertex->vertex_id;
        while (improved) {
            improved = false;
            for (const auto &adj_vertex : vertex->disk_link.nodes()) {
                T v = dir.dot(mesh_->vertex(adj_vertex.first->vertex_id).template cast<T>());
                if (v > best) {
                    best = v;
                    vid = adj_vertex.first->vertex_id;
                    improved = true;
                }
            }
        }
        // update cache
        last_support_vid_ = vid;
        return SupportVertex<DIM>{best, mesh_->vertex(vid).template cast<double>(), vid};
    }
    Eigen::Vector<T, DIM> center() const { return mesh_->center().cast<T>(); }

private:
    EditableMesh *mesh_{nullptr};
    // cache to accelerate support function calculation
    mutable VertexId last_support_vid_{-1};
};

} // namespace vernon::geometry

#endif