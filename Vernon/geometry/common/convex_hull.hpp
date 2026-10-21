#ifndef VERNON_CONVEX_HULL_H
#define VERNON_CONVEX_HULL_H

#include "geometry/common/common.hpp"
#include "geometry/surface_mesh/surface_mesh.h"

#include <memory>

namespace vernon::geometry {

/// TODO: fix collider implementation
template <typename T, int DIM> class ConvexHull {
public:
    ConvexHull() = default;
    explicit ConvexHull(SurfaceMesh hull)
        : mesh_(std::make_shared<const SurfaceMesh>(withAdjacency(std::move(hull)))) {}

    /// \brief hx(dir) = max {x.dot(dir), x \in X}
    SupportVertex<DIM> getSupportVertex(const Eigen::Vector<T, DIM> &dir) const {
        PointIndex point = last_support_.valid() ? last_support_ : PointIndex(0);
        // Hill climbing reaches the global maximum because the hull is convex.
        T best = dir.dot(position(point));
        const RadialEdgeAdjacency adjacency = mesh_->radialEdgeAdjacency().unwrap();
        bool improved = true;
        while (improved) {
            improved = false;
            const PointIndex from = point;
            for (const EdgeIndex edge : adjacency.pointEdges(from)) {
                const PointIndex neighbor = mesh_->otherPoint(edge, from);
                T value = dir.dot(position(neighbor));
                if (value > best) {
                    best = value;
                    point = neighbor;
                    improved = true;
                }
            }
        }
        last_support_ = point;
        return SupportVertex<DIM>{best, position(point).template cast<double>(), static_cast<int>(point.value)};
    }
    Eigen::Vector<T, DIM> center() const {
        Eigen::Vector<T, DIM> sum = Eigen::Vector<T, DIM>::Zero();
        for (const PointIndex point : mesh_->points()) {
            sum += position(point);
        }
        return sum / static_cast<T>(mesh_->pointCount());
    }

private:
    static SurfaceMesh withAdjacency(SurfaceMesh mesh) {
        mesh.buildRadialEdgeAdjacency();
        return mesh;
    }

    Eigen::Vector<T, DIM> position(PointIndex point) const {
        return mesh_->positions()[point.value].template head<DIM>().template cast<T>();
    }

    std::shared_ptr<const SurfaceMesh> mesh_;
    // cache to accelerate support function calculation
    mutable PointIndex last_support_;
};

} // namespace vernon::geometry

#endif
