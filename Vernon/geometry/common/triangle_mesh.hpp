#ifndef VERNON_GEOMETRY_COMMON_TRIANGLE_MESH_HPP
#define VERNON_GEOMETRY_COMMON_TRIANGLE_MESH_HPP

#include "geometry/common/bound_tree.hpp"
#include "geometry/common/mesh_triangle.hpp"
#include "geometry/surface_mesh/surface_mesh.h"

#include <map>
#include <memory>

namespace vernon::geometry {

/// \brief A surface of triangles in its local space, for static collision: the faces of a surface mesh split by
/// `faceTriangles`, under a bound tree. Features keep the mesh's numbering: its points, its edges, and its faces; a
/// split face's diagonals are no mesh edge, so a contact on one names the face. Copies share the data.
template <typename T> class TriangleMesh {
public:
    using Vector = Eigen::Vector3<T>;

    explicit TriangleMesh(SurfaceMesh mesh) : data_(std::make_shared<const Data>(std::move(mesh))) {}

    usize triangleCount() const { return data_->triangles.size(); }
    MeshTriangle<T> triangle(u32 index) const { return data_->triangles[index]; }
    /// \brief calls `visit(triangle)` for every triangle whose bound meets `box`
    template <typename Visit> void forEachTriangle(const AxisAlignedBound3<T> &box, Visit &&visit) const {
        data_->tree.query(box, [&](u32 index) { visit(data_->triangles[index]); });
    }
    AxisAlignedBound3<T> aabb() const { return data_->tree.root(); }
    SphereBound3<T> sphereBound() const {
        const AxisAlignedBound3<T> bound = aabb();
        return SphereBound3<T>(bound.sizes().norm() / 2, bound.center());
    }
    const SurfaceMesh &mesh() const { return data_->mesh; }

    /// \brief the tree is valid and holds every triangle under its corners' bound
    Result<Unit, std::string> validate() const {
        if (data_->tree.size() != data_->triangles.size()) {
            return Err(std::string("a triangle mesh's tree does not hold every triangle"));
        }
        for (u32 index = 0; index < data_->triangles.size(); ++index) {
            if (data_->tree.bound(index) != data_->triangles[index].aabb()) {
                return Err(std::string("a triangle mesh's tree bounds a triangle wrongly"));
            }
        }
        return data_->tree.validate();
    }

private:
    struct Data {
        explicit Data(SurfaceMesh source) : mesh(std::move(source)) {
            std::vector<Vector> positions;
            for (const Eigen::Vector3f &position : mesh.positions()) {
                positions.push_back(position.cast<T>());
            }
            std::vector<std::array<u32, 3>> points;
            for (const FaceIndex face : mesh.faces()) {
                for (const std::array<CornerIndex, 3> &corners : mesh.faceTriangles(face)) {
                    MeshTriangle<T> triangle;
                    std::array<u32, 3> ids{};
                    for (int i = 0; i < 3; ++i) {
                        const CornerIndex from = corners[i];
                        const CornerIndex to = corners[(i + 1) % 3];
                        ids[i] = mesh.cornerPoint(from).value;
                        triangle.corners[i] = positions[ids[i]];
                        triangle.vertex_features[i] = Feature{FeatureKind::Vertex, ids[i]};
                        triangle.edge_features[i] = mesh.cornerNext(from) == to
                                                        ? Feature{FeatureKind::Edge, mesh.cornerEdge(from).value}
                                                        : Feature{FeatureKind::Face, face.value};
                    }
                    triangle.face = Feature{FeatureKind::Face, face.value};
                    triangles.push_back(triangle);
                    points.push_back(ids);
                }
            }
            markActiveEdges(points);
            std::vector<AxisAlignedBound3<T>> bounds;
            bounds.reserve(triangles.size());
            for (const MeshTriangle<T> &triangle : triangles) {
                bounds.push_back(triangle.aabb());
            }
            tree = BoundTree3<T>(bounds);
        }

        /// \brief An edge two triangles share is active by `edgeActive`; a border or one more triangles share is.
        void markActiveEdges(const std::vector<std::array<u32, 3>> &points) {
            std::map<std::pair<u32, u32>, std::vector<std::pair<u32, int>>> sides;
            for (u32 index = 0; index < points.size(); ++index) {
                for (int edge = 0; edge < 3; ++edge) {
                    const u32 a = points[index][edge];
                    const u32 b = points[index][(edge + 1) % 3];
                    sides[{std::min(a, b), std::max(a, b)}].emplace_back(index, edge);
                }
            }
            for (const auto &entry : sides) {
                const std::vector<std::pair<u32, int>> &shared = entry.second;
                if (shared.size() != 2) {
                    continue;
                }
                for (int side = 0; side < 2; ++side) {
                    const auto [index, edge] = shared[side];
                    const auto [other, other_edge] = shared[1 - side];
                    MeshTriangle<T> &triangle = triangles[index];
                    const MeshTriangle<T> &neighbor = triangles[other];
                    if (!geometry::edgeActive<T>(triangle.normal(), triangle.corners[edge],
                                                 triangle.corners[(edge + 1) % 3],
                                                 neighbor.corners[(other_edge + 2) % 3], neighbor.normal())) {
                        triangle.active_edges &= static_cast<u8>(~(1U << edge));
                    }
                }
            }
        }

        SurfaceMesh mesh;
        std::vector<MeshTriangle<T>> triangles;
        BoundTree3<T> tree;
    };

    std::shared_ptr<const Data> data_;
};

using TriangleMeshf = TriangleMesh<float>;
using TriangleMeshd = TriangleMesh<double>;

} // namespace vernon::geometry

#endif
