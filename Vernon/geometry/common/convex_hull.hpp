#ifndef VERNON_CONVEX_HULL_H
#define VERNON_CONVEX_HULL_H

#include "geometry/common/bound.hpp"
#include "geometry/surface_mesh/surface_mesh.h"
#include "utils/result.hpp"

#include <algorithm>
#include <limits>
#include <memory>
#include <numeric>
#include <string>

namespace vernon::geometry {

/// \brief A convex polytope in its local space: the points of a closed convex surface mesh, whose points, edges and
/// faces are its features with the mesh's numbering. Adjacent coplanar faces, such as the triangles a hull builder
/// splits a square into, form one facet: a feature inside a facet is its first face, and a supporting face is a whole
/// facet. Copies share the data.
template <typename T> class ConvexHull {
public:
    using Vector = Eigen::Vector3<T>;

    explicit ConvexHull(SurfaceMesh mesh) : data_(std::make_shared<const Data>(std::move(mesh))) {}

    /// \brief Hill climbing over the edges reaches the farthest point because the hull is convex.
    SupportPoint<T, 3> support(const Vector &dir) const {
        u32 point = 0;
        T best = dir.dot(data_->positions[0]);
        for (bool improved = true; improved;) {
            improved = false;
            const u32 from = point;
            for (u32 i = data_->point_edge_start[from]; i < data_->point_edge_start[from + 1]; ++i) {
                const u32 neighbor = data_->point_edges[i].second;
                const T value = dir.dot(data_->positions[neighbor]);
                if (value > best) {
                    best = value;
                    point = neighbor;
                    improved = true;
                }
            }
        }
        return SupportPoint<T, 3>{data_->positions[point], point};
    }
    /// \brief whether `point` lies on or below every face's plane, or above it by at most `tolerance`
    bool contain(const Vector &point, T tolerance) const {
        for (u32 face = 0; face < data_->normals.size(); ++face) {
            const Vector &origin = data_->positions[data_->face_points[data_->face_start[face]]];
            if (data_->normals[face].dot(point - origin) > tolerance) {
                return false;
            }
        }
        return true;
    }
    /// \brief The smallest mesh feature holding every given point: the point, the edge joining two, or a face holding
    /// them all. None when no single feature holds them.
    Option<Feature> feature(const std::array<u32, 3> &points, usize count) const {
        if (count == 1) {
            return Feature{FeatureKind::Vertex, points[0]};
        }
        if (count == 2) {
            for (u32 i = data_->point_edge_start[points[0]]; i < data_->point_edge_start[points[0] + 1]; ++i) {
                if (data_->point_edges[i].second == points[1]) {
                    const u32 edge = data_->point_edges[i].first;
                    if (data_->edge_facet[edge] != Data::no_facet) {
                        return Feature{FeatureKind::Face, data_->facet_face[data_->edge_facet[edge]]};
                    }
                    return Feature{FeatureKind::Edge, edge};
                }
            }
        }
        for (u32 i = data_->point_face_start[points[0]]; i < data_->point_face_start[points[0] + 1]; ++i) {
            const u32 face = data_->point_faces[i];
            bool holds = true;
            for (usize k = 1; k < count && holds; ++k) {
                holds = false;
                for (u32 c = data_->face_start[face]; c < data_->face_start[face + 1]; ++c) {
                    holds |= data_->face_points[c] == points[k];
                }
            }
            if (holds) {
                return Feature{FeatureKind::Face, data_->facet_face[data_->face_facet[face]]};
            }
        }
        return none;
    }
    /// \brief the facet whose outward normal lies nearest `dir`, its points ccw seen from outside
    SupportingFace<T> supportingFace(const Vector &dir) const {
        u32 best = 0;
        for (u32 facet = 1; facet < data_->facet_face.size(); ++facet) {
            if (data_->normals[data_->facet_face[facet]].dot(dir) > data_->normals[data_->facet_face[best]].dot(dir)) {
                best = facet;
            }
        }
        SupportingFace<T> face;
        for (u32 c = data_->facet_start[best]; c < data_->facet_start[best + 1]; ++c) {
            face.add(data_->positions[data_->facet_points[c]], Feature{FeatureKind::Vertex, data_->facet_points[c]},
                     Feature{FeatureKind::Edge, data_->facet_edges[c]});
        }
        face.feature = Feature{FeatureKind::Face, data_->facet_face[best]};
        return face;
    }
    /// \brief by the divergence theorem over the faces' fans
    T volume() const {
        T sum = 0;
        for (u32 face = 0; face + 1 < data_->face_start.size(); ++face) {
            const Vector &first = data_->positions[data_->face_points[data_->face_start[face]]];
            for (u32 c = data_->face_start[face] + 1; c + 1 < data_->face_start[face + 1]; ++c) {
                sum += first.dot(
                    data_->positions[data_->face_points[c]].cross(data_->positions[data_->face_points[c + 1]]));
            }
        }
        return sum / 6;
    }
    AxisAlignedBound3<T> aabb() const { return data_->bound; }
    SphereBound3<T> sphereBound() const {
        return SphereBound3<T>(data_->bound.sizes().norm() / 2, data_->bound.center());
    }
    const std::vector<Vector> &positions() const { return data_->positions; }
    const SurfaceMesh &mesh() const { return data_->mesh; }
    usize facetCount() const { return data_->facet_face.size(); }
    /// \brief facet `facet`'s boundary points, ccw seen from outside
    std::vector<u32> facetPoints(usize facet) const {
        return {data_->facet_points.begin() + data_->facet_start[facet],
                data_->facet_points.begin() + data_->facet_start[facet + 1]};
    }
    const Vector &facetNormal(usize facet) const { return data_->normals[data_->facet_face[facet]]; }

    /// \brief Every face has at least 3 points and a unit outward normal, every point lies on or below every face's
    /// plane, every edge joins two faces, the point adjacency matches the mesh's edges, and every facet is a loop of at
    /// least 3 points on its first face's plane.
    Result<Unit, std::string> validate() const {
        const Data &data = *data_;
        if (data.positions.empty() || data.normals.empty()) {
            return Err(std::string("a convex hull needs points and faces"));
        }
        const T scale = std::max(data.bound.sizes().maxCoeff(), T(1));
        const T tolerance = static_cast<T>(1e-4) * scale;
        std::vector<u32> faces_per_edge(data.mesh.edgeCount(), 0);
        for (u32 face = 0; face < data.normals.size(); ++face) {
            if (data.face_start[face + 1] - data.face_start[face] < 3) {
                return Err(std::string("a convex hull face has fewer than 3 points"));
            }
            if (std::abs(data.normals[face].norm() - 1) > static_cast<T>(1e-3)) {
                return Err(std::string("a convex hull face is degenerate"));
            }
            const Vector &origin = data.positions[data.face_points[data.face_start[face]]];
            for (const Vector &point : data.positions) {
                if (data.normals[face].dot(point - origin) > tolerance) {
                    return Err(std::string("a convex hull point lies outside a face"));
                }
            }
            for (u32 c = data.face_start[face]; c < data.face_start[face + 1]; ++c) {
                ++faces_per_edge[data.face_edges[c]];
            }
        }
        for (const u32 count : faces_per_edge) {
            if (count != 2) {
                return Err(std::string("a convex hull is not closed"));
            }
        }
        for (u32 point = 0; point < data.positions.size(); ++point) {
            for (u32 i = data.point_edge_start[point]; i < data.point_edge_start[point + 1]; ++i) {
                const auto &[edge, other] = data.point_edges[i];
                const std::array<PointIndex, 2> &ends = data.mesh.edgePoints(EdgeIndex(edge));
                const bool joins = (ends[0].value == point && ends[1].value == other) ||
                                   (ends[1].value == point && ends[0].value == other);
                if (!joins) {
                    return Err(std::string("a convex hull's point adjacency disagrees with its mesh"));
                }
            }
        }
        for (u32 facet = 0; facet < data.facet_face.size(); ++facet) {
            if (data.facet_start[facet + 1] - data.facet_start[facet] < 3) {
                return Err(std::string("a convex hull facet has fewer than 3 points"));
            }
            const u32 face = data.facet_face[facet];
            const Vector &origin = data.positions[data.face_points[data.face_start[face]]];
            for (u32 c = data.facet_start[facet]; c < data.facet_start[facet + 1]; ++c) {
                if (std::abs(data.normals[face].dot(data.positions[data.facet_points[c]] - origin)) > tolerance) {
                    return Err(std::string("a convex hull facet is not flat"));
                }
            }
        }
        return Ok(unit);
    }

private:
    /// Compressed rows: the entries of point p (or face f) run from `*_start[p]` to `*_start[p + 1]`.
    struct Data {
        explicit Data(SurfaceMesh source) : mesh(std::move(source)) {
            for (const Eigen::Vector3f &position : mesh.positions()) {
                positions.push_back(position.cast<T>());
                bound.Union(positions.back());
            }
            const usize point_count = positions.size();
            std::vector<std::vector<std::pair<u32, u32>>> edges_at(point_count);
            for (const EdgeIndex edge : mesh.edges()) {
                const std::array<PointIndex, 2> &ends = mesh.edgePoints(edge);
                edges_at[ends[0].value].emplace_back(edge.value, ends[1].value);
                edges_at[ends[1].value].emplace_back(edge.value, ends[0].value);
            }
            std::vector<std::vector<u32>> faces_at(point_count);
            face_start.push_back(0);
            for (const FaceIndex face : mesh.faces()) {
                for (const CornerIndex corner : mesh.faceCorners(face)) {
                    face_points.push_back(mesh.cornerPoint(corner).value);
                    face_edges.push_back(mesh.cornerEdge(corner).value);
                    faces_at[mesh.cornerPoint(corner).value].push_back(face.value);
                }
                face_start.push_back(static_cast<u32>(face_points.size()));
                normals.push_back(faceNormal(face_start.size() - 2));
            }
            point_edge_start.push_back(0);
            point_face_start.push_back(0);
            for (usize point = 0; point < point_count; ++point) {
                point_edges.insert(point_edges.end(), edges_at[point].begin(), edges_at[point].end());
                point_edge_start.push_back(static_cast<u32>(point_edges.size()));
                point_faces.insert(point_faces.end(), faces_at[point].begin(), faces_at[point].end());
                point_face_start.push_back(static_cast<u32>(point_faces.size()));
            }
            buildFacets();
        }

        /// \brief The normal of face `face` summed over its fan about its first point in double: a hull over finely
        /// curved input has sliver faces, whose normal a float cross product tilts far enough to put hull points
        /// outside their plane.
        Vector faceNormal(usize face) const {
            const auto &points = mesh.positions();
            const Eigen::Vector3d origin = points[face_points[face_start[face]]].template cast<f64>();
            Eigen::Vector3d sum = Eigen::Vector3d::Zero();
            for (u32 c = face_start[face] + 1; c + 1 < face_start[face + 1]; ++c) {
                sum += (points[face_points[c]].template cast<f64>() - origin)
                           .cross(points[face_points[c + 1]].template cast<f64>() - origin);
            }
            return sum.normalized().template cast<T>();
        }

        /// \brief Whether every point of `faces` lies within `tolerance` of face `face`'s plane.
        bool flatOn(u32 face, const std::vector<u32> &faces, T tolerance) const {
            const Vector &origin = positions[face_points[face_start[face]]];
            for (const u32 other : faces) {
                for (u32 c = face_start[other]; c < face_start[other + 1]; ++c) {
                    if (std::abs(normals[face].dot(positions[face_points[c]] - origin)) > tolerance) {
                        return false;
                    }
                }
            }
            return true;
        }

        /// \brief Joins faces across edges into facets while every joined face's points lie near the facet's root
        /// plane, so a finely curved surface does not chain into one facet, then walks each facet's boundary edges in
        /// the faces' ccw order. The tolerance is a tenth of validate()'s, which checks the facets against it.
        void buildFacets() {
            const T tolerance = static_cast<T>(1e-5) * std::max(bound.sizes().maxCoeff(), T(1));
            const u32 face_count = static_cast<u32>(normals.size());
            std::vector<u32> root(face_count);
            std::iota(root.begin(), root.end(), 0U);
            std::vector<std::vector<u32>> members(face_count);
            for (u32 face = 0; face < face_count; ++face) {
                members[face] = {face};
            }
            const auto find = [&](u32 face) {
                while (root[face] != face) {
                    face = root[face] = root[root[face]];
                }
                return face;
            };
            std::vector<std::vector<u32>> edge_faces(mesh.edgeCount());
            for (u32 face = 0; face < face_count; ++face) {
                for (u32 c = face_start[face]; c < face_start[face + 1]; ++c) {
                    edge_faces[face_edges[c]].push_back(face);
                }
            }
            for (const std::vector<u32> &faces : edge_faces) {
                if (faces.size() != 2) {
                    continue;
                }
                const u32 a = find(faces[0]);
                const u32 b = find(faces[1]);
                const u32 kept = std::min(a, b);
                const u32 joined = std::max(a, b);
                if (a != b && flatOn(kept, members[joined], tolerance)) {
                    root[joined] = kept;
                    members[kept].insert(members[kept].end(), members[joined].begin(), members[joined].end());
                    members[joined].clear();
                }
            }
            face_facet.assign(face_count, no_facet);
            std::vector<u32> facet_of_root(face_count, no_facet);
            for (u32 face = 0; face < face_count; ++face) {
                const u32 top = find(face);
                if (facet_of_root[top] == no_facet) {
                    facet_of_root[top] = static_cast<u32>(facet_face.size());
                    facet_face.push_back(face);
                }
                face_facet[face] = facet_of_root[top];
            }
            edge_facet.assign(mesh.edgeCount(), no_facet);
            for (u32 edge = 0; edge < edge_faces.size(); ++edge) {
                const std::vector<u32> &faces = edge_faces[edge];
                if (faces.size() == 2 && face_facet[faces[0]] == face_facet[faces[1]]) {
                    edge_facet[edge] = face_facet[faces[0]];
                }
            }
            /// (from point, to point, edge) of each facet's boundary
            std::vector<std::vector<std::array<u32, 3>>> boundary(facet_face.size());
            for (u32 face = 0; face < face_count; ++face) {
                for (u32 c = face_start[face]; c < face_start[face + 1]; ++c) {
                    const u32 next = c + 1 < face_start[face + 1] ? c + 1 : face_start[face];
                    if (edge_facet[face_edges[c]] == no_facet) {
                        boundary[face_facet[face]].push_back({face_points[c], face_points[next], face_edges[c]});
                    }
                }
            }
            facet_start.push_back(0);
            for (const std::vector<std::array<u32, 3>> &edges : boundary) {
                std::array<u32, 3> at_edge = edges.front();
                for (usize step = 0; step < edges.size(); ++step) {
                    facet_points.push_back(at_edge[0]);
                    facet_edges.push_back(at_edge[2]);
                    const auto next = std::find_if(edges.begin(), edges.end(), [&](const std::array<u32, 3> &edge) {
                        return edge[0] == at_edge[1];
                    });
                    if (next == edges.end() || (*next)[0] == edges.front()[0]) {
                        break;
                    }
                    at_edge = *next;
                }
                facet_start.push_back(static_cast<u32>(facet_points.size()));
            }
        }

        SurfaceMesh mesh;
        std::vector<Vector> positions;
        AxisAlignedBound3<T> bound;
        /// (edge, other point) per point
        std::vector<std::pair<u32, u32>> point_edges;
        std::vector<u32> point_edge_start;
        std::vector<u32> point_faces;
        std::vector<u32> point_face_start;
        /// each face's points ccw, and the edge from each to the next
        std::vector<u32> face_points;
        std::vector<u32> face_edges;
        std::vector<u32> face_start;
        std::vector<Vector> normals;
        static constexpr u32 no_facet = std::numeric_limits<u32>::max();
        /// each face's facet, each edge's facet when it lies inside one, and each facet's first face
        std::vector<u32> face_facet;
        std::vector<u32> edge_facet;
        std::vector<u32> facet_face;
        /// each facet's boundary points ccw, and the edge from each to the next
        std::vector<u32> facet_points;
        std::vector<u32> facet_edges;
        std::vector<u32> facet_start;
    };

    std::shared_ptr<const Data> data_;
};

using ConvexHullf = ConvexHull<float>;
using ConvexHulld = ConvexHull<double>;

} // namespace vernon::geometry

#endif
