#include "polygon_triangulation.h"

#include "utils/option.hpp"

#include <CDT.h>
#include <Eigen/Geometry>
#include <algorithm>
#include <cmath>
#include <exception>
#include <map>
#include <utility>

namespace vernon::geometry {
namespace {

using Triangles = std::vector<std::array<u32, 3>>;

/// The axes (u, v) of the plane of the Newell normal n of the loop of `n` points `at(0)`, ..., `at(n - 1)`, with
/// u x v = n so that the projection keeps the loop's winding; none when the loop encloses no area along any axis.
template <typename At> Option<std::pair<Eigen::Vector3d, Eigen::Vector3d>> newellAxes(usize n, const At &at) {
    Eigen::Vector3d normal = Eigen::Vector3d::Zero();
    f64 extent = 0.0;
    for (usize i = 0; i < n; ++i) {
        const Eigen::Vector3d from = at(i).template cast<f64>();
        const Eigen::Vector3d to = at((i + 1) % n).template cast<f64>();
        normal += from.cross(to);
        extent = std::max(extent, (to - from).squaredNorm());
    }
    if (!(normal.norm() > 1e-12 * extent)) {
        return none;
    }
    normal.normalize();
    Eigen::Vector3d axis = Eigen::Vector3d::Zero();
    Eigen::Index smallest = 0;
    normal.cwiseAbs().minCoeff(&smallest);
    axis[smallest] = 1.0;
    const Eigen::Vector3d u = normal.cross(axis).normalized();
    return std::make_pair(u, Eigen::Vector3d(normal.cross(u)));
}

/// Points in the plane of the Newell normal, ccw where the loop winds ccw about it; none when the loop encloses no
/// area along any axis.
Option<std::vector<Eigen::Vector2d>> projectOntoNewellPlane(const std::vector<Eigen::Vector3f> &polygon) {
    const auto axes = newellAxes(polygon.size(), [&](usize i) -> const Eigen::Vector3f & { return polygon[i]; });
    if (!axes) {
        return none;
    }
    const auto &[u, v] = *axes;
    std::vector<Eigen::Vector2d> projected;
    projected.reserve(polygon.size());
    for (const Eigen::Vector3f &point : polygon) {
        projected.emplace_back(point.cast<f64>().dot(u), point.cast<f64>().dot(v));
    }
    return projected;
}

f64 orient(const Eigen::Vector2d &a, const Eigen::Vector2d &b, const Eigen::Vector2d &c) {
    return ((b - a).x() * (c - a).y()) - ((b - a).y() * (c - a).x());
}

/// The Delaunay diagonal of a strictly convex quad, which is what CDT returns for one without building a triangulation;
/// none for any other quad.
Option<QuadTriangles> convexQuad(const Eigen::Vector2d *p) {
    for (usize i = 0; i < 4; ++i) {
        if (!(orient(p[i], p[(i + 1) % 4], p[(i + 2) % 4]) > 0.0)) {
            return none;
        }
    }
    // In-circle determinant of p[3] against the ccw triangle p[0], p[1], p[2].
    Eigen::Matrix3d incircle;
    for (usize row = 0; row < 3; ++row) {
        const Eigen::Vector2d d = p[row] - p[3];
        incircle.row(static_cast<Eigen::Index>(row)) << d.x(), d.y(), d.squaredNorm();
    }
    if (incircle.determinant() > 0.0) {
        return QuadTriangles{{{0, 1, 3}, {1, 2, 3}}};
    }
    return QuadTriangles{{{0, 1, 2}, {0, 2, 3}}};
}

/// None when CDT rejects the loop (crossing or overlapping edges, coincident points) or returns anything but a
/// triangulation of it.
Option<Triangles> constrainedDelaunay(const std::vector<Eigen::Vector2d> &projected) {
    const usize n = projected.size();
    std::vector<CDT::V2d<f64>> points;
    std::vector<CDT::Edge> edges;
    points.reserve(n);
    edges.reserve(n);
    for (usize i = 0; i < n; ++i) {
        points.push_back(CDT::V2d<f64>(projected[i].x(), projected[i].y()));
        edges.emplace_back(static_cast<CDT::VertInd>(i), static_cast<CDT::VertInd>((i + 1) % n));
    }
    CDT::Triangulation<f64> cdt(CDT::VertexInsertionOrder::AsProvided);
    try {
        cdt.insertVertices(points);
        cdt.insertEdges(edges);
        cdt.eraseOuterTriangles();
    } catch (const std::exception &) {
        return none;
    }
    if (cdt.vertices.size() != n) {
        return none;
    }
    Triangles triangles;
    triangles.reserve(cdt.triangles.size());
    for (const CDT::Triangle &triangle : cdt.triangles) {
        triangles.push_back({static_cast<u32>(triangle.vertices[0]), static_cast<u32>(triangle.vertices[1]),
                             static_cast<u32>(triangle.vertices[2])});
    }
    if (!isPolygonTriangulation(n, triangles)) {
        return none;
    }
    return triangles;
}

/// Lexicographic: the largest dihedral angle first, then the area.
struct Weight {
    f64 dihedral{};
    f64 area{};

    bool operator<(const Weight &other) const {
        return dihedral < other.dihedral || (dihedral == other.dihedral && area < other.area);
    }
};

} // namespace

std::vector<std::array<u32, 3>> minimumDihedralTriangulation(const std::vector<Eigen::Vector3f> &polygon) {
    const usize n = polygon.size();
    std::vector<Eigen::Vector3d> points;
    points.reserve(n);
    for (const Eigen::Vector3f &point : polygon) {
        points.push_back(point.cast<f64>());
    }
    // Twice the area along the unit normal; zero for a degenerate triangle.
    auto normalOf = [&](usize a, usize b, usize c) { return (points[b] - points[a]).cross(points[c] - points[a]); };
    // A degenerate triangle has no plane, so it counts as folded flat onto its neighbour.
    auto dihedral = [](const Eigen::Vector3d &left, const Eigen::Vector3d &right) {
        const f64 lengths = left.norm() * right.norm();
        if (!(lengths > 0.0)) {
            return static_cast<f64>(EIGEN_PI);
        }
        return std::acos(std::clamp(left.dot(right) / lengths, -1.0, 1.0));
    };

    // weight[i][k] and apex[i][k] describe the best triangulation of the sub-loop i, i + 1, ..., k, closed by the edge
    // (i, k); its triangle on that edge is (i, apex, k). Sub-loops of two vertices are the bare edge, of weight zero.
    std::vector<std::vector<Weight>> weight(n, std::vector<Weight>(n));
    std::vector<std::vector<usize>> apex(n, std::vector<usize>(n, 0));
    for (usize span = 2; span < n; ++span) {
        for (usize i = 0; i + span < n; ++i) {
            const usize k = i + span;
            Option<Weight> best;
            for (usize m = i + 1; m < k; ++m) {
                const Eigen::Vector3d normal = normalOf(i, m, k);
                f64 fold = 0.0;
                if (m - i >= 2) {
                    fold = std::max(fold, dihedral(normal, normalOf(i, apex[i][m], m)));
                }
                if (k - m >= 2) {
                    fold = std::max(fold, dihedral(normal, normalOf(m, apex[m][k], k)));
                }
                const Weight candidate{std::max({fold, weight[i][m].dihedral, weight[m][k].dihedral}),
                                       weight[i][m].area + weight[m][k].area + (0.5 * normal.norm())};
                if (!best || candidate < *best) {
                    best = candidate;
                    apex[i][k] = m;
                }
            }
            weight[i][k] = *best;
        }
    }

    Triangles triangles;
    triangles.reserve(n - 2);
    std::vector<std::pair<usize, usize>> pending{{0, n - 1}};
    while (!pending.empty()) {
        const auto [i, k] = pending.back();
        pending.pop_back();
        if (k - i < 2) {
            continue;
        }
        const usize m = apex[i][k];
        triangles.push_back({static_cast<u32>(i), static_cast<u32>(m), static_cast<u32>(k)});
        pending.emplace_back(i, m);
        pending.emplace_back(m, k);
    }
    return triangles;
}

std::vector<std::array<u32, 3>> triangulatePolygon(const std::vector<Eigen::Vector3f> &polygon) {
    if (polygon.size() == 3) {
        return {{0, 1, 2}};
    }
    if (auto projected = projectOntoNewellPlane(polygon)) {
        if (polygon.size() == 4) {
            if (auto quad = convexQuad(projected->data())) {
                return Triangles(quad->begin(), quad->end());
            }
        }
        if (auto delaunay = constrainedDelaunay(*projected)) {
            return std::move(delaunay).unwrap();
        }
    }
    return minimumDihedralTriangulation(polygon);
}

Option<QuadTriangles> triangulateConvexQuad(const std::array<Eigen::Vector3f, 4> &quad) {
    const auto axes = newellAxes(4, [&](usize i) -> const Eigen::Vector3f & { return quad[i]; });
    if (!axes) {
        return none;
    }
    const auto &[u, v] = *axes;
    std::array<Eigen::Vector2d, 4> projected;
    for (usize i = 0; i < 4; ++i) {
        projected[i] = {quad[i].cast<f64>().dot(u), quad[i].cast<f64>().dot(v)};
    }
    return convexQuad(projected.data());
}

bool isPolygonTriangulation(usize n, const std::vector<std::array<u32, 3>> &triangles) {
    if (n < 3 || triangles.size() != n - 2) {
        return false;
    }
    std::map<std::pair<u32, u32>, u32> directed;
    for (const std::array<u32, 3> &triangle : triangles) {
        for (usize corner = 0; corner < 3; ++corner) {
            const u32 from = triangle[corner];
            const u32 to = triangle[(corner + 1) % 3];
            if (from >= n || from == to) {
                return false;
            }
            if (++directed[{from, to}] > 1) {
                return false;
            }
        }
    }
    for (const auto &[edge, count] : directed) {
        const bool boundary = (edge.first + 1) % n == edge.second;
        const bool reversed_boundary = (edge.second + 1) % n == edge.first;
        const bool paired = directed.count({edge.second, edge.first}) != 0;
        if (reversed_boundary || (!boundary && !paired) || (boundary && paired)) {
            return false;
        }
    }
    for (u32 i = 0; i < n; ++i) {
        if (directed.count({i, static_cast<u32>((i + 1) % n)}) == 0) {
            return false;
        }
    }
    return true;
}

} // namespace vernon::geometry
