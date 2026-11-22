#include "physics/deformable_colliders.h"

#include "geometry/algorithm/quick_hull.h"
#include "geometry/common/sparse_sdf.h"
#include "physics/physics_system.h"

#include <algorithm>
#include <cmath>
#include <limits>
#include <map>
#include <tuple>
#include <unordered_map>
#include <utility>
#include <variant>

namespace vernon::physics {
namespace {

constexpr f64 pi = 3.14159265358979323846;
constexpr usize tri_corners = 0;
constexpr usize tri_edge_owned = 3;
constexpr usize tri_vertex_owned = 6;

/// Turns every triangle of a convex mesh to face away from its vertices' centroid.
ColliderMesh outward(ColliderMesh mesh) {
    Eigen::Vector3d centroid = Eigen::Vector3d::Zero();
    for (const Eigen::Vector3d &vertex : mesh.vertices) {
        centroid += vertex;
    }
    centroid /= static_cast<f64>(std::max<usize>(mesh.vertices.size(), 1));
    for (std::array<u32, 3> &triangle : mesh.triangles) {
        const Eigen::Vector3d &a = mesh.vertices[triangle[0]];
        const Eigen::Vector3d normal = (mesh.vertices[triangle[1]] - a).cross(mesh.vertices[triangle[2]] - a);
        if (normal.dot(a - centroid) < 0.0) {
            std::swap(triangle[1], triangle[2]);
        }
    }
    return mesh;
}

/// The hull of `points`, keeping only the points on it.
ColliderMesh hullOf(const std::vector<Eigen::Vector3d> &points) {
    const geometry::SurfaceMesh hull = geometry::QuickHull(points).generate();
    ColliderMesh mesh;
    std::vector<i64> slot(hull.pointCount(), -1);
    for (const geometry::FaceIndex face : hull.faces()) {
        for (const std::array<geometry::CornerIndex, 3> &corners : hull.faceTriangles(face)) {
            std::array<u32, 3> triangle{};
            for (usize k = 0; k < 3; ++k) {
                const u32 point = hull.cornerPoint(corners[k]).value;
                if (slot[point] < 0) {
                    slot[point] = static_cast<i64>(mesh.vertices.size());
                    mesh.vertices.push_back(hull.positions()[point].cast<f64>());
                }
                triangle[k] = static_cast<u32>(slot[point]);
            }
            mesh.triangles.push_back(triangle);
        }
    }
    return outward(std::move(mesh));
}

/// The segments a circle of radius `radius` needs so that its chords lie inside it by at most `rounded_sag` of it.
usize circleSegments() { return static_cast<usize>(std::ceil(pi / std::acos(1.0 - rounded_sag))); }

/// Points on a sphere of `radius`: an icosahedron's vertices, its edges split until each face's circumradius angle
/// keeps it within `rounded_sag` of the sphere.
std::vector<Eigen::Vector3d> spherePoints(f64 radius) {
    const f64 golden = (1.0 + std::sqrt(5.0)) / 2.0;
    std::vector<Eigen::Vector3d> points = {
        {-1, golden, 0},  {1, golden, 0},  {-1, -golden, 0}, {1, -golden, 0}, {0, -1, golden},  {0, 1, golden},
        {0, -1, -golden}, {0, 1, -golden}, {golden, 0, -1},  {golden, 0, 1},  {-golden, 0, -1}, {-golden, 0, 1},
    };
    std::vector<std::array<u32, 3>> faces = {
        {0, 11, 5},  {0, 5, 1},  {0, 1, 7},  {0, 7, 10}, {0, 10, 11}, {1, 5, 9}, {5, 11, 4},
        {11, 10, 2}, {10, 7, 6}, {7, 1, 8},  {3, 9, 4},  {3, 4, 2},   {3, 2, 6}, {3, 6, 8},
        {3, 8, 9},   {4, 9, 5},  {2, 4, 11}, {6, 2, 10}, {8, 6, 7},   {9, 8, 1},
    };
    for (Eigen::Vector3d &point : points) {
        point.normalize();
    }
    const auto sag = [&]() {
        f64 worst = 0.0;
        for (const std::array<u32, 3> &face : faces) {
            const Eigen::Vector3d center = (points[face[0]] + points[face[1]] + points[face[2]]) / 3.0;
            worst = std::max(worst, 1.0 - center.norm());
        }
        return worst;
    };
    while (sag() > rounded_sag) {
        std::map<std::pair<u32, u32>, u32> middles;
        const auto middle = [&](u32 a, u32 b) {
            const std::pair<u32, u32> key{std::min(a, b), std::max(a, b)};
            const auto found = middles.find(key);
            if (found != middles.end()) {
                return found->second;
            }
            points.push_back((points[a] + points[b]).normalized());
            const u32 index = static_cast<u32>(points.size() - 1);
            middles.emplace(key, index);
            return index;
        };
        std::vector<std::array<u32, 3>> split;
        for (const std::array<u32, 3> &face : faces) {
            const u32 ab = middle(face[0], face[1]);
            const u32 bc = middle(face[1], face[2]);
            const u32 ca = middle(face[2], face[0]);
            split.push_back({face[0], ab, ca});
            split.push_back({face[1], bc, ab});
            split.push_back({face[2], ca, bc});
            split.push_back({ab, bc, ca});
        }
        faces = std::move(split);
    }
    for (Eigen::Vector3d &point : points) {
        point *= radius;
    }
    return points;
}

/// A ring of `circleSegments` points of `radius` about the z axis at height `z`.
void appendRing(std::vector<Eigen::Vector3d> &points, f64 radius, f64 z) {
    const usize segments = circleSegments();
    for (usize k = 0; k < segments; ++k) {
        const f64 angle = 2.0 * pi * static_cast<f64>(k) / static_cast<f64>(segments);
        points.emplace_back(radius * std::cos(angle), radius * std::sin(angle), z);
    }
}

ColliderMesh boxMesh(const Eigen::Vector3d &half) {
    ColliderMesh mesh;
    // Corner (x, y, z) is 4 [x > 0] + 2 [y > 0] + [z > 0], as deformable_contact.py `box_collider` numbers it.
    for (u32 corner = 0; corner < 8; ++corner) {
        mesh.vertices.emplace_back((corner & 4U) != 0 ? half.x() : -half.x(), (corner & 2U) != 0 ? half.y() : -half.y(),
                                   (corner & 1U) != 0 ? half.z() : -half.z());
    }
    const std::array<u32, 3> bits = {4, 2, 1};
    for (usize axis = 0; axis < 3; ++axis) {
        const u32 u = bits[(axis + 1) % 3];
        const u32 v = bits[(axis + 2) % 3];
        for (u32 side = 0; side < 2; ++side) {
            const u32 base = side * bits[axis];
            const std::array<u32, 4> quad = {base, base + u, base + u + v, base + v};
            mesh.triangles.push_back({quad[0], quad[1], quad[2]});
            mesh.triangles.push_back({quad[0], quad[2], quad[3]});
        }
    }
    return outward(std::move(mesh));
}

ColliderMesh convexMesh(const geometry::ConvexHullf &hull) {
    ColliderMesh mesh;
    std::vector<i64> slot(hull.positions().size(), -1);
    const auto vertex = [&](u32 point) {
        if (slot[point] < 0) {
            slot[point] = static_cast<i64>(mesh.vertices.size());
            mesh.vertices.push_back(hull.positions()[point].cast<f64>());
        }
        return static_cast<u32>(slot[point]);
    };
    for (usize facet = 0; facet < hull.facetCount(); ++facet) {
        const std::vector<u32> loop = hull.facetPoints(facet);
        for (usize k = 1; k + 1 < loop.size(); ++k) {
            mesh.triangles.push_back({vertex(loop[0]), vertex(loop[k]), vertex(loop[k + 1])});
        }
    }
    return outward(std::move(mesh));
}

/// The triangles of a static surface whose bounds meet `region`, welded by their vertex features and wound as the
/// surface winds them.
template <typename Surface>
ColliderMesh surfaceMesh(const Surface &surface, const geometry::AxisAlignedBound3d &region) {
    ColliderMesh mesh;
    std::unordered_map<u32, u32> slot;
    const geometry::AxisAlignedBound3f box(region.minVertex().cast<f32>(), region.maxVertex().cast<f32>());
    surface.forEachTriangle(box, [&](const geometry::MeshTriangle<f32> &triangle) {
        std::array<u32, 3> corners{};
        for (usize k = 0; k < 3; ++k) {
            const auto [at, added] =
                slot.emplace(triangle.vertex_features[k].id, static_cast<u32>(mesh.vertices.size()));
            if (added) {
                mesh.vertices.push_back(triangle.corners[k].template cast<f64>());
            }
            corners[k] = at->second;
        }
        mesh.triangles.push_back(corners);
    });
    return mesh;
}

/// A signed distance shape's closed mesh, the triangles whose bounds meet `region` when it is valid, welded by its
/// points. Its winding is the field's, outward.
ColliderMesh closedMesh(const geometry::SdfShape &shape, const geometry::AxisAlignedBound3d &region) {
    const auto [points, faces] = geometry::splitTriangles(shape.mesh());
    ColliderMesh mesh;
    std::vector<i64> slot(points.size(), -1);
    for (const std::array<u32, 3> &face : faces) {
        if (region.valid()) {
            geometry::AxisAlignedBound3d bound;
            for (const u32 point : face) {
                bound.Union(points[point]);
            }
            if (!bound.boundIntersection(region)) {
                continue;
            }
        }
        std::array<u32, 3> corners{};
        for (usize k = 0; k < 3; ++k) {
            if (slot[face[k]] < 0) {
                slot[face[k]] = static_cast<i64>(mesh.vertices.size());
                mesh.vertices.push_back(points[face[k]]);
            }
            corners[k] = static_cast<u32>(slot[face[k]]);
        }
        mesh.triangles.push_back(corners);
    }
    return mesh;
}

void putPoint(std::vector<f64> &column, usize row, const Eigen::Vector3d &value) {
    column[3 * row] = value.x();
    column[(3 * row) + 1] = value.y();
    column[(3 * row) + 2] = value.z();
}

Eigen::Vector3d pointAt(const std::vector<f64> &column, usize row) {
    return {column[3 * row], column[(3 * row) + 1], column[(3 * row) + 2]};
}

std::pair<u32, u32> edgeKey(u32 a, u32 b) { return {std::min(a, b), std::max(a, b)}; }

} // namespace

Result<ColliderMesh, std::string> colliderMesh(const ColliderShape &shape, const geometry::AxisAlignedBound3d &region) {
    return std::visit(
        [&](const auto &value) -> Result<ColliderMesh, std::string> {
            using Shape = std::decay_t<decltype(value)>;
            if constexpr (std::is_same_v<Shape, geometry::Box3f>) {
                return Ok(boxMesh(value.halfExtent().template cast<f64>()));
            } else if constexpr (std::is_same_v<Shape, geometry::Sphere3f>) {
                return Ok(hullOf(spherePoints(value.radius())));
            } else if constexpr (std::is_same_v<Shape, geometry::Capsule3f>) {
                const f64 radius = value.radius();
                const f64 half = value.length() / 2.0;
                std::vector<Eigen::Vector3d> points;
                for (const Eigen::Vector3d &point : spherePoints(radius)) {
                    points.push_back(point + Eigen::Vector3d(0.0, 0.0, point.z() >= 0.0 ? half : -half));
                }
                appendRing(points, radius, half);
                appendRing(points, radius, -half);
                return Ok(hullOf(points));
            } else if constexpr (std::is_same_v<Shape, geometry::Cylinderf>) {
                std::vector<Eigen::Vector3d> points;
                appendRing(points, value.radius(), value.length() / 2.0);
                appendRing(points, value.radius(), -value.length() / 2.0);
                return Ok(hullOf(points));
            } else if constexpr (std::is_same_v<Shape, geometry::ConvexHullf>) {
                return Ok(convexMesh(value));
            } else if constexpr (std::is_same_v<Shape, geometry::TriangleMeshf> ||
                                 std::is_same_v<Shape, geometry::Heightmapf>) {
                return Ok(surfaceMesh(value, region));
            } else if constexpr (std::is_same_v<Shape, geometry::PlaneSurface3f>) {
                return Err(std::string("a plane meets the deformables as their ground, not as a collider mesh"));
            } else {
                static_assert(std::is_same_v<Shape, geometry::SdfShape>);
                return Ok(closedMesh(value, region));
            }
        },
        shape);
}

Result<ColliderTables, std::string> colliderTables(const std::vector<const ColliderMesh *> &meshes,
                                                   const std::vector<std::vector<u32>> &bodies,
                                                   const ColliderCapacity &capacity) {
    usize v = 0;
    usize t = 0;
    usize nodes = 0;
    for (const ColliderMesh *mesh : meshes) {
        v += mesh->vertices.size();
        t += mesh->triangles.size();
        nodes += mesh->triangles.empty() ? 0 : (2 * mesh->triangles.size()) - 1;
    }
    const auto exceeds = [](usize used, u32 room, const char *what) -> Result<Unit, std::string> {
        if (used > room) {
            return Err(std::to_string(used) + " collider " + what + " exceed the capacity of " + std::to_string(room));
        }
        return Ok(unit);
    };
    for (const auto &[used, room, what] :
         {std::tuple{meshes.size(), capacity.colliders, "colliders"}, std::tuple{v, capacity.vertices, "vertices"},
          std::tuple{t, capacity.triangles, "triangles"}, std::tuple{nodes, capacity.nodes, "tree nodes"},
          std::tuple{bodies.size(), capacity.bodies, "bodies"}}) {
        if (auto fits = exceeds(used, room, what); !fits) {
            return Err(std::move(fits).unwrap_err());
        }
    }

    ColliderTables tables;
    tables.capacity = capacity;
    tables.colliders = static_cast<u32>(meshes.size());
    tables.bodies = static_cast<u32>(bodies.size());
    const auto rows = [](u32 count) { return static_cast<usize>(std::max<u32>(count, 1)); };
    tables.vertices.assign(rows(capacity.vertices) * 3, 0.0);
    tables.triangles.assign(rows(capacity.triangles) * ColliderTables::triangle_fields, 0);
    tables.sides.assign(rows(capacity.triangles) * 9, 0.0);
    tables.bounds.assign(rows(capacity.nodes) * 6, 0.0);
    tables.links.assign(rows(capacity.nodes) * 2, 0);
    tables.roots.assign(rows(capacity.colliders) * 2, 0);

    std::vector<std::array<u32, 3>> corners;
    usize vertex_base = 0;
    usize node_base = 0;
    for (usize c = 0; c < meshes.size(); ++c) {
        const ColliderMesh &mesh = *meshes[c];
        std::vector<f64> boxes;
        std::vector<i32> leaves;
        for (usize k = 0; k < mesh.vertices.size(); ++k) {
            putPoint(tables.vertices, vertex_base + k, mesh.vertices[k]);
        }
        for (const std::array<u32, 3> &triangle : mesh.triangles) {
            std::array<u32, 3> global{};
            Eigen::Vector3d low = Eigen::Vector3d::Constant(std::numeric_limits<f64>::max());
            Eigen::Vector3d high = -low;
            for (usize k = 0; k < 3; ++k) {
                if (triangle[k] >= mesh.vertices.size()) {
                    return Err("collider " + std::to_string(c) + " has a triangle naming a vertex it lacks");
                }
                global[k] = static_cast<u32>(vertex_base + triangle[k]);
                low = low.cwiseMin(mesh.vertices[triangle[k]]);
                high = high.cwiseMax(mesh.vertices[triangle[k]]);
            }
            boxes.insert(boxes.end(), {low.x(), low.y(), low.z(), high.x(), high.y(), high.z()});
            leaves.push_back(static_cast<i32>(corners.size()));
            corners.push_back(global);
        }
        tables.roots[2 * c] = static_cast<i32>(node_base);
        tables.roots[(2 * c) + 1] = static_cast<i32>(node_base);
        if (!leaves.empty()) {
            std::vector<f64> bounds;
            std::vector<i32> links;
            buildStaticTree(boxes, leaves, bounds, links);
            const usize count = (2 * leaves.size()) - 1;
            for (usize node = 0; node < count; ++node) {
                std::copy_n(bounds.begin() + static_cast<std::ptrdiff_t>(6 * node), 6,
                            tables.bounds.begin() + static_cast<std::ptrdiff_t>(6 * (node_base + node)));
                tables.links[2 * (node_base + node)] = links[2 * node] + static_cast<i32>(node_base);
                tables.links[(2 * (node_base + node)) + 1] = links[(2 * node) + 1];
            }
            node_base += count;
            tables.roots[(2 * c) + 1] = static_cast<i32>(node_base);
        }
        vertex_base += mesh.vertices.size();
    }

    // Each edge's rows (triangle, corner) in triangle order, so its first row is its lowest triangle's.
    std::map<std::pair<u32, u32>, std::vector<usize>> edge_rows;
    for (usize row = 0; row < corners.size(); ++row) {
        for (usize k = 0; k < 3; ++k) {
            edge_rows[edgeKey(corners[row][k], corners[row][(k + 1) % 3])].push_back((3 * row) + k);
        }
    }
    std::vector<std::vector<u32>> neighbors(v);
    for (const auto &[key, members] : edge_rows) {
        if (members.size() > 2) {
            return Err(std::string("a collider edge joins more than two triangles"));
        }
        neighbors[key.first].push_back(key.second);
        neighbors[key.second].push_back(key.first);
        const usize first = members.front();
        tables.triangles[((first / 3) * ColliderTables::triangle_fields) + tri_edge_owned + (first % 3)] = 1;
        if (members.size() < 2) {
            continue;
        }
        for (usize side = 0; side < 2; ++side) {
            const usize row = members[side];
            const usize other = members[1 - side] / 3;
            const Eigen::Vector3d a = pointAt(tables.vertices, corners[other][0]);
            const Eigen::Vector3d normal = (pointAt(tables.vertices, corners[other][1]) - a)
                                               .cross(pointAt(tables.vertices, corners[other][2]) - a);
            const u32 start = corners[row / 3][row % 3];
            const u32 end = corners[row / 3][((row % 3) + 1) % 3];
            const u32 third = corners[other][0] + corners[other][1] + corners[other][2] - start - end;
            const Eigen::Vector3d from = pointAt(tables.vertices, start);
            Eigen::Vector3d across = normal.cross(pointAt(tables.vertices, end) - from);
            if (across.dot(pointAt(tables.vertices, third) - from) < 0.0) {
                across = -across;
            }
            across.normalize();
            for (usize k = 0; k < 3; ++k) {
                tables.sides[(9 * (row / 3)) + (3 * (row % 3)) + k] = across[static_cast<Eigen::Index>(k)];
            }
        }
    }
    std::vector<u8> seen(v, 0);
    for (usize row = 0; row < corners.size(); ++row) {
        i32 *fields = tables.triangles.data() + (row * ColliderTables::triangle_fields);
        for (usize k = 0; k < 3; ++k) {
            fields[tri_corners + k] = static_cast<i32>(corners[row][k]);
            if (seen[corners[row][k]] == 0) {
                seen[corners[row][k]] = 1;
                fields[tri_vertex_owned + k] = 1;
            }
        }
    }
    tables.neighbor_offsets.assign(static_cast<usize>(capacity.vertices) + 1, 0);
    for (usize vertex = 0; vertex < v; ++vertex) {
        std::sort(neighbors[vertex].begin(), neighbors[vertex].end());
        tables.neighbor_offsets[vertex + 1] =
            tables.neighbor_offsets[vertex] + static_cast<i32>(neighbors[vertex].size());
        tables.neighbors.insert(tables.neighbors.end(), neighbors[vertex].begin(), neighbors[vertex].end());
    }
    for (usize vertex = v + 1; vertex < tables.neighbor_offsets.size(); ++vertex) {
        tables.neighbor_offsets[vertex] = tables.neighbor_offsets[v];
    }
    if (tables.neighbors.size() > capacity.neighbors) {
        return Err(std::to_string(tables.neighbors.size()) + " collider vertex neighbors exceed the capacity of " +
                   std::to_string(capacity.neighbors));
    }
    tables.neighbors.resize(rows(capacity.neighbors), 0);

    tables.body_offsets.assign(static_cast<usize>(capacity.bodies) + 1, 0);
    std::vector<u8> claimed(meshes.size(), 0);
    for (usize b = 0; b < bodies.size(); ++b) {
        for (const u32 member : bodies[b]) {
            if (member >= meshes.size() || claimed[member] != 0) {
                return Err(
                    std::string("each collider belongs to at most one responding body, and the colliders exist"));
            }
            claimed[member] = 1;
            tables.body_members.push_back(static_cast<i32>(member));
        }
        tables.body_offsets[b + 1] = static_cast<i32>(tables.body_members.size());
    }
    for (usize b = bodies.size() + 1; b < tables.body_offsets.size(); ++b) {
        tables.body_offsets[b] = static_cast<i32>(tables.body_members.size());
    }
    tables.body_members.resize(rows(capacity.colliders), 0);
    return Ok(std::move(tables));
}

Result<Unit, std::string> ColliderTables::validate() const {
    const auto rows = [](u32 count) { return static_cast<usize>(std::max<u32>(count, 1)); };
    if (vertices.size() != rows(capacity.vertices) * 3 ||
        triangles.size() != rows(capacity.triangles) * triangle_fields ||
        sides.size() != rows(capacity.triangles) * 9 || neighbor_offsets.size() != capacity.vertices + 1U ||
        neighbors.size() != rows(capacity.neighbors) || bounds.size() != rows(capacity.nodes) * 6 ||
        links.size() != rows(capacity.nodes) * 2 || roots.size() != rows(capacity.colliders) * 2 ||
        body_offsets.size() != capacity.bodies + 1U || body_members.size() != rows(capacity.colliders) ||
        colliders > capacity.colliders || bodies > capacity.bodies) {
        return Err(std::string("a collider table does not span its capacity"));
    }
    // The live triangles are the live trees' leaves.
    std::vector<usize> leaves;
    for (usize c = 0; c < capacity.colliders; ++c) {
        const i32 start = roots[2 * c];
        const i32 stop = roots[(2 * c) + 1];
        if (c >= colliders && start != stop) {
            return Err("collider slot " + std::to_string(c) + " is past the live ones and has a tree");
        }
        std::vector<std::pair<i32, i32>> stack;
        if (start < stop) {
            stack.emplace_back(start, stop);
        }
        while (!stack.empty()) {
            const auto [node, end] = stack.back();
            stack.pop_back();
            if (node < 0 || static_cast<usize>(end) > rows(capacity.nodes) || links[2 * node] != end) {
                return Err("tree node " + std::to_string(node) + " does not escape to the end of its subtree");
            }
            const i32 leaf = links[(2 * node) + 1];
            if (leaf != -1) {
                if (end != node + 1) {
                    return Err("tree leaf " + std::to_string(node) + " has children");
                }
                leaves.push_back(static_cast<usize>(leaf));
                continue;
            }
            const i32 left = node + 1;
            const i32 right = links[2 * left];
            if (!(left < right && right < end)) {
                return Err("tree node " + std::to_string(node) + " does not split into two subtrees");
            }
            for (const i32 child : {left, right}) {
                for (usize k = 0; k < 3; ++k) {
                    if (bounds[(6 * child) + k] < bounds[(6 * node) + k] ||
                        bounds[(6 * child) + 3 + k] > bounds[(6 * node) + 3 + k]) {
                        return Err("tree node " + std::to_string(node) + " does not hold child " +
                                   std::to_string(child));
                    }
                }
            }
            stack.emplace_back(left, right);
            stack.emplace_back(right, end);
        }
    }
    std::sort(leaves.begin(), leaves.end());
    for (usize k = 0; k < leaves.size(); ++k) {
        if (leaves[k] != k) {
            return Err(std::string("the trees' leaves are not every live triangle once"));
        }
    }
    const usize t = leaves.size();
    usize v = 0;
    std::map<std::pair<u32, u32>, std::vector<usize>> edge_rows;
    for (usize row = 0; row < t; ++row) {
        for (usize k = 0; k < 3; ++k) {
            const i32 a = triangles[(row * triangle_fields) + tri_corners + k];
            const i32 b = triangles[(row * triangle_fields) + tri_corners + ((k + 1) % 3)];
            if (a < 0 || b < 0) {
                return Err("triangle " + std::to_string(row) + " names a negative vertex");
            }
            v = std::max(v, static_cast<usize>(a) + 1);
            edge_rows[edgeKey(static_cast<u32>(a), static_cast<u32>(b))].push_back((3 * row) + k);
        }
    }
    if (v > capacity.vertices) {
        return Err(std::string("a triangle names a vertex past the capacity"));
    }
    std::vector<std::vector<i32>> expected(v);
    for (const auto &[key, members] : edge_rows) {
        if (members.size() > 2) {
            return Err(std::string("a collider edge joins more than two triangles"));
        }
        expected[key.first].push_back(static_cast<i32>(key.second));
        expected[key.second].push_back(static_cast<i32>(key.first));
        for (usize m = 0; m < members.size(); ++m) {
            const usize row = members[m];
            const bool owned = triangles[((row / 3) * triangle_fields) + tri_edge_owned + (row % 3)] != 0;
            if (owned != (m == 0)) {
                return Err("edge " + std::to_string(key.first) + "-" + std::to_string(key.second) +
                           " is not listed by exactly its lowest triangle");
            }
            const Eigen::Vector3d side(sides[(9 * (row / 3)) + (3 * (row % 3))],
                                       sides[(9 * (row / 3)) + (3 * (row % 3)) + 1],
                                       sides[(9 * (row / 3)) + (3 * (row % 3)) + 2]);
            if (members.size() == 1) {
                if (side.squaredNorm() != 0.0) {
                    return Err(std::string("a border edge has a side"));
                }
                continue;
            }
            const Eigen::Vector3d from = pointAt(vertices, key.first);
            const Eigen::Vector3d direction = pointAt(vertices, key.second) - from;
            const usize other = members[1 - m] / 3;
            i32 third = 0;
            for (usize k = 0; k < 3; ++k) {
                third += triangles[(other * triangle_fields) + tri_corners + k];
            }
            third -= static_cast<i32>(key.first + key.second);
            if (std::abs(side.norm() - 1.0) > 1e-9 ||
                std::abs(side.dot(direction)) > 1e-9 * std::max(direction.norm(), 1.0) ||
                side.dot(pointAt(vertices, static_cast<usize>(third)) - from) <= 0.0) {
                return Err("triangle " + std::to_string(row / 3) + "'s side " + std::to_string(row % 3) +
                           " is not unit, across its edge and into the other triangle");
            }
        }
    }
    std::vector<u8> seen(v, 0);
    for (usize row = 0; row < t; ++row) {
        for (usize k = 0; k < 3; ++k) {
            const usize vertex = static_cast<usize>(triangles[(row * triangle_fields) + tri_corners + k]);
            const bool owned = triangles[(row * triangle_fields) + tri_vertex_owned + k] != 0;
            if (owned != (seen[vertex] == 0)) {
                return Err("vertex " + std::to_string(vertex) + " is not listed by exactly its lowest triangle");
            }
            seen[vertex] = 1;
        }
    }
    for (usize vertex = 0; vertex < capacity.vertices + 1U; ++vertex) {
        const usize at = std::min(vertex, v);
        if (vertex > v && neighbor_offsets[vertex] != neighbor_offsets[v]) {
            return Err(std::string("the neighbor offsets past the live vertices are not empty"));
        }
        if (vertex >= v) {
            continue;
        }
        std::sort(expected[at].begin(), expected[at].end());
        const auto first = neighbors.begin() + neighbor_offsets[vertex];
        const auto last = neighbors.begin() + neighbor_offsets[vertex + 1];
        if (!std::equal(first, last, expected[at].begin(), expected[at].end())) {
            return Err("vertex " + std::to_string(vertex) + "'s neighbors are not the vertices sharing an edge");
        }
    }
    std::vector<u8> claimed(colliders, 0);
    if (body_offsets[0] != 0) {
        return Err(std::string("the bodies' members do not start at 0"));
    }
    for (usize b = 0; b < capacity.bodies; ++b) {
        if (body_offsets[b + 1] < body_offsets[b] || (b >= bodies && body_offsets[b + 1] != body_offsets[b])) {
            return Err("body slot " + std::to_string(b) +
                       "'s members are not a range, or it is past the live ones and has some");
        }
        for (i32 m = body_offsets[b]; m < body_offsets[b + 1]; ++m) {
            const i32 member = body_members[static_cast<usize>(m)];
            if (member < 0 || static_cast<u32>(member) >= colliders || claimed[static_cast<usize>(member)] != 0) {
                return Err(
                    std::string("each collider belongs to at most one responding body, and the colliders exist"));
            }
            claimed[static_cast<usize>(member)] = 1;
        }
    }
    return Ok(unit);
}

void pseudoNormals(const std::vector<const ColliderMesh *> &meshes, std::vector<f64> &edges,
                   std::vector<f64> &corners) {
    const auto add = [](std::vector<f64> &values, usize at, const Eigen::Vector3d &value) {
        values[at] += value.x();
        values[at + 1] += value.y();
        values[at + 2] += value.z();
    };
    usize vertex_base = 0;
    usize triangle_base = 0;
    for (const ColliderMesh *mesh : meshes) {
        const usize count = mesh->triangles.size();
        std::vector<Eigen::Vector3d> normals(count);
        std::map<std::pair<u32, u32>, Eigen::Vector3d> sums;
        std::map<std::pair<u32, u32>, u32> shared;
        for (usize t = 0; t < count; ++t) {
            const std::array<u32, 3> &corner = mesh->triangles[t];
            const Eigen::Vector3d &a = mesh->vertices[corner[0]];
            const Eigen::Vector3d normal = (mesh->vertices[corner[1]] - a).cross(mesh->vertices[corner[2]] - a);
            const f64 length = normal.norm();
            normals[t] = length > 0.0 ? Eigen::Vector3d(normal / length) : Eigen::Vector3d::Zero();
            for (usize k = 0; k < 3; ++k) {
                const auto key = std::minmax(corner[k], corner[(k + 1) % 3]);
                auto [sum, added] = sums.try_emplace(key, Eigen::Vector3d::Zero());
                sum->second += normals[t];
                ++shared[key];
            }
        }
        for (usize t = 0; t < count; ++t) {
            const std::array<u32, 3> &corner = mesh->triangles[t];
            for (usize k = 0; k < 3; ++k) {
                const auto key = std::minmax(corner[k], corner[(k + 1) % 3]);
                const Eigen::Vector3d edge = shared.at(key) == 1 ? Eigen::Vector3d(2.0 * normals[t]) : sums.at(key);
                add(edges, (9 * (triangle_base + t)) + (3 * k), edge);
                const Eigen::Vector3d &at = mesh->vertices[corner[k]];
                const Eigen::Vector3d u = mesh->vertices[corner[(k + 1) % 3]] - at;
                const Eigen::Vector3d v = mesh->vertices[corner[(k + 2) % 3]] - at;
                const f64 cosine = u.dot(v) / std::max(u.norm() * v.norm(), 1e-300);
                const f64 angle = std::acos(std::clamp(cosine, -1.0, 1.0));
                add(corners, 3 * (vertex_base + corner[k]), angle * normals[t]);
            }
        }
        vertex_base += mesh->vertices.size();
        triangle_base += count;
    }
}

} // namespace vernon::physics
