#ifndef VERNON_PHYSICS_DEFORMABLE_COLLIDERS_H
#define VERNON_PHYSICS_DEFORMABLE_COLLIDERS_H

#include "geometry/common/bound.hpp"
#include "physics/physics_components.h"
#include "utils/result.hpp"
#include "utils/types.h"

#include <Eigen/Eigen>

#include <array>
#include <string>
#include <vector>

namespace vernon::physics {

/// A collider as the deformables' contact sees it (deformable_contact.py `ColliderMesh`): its vertices in its shape's
/// frame and its outward-wound triangles, every edge joining at most two.
struct ColliderMesh {
    std::vector<Eigen::Vector3d> vertices;
    std::vector<std::array<u32, 3>> triangles;
};

/// The rounded primitives' polyhedra have their vertices on the surface, so their faces lie inside it by at most
/// this share of the radius.
inline constexpr f64 rounded_sag = 0.02;

/// `shape`'s contact mesh in its own frame. A box is its 12 triangles; a sphere, capsule or cylinder the hull of
/// points on its surface whose faces lie inside it by at most `rounded_sag` of its radius; a hull its facets fanned.
/// A triangle mesh or heightmap keeps the triangles whose bounds meet `region`, a box in the shape's frame, welded
/// by their vertices. A plane has none, since the deformables meet it as their ground, and neither has a signed
/// distance shape.
Result<ColliderMesh, std::string> colliderMesh(const ColliderShape &shape,
                                               const geometry::AxisAlignedBound3d &region = {});

/// The most colliders, collider vertices and triangles, tree nodes, vertex neighbor entries and responding bodies a
/// cooked deformable's tables hold (vbd.py `ColliderCapacity`).
struct ColliderCapacity {
    u32 colliders{};
    u32 vertices{};
    u32 triangles{};
    u32 nodes{};
    u32 neighbors{};
    u32 bodies{};
};

/// The collider tables a cooked deformable's substep reads (vbd.py `collider_tables`), padded to a capacity: per
/// collider vertex its position, per triangle its corners, whether it lists each edge and each corner (the lowest
/// triangle touching one does) and per edge the unit direction in the other triangle's plane into it, a CSR of each
/// vertex's neighbors, and per collider a tree over its triangles (`buildStaticTree`) whose leaves are triangle rows.
/// A collider slot past the live ones has an empty root, which the substep skips. `body_offsets` and `body_members`
/// are a CSR of each responding body's colliders.
struct ColliderTables {
    static constexpr usize triangle_fields = 9;

    ColliderCapacity capacity;
    u32 colliders{};
    u32 bodies{};
    std::vector<f64> vertices;
    std::vector<i32> triangles;
    std::vector<f64> sides;
    std::vector<i32> neighbor_offsets;
    std::vector<i32> neighbors;
    std::vector<f64> bounds;
    std::vector<i32> links;
    std::vector<i32> roots;
    std::vector<i32> body_offsets;
    std::vector<i32> body_members;

    /// Every column spans its capacity; every edge and vertex is listed once, by the lowest triangle touching it;
    /// sides are unit, across their edges and into the other triangle; the neighbors are the vertices sharing an edge;
    /// each live collider's tree holds its triangles once under boxes holding their children, and the padding is
    /// empty; the bodies' members are live colliders, each in at most one body.
    Result<Unit, std::string> validate() const;
};

/// The tables of `meshes` in order, and of `bodies`, each the indices of one responding body's meshes, within
/// `capacity`.
Result<ColliderTables, std::string> colliderTables(const std::vector<const ColliderMesh *> &meshes,
                                                   const std::vector<std::vector<u32>> &bodies,
                                                   const ColliderCapacity &capacity);

} // namespace vernon::physics

#endif
