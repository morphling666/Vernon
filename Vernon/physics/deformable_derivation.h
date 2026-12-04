#ifndef VERNON_PHYSICS_DEFORMABLE_DERIVATION_H
#define VERNON_PHYSICS_DEFORMABLE_DERIVATION_H

#include "asset/artifact.h"
#include "geometry/algorithm/simulation_generators.h"
#include "geometry/common/bound.hpp"
#include "geometry/common/mesh_embedding.hpp"
#include "geometry/common/polyline.hpp"
#include "geometry/volume_mesh/tet_mesh.h"
#include "utils/result.hpp"
#include "utils/types.h"

#include <Eigen/Eigen>

#include <array>
#include <string>
#include <vector>

namespace vernon::physics {

/// \brief The element kinds of block descent, in the order the solver's tables list them.
enum class ElementKind : u8 { Springs, Triangles, Hinges, Tets, Rods };
inline constexpr usize element_kinds = 5;
inline constexpr std::array<u32, element_kinds> element_corners = {2, 3, 4, 4, 3};

/// \brief Each particle's (element, corner) entries of one element kind, in element order: particle i's are
/// `entries[offsets[i]:offsets[i + 1]]`.
struct VertexAdjacency {
    std::vector<u32> offsets;
    std::vector<std::array<u32, 2>> entries;
};

struct DeformableDerivation;

/// \brief The self-contact tables of a manifold surface (`self_contact.py`). A face row is (two-sided, its edges' rows
/// with edge k joining corners k and k + 1, whether it lists each edge, whether it lists each corner): each edge and
/// vertex is listed by its lowest face. An edge's thirds are its faces' other corners in face order, -1 past a border.
/// `neighbors` are each vertex's surface neighbors, a CSR over the particles. The tree is a depth-first SAH tree over
/// the faces (`buildStaticTree`, leaves the face indices) whose node i's first child is i + 1, `tree_links[i]` the node
/// after its subtree and its face or -1; `tree_heights[i]` is the node's height over its deepest leaf, so a refit of
/// each height in turn finds its children's boxes done.
struct SelfContactTables {
    static constexpr usize face_fields = 10;
    std::vector<std::array<i32, face_fields>> faces;
    std::vector<std::array<i32, 2>> edge_thirds;
    std::vector<u32> neighbor_offsets;
    std::vector<u32> neighbors;
    std::vector<std::array<i32, 2>> tree_links;
    std::vector<u32> tree_heights;
};

/// \brief The surface that collides: `faces` are the cloth triangles, then the tet faces of one tet only in ascending
/// order of their sorted corners, wound as their tet has them; `edges` are the faces' edges and the rod segments, each
/// once with ascending ends, in ascending order. `adjacency` lists each particle's (face, corner) and (edge, corner)
/// entries. A manifold surface, every edge of at most two faces, also has its self-contact tables.
struct DeformableSurface {
    std::vector<std::array<u32, 3>> faces;
    std::vector<std::array<u32, 2>> edges;
    std::array<VertexAdjacency, 2> adjacency;
    Option<SelfContactTables> self_contact;

    /// \brief the faces start with `d`'s triangles and name its edges, every segment is an edge, the adjacency lists
    /// every corner once, and the self-contact tables list each edge and vertex once and hold one tree over the faces
    Result<Unit, std::string> validate(const DeformableDerivation &d) const;
};

/// \brief What block descent derives from a deformable's simulation mesh, independent of its material: the elements,
/// the vertex coloring, each vertex's elements and the colliding surface (world.md 3). Rest data that depends on the
/// material is computed when the deformable spawns.
///
/// A hinge (x0, x1, x2, x3) is an edge two triangles share: face 0 (x0, x1, x2) winds it from x0 to x1 and x3 is the
/// other face's opposite vertex; `hinge_faces` are the two triangles' indices. A rod triple is (previous, middle,
/// next) along a strand; `segments` are the strands' segments, which also are springs and collide as edges. Colors
/// make every two vertices of one element differ, so a color's vertices step independently; `color_vertices` lists the
/// particles color by color, color c at `color_offsets[c]:color_offsets[c + 1]`.
struct DeformableDerivation {
    u32 particles{};
    std::vector<std::array<u32, 2>> springs;
    std::vector<std::array<u32, 3>> triangles;
    std::vector<std::array<u32, 4>> hinges;
    std::vector<std::array<u32, 2>> hinge_faces;
    std::vector<std::array<u32, 4>> tets;
    std::vector<std::array<u32, 3>> rods;
    std::vector<std::array<u32, 2>> segments;
    std::array<VertexAdjacency, element_kinds> adjacency;
    std::vector<u32> colors;
    std::vector<u32> color_vertices;
    std::vector<u32> color_offsets;
    DeformableSurface surface;

    usize colorCount() const { return color_offsets.empty() ? 0 : color_offsets.size() - 1; }
    /// \brief kind's elements' corners flattened, element by element
    std::vector<u32> corners(ElementKind kind) const;

    /// \brief elements name particles, the coloring is proper over every element, each adjacency lists every corner
    /// of its kind once at its own vertex, the color lists are the particles sorted stably by color, and the surface is
    /// the elements' with its tables consistent (`SelfContactTables`)
    Result<Unit, std::string> validate() const;
};

/// \brief A cloth's derivation: its triangles, with hinges over the edges two of them share. Fails on a triangle
/// degenerate at `positions`, an edge more than two triangles share, or two triangles winding a shared edge alike.
Result<DeformableDerivation, std::string> deriveCloth(const std::vector<Eigen::Vector3d> &positions,
                                                      const std::vector<std::array<u32, 3>> &triangles);
/// \brief A soft solid's derivation: its tets.
Result<DeformableDerivation, std::string> deriveSolid(const geometry::TetMesh &mesh);
/// \brief A rod's derivation: per strand a spring and segment per segment and a triple per interior point.
Result<DeformableDerivation, std::string> deriveRod(const geometry::Polyline &line);

/// \brief The points inside any of `boxes`, ascending. Each box is widened around a point by 1e-6 times the larger of 1
/// and the point's largest coordinate, so a flat box authored in f64 holds the mesh's f32-stored points on it.
std::vector<u32> pointsInBoxes(const std::vector<Eigen::Vector3d> &points,
                               const std::vector<geometry::AxisAlignedBound3d> &boxes);

/// \brief How a deformable's particles carry the points of a render surface at rest (`geometry::MeshEmbedding`), with
/// each point's ring of neighbors for its normal. A render point within a millionth of the particles' extent of a
/// particle follows it alone. Any other point of a cloth follows the nearest point of the nearest triangle by its
/// barycentric weights, its offset from there unturned; of a solid, its enclosing tet (`TetMesh::enclosing`); of a
/// rod, the end of its nearest segment whose normal plane (across the tangent from the point before it to the one
/// after) lies nearer, its offset turning with that tangent.
///
/// A ring (a, b, c, d) about a point names the neighbors lying nearest its +u, +v, -u and -v directions in its
/// tangent plane, or the point itself where none lies within 67.5 degrees of that way; equally near neighbors give
/// the highest index. The directions are the uv's u projected into the plane of the point's area-weighted normal and
/// that normal crossed with it, so cross(p_a - p_c, p_b - p_d) is the normal at rest.
Result<geometry::MeshEmbedding, std::string> embedOnSheet(const std::vector<Eigen::Vector3d> &particles,
                                                          const std::vector<std::array<u32, 3>> &triangles,
                                                          const geometry::UvSurface &render);
Result<geometry::MeshEmbedding, std::string> embedInSolid(const geometry::TetMesh &mesh,
                                                          const geometry::UvSurface &render);
Result<geometry::MeshEmbedding, std::string> embedOnRod(const geometry::Polyline &line,
                                                        const geometry::UvSurface &render);

/// \brief A prefab deformable's derived data (world.md 3), cooked as `.cooked.vderived` beside its meshes: the
/// derivation of its simulation mesh, the mesh's points at rest in its node's space, one per particle, which the
/// physics System spawns it from without reading the mesh asset, and the embedding of each renderer at its node, in
/// renderer order. The artifact's version is the derivation's, so a change to any rule above re-derives every
/// deformable without re-cooking a mesh.
struct DerivedDeformableAsset {
    DeformableDerivation derivation;
    std::vector<Eigen::Vector3d> rest;
    std::vector<geometry::MeshEmbedding> embeddings;

    /// \brief the derivation is valid, the rest points are finite and one per particle, and every embedding is valid
    /// over the derivation's particles
    Result<Unit, std::string> validate() const;
};

inline constexpr u16 deformable_derivation_version = 3;

Result<Unit, std::string> encode(BinarySerializer &out, const DerivedDeformableAsset &derived);
void decode(ArtifactDecoder &in, DerivedDeformableAsset &derived);

} // namespace vernon::physics

namespace vernon {

template <> struct ArtifactType<physics::DerivedDeformableAsset> {
    static constexpr std::string_view extension = ".cooked.vderived";
    static constexpr u32 magic = 0x56524456; // "VDRV"
    static constexpr u16 version = physics::deformable_derivation_version;
};

} // namespace vernon

#endif
