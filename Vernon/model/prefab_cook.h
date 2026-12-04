#ifndef VERNON_MODEL_PREFAB_COOK_H
#define VERNON_MODEL_PREFAB_COOK_H

#include "geometry/algorithm/simulation_generators.h"
#include "model/model_cook.h"
#include "physics/physics_assets.h"

#include <filesystem>
#include <map>
#include <string>
#include <string_view>
#include <utility>
#include <variant>
#include <vector>

namespace vernon {

inline constexpr std::string_view prefab_manifest_suffix = ".prefab.json";

/// A box of `cells` cubes split into tets (`geometry::boxTets`).
struct BoxCells {
    Eigen::Vector3d size{Eigen::Vector3d::Ones()};
    std::array<u32, 3> cells{1, 1, 1};
    Eigen::Vector3d origin{Eigen::Vector3d::Zero()};
};

/// One strand of equal segments (`geometry::linePolyline`).
struct LineSegments {
    Eigen::Vector3d from{Eigen::Vector3d::Zero()};
    Eigen::Vector3d to{Eigen::Vector3d::UnitX()};
    u32 segments{1};
};

/// A closed triangle mesh asset carved out of a BCC lattice of `cell` (`geometry::tetrahedralize`), its points the
/// anchors.
struct TetrahedralizedMesh {
    asset::AssetId mesh;
    f64 cell{};
};

/// A deformable's simulation mesh as the cook expands it: an asset of the entry's kind, or a generator.
using SimulationSource = std::variant<asset::AssetId, geometry::SheetGrid, BoxCells, LineSegments, TetrahedralizedMesh>;

/// The renderer the cook gives a deformable whose node has none, drawn from its simulation mesh: a cloth's sheet
/// two-sided, a solid's boundary surface, or a rod's tube of `radius`.
struct DeformableSurface {
    std::map<u32, asset::AssetId> materials;
    Option<f64> radius;
};

/// A shape a renderer draws or a collider holds, centered on the origin of its space; a capsule runs along z, as a
/// collider's does.
using Primitive = std::variant<geometry::Box3f, geometry::Sphere3f, geometry::Capsule3f>;

/// A `*.prefab.json` document, for a prefab no model file describes:
///
/// `{schema_version: 1, type: "prefab", id, nodes, collisions?, bodies?, deformables?, attachments?, continua?}` where
/// - a primitive is `{"box": {size}}`, `{"sphere": {radius}}` or `{"capsule": {length, radius}}`, `length` the
///   segment between the hemispheres' centers;
/// - a node is `{name, parent?, translation?, rotation?, renderers?}`, `parent` an earlier node's name and `rotation`
///   a quaternion `[w, x, y, z]`; a renderer is `{name, mesh, materials?}`, `mesh` an id or a primitive, with
///   materials by slot (`{"0": id}`);
/// - a collision is `{name, node, collider}`, `collider` an id or `{"shapes": [shape, ...]}`, a shape a primitive's
///   one key with `translation?`, `rotation?` and `material?` (a physics material id); a body is `{node, body?}`;
/// - a deformable is `{name, node, material, mesh, mass?, drag?, self_contact?, surface?}`, its `mesh` one of
///   `{"triangles" | "tets" | "polyline": id}`, `{"grid": {size, cells, origin?, axes?, strips?, gap?}}` (axes named
///   "x", "y" or "z"), `{"box": {size, cells, origin?}}`, `{"line": {from, to, segments}}` or
///   `{"tetrahedralize": {mesh, cell}}`, and `surface` `{materials?, radius?}`;
/// - an attachment is `{name, deformable, low, high, to?, stiffness?}`, `to` a node's name;
/// - a continuum is `{name, node, material, velocity?}` with a primitive's one key, the region its points fill.
///
/// Places are nodes; skeletons come from model files.
struct PrefabDocument {
    asset::AssetId id;
    /// Its deformables' `mesh` (where generated) and `derived`, and the meshes and colliders below, are empty until
    /// cooked.
    PrefabAsset prefab;
    /// Per deformable.
    std::vector<SimulationSource> sources;
    std::vector<DeformableSurface> surfaces;
    /// The renderers drawing a primitive, by node and renderer index.
    std::map<std::pair<usize, usize>, Primitive> primitives;
    /// The colliders given by their shapes, by collision index.
    std::map<usize, physics::ColliderAsset> colliders;

    static Result<PrefabDocument, std::string> parse(const nlohmann::json &json);
    static Result<PrefabDocument, std::string> read(const std::filesystem::path &path);
};

/// Writes `document`'s prefab as `<id>.cooked.vprefab`, a primitive renderer's mesh as `<id>/meshes/<renderer>` and a
/// collider given by its shapes as `<id>/colliders/<collision>`. Per deformable it writes a generated simulation
/// mesh as `<id>/meshes/<name>`, the surface renderer of a node without renderers as `<id>/meshes/<name>_surface`,
/// and the derivation with an embedding of each of the node's renderers (`physics::DerivedDeformableAsset`) as
/// `<id>/derived/<name>`. Assets the document names by id load through the `AssetService`, so they must be served by
/// its mounts rather than cooked in the same run, and a change to them is not seen until the document's cook reruns.
Result<Unit, std::string> cookPrefab(const PrefabDocument &document, CookWriter &writer);

/// `*.prefab.json` documents, cooked by `cookPrefab`.
CookKind prefabCookKind();

} // namespace vernon

#endif
