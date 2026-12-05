#ifndef VERNON_MODEL_PREFAB_COOK_H
#define VERNON_MODEL_PREFAB_COOK_H

#include "geometry/algorithm/simulation_generators.h"
#include "model/model_cook.h"
#include "physics/physics_assets.h"

#include <filesystem>
#include <functional>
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

/// A collider shape a cook makes from a mesh asset (assets/design.md, "Layer rule"): the convex hull of the mesh's
/// points, or its convex decomposition (`geometry::convexDecompose`), a flat mesh thickened to `min_thickness`, or
/// else to 1 mm or 1% of its size, whichever is more. The shapes are derived data, so a document keeps the recipe.
struct MeshShape {
    enum class Kind : u8 { Hull, Decomposition };
    Kind kind{Kind::Hull};
    asset::AssetId mesh;
    Option<f64> min_thickness;
};

/// A collider as a document gives it: shapes given whole, and shapes a cook makes from meshes.
struct ColliderRecipe {
    struct Shape {
        std::variant<MeshShape, physics::ColliderShape> shape;
        physics::kinematics::JointPose pose;
        Option<asset::AssetId> material;
    };
    std::vector<Shape> shapes;
};

/// The source surface of the mesh asset `mesh`, in its own space.
using MeshSurfaces = std::function<Result<geometry::SurfaceMesh, std::string>(const asset::AssetId &mesh)>;

/// The collider `recipe` cooks to, its mesh shapes made from what `surfaces` gives; each flat mesh it thickens is
/// reported to `warnings` when given.
Result<physics::ColliderAsset, std::string> cookCollider(const ColliderRecipe &recipe, const MeshSurfaces &surfaces,
                                                         std::vector<std::string> *warnings = nullptr);

/// The `{"shapes": [...]}` a document gives `recipe` by; shapes given whole are boxes, spheres, capsules, cylinders
/// and planes, as only those have a document form.
Result<nlohmann::ordered_json, std::string> colliderJson(const ColliderRecipe &recipe);

/// A `*.prefab.json` document, for a prefab no model file describes:
///
/// `{schema_version: 1, type: "prefab", id, skeletons?, animations?, nodes, collisions?, bodies?, actuators?,
/// deformables?, attachments?, continua?, import?}` where `import` records where an import's assets came from and no
/// cook reads it, and
/// - a skeleton is `{skeleton, node?, self_collision?}`, `skeleton` a skeleton asset id and `node` the node its root
///   bones are in; `animations` are animation asset ids;
/// - a bone is named by the bone's name at a place's bone key with `skeleton?`, an index into `skeletons`, its first
///   when absent;
/// - a primitive is `{"box": {size}}`, `{"sphere": {radius}}` or `{"capsule": {length, radius}}`, `length` the
///   segment between the hemispheres' centers;
/// - a node is `{name, parent? | bone?, renderers?}` with a transform's keys (`document::parseTransform`), `parent`
///   an earlier node; a node is referred to by its name, or by its index where its name is empty or shared; a renderer
///   is `{name, mesh, materials?, skeleton?}`, `mesh` an id or a primitive, with materials by slot (`{"0": id}`) and
///   `skeleton` the index of the skeleton posing a skinned mesh;
/// - a collision is `{name, node | bone, collider, groups?, mask?}`, `collider` an id or `{"shapes": [shape, ...]}`, a
///   shape one of a primitive's keys, `{"cylinder": {length, radius}}`, `{"plane": {}}`, `{"convex_hull": {mesh}}`
///   or `{"convex_decomposition": {mesh, min_thickness?}}` (`MeshShape`), with `translation?`, `rotation?` and
///   `material?` (a physics material id); a body is `{node | bone, body? | inertia?}`, `inertia` a body's explicit
///   mass `{mass, center?, rotational}`, `rotational` a 3x3 matrix by rows about `center`;
/// - an actuator is `{name, joint, skeleton?, motor, gear?, control_range?}`, driving the joint of that name;
/// - a deformable is `{name, node, material, mesh, mass?, drag?, self_contact?, surface?}`, its `mesh` one of
///   `{"triangles" | "tets" | "polyline": id}`, `{"grid": {size, cells, origin?, axes?, strips?, gap?}}` (axes named
///   "x", "y" or "z"), `{"box": {size, cells, origin?}}`, `{"line": {from, to, segments}}` or
///   `{"tetrahedralize": {mesh, cell}}`, and `surface` `{materials?, radius?}`;
/// - an attachment is `{name, deformable, low, high, to? | to_bone?, stiffness?}`, `to` a node's name;
/// - a continuum is `{name, node, material, velocity?}` with a primitive's one key, the region its points fill.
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
    std::map<usize, ColliderRecipe> colliders;
    /// The bodies given by their inertia, by body index.
    std::map<usize, physics::BodyAsset> bodies;

    static Result<PrefabDocument, std::string> parse(const nlohmann::json &json);
    static Result<PrefabDocument, std::string> read(const std::filesystem::path &path);
};

/// The `*.prefab.json` document `PrefabDocument::parse` reads `prefab` back from as `id`. Deformables name their
/// meshes by id, and what a cook derives for them (their derivations and generated meshes) is left out. Nodes are
/// referred to by name where no other node shares it, and by index otherwise.
/// What a document gives in place of the ids `prefab` names: colliders and bodies by the asset ids they replace.
struct PrefabInlines {
    std::map<std::string, ColliderRecipe> colliders;
    std::map<std::string, physics::BodyAsset> bodies;
};

Result<nlohmann::ordered_json, std::string> prefabJson(const asset::AssetId &id, const PrefabAsset &prefab,
                                                       const PrefabInlines &inlines = {});

/// Writes `document`'s prefab as `<id>.cooked.vprefab`, a primitive renderer's mesh as `<id>/meshes/<renderer>` and a
/// collider given by its shapes as `<id>/colliders/<collision>`, a body given by its inertia as `<id>/bodies/<n>`. Per
/// deformable it writes a generated simulation mesh as `<id>/meshes/<name>`, the surface renderer of a node without
/// renderers as `<id>/meshes/<name>_surface`, and the derivation with an embedding of each of the node's renderers
/// (`physics::DerivedDeformableAsset`) as
/// `<id>/derived/<name>`. Assets the document names by id load through the `AssetService`, so they must be served by
/// its mounts rather than cooked in the same run, and a change to them is not seen until the document's cook reruns.
Result<Unit, std::string> cookPrefab(const PrefabDocument &document, CookWriter &writer);

/// `*.prefab.json` documents, cooked by `cookPrefab`.
CookKind prefabCookKind();

} // namespace vernon

#endif
