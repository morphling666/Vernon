#ifndef VERNON_SCENE_RENDER_COMPONENTS_H
#define VERNON_SCENE_RENDER_COMPONENTS_H

#include "render/material/asset/material_asset.h"
#include "render/scene/geometry_table.h"
#include "render/scene/mesh_geometry.h"
#include "world/entity.h"
#include "world/transform_hierarchy.h"

#include <Eigen/Core>

#include <map>
#include <memory>
#include <string_view>
#include <vector>

namespace vernon {

using MaterialRef = std::shared_ptr<const render::material::MaterialInstance>;

/// A mesh resource record: the geometry renderers naming the entity draw, as `render::makeGeometry` makes it. Its
/// sections name their material slots, and the mesh's `material_slot_names` name those. Written through `Mesh`
/// (scene/render_records.h).
struct MeshResource {
    render::Geometry geometry;
};

/// A material resource record: the instance renderers naming the entity draw a slot with; never null.
struct MaterialResource {
    MaterialRef instance;
};

/// Draws the mesh record `mesh` where the entity's `WorldFromLocal` places it, with a material record per slot. An
/// unplaced entity, or one whose mesh is no record, draws nothing; a slot without a material record draws the default
/// lit material.
struct MeshRenderer {
    static constexpr std::string_view type_name = "vernon:MeshRenderer";

    world::Entity mesh;
    std::map<u32, world::Entity> materials;
};

/// Draws the entity's renderer once per transform, each relative to the entity's `WorldFromLocal`, instead of once at
/// it; no transforms draw nothing. Every instance shares the renderer's materials and selection.
struct MeshInstances {
    static constexpr std::string_view type_name = "vernon:MeshInstances";

    std::vector<SpaceTransform> transforms;
};

/// Poses the entity's SkinnedMesh renderer: joint i moves the vertices it weights by its world transform times
/// `inverse_binds[i]`, the identity when the list is shorter. Without a skin the mesh shows its bind pose.
struct Skin {
    std::vector<world::Entity> joints;
    std::vector<Eigen::Matrix4d> inverse_binds;
};

/// Poses the entity's DeformedMesh or ParticleMesh renderer: the particles that carry the mesh's points, in the
/// entity's local space.
/// Replaced, not changed in place, so a proxy keeps the pose it drew while comparing it. Without one the mesh does not
/// draw.
struct Deformation {
    std::shared_ptr<const render::DeformedPose> pose;
};

/// Selects the proxies of the entity and of the entities it owns (`world::OwnedBy`), transitively. An entity selected
/// later has a greater `order`.
struct Selected {
    u64 order{0};
};

/// A perspective camera where its entity's `WorldFromLocal` places it, looking down local -Z with local +Y toward the
/// image's top row; the transform's scale is ignored. The viewport supplies the aspect ratio.
struct CameraLens {
    static constexpr std::string_view type_name = "vernon:CameraLens";

    /// Vertical field of view in radians.
    f64 vertical_fov{EIGEN_PI / 4};
    f64 z_near{0.1};
    f64 z_far{1000.0};
};

/// The sun: light of `radiance` from infinitely far away, travelling along its placed entity's local -Z. A frame
/// draws one sun.
struct Sunlight {
    static constexpr std::string_view type_name = "vernon:Sunlight";

    Eigen::Vector3f radiance{Eigen::Vector3f::Ones()};
};

} // namespace vernon

#endif
