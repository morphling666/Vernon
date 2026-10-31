#ifndef VERNON_SCENE_PROCEDURAL_MESH_H
#define VERNON_SCENE_PROCEDURAL_MESH_H

#include "geometry/surface_mesh/surface_mesh.h"
#include "scene/render_records.h"
#include "utils/types.h"

#include <string>
#include <string_view>
#include <vector>

namespace vernon {

/// A generator of geometry/surface_mesh/shapes.h.
enum class MeshShape : u32 { Plane, Box, Sphere, Cylinder, Cone, Capsule, Torus, Arrow, DoubleArrow };

/// What a mesh record's geometry is generated from, so a scene file can save the record and loading builds the
/// geometry again (`buildProceduralMeshes`). Setting it does not rebuild the geometry.
struct ProceduralMesh {
    static constexpr std::string_view type_name = "vernon:ProceduralMesh";

    MeshShape shape{MeshShape::Box};
    /// The generator's sizes in the order it takes them, each finite and positive: a plane's width and depth, a box's
    /// size, a sphere's radius, a cylinder's or capsule's length and radius, a cone's radius and height, a torus's
    /// inner and outer radius, and an arrow's shaft length, shaft radius, head length and head radius. Segment counts
    /// are the generators' defaults.
    std::vector<f32> parameters;
};

/// `shape` with its generator's default sizes.
ProceduralMesh proceduralMesh(MeshShape shape);

/// The surface `mesh` generates, or why its parameters do not fit its shape.
Result<geometry::SurfaceMesh, std::string> generate(const ProceduralMesh &mesh);

/// A mesh record named `name` of the geometry `mesh` generates, keeping `mesh`, owned by `owner` when one is given.
Result<Mesh, std::string> spawnProceduralMesh(world::World &world, std::string name, world::Entity owner,
                                              const ProceduralMesh &mesh);

/// Gives each record with a `ProceduralMesh` and no geometry the geometry it generates, as after loading a scene; a
/// failure names the record by id. Records built before a failing one keep their geometry.
Result<Unit, std::string> buildProceduralMeshes(world::World &world);

} // namespace vernon

#endif