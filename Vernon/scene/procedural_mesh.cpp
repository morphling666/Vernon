#include "scene/procedural_mesh.h"

#include "geometry/surface_mesh/shapes.h"
#include "scene/mesh_build.h"
#include "utils/format.hpp"

#include <cmath>

namespace vernon {
namespace {

usize parameterCount(MeshShape shape) {
    switch (shape) {
    case MeshShape::Sphere:
        return 1;
    case MeshShape::Plane:
    case MeshShape::Cylinder:
    case MeshShape::Cone:
    case MeshShape::Capsule:
    case MeshShape::Torus:
        return 2;
    case MeshShape::Box:
        return 3;
    case MeshShape::Arrow:
    case MeshShape::DoubleArrow:
        return 4;
    }
    return 0;
}

} // namespace

ProceduralMesh proceduralMesh(MeshShape shape) {
    switch (shape) {
    case MeshShape::Plane:
        return {shape, {1.0F, 1.0F}};
    case MeshShape::Box:
        return {shape, {1.0F, 1.0F, 1.0F}};
    case MeshShape::Sphere:
        return {shape, {0.5F}};
    case MeshShape::Cylinder:
        return {shape, {1.0F, 0.2F}};
    case MeshShape::Cone:
        return {shape, {2.0F, 1.0F}};
    case MeshShape::Capsule:
        return {shape, {1.0F, 0.2F}};
    case MeshShape::Torus:
        return {shape, {0.4F, 0.5F}};
    case MeshShape::Arrow:
    case MeshShape::DoubleArrow:
        return {shape, {0.6F, 0.01F, 0.2F, 0.04F}};
    }
    return {shape, {}};
}

Result<geometry::SurfaceMesh, std::string> generate(const ProceduralMesh &mesh) {
    const std::vector<f32> &p = mesh.parameters;
    const usize count = parameterCount(mesh.shape);
    if (count == 0) {
        return Err(utils::format("{} is no mesh shape", static_cast<u32>(mesh.shape)));
    }
    if (p.size() != count) {
        return Err(utils::format("the shape takes {} parameter{}, not {}", count, count == 1 ? "" : "s", p.size()));
    }
    for (usize index = 0; index < p.size(); ++index) {
        if (!std::isfinite(p[index]) || p[index] <= 0.0F) {
            return Err(utils::format("parameter {} is not finite and positive", index));
        }
    }
    switch (mesh.shape) {
    case MeshShape::Plane:
        return Ok(geometry::planeMesh(p[0], p[1]));
    case MeshShape::Box:
        return Ok(geometry::boxMesh(Eigen::Vector3f(p[0], p[1], p[2])));
    case MeshShape::Sphere:
        return Ok(geometry::sphereMesh(p[0]));
    case MeshShape::Cylinder:
        return Ok(geometry::cylinderMesh(p[0], p[1]));
    case MeshShape::Cone:
        return Ok(geometry::coneMesh(p[0], p[1]));
    case MeshShape::Capsule:
        return Ok(geometry::capsuleMesh(p[0], p[1]));
    case MeshShape::Torus:
        if (p[0] >= p[1]) {
            return Err(std::string("the inner radius is not below the outer radius"));
        }
        return Ok(geometry::torusMesh(p[0], p[1]));
    case MeshShape::Arrow:
        return Ok(geometry::arrowMesh(p[0], p[1], p[2], p[3]));
    case MeshShape::DoubleArrow:
        return Ok(geometry::doubleArrowMesh(p[0], p[1], p[2], p[3]));
    }
    return Err(utils::format("{} is no mesh shape", static_cast<u32>(mesh.shape)));
}

Result<Mesh, std::string> spawnProceduralMesh(world::World &world, std::string name, world::Entity owner,
                                              const ProceduralMesh &mesh) {
    auto surface = generate(mesh);
    if (!surface) {
        return Err(std::move(surface).unwrap_err());
    }
    auto geometry = buildGeometry(std::move(surface).unwrap());
    if (!geometry) {
        return Err(std::move(geometry).unwrap_err());
    }
    auto record = Mesh::spawn(world, std::move(name), owner, std::move(geometry).unwrap());
    if (!record) {
        return record;
    }
    world.set(record.unwrap().entity(), mesh).expect("a new record is alive");
    return record;
}

Result<Unit, std::string> buildProceduralMeshes(world::World &world) {
    std::vector<std::pair<world::Entity, ProceduralMesh>> unbuilt;
    world.each<ProceduralMesh>([&](world::Entity entity, const ProceduralMesh &mesh) {
        if (!world.has<MeshResource>(entity)) {
            unbuilt.emplace_back(entity, mesh);
        }
    });
    for (const auto &[entity, mesh] : unbuilt) {
        auto geometry =
            generate(mesh).and_then([](geometry::SurfaceMesh surface) { return buildGeometry(std::move(surface)); });
        if (!geometry) {
            return Err(utils::format("entity {}: {}: {}", *world.id(entity), ProceduralMesh::type_name,
                                     geometry.unwrap_err()));
        }
        world.set(entity, MeshResource{std::move(geometry).unwrap()}).expect("a visited record is alive");
    }
    return Ok(unit);
}

} // namespace vernon