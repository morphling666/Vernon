#ifndef VERNON_SCENE_MESH_BUILD_H
#define VERNON_SCENE_MESH_BUILD_H

#include "geometry/common/mesh_embedding.hpp"
#include "geometry/surface_mesh/mesh_operator.h"
#include "render/scene/geometry_table.h"

namespace vernon {

/// What a mesh lacking its own attributes gets: corner normals smooth across edges whose faces are at most
/// `crease_angle` radians apart, uv0 from `UnwrapUVs`, and tangents.
geometry::MeshOperatorRegistry meshOperators(f32 crease_angle);

/// `meshOperators` with a 60 degree crease angle.
const geometry::MeshOperatorRegistry &defaultMeshOperators();

/// `mesh` as geometry, after `operators` produce what its geometry kind requires (corner normals, uv0 and tangents).
/// A mesh with joint indices and weights is a SkinnedMesh, whose weights are renormalized because importers quantize
/// them. The mesh is taken by value so that a document the caller keeps editing never holds derived attributes its
/// edits would make stale.
Result<render::GeometryDesc, std::string> buildMesh(geometry::SurfaceMesh mesh,
                                                    const geometry::MeshOperatorRegistry &operators,
                                                    render::GeometryUsage usage = render::GeometryUsage::Static);

/// `mesh` built with `defaultMeshOperators()` into the geometry a mesh record holds (`Mesh::spawn`).
Result<render::Geometry, std::string> buildGeometry(geometry::SurfaceMesh mesh,
                                                    render::GeometryUsage usage = render::GeometryUsage::Static);

/// `mesh`, in its rest pose, built with `defaultMeshOperators()` into a DeformedMesh whose points `embedding` carries.
Result<render::Geometry, std::string> buildDeformedGeometry(geometry::SurfaceMesh mesh,
                                                            geometry::MeshEmbedding embedding);

/// `mesh`, its points' positions their offsets from their particles, built with `defaultMeshOperators()` into a
/// ParticleMesh whose point i follows particle `owners[i]` of `particles`.
Result<render::Geometry, std::string> buildParticleGeometry(geometry::SurfaceMesh mesh, std::vector<u32> owners,
                                                            u32 particles);

} // namespace vernon

#endif
