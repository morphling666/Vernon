#ifndef VERNON_RENDER_BUILTIN_GEOMETRY_KINDS_H
#define VERNON_RENDER_BUILTIN_GEOMETRY_KINDS_H

#include "render/scene/geometry_kind.h"

namespace vernon::render::detail {

// The registry makes these when it is first used, before any lookup, so the built-ins are always registered.
std::unique_ptr<const GeometryKind> makeStaticMeshKind();
std::unique_ptr<const GeometryKind> makeSkinnedMeshKind();
std::unique_ptr<const GeometryKind> makeDeformedMeshKind();
std::unique_ptr<const GeometryKind> makeParticleMeshKind();
std::unique_ptr<const GeometryKind> makeTerrainKind();

} // namespace vernon::render::detail

#endif
