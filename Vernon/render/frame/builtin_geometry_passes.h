#ifndef VERNON_RENDER_BUILTIN_GEOMETRY_PASSES_H
#define VERNON_RENDER_BUILTIN_GEOMETRY_PASSES_H

#include "render/frame/geometry_kind_passes.h"

namespace vernon::render::detail {

// The registry makes these when it is first used, before any lookup, so the built-ins are always registered.
std::unique_ptr<const GeometryKindPasses> makeStaticMeshPasses();
std::unique_ptr<const GeometryKindPasses> makeSkinnedMeshPasses();
std::unique_ptr<const GeometryKindPasses> makeDeformedMeshPasses();
std::unique_ptr<const GeometryKindPasses> makeParticleMeshPasses();
std::unique_ptr<const GeometryKindPasses> makeTerrainPasses();

} // namespace vernon::render::detail

#endif
