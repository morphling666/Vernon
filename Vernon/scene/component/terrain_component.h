#ifndef VERNON_SCENE_TERRAIN_COMPONENT_H
#define VERNON_SCENE_TERRAIN_COMPONENT_H

#include "scene/component/geometry_component.h"

namespace vernon {

/// Draws a terrain patch as a Terrain resource of `MeshRegistry::global()`. The patch's points are relative to
/// `render::terrainPatchOrigin`, so the frame places the patch's origin and the face axes are given in its frame.
class TerrainComponent : public GeometryComponent {
public:
    explicit TerrainComponent(std::string name = "") : GeometryComponent(std::move(name)) {}

    /// Draws `patch` as a new revision of the component's resource, or as a new resource for the first patch.
    Result<Unit, std::string> setPatch(std::shared_ptr<const render::TerrainPatch> patch);
    /// None before the first patch.
    std::shared_ptr<const render::TerrainPatch> patch() const;
};

} // namespace vernon
#endif
