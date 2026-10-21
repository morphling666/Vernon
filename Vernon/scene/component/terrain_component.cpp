#include "scene/component/terrain_component.h"

namespace vernon {

Result<Unit, std::string> TerrainComponent::setPatch(std::shared_ptr<const render::TerrainPatch> patch) {
    render::GeometryDesc desc;
    desc.kind = render::GeometryKind::Terrain;
    desc.terrain = std::move(patch);
    if (mesh().valid()) {
        auto set = MeshRegistry::global().set(mesh(), desc);
        if (!set) {
            return Err("terrain component '" + name() + "': " + set.unwrap_err());
        }
        redraw();
        return Ok(unit);
    }
    auto added = MeshRegistry::global().add(desc);
    if (!added) {
        return Err("terrain component '" + name() + "': " + added.unwrap_err());
    }
    draw(std::move(added).unwrap());
    return Ok(unit);
}

std::shared_ptr<const render::TerrainPatch> TerrainComponent::patch() const {
    if (const ConstOptionRef<MeshRow> row = mesh().row()) {
        return row->get().value.terrain;
    }
    return nullptr;
}

} // namespace vernon
