#include "scene/component/mesh_component.h"

#include "scene/mesh_build.h"

#include <algorithm>

namespace vernon {

void MeshComponent::setMesh(MeshHandle mesh) {
    document_.reset();
    draw(std::move(mesh));
}

Result<Unit, std::string> MeshComponent::build(geometry::SurfaceMesh mesh, MeshDocument document,
                                               render::GeometryUsage usage) {
    const bool keep = document == MeshDocument::Keep;
    auto desc = keep ? buildMesh(mesh, defaultMeshOperators(), usage)
                     : buildMesh(std::move(mesh), defaultMeshOperators(), usage);
    if (!desc) {
        return Err("mesh component '" + name() + "': " + desc.unwrap_err());
    }
    auto added = MeshRegistry::global().add(desc.unwrap());
    if (!added) {
        return Err("mesh component '" + name() + "': " + added.unwrap_err());
    }
    document_.reset();
    if (keep) {
        document_ = std::move(mesh);
    }
    draw(std::move(added).unwrap());
    return Ok(unit);
}

Result<Unit, std::string>
MeshComponent::edit(const std::function<Result<Unit, std::string>(geometry::SurfaceMesh &)> &op) {
    if (!document_) {
        return Err("mesh component '" + name() + "' keeps no document to edit");
    }
    const MeshRow &row = mesh().row().expect("a component with a document draws the mesh built from it").get();
    geometry::SurfaceMesh edited = *document_;
    auto ran = op(edited);
    if (!ran) {
        return ran;
    }
    auto desc = buildMesh(edited, defaultMeshOperators(), row.value.usage);
    if (!desc) {
        return Err("mesh component '" + name() + "': " + desc.unwrap_err());
    }
    auto set = MeshRegistry::global().set(mesh(), desc.unwrap());
    if (!set) {
        return set;
    }
    document_ = std::move(edited);
    redraw();
    return Ok(unit);
}

ConstOptionRef<geometry::SurfaceMesh> MeshComponent::document() const {
    if (!document_) {
        return none;
    }
    return std::cref(*document_);
}

Result<Unit, std::string> MeshComponent::setMaterial(const MaterialRef &material, const std::string &slot_name) {
    const ConstOptionRef<MeshRow> row = mesh().row();
    if (!row) {
        return Err("mesh component '" + name() + "' has no mesh to name slot '" + slot_name + "'");
    }
    const std::vector<std::string> &names = geometry::materialSlotNames(row->get().value.mesh->attributes());
    const auto found = std::find(names.begin(), names.end(), slot_name);
    if (slot_name.empty() || found == names.end()) {
        return Err("mesh component '" + name() + "' has no slot named '" + slot_name + "'");
    }
    setMaterial(material, static_cast<u32>(found - names.begin()));
    return Ok(unit);
}

} // namespace vernon
