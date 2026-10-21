#ifndef VERNON_SCENE_MESH_COMPONENT_H
#define VERNON_SCENE_MESH_COMPONENT_H

#include "geometry/surface_mesh/surface_mesh.h"
#include "scene/component/geometry_component.h"

#include <functional>

namespace vernon {

/// Whether a component built from a surface mesh keeps it as the document `MeshComponent::edit` changes.
enum class MeshDocument : u8 { Drop, Keep };

/// Draws a mesh resource, and for a skinned mesh the pose of its skin.
class MeshComponent : public GeometryComponent {
public:
    explicit MeshComponent(std::string name = "") : GeometryComponent(std::move(name)) {}

    /// Draws `mesh`, dropping the document.
    void setMesh(MeshHandle mesh);
    /// Builds `mesh` with `defaultMeshOperators()` into a new resource of `MeshRegistry::global()` and draws it.
    Result<Unit, std::string> build(geometry::SurfaceMesh mesh, MeshDocument document = MeshDocument::Drop,
                                    render::GeometryUsage usage = render::GeometryUsage::Static);
    /// Runs `op` on a copy of the document and builds it into a new revision of the mesh, which must belong to
    /// `MeshRegistry::global()`; only then does the copy become the document.
    Result<Unit, std::string> edit(const std::function<Result<Unit, std::string>(geometry::SurfaceMesh &)> &op);

    ConstOptionRef<geometry::SurfaceMesh> document() const;

    using GeometryComponent::setMaterial;
    /// Errors when the mesh names no slot `slot_name`.
    Result<Unit, std::string> setMaterial(const MaterialRef &material, const std::string &slot_name);

    void setSkin(std::shared_ptr<SkinComponent> skin) { skin_ = std::move(skin); }
    const SkinComponent *skin() const override { return skin_.get(); }

private:
    Option<geometry::SurfaceMesh> document_;
    std::shared_ptr<SkinComponent> skin_;
};

} // namespace vernon
#endif
