#ifndef VERNON_SCENE_GEOMETRY_COMPONENT_H
#define VERNON_SCENE_GEOMETRY_COMPONENT_H

#include "primitive.h"
#include "scene/render_components.h"

namespace vernon {

/// Published when a geometry component draws another resource or a new revision it built.
struct MeshRefresh {};
/// Published when a slot's material is set; materials never change in place.
struct MaterialUpdate {};

/// Draws a resource of `MeshRegistry` where the component's frame places it, with a material per slot. Transforms move
/// only the frame: the content changes only through a new revision of the resource or a write to a Dynamic one, so
/// every holder of the handle sees the same content.
class GeometryComponent : public Primitive3f {
public:
    GeometryComponent(const GeometryComponent &) = delete;
    GeometryComponent &operator=(const GeometryComponent &) = delete;

    const MeshHandle &mesh() const { return mesh_; }

    /// Sets the material of every slot the resource has a section for now.
    void setMaterial(const MaterialRef &material);
    void setMaterial(const MaterialRef &material, u32 slot);
    const SlotMaterials &materials() const { return materials_; }

    /// What the resource is drawn with.
    Eigen::Matrix4f worldTransform() const { return frame().getWorldTransform(); }
    Eigen::Vector3f center() const override;
    geometry::SphereBound3f getSphereBound() const override;
    geometry::AxisAlignedBound3f getAxisAlignedBound() const override;

protected:
    explicit GeometryComponent(std::string name) : Primitive3f(std::move(name)) {}

    /// Draws `mesh` and publishes `MeshRefresh`.
    void draw(MeshHandle mesh);
    /// Publishes `MeshRefresh` for a new revision of the drawn resource.
    void redraw() { publish(MeshRefresh{}); }

private:
    /// The bind-pose bounds of the resource, empty without one.
    Eigen::AlignedBox3f localBounds() const;

    MeshHandle mesh_;
    SlotMaterials materials_;
};

} // namespace vernon
#endif
