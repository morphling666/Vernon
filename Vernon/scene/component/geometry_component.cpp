#include "scene/component/geometry_component.h"

namespace vernon {

void GeometryComponent::draw(MeshHandle mesh) {
    mesh_ = std::move(mesh);
    publish(MeshRefresh{});
}

void GeometryComponent::setMaterial(const MaterialRef &material) {
    if (const ConstOptionRef<MeshRow> row = mesh_.row()) {
        for (const render::GeometrySection &section : row->get().value.sections) {
            materials_[section.slot] = material;
        }
    }
    publish(MaterialUpdate{});
}

void GeometryComponent::setMaterial(const MaterialRef &material, u32 slot) {
    materials_[slot] = material;
    publish(MaterialUpdate{});
}

Eigen::AlignedBox3f GeometryComponent::localBounds() const {
    if (const ConstOptionRef<MeshRow> row = mesh_.row()) {
        return row->get().value.bounds;
    }
    return {};
}

Eigen::Vector3f GeometryComponent::center() const {
    const Eigen::AlignedBox3f bounds = localBounds();
    const Eigen::Vector3f local = bounds.isEmpty() ? Eigen::Vector3f::Zero() : Eigen::Vector3f(bounds.center());
    return frame().mapFromLocalToWorldPosition(local);
}

geometry::SphereBound3f GeometryComponent::getSphereBound() const {
    const Eigen::AlignedBox3f bounds = localBounds();
    if (bounds.isEmpty()) {
        return {};
    }
    const f32 scale = worldTransform().block<3, 3>(0, 0).colwise().norm().maxCoeff();
    return {bounds.diagonal().norm() * 0.5F * scale, center()};
}

geometry::AxisAlignedBound3f GeometryComponent::getAxisAlignedBound() const {
    const Eigen::AlignedBox3f bounds = localBounds();
    if (bounds.isEmpty()) {
        return {};
    }
    return geometry::AxisAlignedBound3f(bounds.min(), bounds.max()).getTransformed(worldTransform());
}

} // namespace vernon
