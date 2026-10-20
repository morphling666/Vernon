#ifndef VERNON_SCENE_MESH_COMPONENT_H
#define VERNON_SCENE_MESH_COMPONENT_H

#include "geometry/algorithm/quadric_error_metric.h"
#include "geometry/surface_mesh/skin.h"
#include "geometry/surface_mesh/surface_mesh.h"
#include "primitive.h"
#include "render/material/asset/material_asset.h"

namespace vernon {

struct MeshCompRayIntersection : public geometry::GeoRayIntersection {
    Primitive3f *comp{nullptr};
};

struct MeshRefresh {};
/// Published when a mesh group's material is set; materials never change in place.
struct MaterialUpdate {};

using MaterialRef = std::shared_ptr<const render::material::MaterialInstance>;
/// Materials by mesh group; a group without one draws the default lit material.
using GroupMaterials = std::unordered_map<std::string, MaterialRef>;

/// \brief mesh component include geometry and material
template <typename MeshTy> class SurfaceMeshComponent : public Primitive3f {
public:
    SurfaceMeshComponent(std::string name = "") : Primitive3f(std::move(name)) {}
    SurfaceMeshComponent(const SurfaceMeshComponent &comp) { *this = comp; }
    SurfaceMeshComponent(SurfaceMeshComponent &&comp) noexcept { *this = std::move(comp); }
    SurfaceMeshComponent &operator=(const SurfaceMeshComponent &comp) {
        Primitive3f::operator=(comp);
        mesh_ = std::make_shared<MeshTy>(*comp.mesh_);
        skin_ = std::make_shared<SkinComponent>(*comp.skin_);
        materials_ = comp.materials_;
        // notify add new data
        notifyAndSubscribe(true);
        return *this;
    }
    SurfaceMeshComponent &operator=(SurfaceMeshComponent &&comp) noexcept {
        Primitive3f::operator=(std::move(comp));
        mesh_ = std::move(comp.mesh_);
        skin_ = std::move(comp.skin_);
        materials_ = std::move(comp.materials_);
        // notify add new data
        notifyAndSubscribe(true);
        return *this;
    }
    template <typename RetT = void>
    std::enable_if_t<std::is_same_v<MeshTy, geometry::EditableMesh>, RetT> simplify(int num_contractions) {
        geometry::QuadricErrorMetric qem(mesh_->getDescriptor());
        qem.simplify(num_contractions);
        publish(geometry::SurfaceMesh::TopologyUpdate{});
    }
    template <typename RetT = void>
    std::enable_if_t<std::is_same_v<MeshTy, geometry::EditableMesh>, RetT> simplifyToError(float max_error) {
        geometry::QuadricErrorMetric qem(mesh_->getDescriptor());
        qem.simplifyToError(max_error);
        publish(geometry::SurfaceMesh::TopologyUpdate{});
    }
    template <typename RetT = void>
    std::enable_if_t<std::is_same_v<MeshTy, geometry::EditableMesh>, RetT>
    simplifyToFaceCount(size_t target_face_count) {
        geometry::QuadricErrorMetric qem(mesh_->getDescriptor());
        qem.simplifyToFaceCount(target_face_count);
        publish(geometry::SurfaceMesh::TopologyUpdate{});
    }

    void setMesh(const std::shared_ptr<MeshTy> &mesh) {
        mesh_ = mesh;
        // notify add new data
        notifyAndSubscribe();
    }
    /// Sets the material of every mesh group the mesh has now.
    void setMaterial(const MaterialRef &material) {
        for (const auto &[name, _] : mesh_->meshGroups()) {
            materials_[name] = material;
        }
        publish(MaterialUpdate{});
    }
    void setMaterial(const MaterialRef &material, const std::string &group_name) {
        materials_[group_name] = material;
        publish(MaterialUpdate{});
    }
    void setSmoothLevel(int smooth_level, const std::string &group_name) {
        /// TODO: set smooth level
    }
    void setSkin(std::shared_ptr<SkinComponent> skin) {
        skin_ = std::move(skin);
        // notify add new data
        notifyAndSubscribe(true);
    }

    const std::shared_ptr<MeshTy> &getMesh() const { return mesh_; }

    const SkinComponent *getSkin() const { return skin_.get(); }
    SkinComponent *getSkin() { return skin_.get(); }

    const GroupMaterials &materials() const { return materials_; }
    Eigen::Vector3f center() const override { return frame().mapFromLocalToWorldPosition(mesh_->center()); }

    geometry::SphereBound3f getSphereBound() const override {
        auto *sbb = mesh_->bound().template get<geometry::SphereBound3f>();
        return geometry::SphereBound3f(sbb->radius() * frame().localScale().maxCoeff(),
                                       frame().mapFromLocalToWorldPosition(sbb->center()));
    }
    geometry::AxisAlignedBound3f getAxisAlignedBound() const override {
        // transform vertex and recompute bound
        auto *aabb = mesh_->bound().template get<geometry::AxisAlignedBound3f>();
        return aabb->getTransformed(model());
    }

    void rayIntersection(const geometry::Ray3f &ray, geometry::RayIntersectionf &intersection) const {
        /// TODO: add implementation for rayIntersection (see PolygonMesh as reference)
        Eigen::Matrix4f inv_trans = model().inverse();
        Eigen::Vector4f homo_pos = Eigen::Vector4f::Ones();
        Eigen::Vector4f homo_dir = Eigen::Vector4f::Zero();
        homo_pos.segment<3>(0) = ray.position();
        homo_dir.segment<3>(0) = ray.direction();
        geometry::Ray3f inv_ray((inv_trans * homo_pos).segment<3>(0), (inv_trans * homo_dir).segment<3>(0));

        mesh_->rayIntersection(inv_ray, intersection);
        if (auto *inter = dynamic_cast<MeshCompRayIntersection *>(&intersection)) {
            inter->comp = inter->is_hit ? const_cast<SurfaceMeshComponent *>(this) : nullptr;
        }
    }
    void regionSelection(const geometry::Frustum3f &region, geometry::ShapeRelationResult &relation,
                         std::function<bool(geometry::ShapeRelation)> filter) const {
        /// TODO: add implementation for regionSelection (see PolygonMesh as reference)
        geometry::Frustum3f transformed_region = region;
        mesh_->regionSelection(transformed_region, relation, filter);
    }

protected:
    void notifyAndSubscribe(bool subscribe_skin = false) {
        publish(MeshRefresh{});
        // subscribe skin
        if (skin_ && subscribe_skin) {
            subscribe<SkinJointsUpdate>(
                [this](const SkinJointsUpdate &) {
                    // notify update bone buffer
                    publish(SkinJointsUpdate{});
                },
                skin_.get());
        }
    }
    void updateNormalFromTransform(const Eigen::Matrix4f &trs) {
        if constexpr (!std::is_same_v<MeshTy, geometry::NonDeformableMesh>) {
            mesh_->updateNormalFromTransform(trs);
        }
    }
    // transform model
    void chasingFrame(const utils::Frame3f &from_frame, const utils::Frame3f &to_frame) override {
        if constexpr (!std::is_same_v<MeshTy, geometry::NonDeformableMesh>) {
            Eigen::Matrix4f model = to_frame.getWorldTransform() * from_frame.getWorldTransform().inverse();
            for (const auto &vid : mesh_->vertexIndice()) {
                auto pos = frame().mapFromLocalToWorldPosition(mesh_->vertex(vid));
                Eigen::Vector4f tmp_pos(pos.x(), pos.y(), pos.z(), 1.0);
                mesh_->updatePosition(vid, frame().mapFromWorldToLocalPosition((model * tmp_pos).head<3>()));
            }
            updateNormalFromTransform(model);
            mesh_->buildCenter();
            mesh_->buildBounds();
            mesh_->buildBVH();
            publish(geometry::SurfaceMesh::AttributeUpdate{});
        }
    }
    void translateInRefFrameImpl(const Eigen::Vector3f &offset, const utils::Frame3f &ref_frame) override {
        if constexpr (!std::is_same_v<MeshTy, geometry::NonDeformableMesh>) {
            Eigen::Vector3f world_offset = ref_frame.mapFromLocalToWorldVector(offset);
            for (const auto &vid : mesh_->vertexIndice()) {
                auto pos = frame().mapFromLocalToWorldPosition(mesh_->vertex(vid));
                mesh_->updatePosition(vid, frame().mapFromWorldToLocalPosition(pos + world_offset));
            }
            mesh_->buildCenter();
            mesh_->buildBounds();
            mesh_->buildBVH();
            publish(geometry::SurfaceMesh::AttributeUpdate{});
        }
    }
    void scaleInRefFrameImpl(const Eigen::Vector3f &scale_factor, const utils::Frame3f &ref_frame) override {
        if constexpr (!std::is_same_v<MeshTy, geometry::NonDeformableMesh>) {
            for (const auto &vid : mesh_->vertexIndice()) {
                auto pos = frame().mapFromLocalToWorldPosition(mesh_->vertex(vid));
                Eigen::Vector3f local_pos = ref_frame.mapFromWorldToLocalPosition(pos).cwiseProduct(scale_factor);
                mesh_->updatePosition(
                    vid, frame().mapFromWorldToLocalPosition(ref_frame.mapFromLocalToWorldPosition(local_pos)));
            }
            Eigen::Matrix4f model(Eigen::Matrix4f::Identity());
            model.block<3, 3>(0, 0) = ref_frame.getWorldRotation().transpose();
            model(0, 0) = model(0, 0) * scale_factor(0);
            model(1, 1) = model(1, 1) * scale_factor(1);
            model(2, 2) = model(2, 2) * scale_factor(2);
            updateNormalFromTransform(model);

            mesh_->buildCenter();
            mesh_->buildBounds();
            mesh_->buildBVH();
            publish(geometry::SurfaceMesh::AttributeUpdate{});
        }
    }
    void rotateInRefFrameImpl(const Eigen::Matrix3f &rotation, const utils::Frame3f &ref_frame) override {
        if constexpr (!std::is_same_v<MeshTy, geometry::NonDeformableMesh>) {
            for (const auto &vid : mesh_->vertexIndice()) {
                auto pos = frame().mapFromLocalToWorldPosition(mesh_->vertex(vid));
                Eigen::Vector3f local_pos = ref_frame.mapFromWorldToLocalPosition(pos);
                local_pos = rotation * local_pos;
                mesh_->updatePosition(
                    vid, frame().mapFromWorldToLocalPosition(ref_frame.mapFromLocalToWorldPosition(local_pos)));
            }
            Eigen::Matrix4f model(Eigen::Matrix4f::Identity());
            model.block<3, 3>(0, 0) = rotation;
            updateNormalFromTransform(model);

            mesh_->buildCenter();
            mesh_->buildBounds();
            mesh_->buildBVH();
            publish(geometry::SurfaceMesh::AttributeUpdate{});
        }
    }
    void homogeneousTransformInRefFrameImpl(const Eigen::Matrix4f &trans, const utils::Frame3f &ref_frame) override {
        if constexpr (!std::is_same_v<MeshTy, geometry::NonDeformableMesh>) {
            for (const auto &vid : mesh_->vertexIndice()) {
                auto pos = frame().mapFromLocalToWorldPosition(mesh_->vertex(vid));
                Eigen::Vector3f local_pos = ref_frame.mapFromWorldToLocalPosition(pos);
                Eigen::Vector4f tmp_pos(local_pos.x(), local_pos.y(), local_pos.z(), 1.0);
                tmp_pos = trans * tmp_pos;
                mesh_->updatePosition(
                    vid, frame().mapFromWorldToLocalPosition(ref_frame.mapFromLocalToWorldPosition(tmp_pos.head<3>())));
            }
            updateNormalFromTransform(trans);

            mesh_->buildCenter();
            mesh_->buildBounds();
            mesh_->buildBVH();
            publish(geometry::SurfaceMesh::AttributeUpdate{});
        }
    }

private:
    std::shared_ptr<MeshTy> mesh_;
    std::shared_ptr<SkinComponent> skin_;
    GroupMaterials materials_;
};

using NonDeformableMeshComponent = SurfaceMeshComponent<geometry::NonDeformableMesh>;
using DeformableMeshComponent = SurfaceMeshComponent<geometry::DeformableMesh>;
using EditableMeshComponent = SurfaceMeshComponent<geometry::EditableMesh>;

using GeometryComponents = ComponentGroup<NonDeformableMeshComponent, DeformableMeshComponent, EditableMeshComponent>;

} // namespace vernon
#endif