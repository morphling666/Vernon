#ifndef VERNON_SCENE_MESH_COMPONENT_H
#define VERNON_SCENE_MESH_COMPONENT_H

#include "geometry/surface_mesh/surface_mesh.h"
#include "primitive.h"
#include "render/material/material.h"

namespace vernon {
/// \brief mesh component include geometry and material
template <typename MeshTy> class SurfaceMeshComponent : public Primitive3f {
public:
    SurfaceMeshComponent(std::string name = "") : Primitive3f(std::move(name)) {}
    SurfaceMeshComponent(const SurfaceMeshComponent &comp) { *this = comp; }
    SurfaceMeshComponent(SurfaceMeshComponent &&comp) noexcept { *this = std::move(comp); }
    SurfaceMeshComponent &operator=(const SurfaceMeshComponent &comp) {
        Primitive3f::operator=(comp);
        mesh_ = std::make_shared<MeshTy>(*comp.mesh_);
        for (auto &mat : materials_) {
            materials_[mat.first] = utils::makeCopyOnWrite<render::Material>(*comp.materials_.at(mat.first));
        }
        return *this;
    }
    SurfaceMeshComponent &operator=(SurfaceMeshComponent &&comp) noexcept {
        Primitive3f::operator=(std::move(comp));
        mesh_ = std::move(comp.mesh_);
        materials_ = std::move(comp.materials_);
        return *this;
    }
    void setMesh(const std::shared_ptr<MeshTy> &mesh) { mesh_ = mesh; }
    void setMaterial(const utils::CopyOnWrite<render::Material> &material) {
        for (const auto &[name, group] : mesh_->meshGroups()) {
            setMaterial(material, name);
        }
    }
    void setMaterial(const utils::CopyOnWrite<render::Material> &material, const std::string &group_name) {
        materials_[group_name] = material;
    }
    void setSmoothLevel(int smooth_level, const std::string &group_name) {
        /// TODO: set smooth level
    }
    std::shared_ptr<MeshTy> &getMesh() { return mesh_; }
    const std::unordered_map<std::string, utils::CopyOnWrite<render::Material>> &materials() const {
        return materials_;
    }
    Eigen::Vector3f center() const override { return frame_.mapFromLocalToWorldPosition(mesh_->center()); }

    geometry::SphereBound3f getSphereBound() const override {
        auto *sbb = mesh_->bound().template get<geometry::SphereBound3f>();
        return geometry::SphereBound3f(sbb->radius() * frame_.localScale().maxCoeff(),
                                       frame_.mapFromLocalToWorldPosition(sbb->center()));
    }
    geometry::AxisAlignedBound3f getAxisAlignedBound() const override {
        // transform vertex and recompute bound
        auto *aabb = mesh_->bound().template get<geometry::AxisAlignedBound3f>();
        Eigen::Vector3f new_max_vert = frame_.mapFromLocalToWorldPosition(aabb->minVertex());
        Eigen::Vector3f new_min_vert = frame_.mapFromLocalToWorldPosition(aabb->maxVertex());
        geometry::AxisAlignedBound3f new_aabb;
        new_aabb.Union(new_min_vert);
        new_aabb.Union(new_max_vert);
        return new_aabb;
    }

    void rayIntersection(const geometry::Ray3f &ray, geometry::RayIntersectionf &intersection) const override {
        /// TODO: add implementation for rayIntersection (see PolygonMesh as reference)
        // mesh_->rayIntersection(transformed_ray, intersection);
    }
    void regionSelection(geometry::Frustum3f &region, geometry::ShapeRelationResult &relation,
                         std::function<bool(geometry::ShapeRelation)> filter) const override {
        /// TODO: add implementation for regionSelection (see PolygonMesh as reference)
        // mesh_->regionSelection(transformed_region, relation, filter);
    }
    /// \brief build bvh if neccessary
    void buildBVH() {
        bvh_.clear();
        bvh_.buildBVHTree(
            mesh_->faceIndice().begin(), mesh_->faceIndice().end(),
            [this](auto it) {
                geometry::FaceId fid = *it;
                utils::BVHPrimitive prim;
                const auto &face = mesh_->indexFace(fid);
                prim.centroid.setZero();
                int vsize = 0;
                for (const auto &vid : face.vertexIndice()) {
                    Eigen::Vector3f position = mesh_->vertex(vid);
                    prim.aabb.Union(position);
                    prim.centroid += position;
                    vsize += 1;
                }
                prim.centroid /= vsize;
                prim.ray_intersection = [face](const geometry::Ray3f &ray, geometry::RayIntersectionf &intersection) {
                    /// TODO: add ray intersection of face
                };
                prim.region_selection = [face](geometry::Frustum3f &region, geometry::ShapeRelationResult &relation,
                                               std::function<bool(geometry::ShapeRelation)> filter) {
                    /// TODO: add region selection of face
                };
                return prim;
            },
            utils::BVHTree::HLBVH);
    }

protected:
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
                auto pos = frame_.mapFromLocalToWorldPosition(mesh_->vertex(vid));
                Eigen::Vector4f tmp_pos(pos.x(), pos.y(), pos.z(), 1.0);
                mesh_->updatePosition(vid, frame_.mapFromWorldToLocalPosition((model * tmp_pos).head<3>()));
            }
            updateNormalFromTransform(model);
            mesh_->buildBounds();
        }
    }
    void translateInRefFrameImpl(const Eigen::Vector3f &offset, const utils::Frame3f &ref_frame) override {
        if constexpr (!std::is_same_v<MeshTy, geometry::NonDeformableMesh>) {
            Eigen::Vector3f world_offset = ref_frame.mapFromLocalToWorldVector(offset);
            for (const auto &vid : mesh_->vertexIndice()) {
                // change position
                auto pos = frame_.mapFromLocalToWorldPosition(mesh_->vertex(vid));
                mesh_->updatePosition(vid, frame_.mapFromWorldToLocalPosition(pos + world_offset));
            }
            mesh_->buildBounds();
        }
    }
    void scaleInRefFrameImpl(const Eigen::Vector3f &scale_factor, const utils::Frame3f &ref_frame) override {
        if constexpr (!std::is_same_v<MeshTy, geometry::NonDeformableMesh>) {
            for (const auto &vid : mesh_->vertexIndice()) {
                auto pos = frame_.mapFromLocalToWorldPosition(mesh_->vertex(vid));
                Eigen::Vector3f local_pos = ref_frame.mapFromWorldToLocalPosition(pos).cwiseProduct(scale_factor);
                mesh_->updatePosition(
                    vid, frame_.mapFromWorldToLocalPosition(ref_frame.mapFromLocalToWorldPosition(local_pos)));
            }
            Eigen::Matrix4f model(Eigen::Matrix4f::Identity());
            model.block<3, 3>(0, 0) = ref_frame.getWorldRotation().transpose();
            model(0, 0) = model(0, 0) * scale_factor(0);
            model(1, 1) = model(1, 1) * scale_factor(1);
            model(2, 2) = model(2, 2) * scale_factor(2);
            updateNormalFromTransform(model);

            mesh_->buildBounds();
        }
    }
    void rotateInRefFrameImpl(const Eigen::Matrix3f &rotation, const utils::Frame3f &ref_frame) override {
        if constexpr (!std::is_same_v<MeshTy, geometry::NonDeformableMesh>) {
            for (const auto &vid : mesh_->vertexIndice()) {
                auto pos = frame_.mapFromLocalToWorldPosition(mesh_->vertex(vid));
                Eigen::Vector3f local_pos = ref_frame.mapFromWorldToLocalPosition(pos);
                local_pos = rotation * local_pos;
                mesh_->updatePosition(
                    vid, frame_.mapFromWorldToLocalPosition(ref_frame.mapFromLocalToWorldPosition(local_pos)));
            }
            Eigen::Matrix4f model(Eigen::Matrix4f::Identity());
            model.block<3, 3>(0, 0) = rotation;
            updateNormalFromTransform(model);

            mesh_->buildBounds();
        }
    }
    void homogeneousTransformInRefFrameImpl(const Eigen::Matrix4f &trans, const utils::Frame3f &ref_frame) override {
        if constexpr (!std::is_same_v<MeshTy, geometry::NonDeformableMesh>) {
            for (const auto &vid : mesh_->vertexIndice()) {
                auto pos = frame_.mapFromLocalToWorldPosition(mesh_->vertex(vid));
                Eigen::Vector3f local_pos = ref_frame.mapFromWorldToLocalPosition(pos);
                Eigen::Vector4f tmp_pos(local_pos.x(), local_pos.y(), local_pos.z(), 1.0);
                tmp_pos = trans * tmp_pos;
                mesh_->updatePosition(
                    vid, frame_.mapFromWorldToLocalPosition(ref_frame.mapFromLocalToWorldPosition(tmp_pos.head<3>())));
            }
            updateNormalFromTransform(trans);

            mesh_->buildBounds();
        }
    }

private:
    std::shared_ptr<MeshTy> mesh_;
    std::unordered_map<std::string, utils::CopyOnWrite<render::Material>> materials_;
    utils::BVHTree bvh_;
};

using NonDeformableMeshComponent = SurfaceMeshComponent<geometry::NonDeformableMesh>;
using DeformableMeshComponent = SurfaceMeshComponent<geometry::DeformableMesh>;
using EditableMeshComponent = SurfaceMeshComponent<geometry::EditableMesh>;

using GeometryComponents = ComponentGroup<NonDeformableMeshComponent, DeformableMeshComponent, EditableMeshComponent>;

} // namespace vernon
#endif