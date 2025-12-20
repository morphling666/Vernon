#include "coordinator.h"
#include "geometry/surface_mesh/box_mesh.h"
#include "geometry/surface_mesh/cone_mesh.h"
#include "geometry/surface_mesh/cylinder_mesh.h"
#include "geometry/surface_mesh/plane_mesh.h"
#include "geometry/surface_mesh/sphere_mesh.h"
#include "geometry/surface_mesh/surface_mesh.h"
#include "geometry/surface_mesh/torus_mesh.h"
#include "scene/component/mesh_component.h"

namespace vernon {

struct CoordinatorParam {
    float torusInnerRadius() const { return torusOuterRadius() - torus_radius; }
    float torusOuterRadius() const { return axis_lenght + arrow_length; }

    float center_radius{0.1};
    float axis_lenght{0.8};
    float axis_radius{0.02};
    // scaler's box size
    float box_size{0.1};
    // arrow length
    float arrow_length{0.4};
    float arrow_radius{0.1};
    // torus radius
    float torus_radius{0.02};
    // plane size
    float plane_size{0.2};
};

Coordinator::Coordinator()
    : Object("Coordinator"), sphere_center_(addGeometryComponent<NonDeformableMeshComponent>("Center")),
      cylinder_x_(addGeometryComponent<NonDeformableMeshComponent>("X Stem")),
      cylinder_y_(addGeometryComponent<NonDeformableMeshComponent>("Y Stem")),
      cylinder_z_(addGeometryComponent<NonDeformableMeshComponent>("Z Stem")),
      scale_x_(addGeometryComponent<NonDeformableMeshComponent>("X Scaler")),
      scale_y_(addGeometryComponent<NonDeformableMeshComponent>("Y Scaler")),
      scale_z_(addGeometryComponent<NonDeformableMeshComponent>("Z Scaler")),
      move_x_(addGeometryComponent<NonDeformableMeshComponent>("X Header")),
      move_y_(addGeometryComponent<NonDeformableMeshComponent>("Y Header")),
      move_z_(addGeometryComponent<NonDeformableMeshComponent>("Z Header")),
      rotate_x_(addGeometryComponent<NonDeformableMeshComponent>("X Rotator")),
      rotate_y_(addGeometryComponent<NonDeformableMeshComponent>("Y Rotator")),
      rotate_z_(addGeometryComponent<NonDeformableMeshComponent>("Z Rotator")),
      plane_xy_(addGeometryComponent<NonDeformableMeshComponent>("XY Plane")),
      plane_xz_(addGeometryComponent<NonDeformableMeshComponent>("XZ Plane")),
      plane_yz_(addGeometryComponent<NonDeformableMeshComponent>("YZ Plane")) {

    /// TODO: read config in file
    CoordinatorParam param;
    // add geometry
    geometry::SphereMeshCreator sphere_creator(param.center_radius);
    auto sphere_mesh = std::make_shared<NonDeformableMesh>();
    sphere_creator.build(sphere_mesh.get());

    sphere_center_->setMesh(sphere_mesh);
    auto center_mat = utils::makeCopyOnWrite<render::ColorMaterial>();
    center_mat.sharedWrite()->setColor(Eigen::Vector4f(0.5, 0.4, 0.3, 1.0));
    sphere_center_->setMaterial(center_mat);

    geometry::BoxMeshCreator box_creator(Eigen::Vector3f(param.box_size, param.box_size, param.box_size));
    auto box_mesh = std::make_shared<NonDeformableMesh>();
    box_creator.build(box_mesh.get());
    scale_x_->setMesh(box_mesh);
    scale_y_->setMesh(box_mesh);
    scale_z_->setMesh(box_mesh);

    scale_x_->translate(Eigen::Vector3f(param.axis_lenght + param.box_size / 2, 0, 0));
    scale_y_->translate(Eigen::Vector3f(0.0, param.axis_lenght + param.box_size / 2, 0));
    scale_z_->translate(Eigen::Vector3f(0.0, 0, param.axis_lenght + param.box_size / 2));

    auto x_mat = utils::makeCopyOnWrite<render::ColorMaterial>();
    x_mat.sharedWrite()->setColor(Eigen::Vector4f(1.0, 0.0, 0.0, 1.0));
    auto y_mat = utils::makeCopyOnWrite<render::ColorMaterial>();
    y_mat.sharedWrite()->setColor(Eigen::Vector4f(0.0, 1.0, 0.0, 1.0));
    auto z_mat = utils::makeCopyOnWrite<render::ColorMaterial>();
    z_mat.sharedWrite()->setColor(Eigen::Vector4f(0.0, 0.0, 1.0, 1.0));

    scale_x_->setMaterial(x_mat);
    scale_y_->setMaterial(y_mat);
    scale_z_->setMaterial(z_mat);

    geometry::CylinderMeshCreator cylinder_creator(param.axis_lenght, param.axis_radius);
    auto cylinder_mesh = std::make_shared<NonDeformableMesh>();

    cylinder_creator.build(cylinder_mesh.get());
    cylinder_x_->setMesh(cylinder_mesh);
    cylinder_y_->setMesh(cylinder_mesh);
    cylinder_z_->setMesh(cylinder_mesh);

    cylinder_x_->setMaterial(x_mat);
    cylinder_y_->setMaterial(y_mat);
    cylinder_z_->setMaterial(z_mat);

    cylinder_x_->rotate(-M_PI / 2, Eigen::Vector3f(0, 0, 1));
    cylinder_z_->rotate(M_PI / 2, Eigen::Vector3f(1, 0, 0));

    cylinder_x_->translate(Eigen::Vector3f(0, param.axis_lenght / 2, 0));
    cylinder_y_->translate(Eigen::Vector3f(0, param.axis_lenght / 2, 0));
    cylinder_z_->translate(Eigen::Vector3f(0, param.axis_lenght / 2, 0));

    geometry::ConeMeshCreator cone_creator(param.arrow_radius, param.arrow_length);
    auto cone_mesh = std::make_shared<NonDeformableMesh>();

    cone_creator.build(cone_mesh.get());
    move_x_->setMesh(cone_mesh);
    move_y_->setMesh(cone_mesh);
    move_z_->setMesh(cone_mesh);

    move_x_->translate(Eigen::Vector3f(param.axis_lenght, 0, 0));
    move_y_->translate(Eigen::Vector3f(0.0, param.axis_lenght, 0));
    move_z_->translate(Eigen::Vector3f(0.0, 0, param.axis_lenght));

    move_x_->rotate(-M_PI / 2, Eigen::Vector3f(0, 0, 1));
    move_z_->rotate(M_PI / 2, Eigen::Vector3f(1, 0, 0));

    move_x_->setMaterial(x_mat);
    move_y_->setMaterial(y_mat);
    move_z_->setMaterial(z_mat);

    geometry::TorusMeshCreator torus_creator(param.torusInnerRadius(), param.torusOuterRadius());
    auto torus_mesh = std::make_shared<NonDeformableMesh>();

    torus_creator.build(torus_mesh.get());
    rotate_x_->setMesh(torus_mesh);
    rotate_y_->setMesh(torus_mesh);
    rotate_z_->setMesh(torus_mesh);

    rotate_x_->setMaterial(x_mat);
    rotate_y_->setMaterial(y_mat);
    rotate_z_->setMaterial(z_mat);

    rotate_x_->rotate(-M_PI / 2, Eigen::Vector3f(0, 0, 1));
    rotate_y_->rotate(M_PI / 2, Eigen::Vector3f(1, 0, 0));

    geometry::PlaneMeshCreator plane_creator(param.plane_size, param.plane_size);
    auto plane_mesh = std::make_shared<NonDeformableMesh>();

    plane_creator.build(plane_mesh.get());
    plane_xy_->setMesh(plane_mesh);
    plane_xz_->setMesh(plane_mesh);
    plane_yz_->setMesh(plane_mesh);

    plane_yz_->setMaterial(x_mat);
    plane_xz_->setMaterial(y_mat);
    plane_xy_->setMaterial(z_mat);

    plane_yz_->rotate(M_PI / 2, Eigen::Vector3f(0, 0, 1));
    plane_xy_->rotate(-M_PI / 2, Eigen::Vector3f(1, 0, 0));

    plane_xy_->translate(Eigen::Vector3f(param.axis_lenght / 2, 0, param.axis_lenght / 2));
    plane_xz_->translate(Eigen::Vector3f(param.axis_lenght / 2, 0, param.axis_lenght / 2));
    plane_yz_->translate(Eigen::Vector3f(param.axis_lenght / 2, 0, param.axis_lenght / 2));

    setMode(CoordinateMode::NoneMode);
}

void Coordinator::rayIntersection(const geometry::Ray3f &ray, geometry::RayIntersectionf &intersection) const {
    for (const auto &comp : visible_comps_) {
        comp->rayIntersection(ray, intersection);
    }
}

const std::unordered_set<const NonDeformableMeshComponent *> &Coordinator::activedComponents() const {
    return actived_comps_;
}

const std::unordered_set<const NonDeformableMeshComponent *> &Coordinator::visibleComponents() const {
    return visible_comps_;
}

CoordinateActiveComponent Coordinator::activate(const Primitive3f *comp) {
    actived_comps_.clear();
    switch (mode_) {
    case CoordinateMode::MoveMode:
        if (comp == sphere_center_) {
            active_comp_ = CoordinateActiveComponent::ComponentCenter;
            actived_comps_.insert(sphere_center_);
        } else if (comp == move_x_ || comp == cylinder_x_) {
            active_comp_ = CoordinateActiveComponent::ComponentX;
            actived_comps_.insert(move_x_);
            actived_comps_.insert(cylinder_x_);
        } else if (comp == move_y_ || comp == cylinder_y_) {
            active_comp_ = CoordinateActiveComponent::ComponentY;
            actived_comps_.insert(move_y_);
            actived_comps_.insert(cylinder_y_);
        } else if (comp == move_z_ || comp == cylinder_z_) {
            active_comp_ = CoordinateActiveComponent::ComponentZ;
            actived_comps_.insert(move_z_);
            actived_comps_.insert(cylinder_z_);
        } else if (comp == plane_xy_) {
            active_comp_ = CoordinateActiveComponent::ComponentXY;
            actived_comps_.insert(plane_xy_);
        } else if (comp == plane_xz_) {
            active_comp_ = CoordinateActiveComponent::ComponentXZ;
            actived_comps_.insert(plane_xz_);
        } else if (comp == plane_yz_) {
            active_comp_ = CoordinateActiveComponent::ComponentYZ;
            actived_comps_.insert(plane_yz_);
        } else {
            active_comp_ = CoordinateActiveComponent::ComponentNone;
        }
        break;
    case CoordinateMode::ScaleMode:
        if (comp == sphere_center_) {
            active_comp_ = CoordinateActiveComponent::ComponentCenter;
            actived_comps_.insert(sphere_center_);
        } else if (comp == scale_x_ || comp == cylinder_x_) {
            active_comp_ = CoordinateActiveComponent::ComponentX;
            actived_comps_.insert(scale_x_);
            actived_comps_.insert(cylinder_x_);
        } else if (comp == scale_y_ || comp == cylinder_y_) {
            active_comp_ = CoordinateActiveComponent::ComponentY;
            actived_comps_.insert(scale_y_);
            actived_comps_.insert(cylinder_y_);
        } else if (comp == scale_z_ || comp == cylinder_z_) {
            active_comp_ = CoordinateActiveComponent::ComponentZ;
            actived_comps_.insert(scale_z_);
            actived_comps_.insert(cylinder_z_);
        } else if (comp == plane_xy_) {
            active_comp_ = CoordinateActiveComponent::ComponentXY;
            actived_comps_.insert(plane_xy_);
        } else if (comp == plane_xz_) {
            active_comp_ = CoordinateActiveComponent::ComponentXZ;
            actived_comps_.insert(plane_xz_);
        } else if (comp == plane_yz_) {
            active_comp_ = CoordinateActiveComponent::ComponentYZ;
            actived_comps_.insert(plane_yz_);
        } else {
            active_comp_ = CoordinateActiveComponent::ComponentNone;
        }
        break;
    case CoordinateMode::RotateMode:
        if (comp == rotate_x_) {
            active_comp_ = CoordinateActiveComponent::ComponentX;
            actived_comps_.insert(rotate_x_);
        } else if (comp == rotate_y_) {
            active_comp_ = CoordinateActiveComponent::ComponentY;
            actived_comps_.insert(rotate_y_);
        } else if (comp == rotate_z_) {
            active_comp_ = CoordinateActiveComponent::ComponentZ;
            actived_comps_.insert(rotate_z_);
        } else {
            active_comp_ = CoordinateActiveComponent::ComponentNone;
        }
        break;
    default:
        // none mode
        active_comp_ = CoordinateActiveComponent::ComponentNone;
        break;
    }
    return active_comp_;
}

void Coordinator::alignFrame(const utils::Frame3f &frame) {
    frame_ = frame;
    updateSubTreeFrame(utils::FrameUpdateRule::KeepRelativeFrame);
}

CoordinateMode Coordinator::getMode() const { return mode_; }

void Coordinator::setMode(CoordinateMode mode) {
    mode_ = mode;
    visible_comps_.clear();
    switch (mode) {
    case CoordinateMode::MoveMode:
        visible_comps_.insert(sphere_center_);
        visible_comps_.insert(cylinder_x_);
        visible_comps_.insert(cylinder_y_);
        visible_comps_.insert(cylinder_z_);
        visible_comps_.insert(move_x_);
        visible_comps_.insert(move_y_);
        visible_comps_.insert(move_z_);
        visible_comps_.insert(plane_xy_);
        visible_comps_.insert(plane_xz_);
        visible_comps_.insert(plane_yz_);
        break;
    case CoordinateMode::RotateMode:
        visible_comps_.insert(sphere_center_);
        visible_comps_.insert(rotate_x_);
        visible_comps_.insert(rotate_y_);
        visible_comps_.insert(rotate_z_);
        break;
    case CoordinateMode::ScaleMode:
        visible_comps_.insert(sphere_center_);
        visible_comps_.insert(cylinder_x_);
        visible_comps_.insert(cylinder_y_);
        visible_comps_.insert(cylinder_z_);
        visible_comps_.insert(scale_x_);
        visible_comps_.insert(scale_y_);
        visible_comps_.insert(scale_z_);
        visible_comps_.insert(plane_xy_);
        visible_comps_.insert(plane_xz_);
        visible_comps_.insert(plane_yz_);
        break;
    default:
        // none mode
        break;
    }
}

} // namespace vernon