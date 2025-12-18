#include "coordinator.h"
#include "geometry/surface_mesh/box_mesh.h"
#include "geometry/surface_mesh/cylinder_mesh.h"
#include "geometry/surface_mesh/surface_mesh.h"
#include "scene/component/mesh_component.h"
#include <memory>

namespace vernon {

Coordinator::Coordinator()
    : Object("Coordinator"), cube_center_(addGeometryComponent<NonDeformableMeshComponent>("Center Scaler")),
      cube_x_(addGeometryComponent<NonDeformableMeshComponent>("X Scaler")),
      cube_y_(addGeometryComponent<NonDeformableMeshComponent>("Y Scaler")),
      cube_z_(addGeometryComponent<NonDeformableMeshComponent>("Z Scaler")),
      scale_x_(addGeometryComponent<NonDeformableMeshComponent>("Z Scaler")),
      scale_y_(addGeometryComponent<NonDeformableMeshComponent>("Z Scaler")),
      scale_z_(addGeometryComponent<NonDeformableMeshComponent>("Z Scaler")),
      move_x_(addGeometryComponent<NonDeformableMeshComponent>("Z Scaler")),
      move_y_(addGeometryComponent<NonDeformableMeshComponent>("Z Scaler")),
      move_z_(addGeometryComponent<NonDeformableMeshComponent>("Z Scaler")),
      rotate_x_(addGeometryComponent<NonDeformableMeshComponent>("Z Scaler")),
      rotate_y_(addGeometryComponent<NonDeformableMeshComponent>("Z Scaler")),
      rotate_z_(addGeometryComponent<NonDeformableMeshComponent>("Z Scaler")) {
    // add geometry
    geometry::BoxMeshCreator box_creator;

    auto cube_mesh = std::make_shared<NonDeformableMesh>();
    box_creator.build(cube_mesh.get());

    cube_center_->setMesh(cube_mesh);

    scale_x_->setMesh(cube_mesh);
    scale_y_->setMesh(cube_mesh);
    scale_z_->setMesh(cube_mesh);

    geometry::CylinderMeshCreator cylinder_creator;
    auto cylinder_mesh = std::make_shared<NonDeformableMesh>();

    cylinder_creator.build(cylinder_mesh.get());
    cube_x_->setMesh(cylinder_mesh);
    cube_y_->setMesh(cylinder_mesh);
    cube_z_->setMesh(cylinder_mesh);
}

} // namespace vernon