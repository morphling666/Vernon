#include "polygon_mesh.h"
using namespace std;
using namespace Eigen;

namespace Vernon {

NormalCoord NormalCoord::rotationToNormal(NormalCoord &coord, Eigen::Vector3f &target_normal) {
    NormalCoord res;
    Eigen::Vector3f axis = coord.n.cross(target_normal).normalized();
    float cos_theta = coord.n.dot(target_normal);
    float sin_theta = coord.n.cross(target_normal).norm();
    //    Eigen::Matrix3f A = Eigen::Matrix3f::Zero();
    //    A(0, 1) = -axis(2);
    //    A(0, 2) = axis(1);
    //    A(1, 2) = -axis(0);
    //    A(1, 0) = -A(0, 1);
    //    A(2, 1) = -A(1, 2);
    //    A(2, 0) = -A(0, 2);
    //    Eigen::Matrix3f rotation = Eigen::Matrix3f::Identity() + A * sin_theta + A * A * (1 - cos_theta);
    res.e1 = Utils::rotateWithAxis(coord.e1, axis, sin_theta, cos_theta).normalized();
    // res.e1 = (rotation * coord.e1).normalized();
    res.n = target_normal.normalized();
    res.e2 = res.n.cross(res.e1);
    //    float cos_theta_check = res.e1.dot(coord.e1);
    //    float orth_check = res.e1.dot(res.n);
    //    printf("coord dot=%f\n", coord.e1.dot(coord.n));
    //    printf("theta=%f, theta2=%f, dot=%f\n",cos_theta, cos_theta_check, orth_check);
    return res;
}

MeshGroup::MeshGroup() {
    // material.reset(MaterialFactory::makeInstance("VernonDefaultMaterial"));
    // material = MaterialFactory::material_library["VernonDefaultMaterial"];
    // sim_elem = make_unique<PhysicalElement>();
}

MeshGroup::MeshGroup(const MeshGroup &mg) {
    face_index = mg.face_index;
    vertex_index = mg.vertex_index;
    // material = mg.material;
    // sim_elem = mg.sim_elem;
    subdivision_level = mg.subdivision_level;
    smooth_level = mg.smooth_level;
}

MeshGroup &MeshGroup::operator=(const MeshGroup &mg) {
    face_index = mg.face_index;
    vertex_index = mg.vertex_index;
    // material = mg.material;
    // sim_elem = mg.sim_elem;
    subdivision_level = mg.subdivision_level;
    smooth_level = mg.smooth_level;
    return *this;
}

MaterialGroup::MaterialGroup() {
    // material = MaterialFactory::material_library["VernonDefaultMaterial"];
    material = Render::MaterialLibrary::instance().getMaterial("VernonDefaultMaterial");
}

MaterialGroup::MaterialGroup(const MaterialGroup &mg) {
    face_index = mg.face_index;
    vertex_index = mg.vertex_index;
    material = mg.material;
    // sim_elem = mg.sim_elem;
    subdivision_level = mg.subdivision_level;
    smooth_level = mg.smooth_level;
}

MaterialGroup &MaterialGroup::operator=(const MaterialGroup &mg) {
    face_index = mg.face_index;
    vertex_index = mg.vertex_index;
    material = mg.material;
    // sim_elem = mg.sim_elem;
    subdivision_level = mg.subdivision_level;
    smooth_level = mg.smooth_level;
    return *this;
}

PhysicalGroup::PhysicalGroup() {}

PhysicalGroup::PhysicalGroup(const PhysicalGroup &mg) {
    face_index = mg.face_index;
    vertex_index = mg.vertex_index;
    sim_elem = mg.sim_elem;
    subdivision_level = mg.subdivision_level;
    smooth_level = mg.smooth_level;
}

PhysicalGroup &PhysicalGroup::operator=(const PhysicalGroup &mg) {
    face_index = mg.face_index;
    vertex_index = mg.vertex_index;
    sim_elem = mg.sim_elem;
    subdivision_level = mg.subdivision_level;
    smooth_level = mg.smooth_level;
    return *this;
}

Boundry::Boundry() : length(0.0f) {}

Boundry::Boundry(const Boundry &b) {
    length = b.length;
    boundry = b.boundry;
}

Boundry &Boundry::operator=(const Boundry &b) {
    length = b.length;
    boundry = b.boundry;
    return *this;
}

} // namespace Vernon
