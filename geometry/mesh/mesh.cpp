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
    res.e1 = rotateWithAxis(coord.e1, axis, sin_theta, cos_theta).normalized();
    // res.e1 = (rotation * coord.e1).normalized();
    res.n = target_normal.normalized();
    res.e2 = res.n.cross(res.e1);
    //    float cos_theta_check = res.e1.dot(coord.e1);
    //    float orth_check = res.e1.dot(res.n);
    //    printf("coord dot=%f\n", coord.e1.dot(coord.n));
    //    printf("theta=%f, theta2=%f, dot=%f\n",cos_theta, cos_theta_check, orth_check);
    return res;
}

MeshGroup::MeshGroup(Primitive *parent_) : Primitive(parent_) {
    // material.reset(MaterialFactory::makeInstance("VernonDefaultMaterial"));
    // material = MaterialFactory::material_library["VernonDefaultMaterial"];
    // sim_elem = make_unique<PhysicalElement>();
}

MeshGroup::MeshGroup(const MeshGroup &mg) {
    face_index = mg.face_index;
    vertex_index = mg.vertex_index;
    aabb = mg.aabb;
    // material = mg.material;
    // sim_elem = mg.sim_elem;
    subdivision_level = mg.subdivision_level;
    smooth_level = mg.smooth_level;
    parent = mg.parent;
}

MeshGroup &MeshGroup::operator=(const MeshGroup &mg) {
    face_index = mg.face_index;
    vertex_index = mg.vertex_index;
    aabb = mg.aabb;
    // material = mg.material;
    // sim_elem = mg.sim_elem;
    subdivision_level = mg.subdivision_level;
    smooth_level = mg.smooth_level;
    parent = mg.parent;
    return *this;
}

void MeshGroup::rayIntersection(const Ray3f &ray, Intersection &inter) {
    inter.t = numeric_limits<float>::max();
    for (auto it = face_index.begin(); it != face_index.end(); ++it) {
        int index = *it;
        vector<int> vert = static_cast<PolygonMesh *>(parent)->getFaceVertices(index);
        int face_vertex_size = vert.size();
        for (int j = 1; j < face_vertex_size - 1; ++j) {
            Vector3f v0 = static_cast<PolygonMesh *>(parent)->getVertices()[vert[0]]->position;
            Vector3f v1 = static_cast<PolygonMesh *>(parent)->getVertices()[vert[j]]->position;
            Vector3f v2 = static_cast<PolygonMesh *>(parent)->getVertices()[vert[j + 1]]->position;
            Vector3f e1 = v1 - v0;
            Vector3f e2 = v2 - v0;
            Vector3f P = ray.direction.cross(e2);
            Vector3f T;
            float det = P.dot(e1);
            if (det > 0)
                T = ray.position - v0;
            else {
                T = v0 - ray.position;
                det = -det;
            }
            if (det < 1e-10) {
                continue;
            }
            float u = T.dot(P);
            // cout<<"u = "<<u<<endl;
            if (u < 0.0 || u > det)
                continue;
            Vector3f Q = T.cross(e1);
            float v = ray.direction.dot(Q);
            // cout<<"v = "<<u<<endl;
            if (v < 0.0 || u + v > det)
                continue;
            float t = e2.dot(Q);
            t /= det;

            if (t < inter.t && t > 0.01) {
                static_cast<MeshFaceIntersection &>(inter).face_id = index;
                static_cast<MeshFaceIntersection &>(inter).obj_name = parent->name;
                static_cast<MeshFaceIntersection &>(inter).is_hit = true;
                static_cast<MeshFaceIntersection &>(inter).t = t;
                break;
            }
        }
    }
}

MaterialGroup::MaterialGroup(Primitive *parent_) : MeshGroup(parent_) {
    material = MaterialFactory::material_library["VernonDefaultMaterial"];
}

MaterialGroup::MaterialGroup(const MaterialGroup &mg) {
    face_index = mg.face_index;
    vertex_index = mg.vertex_index;
    aabb = mg.aabb;
    material = mg.material;
    // sim_elem = mg.sim_elem;
    subdivision_level = mg.subdivision_level;
    smooth_level = mg.smooth_level;
    parent = mg.parent;
}

MaterialGroup &MaterialGroup::operator=(const MaterialGroup &mg) {
    face_index = mg.face_index;
    vertex_index = mg.vertex_index;
    aabb = mg.aabb;
    material = mg.material;
    // sim_elem = mg.sim_elem;
    subdivision_level = mg.subdivision_level;
    smooth_level = mg.smooth_level;
    parent = mg.parent;
    return *this;
}

PhysicalGroup::PhysicalGroup(Primitive *parent_) : MeshGroup(parent_) {}

PhysicalGroup::PhysicalGroup(const PhysicalGroup &mg) {
    face_index = mg.face_index;
    vertex_index = mg.vertex_index;
    aabb = mg.aabb;
    sim_elem = mg.sim_elem;
    subdivision_level = mg.subdivision_level;
    smooth_level = mg.smooth_level;
    parent = mg.parent;
}

PhysicalGroup &PhysicalGroup::operator=(const PhysicalGroup &mg) {
    face_index = mg.face_index;
    vertex_index = mg.vertex_index;
    aabb = mg.aabb;
    sim_elem = mg.sim_elem;
    subdivision_level = mg.subdivision_level;
    smooth_level = mg.smooth_level;
    parent = mg.parent;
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
