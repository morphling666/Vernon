#include "polygon_mesh.h"
using namespace std;
using namespace Eigen;

namespace Vernon {

MeshGroup::MeshGroup() {
    parent = NULL;
    material = MaterialFactory::material_library["VernonDefaultMaterial"];
    //sim_elem = make_unique<PhysicalElement>();
}

MeshGroup::MeshGroup(PolygonMesh *p) {
    parent = p;
    material = MaterialFactory::material_library["VernonDefaultMaterial"];
    //sim_elem = make_unique<PhysicalElement>();
}

MeshGroup::MeshGroup(const MeshGroup &mg) {
    face_index = mg.face_index;
    vertex_index = mg.vertex_index;
    box = mg.box;
    material = mg.material;
    sim_elem = mg.sim_elem;
    subdivision_level = mg.subdivision_level;
    smooth_level = mg.smooth_level;
    parent = mg.parent;
}

MeshGroup &MeshGroup::operator=(const MeshGroup &mg) {
    face_index = mg.face_index;
    vertex_index = mg.vertex_index;
    box = mg.box;
    material = mg.material;
    sim_elem = mg.sim_elem;
    subdivision_level = mg.subdivision_level;
    smooth_level = mg.smooth_level;
    parent = mg.parent;
    return *this;
}

MeshIntersection MeshGroup::rayIntersectWithMesh(Ray &ray) {
    MeshIntersection intersect;
    intersect.t = numeric_limits<float>::max();
    for (auto it = face_index.begin(); it != face_index.end(); ++it) {
        int index = *it;
        HalfEdgeEdge *edge = parent->getFaces()[index]->edge;
        Vector3f v0 = parent->getVertices()[edge->vertex->vertex_id]->position;
        Vector3f v1 = parent->getVertices()[edge->next->vertex->vertex_id]->position;
        Vector3f v2 = parent->getVertices()[edge->next->next->vertex->vertex_id]->position;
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
        // cout<<"det = "<<det<<endl;
        //        if (det < 1e-4) {
        //            continue;
        //        }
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

        if (t < intersect.t && t > 0.01) {
            intersect.is_hit = true;
            intersect.t = t;
            intersect.face_index = index;
            intersect.hit_pos = ray.position + t * ray.direction;
        }
    }
    return intersect;
}

Intersection MeshGroup::rayIntersect(Ray &ray) {
    Intersection intersect;
    intersect.t = numeric_limits<float>::max();
    for (auto it = face_index.begin(); it != face_index.end(); ++it) {
        int index = *it;
        HalfEdgeEdge *edge = parent->getFaces()[index]->edge;
        Vector3f v0 = parent->getVertices()[edge->vertex->vertex_id]->position;
        Vector3f v1 = parent->getVertices()[edge->next->vertex->vertex_id]->position;
        Vector3f v2 = parent->getVertices()[edge->next->next->vertex->vertex_id]->position;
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
        // cout<<"det = "<<det<<endl;
        //        if (det < 1e-4) {
        //            continue;
        //        }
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

        if (t < intersect.t && t > 0.01) {
            intersect.is_hit = true;
            intersect.t = t;
        }
    }
    return intersect;
}

}
