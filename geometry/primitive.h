#ifndef PRIMITIVE_H
#define PRIMITIVE_H

#include "utils/boundbox_new.h"
#include "utils/transform.h"

namespace Vernon {

struct Primitive {
    Primitive(Primitive *parent_ = nullptr) : parent(parent_) {}
    template <typename IntersectionType> void rayIntersect(const Ray3f &ray, IntersectionType &intersection) {
        static_assert(std::is_base_of_v<Intersection, IntersectionType>,
                      "IntersectionType should be derived from Intersection");
        rayIntersection(ray, intersection);
    }
    // virtual void render() {}
    virtual ~Primitive() {}
    void setParent(Primitive *parent_) {
        parent = parent_;
        if (parent)
            transform.setParent(&parent->transform);
    }
    Eigen::Vector3f &getCentriod() { return centroid; }
    BoundBox3f &getBoundBox() { return aabb; }

    BoundBox3f aabb;
    VernonVector3 centroid;
    Transform transform;
    std::string name;
    Primitive *parent;

protected:
    virtual void rayIntersection(const Ray3f &ray, Intersection &intersection) {}
};

// struct MeshVertex : public Primitive {
//    MeshVertex(int id, const VernonVector3 &pos, const VernonVector3 &n) : vertex_id(id), position(pos), normal(n) {}
//    void assignUV(int port_id, const VernonVectorX &uv) {
//        if (uv.size() <= port_id) {
//            uvs.resize(port_id + 1);
//        }
//        uvs[port_id] = uv;
//    }
//    template <typename... Args> void emplaceBackUV(Args &&...uv) { uvs.emplace_back(uv...); }
//    int vertex_id;
//    VernonVector3 position;
//    VernonVector3 normal;
//    std::vector<VernonVectorX> uvs;
//};

// struct MeshEdge : public Primitive {
//    int edge_id;
//    std::pair<int, int> endpoints;
//};

// struct MeshFace : public Primitive {
//    MeshFace(int id, const std::vector<int> &vertex_idx) : face_id(id), vertex_indice(vertex_idx) {}
//    int face_id;
//    VernonVector3 normal;
//    std::vector<int> vertex_indice;
//};

} // namespace Vernon

#endif
