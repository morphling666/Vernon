#include "primitive_wrapper.h"
#include "geometry/arrow.h"
#include "geometry/cone.h"
#include "geometry/cube.h"
#include "geometry/curve.h"
#include "geometry/cylinder.h"
#include "geometry/plane.h"
#include "geometry/sphere.h"

namespace Vernon {

class PrimitiveWrapper::PrimitiveWrapperImpl {
public:
    PrimitiveWrapperImpl() {}
    std::shared_ptr<Geometry::Primitive> primitive;
};

enum class NativePrimitive {
    Vertex,
    Edge,
    Face,
    Curve,
    PolygonMesh,
    Plane,
    Cube,
    Sphere,
    Cone,
    Cylinder,
    Arrow,
};

PrimitiveWrapper::PrimitiveWrapper(std::uint32_t ptype) : _impl(std::make_shared<PrimitiveWrapperImpl>()) {
    switch (static_cast<NativePrimitive>(ptype)) {
    case NativePrimitive::Curve:
        _impl->primitive = std::make_shared<Geometry::Curve>();
        break;
    case NativePrimitive::PolygonMesh:
        _impl->primitive = std::make_shared<Geometry::PolygonMesh>();
        break;
    case NativePrimitive::Plane:
        _impl->primitive = std::make_shared<Geometry::Plane>();
        break;
    case NativePrimitive::Cube:
        _impl->primitive = std::make_shared<Geometry::Cube>();
        break;
    case NativePrimitive::Sphere:
        _impl->primitive = std::make_shared<Geometry::Sphere>();
        break;
    case NativePrimitive::Cone:
        _impl->primitive = std::make_shared<Geometry::Cone>();
        break;
    case NativePrimitive::Cylinder:
        _impl->primitive = std::make_shared<Geometry::Cylinder>();
        break;
    case NativePrimitive::Arrow:
        _impl->primitive = std::make_shared<Geometry::Arrow>();
        break;
    default:
        break;
    }
}

void PrimitiveWrapper::set_plane(float width, float height) const {
    if (auto plane = std::dynamic_pointer_cast<Geometry::Plane>(_impl->primitive)) {
        plane->resize(width, height);
    }
}

void PrimitiveWrapper::set_cube(float width, float height, float depth) const {
    if (auto cube = std::dynamic_pointer_cast<Geometry::Cube>(_impl->primitive)) {
        // cube->resize(width, height, depth);
    }
}

void PrimitiveWrapper::set_sphere(float radius) const {
    if (auto sphere = std::dynamic_pointer_cast<Geometry::Sphere>(_impl->primitive)) {
        // sphere->resize(radius);
    }
}

void PrimitiveWrapper::translate(const float *translation) const {
    _impl->primitive->translate(Eigen::Vector3f(translation));
}

void PrimitiveWrapper::rotate(float angle, const float *axis) const {
    _impl->primitive->rotate(angle, Eigen::Vector3f(axis));
}

void PrimitiveWrapper::scale(const float *sc) const { _impl->primitive->scale(Eigen::Vector3f(sc)); }

void PrimitiveWrapper::add_vertex(std::int32_t vid, const float *pos) const {
    if (auto mesh = std::dynamic_pointer_cast<Geometry::PolygonMesh>(_impl->primitive)) {
        mesh->addVertex(vid, Eigen::Vector3f(pos));
    }
}

void PrimitiveWrapper::add_face(std::int32_t fid, rust::Slice<const std::int32_t> orient_vertex_seq) const {
    if (auto mesh = std::dynamic_pointer_cast<Geometry::PolygonMesh>(_impl->primitive)) {
        mesh->addFace(fid, rustSlice2stdVector(orient_vertex_seq));
    }
}

void PrimitiveWrapper::finalize() const {
    if (auto mesh = std::dynamic_pointer_cast<Geometry::PolygonMesh>(_impl->primitive)) {
        mesh->meshFinalized();
    }
}

std::shared_ptr<Geometry::Primitive> PrimitiveWrapper::get_primitive() { return _impl->primitive; }

std::unique_ptr<PrimitiveWrapper> new_primitive(std::uint32_t ptype) {
    return std::make_unique<PrimitiveWrapper>(ptype);
}

} // namespace Vernon
