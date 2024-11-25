#ifndef VERNON_CAPSULE_MESH_H
#define VERNON_CAPSULE_MESH_H

#include "geometry/common/capsule.hpp"
#include "surface_mesh.h"

namespace Vernon {
namespace Geometry {

class CapsuleMesh : public SurfaceMesh {
public:
    CapsuleMesh(float radius, float length);
    CapsuleMesh(Capsule3f capsule);
    const Capsule3f &param() const { return _capsule; }

private:
    void constructMesh();
    Capsule3f _capsule;
};

} // namespace Geometry
} // namespace Vernon

#endif