#ifndef VERNON_GEOMETRY_H
#define VERNON_GEOMETRY_H

#include "common/capsule_collider.hpp"

#include "cube.h"
#include "curve.h"
#include "cylinder.h"
#include "plane.h"
#include "sphere.h"
#include "surface_mesh/box_mesh.h"
#include "surface_mesh/plane_mesh.h"
#include "surface_mesh/sphere_mesh.h"
#include "surface_mesh/surface_mesh.h"
// #include "surface_mesh/cylinder_mesh.h"
#include "surface_mesh/capsule_mesh.h"

namespace Vernon {
namespace Geometry {

// TODO: CylinderCollider, ConvexhullCollider need to be added
template <typename T>
using Colliders3 = ColliderGroup<T, 3, BoxCollider<T, 3>, SphereCollider<T, 3>, CapsuleCollider<T, 3>>;

template <typename T>
using Colliders2 = ColliderGroup<T, 2, BoxCollider<T, 2>, SphereCollider<T, 2>, CapsuleCollider<T, 2>>;

using Colliders3f = Colliders3<float>;
using Colliders3d = Colliders3<double>;

using Colliders2f = Colliders2<float>;
using Colliders2d = Colliders2<double>;

using Geometries = GeometryGroup<Curve, PolygonMesh, SphereMesh, Cube, Cylinder, Plane, SurfaceMesh, PlaneMesh, BoxMesh,
                                 SphereSurfaceMesh, CapsuleMesh>;

} // namespace Geometry
} // namespace Vernon

#endif