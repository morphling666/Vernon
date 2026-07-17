#ifndef VERNON_MESH_COLLIDER_H
#define VERNON_MESH_COLLIDER_H

#include "collider.hpp"
#include "geometry/surface_mesh/surface_mesh.h"

namespace vernon::geometry {

/// \brief mesh collider
template <typename T, int DIM> class MeshCollider : public ShapeTrait<T, DIM> {
public:
    MeshCollider(const SurfaceMesh *mesh) : ShapeTrait<T, DIM>(), mesh_(mesh) {}

private:
    const SurfaceMesh *mesh_{nullptr};
};

} // namespace vernon::geometry

#endif