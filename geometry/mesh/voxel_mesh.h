#ifndef VOXEL_MESH_H
#define VOXEL_MESH_H

#include "triangle_mesh.h"

namespace Vernon {
namespace Geometry {
class VoxelMesh : public Primitive {
public:
    VoxelMesh();
    ~VoxelMesh() {}

protected:
    TriangleMesh triangular_mesh;
};
} // namespace Geometry
} // namespace Vernon

#endif // VOXEL_MESH_H
