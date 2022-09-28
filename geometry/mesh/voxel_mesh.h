#ifndef VOXEL_MESH_H
#define VOXEL_MESH_H

#include "triangle_mesh.h"

namespace Vernon {

class VoxelMesh: public Object
{
public:
    VoxelMesh();
    ~VoxelMesh() {}
protected:
    TriangleMesh triangular_mesh;

};

}

#endif // VOXEL_MESH_H
