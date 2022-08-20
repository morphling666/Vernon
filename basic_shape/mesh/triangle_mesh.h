#ifndef TRIANGLE_MESH_H
#define TRIANGLE_MESH_H

#include "polygon_mesh.h"

namespace Vernon {

class TriangleMesh: public PolygonMesh
{
public:
    TriangleMesh();
    void loopSubdivision();
    void subdivision(SubdivisionType type, int level) override;
};

}
#endif // TRIANGLE_MESH_H
