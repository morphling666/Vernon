#ifndef CUBE_H
#define CUBE_H

#include "mesh/polygon_mesh.h"

namespace Vernon {

class Cube : public PolygonMesh {
public:
    Cube();
    void quadMesh();
    void triangleMesh();
    ~Cube();

private:
    Eigen::Vector3f cube_vertex[8] = {
        {-0.5f, -0.5f, -0.5f}, {-0.5f, -0.5f, 0.5f},
        {0.5f, -0.5f, 0.5f},   {0.5f, -0.5f, -0.5f},

        {-0.5f, 0.5f, -0.5f},  {-0.5f, 0.5f, 0.5f},
        {0.5f, 0.5f, 0.5f},    {0.5f, 0.5f, -0.5f},
    };
};

}

#endif
