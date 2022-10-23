#ifndef COORDINATE_H
#define COORDINATE_H

#include "mesh/polygon_mesh.h"

namespace Vernon {

class Coordinator: public PolygonMesh {
public:
    Coordinator();
    void renderFace() override;
};

class Rotator: public PolygonMesh {
public:
    Rotator();
    void renderFace() override;
};

}


#endif
