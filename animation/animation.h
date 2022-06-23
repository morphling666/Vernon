#ifndef ANIMATION_H
#define ANIMATION_H

#include "basic_shape/mesh/mesh.h"

class Animation {
    void setFrame(float frame);
    void update();
    void reset();
    void addAnimationObject();
    std::vector<Mesh *> meshes;
    float interval;
};

#endif
