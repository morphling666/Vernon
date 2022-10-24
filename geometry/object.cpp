#include "Scene.h"

namespace Vernon {

Coordinate::Coordinate() {
   mode = MOVE_MODE;
   origin.setZero();
//   move_x.reset(new Coordinator());
//   move_x->rotate(PI / 2.0, Eigen::Vector3f(0.0, 0.0, 1.0));
//   move_y.reset(new Coordinator());
//   move_z.reset(new Coordinator());
//   move_z->rotate(PI / 2.0, Eigen::Vector3f(1.0, 0.0, 0.0));
}

Coordinate::Coordinate(const Coordinate &cd) {
    mode = cd.mode;
    origin = cd.origin;
}

Coordinate &Coordinate::operator=(const Coordinate &cd) {
    mode = cd.mode;
    origin = cd.origin;
    return *this;
}

Object::Object() {}

Object::Object(const Object &obj) {
    hasSelected = obj.hasSelected;
    viewers = obj.viewers;
    coord = obj.coord;
    topBoundBox = obj.topBoundBox;
    lightMVP = obj.lightMVP;
    shadowMapTexture = obj.shadowMapTexture;
    gBuffer = obj.gBuffer;
    model = obj.model;
    translation = obj.translation;
    scale = obj.scale;
    rotation = obj.rotation;
    colidable = obj.colidable;
    freeze = obj.freeze;
}

Object &Object::operator=(const Object &obj) {
    hasSelected = obj.hasSelected;
    viewers = obj.viewers;
    coord = obj.coord;
    topBoundBox = obj.topBoundBox;
    lightMVP = obj.lightMVP;
    shadowMapTexture = obj.shadowMapTexture;
    gBuffer = obj.gBuffer;
    model = obj.model;
    translation = obj.translation;
    scale = obj.scale;
    rotation = obj.rotation;
    colidable = obj.colidable;
    freeze = obj.freeze;
    return *this;
}

void Object::renderVertex() {}

void Object::renderEdge() {}

void Object::renderFace() {}

void Object::renderNormal() {}

void Object::renderCoordinates() {}

void Object::renderGeodesic() {}

void Object::renderSilhouette() {}

void Object::render(int renderMode) {
    if (renderMode & ENABLE_COORD)
        renderCoordinates();
    if (renderMode & ENABLE_FACE)
        renderFace();
    if (renderMode & ENABLE_EDGE) {
        renderEdge();
        // renderNormal();
    }
    if (renderMode & ENABLE_NORMAL)
        renderNormal();
    if (renderMode & ENABLE_GEODESIC)
        renderGeodesic();
}

void Object::applyMaterial(const std::shared_ptr<Material> &material) {}

void Object::resetMaterial() {}

void Object::applyPhysicalTrait(const std::shared_ptr<PhysicalElement> &pe) {}

void Object::resetPhysicalTrait() {}

void Object::generateUV() {}

void Object::smooth(int level, bool is_global) {

}

void Object::subdivision(SubdivisionType type, int level) {

}

void Object::generateLOD(int level) {

}

void Object::addToScene(Scene *scene) {
    viewers = scene;
}


}
