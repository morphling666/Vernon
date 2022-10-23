#include "Scene.h"

namespace Vernon {

Coordinate::Coordinate() {
   mode = MOVE_MODE;
   origin.setZero();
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

void Coordinate::render() {
//    switch (mode) {
//    case MOVE_MODE:
//        cube_center->renderFace();
//        move_x->renderFace();
//        move_y->renderFace();
//        move_z->renderFace();
//        break;
//    case SCALE_MODE:
//        cube_center->renderFace();
//        cube_x->renderFace();
//        cube_y->renderFace();
//        cube_z->renderFace();
//        scale_x->renderFace();
//        scale_y->renderFace();
//        scale_z->renderFace();
//        break;
//    case ROTATE_MODE:
//        rotate_x->renderFace();
//        rotate_y->renderFace();
//        rotate_z->renderFace();
//        break;
//    }
}

void Coordinate::hitWhichObject(const Ray &ray) {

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
