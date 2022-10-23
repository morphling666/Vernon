#include "Scene.h"

namespace Vernon {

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
