#include "Scene.h"

namespace Vernon {

// Coordinate::Coordinate() {
//    mode = MOVE_MODE;
//    origin.setZero();
//}

// Coordinate::Coordinate(const Coordinate &cd) {
//    mode = cd.mode;
//    origin = cd.origin;
//}

// Coordinate &Coordinate::operator=(const Coordinate &cd) {
//    mode = cd.mode;
//    origin = cd.origin;
//    return *this;
//}

Object::Object(Primitive *parent_) : Primitive(parent_) {}

Object::Object(const Object &obj) {
    //    hasSelected = obj.hasSelected;
    //    viewers = obj.viewers;
    //    coord = obj.coord;
    //    topBoundBox = obj.topBoundBox;
    //    lightMVP = obj.lightMVP;
    //    shadowMapTexture = obj.shadowMapTexture;
    //    gBuffer = obj.gBuffer;
    //    model = obj.model;
    //    translation = obj.translation;
    //    scale = obj.scale;
    //    rotation = obj.rotation;
    //    colidable = obj.colidable;
    //    freeze = obj.freeze;
    name = obj.name;
    trait = obj.trait;
    viewers = obj.viewers;
    aabb = obj.aabb;
    centroid = obj.centroid;
    transform = obj.transform;
    colidable = obj.colidable;
    freeze = obj.freeze;
    parent = obj.parent;
}

Object &Object::operator=(const Object &obj) {
    //    hasSelected = obj.hasSelected;
    //    viewers = obj.viewers;
    //    coord = obj.coord;
    //    topBoundBox = obj.topBoundBox;
    //    lightMVP = obj.lightMVP;
    //    shadowMapTexture = obj.shadowMapTexture;
    //    gBuffer = obj.gBuffer;
    //    model = obj.model;
    //    translation = obj.translation;
    //    scale = obj.scale;
    //    rotation = obj.rotation;
    //    colidable = obj.colidable;
    //    freeze = obj.freeze;
    name = obj.name;
    trait = obj.trait;
    viewers = obj.viewers;
    aabb = obj.aabb;
    centroid = obj.centroid;
    transform = obj.transform;
    colidable = obj.colidable;
    freeze = obj.freeze;
    parent = obj.parent;
    return *this;
}

void Object::renderVertex() {}

void Object::renderEdge() {}

void Object::renderFace() {}

void Object::renderNormal() {}

void Object::renderGeodesic() {}

void Object::renderSilhouette() {}

void Object::render(int renderMode) {
    if (renderMode & ENABLE_FACE)
        renderFace();
    if (renderMode & ENABLE_EDGE) {
        renderEdge();
        // renderNormal();
    }
    if (renderMode & ENABLE_NORMAL)
        renderNormal();
    if (renderMode & ENABLE_VERTEX)
        renderVertex();
    if (renderMode & ENABLE_GEODESIC)
        renderGeodesic();
}

void Object::objectTranslate(const Eigen::Vector3f &offset) { transform.translate(offset); }

void Object::objectScale(const Eigen::Vector3f &sc) { transform.scale(sc); }

void Object::objectRotate(float angle, const Eigen::Vector3f &axis) { transform.rotate(angle, axis); }

void Object::objectTransform(const Eigen::Matrix4f &trans) {
    Eigen::Vector3f translate_vec(trans(0, 3), trans(1, 3), trans(2, 3));
    transform.translate(translate_vec);
    Eigen::Vector3f scale_vec;
    Eigen::Matrix4f rotation = Eigen::Matrix4f::Identity();
    for (int i = 0; i < 3; ++i) {
        for (int j = 0; j < 3; ++j) {
            if (i != j)
                rotation(i, j) = trans(i, j);
        }
    }
    for (int i = 0; i < 3; ++i) {
        float val1 = rotation((i + 1) % 3, i);
        float val2 = rotation((i + 2) % 3, i);
        rotation(i, i) = std::sqrt(1.0 - val1 * val1 - val2 * val2);
        scale_vec(i) = trans(i, i) / rotation(i, i);
    }
    transform.rotate(rotation);
    transform.scale(scale_vec);
}

// void Object::applyMaterial(const std::shared_ptr<Material> &material) {}

// void Object::resetMaterial() {}

// void Object::applyPhysicalTrait(const std::shared_ptr<PhysicalElement> &pe) {}

// void Object::resetPhysicalTrait() {}

void Object::generateUV() {}

void Object::smooth(int level, bool is_global) {}

void Object::subdivision(SubdivisionType type, int level) {}

void Object::generateLOD(int level) {}

void Object::addToScene(Scene *scene) { viewers = scene; }

} // namespace Vernon
