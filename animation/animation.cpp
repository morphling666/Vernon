#include "animation.h"

void Animation::setFrame(float frame) {
    interval = 1000.0 / frame;
}

void Animation::update() {
    for(auto &mesh : meshes) {
        for(auto vertex_it = mesh->vertex_map.begin(); vertex_it != mesh->vertex_map.end(); ++vertex_it) {
            int i = 0;
            for(auto &joint : vertex_it->second->skin.joints) {
                vertex_it->second->position += vertex_it->second->skin.weights[i] * joint->bindPosMatrix;
                ++i;
            }
        }
    }
}

void Animation::reset() {

}

void Animation::addAnimationObject() {

}
