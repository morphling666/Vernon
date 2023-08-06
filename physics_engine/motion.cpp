#include "motion.h"
#include <iostream>

namespace Vernon {
namespace PhysicsEngine {

void Motion::setFrame(float fps) { frame_interval = 1.0f / fps; }

void Motion::addObject(std::shared_ptr<Geometry::Object> &obj) {
    if (obj->trait != Geometry::VOXEL_MESH) {
        std::shared_ptr<Geometry::PolygonMesh> poly = std::dynamic_pointer_cast<Geometry::PolygonMesh>(obj);
        //        if (poly->physical_elem) {
        //            poly->physical_elem->initStatus();
        //            objects.emplace_back(poly->physical_elem);
        //        }
    }
}

void Motion::reset() {
    for (size_t i = 0; i < objects.size(); ++i) {
        objects[i]->resetStatus();
    }
}

void Motion::update() {
    for (size_t i = 0; i < objects.size(); ++i) {
        objects[i]->preprocessStatus(frame_interval);
    }
    for (size_t i = 0; i < objects.size(); ++i) {
        for (size_t j = i + 1; j < objects.size(); ++j) {
            objects[i]->collisionHandle(objects[j], frame_interval);
            objects[j]->collisionHandle(objects[i], frame_interval);
        }
    }
    for (size_t i = 0; i < objects.size(); ++i) {
        objects[i]->postprocessStatus();
    }
}

}
} // namespace Vernon
