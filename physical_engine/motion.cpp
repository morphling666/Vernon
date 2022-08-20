#include "motion.h"
#include <iostream>
using namespace Eigen;
using namespace std;

namespace Vernon {

void Motion::setFrame(float fps) { frame_interval = 1.0f / fps; }

void Motion::addObject(Object *obj) {
//    if (obj_set.find(obj) == obj_set.end()) {
//        obj_set.insert(obj);
//        Material *m = obj->get_mesh()->getMaterial();
//        m->sim_elem->initStatus();
//        objects.emplace_back(m->sim_elem);
//    }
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
