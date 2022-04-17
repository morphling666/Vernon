#include "motion.h"
#include <iostream>
using namespace Eigen;
using namespace std;

void Motion::setFrame(float fps) { frame_interval = 1.0f / fps; }

void Motion::addRigidObject(Object *obj) {
    RigidBody rigid(obj);
    rigid.recordInitState();
    rigid_objects.emplace_back(rigid);
}

void Motion::addObject(Object *obj) {
    Material *m = obj->get_mesh()->getMaterial();
    m->sim_elem->initStatus();
    //    switch (m->sim_elem->trait) {
    //    case RIGID_BODY:
    //    {
    //        RigidBody *rigid = dynamic_cast<RigidBody *>(m->sim_elem);
    //        rigid->recordInitState();
    //        printf("rigid here\n");
    //        break;
    //    }
    //    default:
    //        break;
    //    }
    objects.emplace_back(m->sim_elem);
}

void Motion::reset() {
    for (int i = 0; i < objects.size(); ++i) {
        objects[i]->resetStatus();
    }
}

void Motion::update() {
    for (int i = 0; i < objects.size(); ++i) {
        objects[i]->preprocessStatus(frame_interval);
    }
    for (int i = 0; i < objects.size(); ++i) {
        for (int j = i + 1; j < objects.size(); ++j) {
            objects[i]->collisionHandle(objects[j], frame_interval);
            objects[j]->collisionHandle(objects[i], frame_interval);
        }
    }
    for (int i = 0; i < objects.size(); ++i) {
        objects[i]->postprocessStatus();
    }
}

void Motion::addCloth(Object *obj) {
    Cloth cloth(obj);
    cloth_objects.emplace_back(cloth);
}
