#include "motion.h"
#include <iostream>
using namespace Eigen;
using namespace std;

namespace Vernon {

void Motion::setFrame(float fps) { frame_interval = 1.0f / fps; }

void Motion::addObject(shared_ptr<Object> &obj) {
    if (obj->trait != VOXEL_MESH) {
        shared_ptr<PolygonMesh> poly = dynamic_pointer_cast<PolygonMesh>(obj);
        unordered_map<string, MeshGroup> &mesh_group = poly->getMeshGroup();
        for (auto it = mesh_group.begin(); it != mesh_group.end(); ++it) {
            if (it->second.sim_elem) {
                it->second.sim_elem->initStatus();
                objects.emplace_back(it->second.sim_elem);
            }
        }
    }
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
