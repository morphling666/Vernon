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

void Motion::reset() {
    for (int i = 0; i < rigid_objects.size(); ++i) {
        rigid_objects[i].obj->get_mesh()->updateVertex(
            rigid_objects[i].init_particle);
        rigid_objects[i].resetStatus();
    }
    for (int i = 0; i < cloth_objects.size(); ++i) {
        cloth_objects[i].obj->get_mesh()->updateVertex(
            cloth_objects[i].init_points);
        cloth_objects[i].resetStatus();
    }
}

void Motion::update() {
    for (int i = 0; i < rigid_objects.size(); ++i) {
        rigid_objects[i].updateStatus(frame_interval);
        for (int j = 0; j < rigid_objects.size(); ++j) {
            if (i != j) {
                rigid_objects[i].rigidContact(rigid_objects[j], frame_interval);
            }
        }
        // rigid_objects[i].updateStatus(frame_interval);
        rigid_objects[i].updateParticle();
        rigid_objects[i].obj->get_mesh()->updateVertex(
            rigid_objects[i].particle);
    }
    for (int i = 0; i < cloth_objects.size(); ++i) {
        cloth_objects[i].updateStatus(frame_interval);
        cloth_objects[i].obj->get_mesh()->updateVertex(cloth_objects[i].points);
    }
}

void Motion::addCloth(Object *obj) {
    Cloth cloth(obj);
    cloth_objects.emplace_back(cloth);
}
