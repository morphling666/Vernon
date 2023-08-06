#include "scene.h"
#include "urdf_loader.h"

namespace Vernon {
namespace Robotics {

Robot::Robot(const std::string &filename) {
    URDFLoader loader(filename);
    loader >> *this;
    //    for (auto it = _skeleton.getJoints().begin(); it != _skeleton.getJoints().end(); ++it) {
    //        if (std::dynamic_pointer_cast<Kinematic::RevolauteJoint>(it->second)) {

    //        } else if (std::dynamic_pointer_cast<Kinematic::ContinousJoint>(it->second)) {

    //        } else if (std::dynamic_pointer_cast<Kinematic::PrismaticJoint>(it->second)) {

    //        } else if (std::dynamic_pointer_cast<Kinematic::PlanarJoint>(it->second)) {

    //        }
    //    }
}

void Robot::addToScene(Scene *scene_) {
    for (auto it = _skeleton.getLinks().begin(); it != _skeleton.getLinks().end(); ++it) {
        for (auto &geo : it->second->getGeometry()) {
            geo->addToScene(scene_);
        }
    }
}

void Robot::render() { _skeleton.render(); }

void step(float delta_t) {}

} // namespace Robotics
} // namespace Vernon
