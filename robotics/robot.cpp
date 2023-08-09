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

void Robot::render(Scene *scene) { _skeleton.render(scene); }

void step(float delta_t) {}

} // namespace Robotics
} // namespace Vernon
