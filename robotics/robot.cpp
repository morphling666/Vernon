#include "robot.h"
namespace Vernon {
namespace Robotics {

Robot::Robot(const std::string &filename) {
    URDFLoader loader(filename);
    loader >> *this;
}

} // namespace Robotics
} // namespace Vernon
