#ifndef VERNON_TRANSMISSION_H
#define VERNON_TRANSMISSION_H

#include "scene/object.h"

namespace vernon {
namespace physics {
namespace kinematics {

enum class TransmissionType { SimpleTransmission };
enum class ControlPortType { Effort, Position, Velocity };

struct ActuatorParam {
    std::string name;
    double mechanical_reduction{0};
};

struct TransmissionJointParam {
    std::string name;
    ControlPortType hardware_interface{ControlPortType::Effort};
};

struct TransmissionParam {
    std::string name;
    TransmissionType type{TransmissionType::SimpleTransmission};
    ActuatorParam actuator_param;
    TransmissionJointParam joint_param;
};

class Actuator : public Object {
public:
    Actuator(TransmissionParam param);
    const TransmissionParam &transmissionParam() const { return param_; }

private:
    TransmissionParam param_;
};

} // namespace kinematics

} // namespace physics
} // namespace vernon

#endif