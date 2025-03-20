#include "transmission.h"

namespace vernon {
namespace physics {
namespace kinematics {

Actuator::Actuator(TransmissionParam param) : Object(param.actuator_param.name), param_(std::move(param)) {}

} // namespace kinematics

} // namespace physics
} // namespace vernon