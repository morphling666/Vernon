#include "motor.h"

#include <cmath>

namespace vernon {
namespace physics {

Result<Unit, std::string> MotorAsset::validate() const {
    if (!std::isfinite(kp) || !std::isfinite(kv) || kp < 0.0 || kv < 0.0) {
        return Err(std::string("a motor's gains must be finite and not negative"));
    }
    if (control == MotorControl::Torque && (kp != 0.0 || kv != 0.0)) {
        return Err(std::string("a torque motor takes no gains"));
    }
    if (control == MotorControl::Position && kp == 0.0) {
        return Err(std::string("a position motor needs kp"));
    }
    if (control == MotorControl::Velocity && (kv == 0.0 || kp != 0.0)) {
        return Err(std::string("a velocity motor needs kv and takes no kp"));
    }
    if (std::isnan(effort_limit) || effort_limit <= 0.0) {
        return Err(std::string("a motor's effort_limit must be positive"));
    }
    if (dc && !(std::isfinite(dc->saturation_effort) && dc->saturation_effort > 0.0 &&
                std::isfinite(dc->velocity_limit) && dc->velocity_limit > 0.0)) {
        return Err(std::string("a DC motor's saturation_effort and velocity_limit must be finite and positive"));
    }
    if (!std::isfinite(rotor_inertia) || rotor_inertia < 0.0) {
        return Err(std::string("a motor's rotor_inertia must be finite and not negative"));
    }
    return Ok(unit);
}

} // namespace physics
} // namespace vernon
