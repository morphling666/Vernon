#include "program/core/program_binding.h"

#include <algorithm>
#include <limits>

namespace vernon::program::binding_detail {

Result<Unit, std::string> validateParameterSlots(const std::vector<ProgramParameter> &parameters) {
    u32 slot_count = 0;
    for (const ProgramParameter &parameter : parameters) {
        if (parameter.slot == std::numeric_limits<u32>::max()) {
            return Err("Program reflection contains an invalid maximum parameter slot");
        }
        slot_count = std::max(slot_count, parameter.slot + 1);
    }
    std::vector<bool> occupied(slot_count);
    for (const ProgramParameter &parameter : parameters) {
        if (occupied[parameter.slot]) {
            return Err("Program reflection contains duplicate parameter slot " + std::to_string(parameter.slot));
        }
        occupied[parameter.slot] = true;
    }
    return Ok(unit);
}

} // namespace vernon::program::binding_detail
