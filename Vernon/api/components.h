#ifndef VERNON_API_COMPONENTS_H
#define VERNON_API_COMPONENTS_H

#include "utils/option.hpp"
#include "utils/result.hpp"
#include "world/schedule.h"

#include <string>
#include <string_view>
#include <vector>

namespace vernon::api {

/// A component as a system declares it: the type name schedules order systems by, and whether a derivation derives it.
struct BoundComponent {
    std::string type;
    bool derived{false};
};

/// The component of the schema Struct `name`, as the API's Structs name them; none for another name.
Option<BoundComponent> boundComponent(std::string_view name);

/// The schema Struct names of every component the generic externs reach, in schema order.
std::vector<std::string_view> componentSchemas();

/// Adds the components a system reads and writes, by schema Struct name, to `declaration`: a written component is also
/// read, and a read derived one lists in `derived`. Fails, naming the system, for a name no component has or a written
/// derived component.
Result<Unit, std::string> declareComponents(world::SystemDeclaration &declaration,
                                            const std::vector<std::string> &reads,
                                            const std::vector<std::string> &writes);

} // namespace vernon::api

#endif
