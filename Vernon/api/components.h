#ifndef VERNON_API_COMPONENTS_H
#define VERNON_API_COMPONENTS_H

#include "utils/option.hpp"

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

} // namespace vernon::api

#endif
