#ifndef VERNON_WORLD_NAME_H
#define VERNON_WORLD_NAME_H

#include <string>
#include <string_view>

namespace vernon::world {

/// What a person calls the entity; not unique, and not how entities refer to one another.
struct Name {
    static constexpr std::string_view type_name = "vernon:Name";

    std::string value;
};

} // namespace vernon::world

#endif
