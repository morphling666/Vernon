#include "component.h"

namespace Vernon {
namespace ECS {

// uint32_t current_comp_id = 0;
// std::unordered_map<std::type_index, uint32_t> component_type_id;

// ArhceTypeID arche_type_id = 0;
// std::unordered_map<std::unordered_set<ComponentID>, ArhceTypeID, SetHash<uint32_t>> arche_type_to_id;

ArhceTypeID allocateArcheID(const std::unordered_set<ComponentID> &comp_set) {
    if (arche_type_to_id.find(comp_set) == arche_type_to_id.end())
        arche_type_to_id[comp_set] = arche_type_id++;
    return arche_type_to_id[comp_set];
}

} // namespace ECS
} // namespace Vernon