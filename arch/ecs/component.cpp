#include "component.h"

namespace Vernon {
namespace ECS {

uint32_t current_comp_id = 0;
std::unordered_map<std::type_index, uint32_t> component_type_id;

ArhceTypeID arche_type_id = 0;
std::unordered_map<std::unordered_set<ComponentID>, ArhceTypeID, SetHash<uint32_t>> arche_type_to_id;

ArhceTypeID allocateArcheID(const std::unordered_set<ComponentID> &comp_set) {
    if (arche_type_to_id.find(comp_set) == arche_type_to_id.end())
        arche_type_to_id[comp_set] = arche_type_id++;
    return arche_type_to_id[comp_set];
}

void ArcheTypeBase::addEntity(Entity entity, bool call_ctor) {
    if (entity_set.find(entity) == entity_set.end()) {
        entity_set.insert(entity);
        int offset = allocateChunkOffset();
        usage_status.insert(offset);
        chunk_offset[entity] = offset;
        if (call_ctor) {
            constructEntity(offset);
        }
    }
}
void ArcheTypeBase::removeEntity(Entity entity, bool call_dtor) {
    if (entity_set.find(entity) != entity_set.end()) {
        entity_set.erase(entity);
        int offset = chunk_offset[entity];
        usage_status.erase(offset);
        chunk_offset.erase(entity);
        if (call_dtor) {
            deconstructEntity(offset);
        }
    }
}

} // namespace ECS
} // namespace Vernon