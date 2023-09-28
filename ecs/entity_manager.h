#pragma once

#include "component.h"

#include <type_traits>
#include <typeindex>
#include <unordered_map>

namespace Vernon {
namespace ECS {

class EntityManager {
public:
    template <typename AType> Entity createEntity() {
        uint32_t sig = AType{}.signature;
        Entity id = getEntity(sig);
        if (arche_id_to_arche.find(sig) == arche_id_to_arche.end()) {
            arche_id_to_arche[sig] = std::make_shared<AType>();
        }
        entity_to_arche[id] = arche_id_to_arche[sig];
        arche_id_to_arche[sig]->addEntity(id);
        return id;
    }
    template <typename T> void addComponent(Entity id) {
        if (entity_to_arche[id]->hasComponent<T>())
            return;
        std::set<TypeID> comp_ids = entity_to_arche[id]->comp_ids;
        TypeID type_id = getTypeID<T>();
        comp_ids.insert(type_id);
        std::shared_ptr<ArcheTypeBase> prev_arche = entity_to_arche[id];
        if (arche_type_to_id.find(comp_ids) != arche_type_to_id.end()) {
            // find arche type
            TypeID sig = arche_type_to_id[comp_ids];
            entity_to_arche[id]->removeEntity(id, false);
            entity_to_arche[id] = arche_id_to_arche[sig];
            arche_id_to_arche[sig]->addEntity(id, false);
        } else {
            std::shared_ptr<ArcheTypeBase> new_type = std::make_shared<ArcheTypeBase>();
            new_type->comp_ids = comp_ids;
            new_type->ctors = entity_to_arche[id]->ctors;
            new_type->dtors = entity_to_arche[id]->dtors;
            new_type->ctors[type_id] = [&](void *addr) { return new (addr) T; };
            new_type->dtors[type_id] = [&](void *addr) { reinterpret_cast<T *>(addr)->~T(); };
            new_type->addEntity(id, false);
            TypeID sig = new_type->getArcheID();
            entity_to_arche[id]->removeEntity(id, false);
            arche_id_to_arche[sig] = new_type;
            entity_to_arche[id] = new_type;
            entity_to_arche[id]->chunk[type_id].setElementSize(sizeof(T));
            entity_to_arche[id]->chunk[type_id].allocate<T>(id);
        }
        for (auto it = prev_arche->chunk.begin(); it != prev_arche->chunk.end(); ++it) {
            int elem_size = it->second.elem_size;
            uint64_t offset = id & 0x00000000ffffffff;
            entity_to_arche[id]->chunk[it->first].setElementSize(elem_size);
            void *new_data = entity_to_arche[id]->chunk[it->first].extendTo(id);
            memmove(new_data, it->second.data.data() + elem_size * offset, elem_size);
        }
    }
    template <typename T> T &getComponent(Entity id) { return entity_to_arche[id]->getComponent<T>(id); }
    template <typename T> void removeComponent(Entity id) {
        std::set<TypeID> comp_ids = entity_to_arche[id]->comp_ids;
        TypeID type_id = getTypeID<T>();
        comp_ids.erase(type_id);
        std::shared_ptr<ArcheTypeBase> prev_arche = entity_to_arche[id];
        if (arche_type_to_id.find(comp_ids) != arche_type_to_id.end()) {
            // find arche type
            TypeID sig = arche_type_to_id[comp_ids];
            entity_to_arche[id]->removeEntity(id, false);
            entity_to_arche[id] = arche_id_to_arche[sig];
            arche_id_to_arche[sig]->addEntity(id, false);
        } else {
            std::shared_ptr<ArcheTypeBase> new_type = std::make_shared<ArcheTypeBase>();
            new_type->comp_ids = comp_ids;
            new_type->ctors = entity_to_arche[id]->ctors;
            new_type->dtors = entity_to_arche[id]->dtors;
            new_type->ctors.erase(type_id);
            new_type->dtors.erase(type_id);
            new_type->addEntity(id, false);
            TypeID sig = new_type->getArcheID();
            entity_to_arche[id]->removeEntity(id, false);
            arche_id_to_arche[sig] = new_type;
            entity_to_arche[id] = new_type;
        }
        for (auto it = prev_arche->chunk.begin(); it != prev_arche->chunk.end(); ++it) {
            if (it->first != type_id) {
                int elem_size = it->second.elem_size;
                uint64_t offset = id & 0x00000000ffffffff;
                entity_to_arche[id]->chunk[it->first].setElementSize(elem_size);
                void *new_data = entity_to_arche[id]->chunk[it->first].extendTo(id);
                memmove(new_data, it->second.data.data() + elem_size * offset, elem_size);
            }
        }
    }
    template <typename... Args, typename Func> void forEach(Func &&func) {
        std::tuple<Args...> type_list{Args{}...};
        std::unordered_set<Entity> entities = withAll<Args...>();
        for (auto it = entities.begin(); it != entities.end(); ++it) {
            entity_to_arche[*it]->forEach(type_list, std::forward<Func>(func));
        }
    }
    template <typename... Args> std::unordered_set<Entity> withAll() {
        std::tuple<Args...> type_list{Args{}...};
        std::unordered_set<Entity> entities;
        for (auto it = entity_to_arche.begin(); it != entity_to_arche.end(); ++it) {
            bool all_have = true;
            forEachTuple(type_list, [&](auto val) {
                using T = std::decay_t<decltype(val)>;
                if (!it->second->hasComponent<T>())
                    all_have = false;
            });
            if (all_have)
                entities.insert(it->first);
        }
        return entities;
    }
    template <typename... Args> std::unordered_set<Entity> withAny() {
        std::tuple<Args...> type_list{Args{}...};
        std::unordered_set<Entity> entities;
        for (auto it = entity_to_arche.begin(); it != entity_to_arche.end(); ++it) {
            bool have_any = false;
            forEachTuple(type_list, [&](auto val) {
                using T = std::decay_t<decltype(val)>;
                if (it->second->hasComponent<T>())
                    have_any = true;
            });
            if (have_any)
                entities.insert(it->first);
        }
        return entities;
    }
    template <typename... Args> std::unordered_set<Entity> withNone() {
        std::tuple<Args...> type_list{Args{}...};
        std::unordered_set<Entity> entities;
        for (auto it = entity_to_arche.begin(); it != entity_to_arche.end(); ++it) {
            bool have_none = true;
            forEachTuple(type_list, [&](auto val) {
                using T = std::decay_t<decltype(val)>;
                if (it->second->hasComponent<T>())
                    have_none = false;
            });
            if (have_none)
                entities.insert(it->first);
        }
        return entities;
    }
    Entity getEntity(TypeID signature) {
        TypeID low_id = low_entity_id[signature]++;
        return static_cast<uint64_t>(signature) << 32 | low_id;
    }
    void deleteEntity(Entity id) {
        entity_to_arche[id]->removeEntity(id);
        entity_to_arche.erase(id);
    }
    std::unordered_map<Entity, std::shared_ptr<ArcheTypeBase>> entity_to_arche;

    std::unordered_map<TypeID, std::shared_ptr<ArcheTypeBase>> arche_id_to_arche;
    std::unordered_map<TypeID, uint32_t> low_entity_id;
};

} // namespace ECS
} // namespace Vernon