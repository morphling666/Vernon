#pragma once

#include "component.h"

#include <type_traits>
#include <typeindex>
#include <unordered_map>

namespace Vernon {
namespace ECS {

class EntityManager {
public:
    EntityManager() : current_idx(0) {}
    template <typename AType> Entity createEntity() {
        ArhceTypeID arche_id = AType::archeTypeID();
        if (arche_id_to_arche.find(arche_id) == arche_id_to_arche.end()) {
            arche_id_to_arche[arche_id] = std::make_shared<AType>();
        }
        Entity entity = getEntityID();
        entity_to_arche_id[entity] = arche_id;
        arche_id_to_arche[arche_id]->addEntity(entity);
        return entity;
    }
    // batch create
    template <typename AType> std::vector<Entity> createEntity(size_t num) {
        ArhceTypeID arche_id = AType::archeTypeID();
        if (arche_id_to_arche.find(arche_id) == arche_id_to_arche.end()) {
            arche_id_to_arche[arche_id] = std::make_shared<AType>();
        }
        std::vector<Entity> entity_vec(num);
        for (int i = 0; i < num; ++i) {
            Entity entity = getEntityID();
            entity_vec[i] = entity;
            entity_to_arche_id[entity] = arche_id;
            arche_id_to_arche[arche_id]->addEntity(entity);
        }
        return std::move(entity_vec);
    }
    template <typename T> void addComponent(Entity entity) {
        ArhceTypeID arche_id = entity_to_arche_id[entity];
        if (arche_id_to_arche[arche_id]->hasComponent<T>())
            return;
        std::unordered_set<ComponentID> comp_set = arche_id_to_arche[entity]->component_set;
        ComponentID comp_id = getComponentID<T>();
        comp_set.insert(comp_id);
        std::shared_ptr<ArcheTypeBase> &prev_arche = arche_id_to_arche[entity];
        int prev_offset = prev_arche->chunk_offset[entity];
        ArhceTypeID new_arche_id = 0;
        if (arche_type_to_id.find(comp_set) != arche_type_to_id.end()) {
            // find arche type
            new_arche_id = arche_type_to_id[comp_set];
            // remove entity from prev arche
            arche_id_to_arche[arche_id]->removeEntity(entity, false);
            // assign entity to new arche id
            entity_to_arche_id[entity] = new_arche_id;
            // add entity to new arche
            arche_id_to_arche[new_arche_id]->addEntity(entity, false);
        } else {
            // produce a new arche type
            std::shared_ptr<ArcheTypeBase> new_type = std::make_shared<ArcheTypeBase>();
            // init new arche tye
            new_type->component_set = comp_set;
            // copy ctors,copy_ctors and dtors
            new_type->ctors = arche_id_to_arche[arche_id]->ctors;
            new_type->copy_ctors = arche_id_to_arche[arche_id]->copy_ctors;
            new_type->dtors = arche_id_to_arche[arche_id]->dtors;
            // assign new compoent ctors,copy_ctors and dtors
            new_type->ctors[comp_id] = [](void *addr) { return new (addr) T; };
            new_type->copy_ctors[comp_id] = [](void *dst, void *src) { new (dst) T(*reinterpret_cast<T *>(src)); };
            new_type->dtors[comp_id] = [](void *addr) { reinterpret_cast<T *>(addr)->~T(); };
            new_type->addEntity(entity, false);
            new_arche_id = allocateArcheID(comp_set);
            // remove entity from prev arche
            arche_id_to_arche[arche_id]->removeEntity(entity, false);
            // assign entity to new arche type
            entity_to_arche_id[entity] = new_arche_id;
            arche_id_to_arche[new_arche_id] = new_type;
            // add entity to new arche type
            arche_id_to_arche[new_arche_id]->chunk[comp_id].setElementSize(sizeof(T));
        }
        // construct new component on chunk of new arche
        int new_offset = arche_id_to_arche[new_arche_id]->getChunkOffset(entity);
        arche_id_to_arche[new_arche_id]->constructComponent(comp_id, new_offset);
        // copy prev arche compoent to new arche component
        for (auto it = prev_arche->chunk.begin(); it != prev_arche->chunk.end(); ++it) {
            int elem_size = it->second.elem_size;
            arche_id_to_arche[new_arche_id]->chunk[it->first].setElementSize(elem_size);
            arche_id_to_arche[new_arche_id]->chunk[it->first].enlargeTo(
                new_offset, arche_id_to_arche[new_arche_id]->copy_ctors[it->first]);
            void *new_data = arche_id_to_arche[new_arche_id]->chunk[it->first].getAddress(new_offset);
            arche_id_to_arche[new_arche_id]->copy_ctors[it->first](new_data, it->second.data + elem_size * prev_offset);
            arche_id_to_arche[new_arche_id]->dtors[it->first](it->second.data + elem_size * prev_offset);
        }
    }
    template <typename T> T &getComponent(Entity entity) {
        ArhceTypeID arche_id = entity_to_arche_id[entity];
        return arche_id_to_arche[arche_id]->getComponent<T>(entity);
    }
    template <typename T> void removeComponent(Entity entity) {
        ArhceTypeID arche_id = entity_to_arche_id[entity];
        std::unordered_set<ComponentID> comp_set = arche_id_to_arche[arche_id]->component_set;
        ComponentID comp_id = getComponentID<T>();
        // component T is not in entity's compoent set
        if (!comp_set.count(comp_id))
            return;
        comp_set.erase(comp_id);
        std::shared_ptr<ArcheTypeBase> prev_arche = arche_id_to_arche[arche_id];
        int prev_offset = prev_arche->chunk_offset[entity];
        ArhceTypeID new_arche_id = 0;
        if (arche_type_to_id.find(comp_set) != arche_type_to_id.end()) {
            // find arche type
            new_arche_id = arche_type_to_id[comp_set];
            // remove entity from prev arche
            arche_id_to_arche[arche_id]->removeEntity(entity, false);
            // add entity to new arhce
            entity_to_arche_id[entity] = new_arche_id;
            arche_id_to_arche[new_arche_id]->addEntity(entity, false);
        } else {
            std::shared_ptr<ArcheTypeBase> new_type = std::make_shared<ArcheTypeBase>();
            new_type->component_set = comp_set;
            new_type->ctors = arche_id_to_arche[arche_id]->ctors;
            new_type->copy_ctors = arche_id_to_arche[arche_id]->copy_ctors;
            new_type->dtors = arche_id_to_arche[arche_id]->dtors;
            new_type->ctors.erase(comp_id);
            new_type->copy_ctors.erase(comp_id);
            new_type->dtors.erase(comp_id);
            new_type->addEntity(entity, false);
            // allocate new arche type id
            new_arche_id = allocateArcheID(comp_set);
            // remove entity from prev arche
            arche_id_to_arche[arche_id]->removeEntity(entity, false);
            // add entity to new arhce
            arche_id_to_arche[new_arche_id] = new_type;
            entity_to_arche_id[entity] = new_arche_id;
        }
        // construct new component on chunk of new arche
        int new_offset = arche_id_to_arche[new_arche_id]->getChunkOffset(entity);
        for (auto it = prev_arche->chunk.begin(); it != prev_arche->chunk.end(); ++it) {
            if (it->first != comp_id) {
                int elem_size = it->second.elem_size;
                arche_id_to_arche[new_arche_id]->chunk[it->first].setElementSize(elem_size);
                arche_id_to_arche[new_arche_id]->chunk[it->first].enlargeTo(
                    new_offset, arche_id_to_arche[new_arche_id]->copy_ctors[it->first]);
                void *new_data = arche_id_to_arche[new_arche_id]->chunk[it->first].getAddress(new_offset);
                arche_id_to_arche[new_arche_id]->copy_ctors[it->first](new_data,
                                                                       it->second.data + elem_size * prev_offset);
                arche_id_to_arche[new_arche_id]->dtors[it->first](it->second.data + elem_size * prev_offset);
            } else {
                it->second.deallocate(arche_id_to_arche[arche_id]->dtors[comp_id], prev_offset);
            }
        }
    }
    // template <typename... Args, typename Func> void forEach(Func &&func) {
    //     std::tuple<Args...> type_list{Args{}...};
    //     std::unordered_set<Entity> entities = withAll<Args...>();
    //     for (auto it = entities.begin(); it != entities.end(); ++it) {
    //         entity_to_arche[*it]->forEach(type_list, std::forward<Func>(func));
    //     }
    // }
    // template <typename... Args> std::unordered_set<Entity> withAll() {
    //     std::tuple<Args...> type_list{Args{}...};
    //     std::unordered_set<Entity> entities;
    //     for (auto it = entity_to_arche.begin(); it != entity_to_arche.end(); ++it) {
    //         bool all_have = true;
    //         forEachTuple(type_list, [&](auto val) {
    //             using T = std::decay_t<decltype(val)>;
    //             if (!it->second->hasComponent<T>())
    //                 all_have = false;
    //         });
    //         if (all_have)
    //             entities.insert(it->first);
    //     }
    //     return entities;
    // }
    // template <typename... Args> std::unordered_set<Entity> withAny() {
    //     std::tuple<Args...> type_list{Args{}...};
    //     std::unordered_set<Entity> entities;
    //     for (auto it = entity_to_arche.begin(); it != entity_to_arche.end(); ++it) {
    //         bool have_any = false;
    //         forEachTuple(type_list, [&](auto val) {
    //             using T = std::decay_t<decltype(val)>;
    //             if (it->second->hasComponent<T>())
    //                 have_any = true;
    //         });
    //         if (have_any)
    //             entities.insert(it->first);
    //     }
    //     return entities;
    // }
    // template <typename... Args> std::unordered_set<Entity> withNone() {
    //     std::tuple<Args...> type_list{Args{}...};
    //     std::unordered_set<Entity> entities;
    //     for (auto it = entity_to_arche.begin(); it != entity_to_arche.end(); ++it) {
    //         bool have_none = true;
    //         forEachTuple(type_list, [&](auto val) {
    //             using T = std::decay_t<decltype(val)>;
    //             if (it->second->hasComponent<T>())
    //                 have_none = false;
    //         });
    //         if (have_none)
    //             entities.insert(it->first);
    //     }
    //     return entities;
    // }
    inline Entity getEntityID() { return current_idx++; }
    void deleteEntity(Entity entity) {
        ArhceTypeID arche_id = entity_to_arche_id[entity];
        arche_id_to_arche[arche_id]->removeEntity(entity);
        entity_to_arche_id.erase(entity);
    }
    ~EntityManager() {
        for (auto &entity : entity_to_arche_id) {
            arche_id_to_arche[entity.second]->removeEntity(entity.first);
        }
    }

protected:
    std::unordered_map<Entity, ArhceTypeID> entity_to_arche_id;
    std::unordered_map<ArhceTypeID, std::shared_ptr<ArcheTypeBase>> arche_id_to_arche;
    Entity current_idx;
};

} // namespace ECS
} // namespace Vernon