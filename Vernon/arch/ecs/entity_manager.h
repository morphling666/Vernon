#pragma once

#include "component.h"

#include <memory>
#include <optional>
#include <type_traits>
#include <typeindex>
#include <unordered_map>

namespace vernon {
namespace ecs {

class EntityManager {
public:
    EntityManager() : next_id(0) {}
    // builder pattern to initialize entity
    template <typename AType> EntityID createEntity() {
        ArcheTypeID archetype_id = AType::archeTypeID();
        EntityID id = next_id;
        if (!arche_id_to_arche.count(archetype_id)) {
            arche_id_to_arche[archetype_id] = std::make_shared<AType>();
        }
        entity_to_arche_id[id] = archetype_id;
        // arche_id_to_arche[archetype_id]->addEntity(id);
        next_id += 1;
        return id;
    }
    template <typename T, typename... Args> void initComponent(EntityID id, Args &&...args) {
        ArcheTypeID archetype_id = entity_to_arche_id.at(id);
        arche_id_to_arche[archetype_id]->initComponent<T, Args...>(id, std::forward<Args>(args)...);
    }
    void buildEntity(EntityID id) {
        ArcheTypeID archetype_id = entity_to_arche_id.at(id);
        entity_refcounter[id] = 1;
        arche_id_to_arche[archetype_id]->addEntity(id, component_refcount);
    }
    // builder pattern to initialize entity
    EntityID cloneFromEntity(EntityID id) {
        ArcheTypeID archetype_id = entity_to_arche_id.at(id);
        EntityID new_id = next_id;
        entity_to_arche_id[new_id] = archetype_id;
        auto archetype = arche_id_to_arche[archetype_id];
        // clone pointer address from old to new
        for (auto &comp : archetype->component_addr[id]) {
            archetype->component_addr[new_id][comp.first] = archetype->ctors[comp.first](comp.second);
        }
        entity_refcounter[new_id] = 1;
        archetype->addEntity(new_id, component_refcount);
        next_id += 1;
        return new_id;
    }
    template <typename T> bool hasComponent(EntityID id) const {
        ArcheTypeID archetype_id = entity_to_arche_id.at(id);
        return arche_id_to_arche.at(archetype_id)->hasComponent<T>();
    }
    template <typename T> const T &getComponent(EntityID id) const {
        ArcheTypeID archetype_id = entity_to_arche_id.at(id);
        return arche_id_to_arche.at(archetype_id)->getComponent<T>(id);
    }
    template <typename T> T &getComponent(EntityID id) {
        ArcheTypeID archetype_id = entity_to_arche_id.at(id);
        return arche_id_to_arche.at(archetype_id)->getComponent<T>(id);
    }
    template <typename T, typename... Args> void setComponent(EntityID id, Args &&...args) {
        ArcheTypeID archetype_id = entity_to_arche_id.at(id);
        return arche_id_to_arche.at(archetype_id)->setComponent<T>(id, std::forward<Args>(args)...);
    }
    // create new entity id, release previous one
    template <typename T, typename... Args> void addComponent(EntityID id, Args &&...args) {
        ArcheTypeID archetype_id = entity_to_arche_id.at(id);
        auto archetype = arche_id_to_arche.at(archetype_id);
        std::unordered_set<ComponentID> new_comp_set = archetype->component_set;
        ComponentID hash = getComponentID<T>();
        new_comp_set.insert(hash);
        ArcheTypeID new_archetype_id = allocateArcheID(new_comp_set);
        if (arche_id_to_arche.count(new_archetype_id)) {
            // archetype already exist
            auto new_arche = arche_id_to_arche[new_archetype_id];
            // copy pointer address from old to new
            for (auto &comp : archetype->component_addr[id]) {
                new_arche->component_addr[id][comp.first] = comp.second;
            }
            new_arche->initComponent<T>(id, std::forward<Args>(args)...);
            // update refcount
            new_arche->addEntity(id, component_refcount);
        } else {
            // not exist, create archetype
            arche_id_to_arche[new_archetype_id] = std::make_shared<ArcheTypeBase>();
            auto new_arche = arche_id_to_arche[new_archetype_id];
            new_arche->arche_id = new_archetype_id;
            new_arche->component_set = new_comp_set;
            new_arche->ctors = archetype->ctors;
            new_arche->dtors = archetype->dtors;
            new_arche->ctors[hash] = [](void *src) -> void * {
                return (!src) ? new T : new T(*reinterpret_cast<T *>(src));
            };
            new_arche->dtors[hash] = [](void *addr) {
                std::cout << "dtor=" << getComponentID<T>() << std::endl;
                delete reinterpret_cast<T *>(addr);
            };
            // copy pointer address from old to new
            for (auto &comp : archetype->component_addr[id]) {
                new_arche->component_addr[id][comp.first] = comp.second;
            }
            new_arche->initComponent<T>(id, std::forward<Args>(args)...);
            // update refcount
            new_arche->addEntity(id, component_refcount);
        }
        entity_to_arche_id[id] = new_archetype_id;
        // release original entity id
        archetype->decreaseReference(id, component_refcount);
        archetype->removeEntity(id);
        // decreaseReference(id);
    }
    template <typename T> void removeComponent(EntityID id) {
        ArcheTypeID archetype_id = entity_to_arche_id.at(id);
        auto archetype = arche_id_to_arche.at(archetype_id);
        std::unordered_set<ComponentID> new_comp_set = archetype->component_set;
        ComponentID hash = getComponentID<T>();
        new_comp_set.erase(hash);
        ArcheTypeID new_archetype_id = allocateArcheID(new_comp_set);
        if (arche_id_to_arche.count(new_archetype_id)) {
            // archetype already exist
            auto new_arche = arche_id_to_arche[new_archetype_id];
            // copy pointer address from old to new
            for (auto &comp : archetype->component_addr[id]) {
                if (comp.first != hash)
                    new_arche->component_addr[id][comp.first] = comp.second;
            }
            // update refcount
            new_arche->addEntity(id, component_refcount);
        } else {
            // not exist, create archetype
            arche_id_to_arche[new_archetype_id] = std::make_shared<ArcheTypeBase>();
            auto new_arche = arche_id_to_arche[new_archetype_id];
            new_arche->arche_id = new_archetype_id;
            new_arche->component_set = new_comp_set;
            new_arche->ctors = archetype->ctors;
            new_arche->dtors = archetype->dtors;
            new_arche->ctors.erase(hash);
            new_arche->dtors.erase(hash);
            // copy pointer address from old to new
            for (auto &comp : archetype->component_addr[id]) {
                if (comp.first != hash)
                    new_arche->component_addr[id][comp.first] = comp.second;
            }
            // update refcount
            new_arche->addEntity(id, component_refcount);
        }
        entity_to_arche_id[id] = new_archetype_id;
        archetype->decreaseReference(id, component_refcount);
        archetype->clearComponent(id, hash, component_refcount);
        archetype->removeEntity(id);
        // decreaseReference(id);
    }
    void decreaseReference(EntityID id) {
        ArcheTypeID archetype_id = entity_to_arche_id.at(id);
        arche_id_to_arche.at(archetype_id)->decreaseReference(id, component_refcount);
        entity_refcounter[id] -= 1;
        if (!entity_refcounter[id]) {
            std::cout << "release entity" << id << std::endl;
            arche_id_to_arche.at(archetype_id)->removeEntity(id);
            entity_to_arche_id.erase(id);
        }
    }
    void increaseReference(EntityID id) {
        ArcheTypeID archetype_id = entity_to_arche_id.at(id);
        entity_refcounter[id] += 1;
        arche_id_to_arche.at(archetype_id)->increaseReference(id, component_refcount);
    }
    ~EntityManager() {
        for (auto &entity : entity_to_arche_id) {
            std::cout << "manager has some entity counter > 1" << std::endl;
            arche_id_to_arche[entity.second]->clear(entity.first, component_refcount);
        }
    }

protected:
    std::unordered_map<EntityID, ArcheTypeID> entity_to_arche_id;
    std::unordered_map<ArcheTypeID, std::shared_ptr<ArcheTypeBase>> arche_id_to_arche;
    std::unordered_map<EntityID, std::unordered_map<ComponentID, int>> component_refcount;
    // std::unordered_map<ComponentID, int> component_refcount;
    std::unordered_map<EntityID, int> entity_refcounter;
    EntityID next_id;
};

inline EntityManager entity_manager;

template <typename... CompType> class Query {
public:
    template <typename... FilterCompType, typename EntityIterType>
    static void withAll(EntityIterType begin, EntityIterType end, std::function<void(CompType...)> func) {
        for (auto it = begin; it != end; ++it) {
            bool has_all = (it->template hasComponent<FilterCompType>() && ...);
            if (has_all) {
                func(it->template getComponent<std::decay_t<CompType>>()...);
            }
        }
    }
    template <typename... FilterCompType, typename EntityIterType>
    static void withNone(EntityIterType begin, EntityIterType end, std::function<void(CompType...)> func) {
        for (auto it = begin; it != end; ++it) {
            bool has_none = (!it->template hasComponent<FilterCompType>() && ...);
            if (has_none) {
                func(it->template getComponent<std::decay_t<CompType>>()...);
            }
        }
    }
    template <typename... FilterCompType, typename EntityIterType>
    static void withAny(EntityIterType begin, EntityIterType end, std::function<void(CompType...)> func) {
        for (auto it = begin; it != end; ++it) {
            bool has_any = (it->template hasComponent<FilterCompType>() || ...);
            if (has_any) {
                func(it->template getComponent<std::decay_t<CompType>>()...);
            }
        }
    }
};
class Entity {
public:
    template <typename AType> static Entity createEntity() {
        EntityID id = entity_manager.createEntity<AType>();
        return Entity(id);
    }
    template <typename T, typename... Args> Entity &initComponent(Args &&...args) {
        entity_manager.initComponent<T, Args...>(id.value(), std::forward<Args>(args)...);
        return *this;
    }
    Entity &build() {
        entity_manager.buildEntity(id.value());
        return *this;
    }
    Entity(const Entity &entity) { *this = entity; }
    Entity &operator=(const Entity &entity) {
        std::cout << "assign" << std::endl;
        if (entity.id == id) { // direct return if self
            return *this;
        }
        if (id.has_value()) {
            std::cout << "has value=" << id.value() << std::endl;
            // entity_manager.removeEntity(id.value());
            entity_manager.decreaseReference(id.value());
        }
        id = entity.id;
        std::cout << "increase value=" << id.value() << std::endl;
        entity_manager.increaseReference(id.value());
        std::cout << "end increase=" << id.value() << std::endl;
        return *this;
    }
    // Entity(Entity&& entity) = delete;
    // Entity &operator=(Entity&& entity) = delete;
    Entity clone() const { return Entity(entity_manager.cloneFromEntity(id.value())); }
    template <typename T> bool hasComponent() const { return entity_manager.hasComponent<T>(id.value()); }
    template <typename... Args> bool hasComponents() const { return (hasComponent<Args>() && ...); }
    template <typename T> const T &getComponent() const { return entity_manager.getComponent<T>(id.value()); }
    template <typename T> T &getComponent() { return entity_manager.getComponent<T>(id.value()); }
    template <typename T, typename... Args> void setComponent(Args &&...args) {
        entity_manager.setComponent<T>(id.value(), std::forward<Args>(args)...);
    }
    template <typename T, typename... Args> void addComponent(Args &&...args) {
        if (hasComponent<T>()) {
            return setComponent<T, Args...>(std::forward<Args>(args)...);
        }
        entity_manager.addComponent<T>(id.value(), std::forward<Args>(args)...);
    }
    template <typename T> void removeComponent() {
        if (hasComponent<T>()) {
            entity_manager.removeComponent<T>(id.value());
        }
    }
    ~Entity() {
        if (id.has_value()) {
            std::cout << "decrease entity ref=" << id.value() << std::endl;
            // entity_manager.removeEntity(id.value());
            entity_manager.decreaseReference(id.value());
        }
    }

private:
    Entity(EntityID entity_id) : id(entity_id) {}
    std::optional<EntityID> id;
};

} // namespace ecs
} // namespace vernon