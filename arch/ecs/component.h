#pragma once
#include "utils/utils.h"
#include <iostream>
#include <string>
#include <type_traits>
#include <typeindex>
#include <unordered_map>
#include <unordered_set>
namespace Vernon {
namespace ECS {

static uint32_t comp_id = 0;
static std::unordered_map<std::type_index, uint32_t> component_type_id;
using ComponentID = uint32_t;
using ArhceTypeID = uint32_t;
using Entity = uint64_t;

class Component {
public:
    Component() {}
};

template <typename T> static inline ComponentID getComponentID() {
    if (component_type_id.find(std::type_index(typeid(T))) == component_type_id.end())
        component_type_id[std::type_index(typeid(T))] = comp_id++;
    return component_type_id[std::type_index(typeid(T))];
}

struct Chunk {
    Chunk() : elem_size(0) { data.resize(1 << 12); }
    inline void setElementSize(size_t size) { elem_size = size; }
    inline void enlargeTo(int offset) {
        if (offset > data.size() / elem_size) {
            data.resize(data.size() * 2);
        }
    }
    inline void *getAddress(int offset) { return data.data() + elem_size * offset; }
    template <typename T> T &get(Entity entity, int offset) {
        return *reinterpret_cast<T *>(data.data() + offset * elem_size);
    }
    void *allocate(const std::function<void *(void *)> &ctor, Entity entity, int offset) {
        enlargeTo(offset);
        return ctor(reinterpret_cast<void *>(data.data() + offset * elem_size));
    }
    void deallocate(const std::function<void(void *)> &dtor, Entity entity, int offset) {
        dtor(reinterpret_cast<void *>(data.data() + offset * elem_size));
    }
    std::vector<char> data;
    int elem_size;
};

template <typename Tuple, typename Func, size_t... Size>
constexpr void forEachTupleImpl(Tuple &&t, Func &&f, std::index_sequence<Size...>) {
    (f(std::get<Size>(std::forward<Tuple>(t))), ...);
}

template <typename Tuple, typename Func> constexpr void forEachTuple(Tuple &&t, Func &&f) {
    forEachTupleImpl(std::forward<Tuple>(t), std::forward<Func>(f),
                     std::make_index_sequence<std::tuple_size_v<std::decay_t<Tuple>>>());
}

template <typename T> struct SetHash {
    size_t operator()(const std::set<T> &s) const {
        size_t hs = 0;
        for (auto &e : s) {
            hs ^= std::hash<T>()(e);
        }
        return hs;
    }
    // friend bool operator==(const std::set<int> &s1, const std::set<int> &s2) {
    //     return true;
    // }
};

static ArhceTypeID arche_type_id = 0;
static std::unordered_map<std::set<ComponentID>, ArhceTypeID, SetHash<uint32_t>> arche_type_to_id;

class ArcheTypeBase {
public:
    ArcheTypeBase() : arche_id(0) {}
    template <typename Tuple> ArcheTypeBase(Tuple &&type_list) : arche_id(0) {
        forEachTuple(std::forward<Tuple>(type_list), [this](auto val) {
            using T = std::decay_t<decltype(val)>;
            // register ctor and dtor of component T
            ComponentID hash = getComponentID<T>();
            ctors[hash] = [](void *addr) { return new (addr) T; };
            dtors[hash] = [](void *addr) { reinterpret_cast<T *>(addr)->~T(); };
            chunk[hash].setElementSize(sizeof(T));
            component_set.insert(hash);
        });
        arche_id = allocateArcheID();
    }
    inline void constructComponent(ComponentID comp_id, Entity entity, int offset) {
        chunk[comp_id].allocate(ctors[comp_id], entity, offset);
    }
    inline void constructEntity(Entity entity, int offset) {
        for (auto it = ctors.begin(); it != ctors.end(); ++it) {
            constructComponent(it->first, entity, offset);
        }
    }
    inline void deconstructComponent(ComponentID comp_id, Entity entity, int offset) {
        chunk[comp_id].deallocate(dtors[comp_id], entity, offset);
    }
    inline void deconstructEntity(Entity entity, int offset) {
        for (auto it = dtors.begin(); it != dtors.end(); ++it) {
            deconstructComponent(it->first, entity, offset);
        }
    }
    void addEntity(Entity entity, bool call_ctor = true) {
        if (entity_set.find(entity) == entity_set.end()) {
            entity_set.insert(entity);
            int offset = allocateChunkOffset();
            usage_status.insert(offset);
            chunk_offset[entity] = offset;
            if (call_ctor) {
                constructEntity(entity, offset);
            }
        }
    }
    void removeEntity(Entity entity, bool call_dtor = true) {
        if (entity_set.find(entity) != entity_set.end()) {
            entity_set.erase(entity);
            int offset = chunk_offset[entity];
            usage_status.erase(offset);
            chunk_offset.erase(entity);
            if (call_dtor) {
                deconstructEntity(entity, offset);
            }
        }
    }
    template <typename T> bool hasComponent() {
        return (component_set.find(getComponentID<T>()) != component_set.end());
    }
    template <typename T> T &getComponent(Entity entity) {
        return chunk[getComponentID<T>()].template get<T>(entity, chunk_offset[entity]);
    }
    inline int allocateChunkOffset() { return Utils::firstMissingNonNegative(usage_status); }
    inline int getChunkOffset(Entity entity) { return chunk_offset[entity]; }
    template <typename Tuple, typename Func> void forEach(Tuple &&type_list, Func &&func) {
        forEachImpl(std::forward<Tuple>(type_list), std::forward<Func>(func),
                    std::make_index_sequence<std::tuple_size_v<std::decay_t<Tuple>>>());
    }
    template <typename Tuple, typename Func, size_t... Size>
    void forEachImpl(Tuple &&type_list, Func &&func, std::index_sequence<Size...>) {
        func(std::get<Size>(type_list)...);
    }
    inline ArhceTypeID allocateArcheID() {
        if (arche_type_to_id.find(component_set) == arche_type_to_id.end())
            arche_type_to_id[component_set] = arche_type_id++;
        return arche_type_to_id[component_set];
    }
    virtual ~ArcheTypeBase() {
        for (auto &entity : entity_set) {
            for (auto &comp_id : component_set) {
                chunk[comp_id].deallocate(dtors[comp_id], entity, chunk_offset[entity]);
            }
        }
    }
    ArhceTypeID arche_id;
    std::unordered_set<Entity> entity_set;
    std::set<ComponentID> component_set;
    std::unordered_map<ComponentID, std::function<void *(void *)>> ctors;
    std::unordered_map<ComponentID, std::function<void(void *)>> dtors;
    std::unordered_map<ComponentID, Chunk> chunk;
    // entity compoents offset in chunk
    std::unordered_map<Entity, int> chunk_offset;
    // used offset in chunk
    std::unordered_set<int> usage_status;
};

template <typename... Args> class ArcheType : public ArcheTypeBase {
public:
    ArcheType() : ArcheTypeBase(std::tuple<Args...>{Args{}...}) {}
};

} // namespace ECS
} // namespace Vernon