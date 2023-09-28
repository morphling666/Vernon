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
using TypeID = uint32_t;
using Entity = uint64_t;

class Component {
public:
    Component() {}
};

template <typename T> static inline TypeID getTypeID() {
    if (component_type_id.find(std::type_index(typeid(T))) == component_type_id.end())
        component_type_id[std::type_index(typeid(T))] = comp_id++;
    return component_type_id[std::type_index(typeid(T))];
}

struct Chunk {
    Chunk() : size(0), elem_size(0) {}
    inline void setElementSize(size_t sz) { elem_size = sz; }
    inline void *extendTo(Entity id) {
        if (id >= size / elem_size) {
            size += elem_size;
            data.resize(size);
        }
        usage_status.insert(id);
        return data.data() + id * elem_size;
    }
    template <typename T> T *allocate(Entity id) { return new (extendTo(id)) T; }
    template <typename T> T &get(Entity id) { return *reinterpret_cast<T *>(data.data() + id * elem_size); }
    template <typename T> void deallocate(Entity id) {
        usage_status.erase(id);
        delete reinterpret_cast<T *>(data.data() + id * elem_size);
    }
    void *allocate(const std::function<void *(void *)> &ctor, Entity id) {
        if (id >= size / elem_size) {
            extendTo(id);
        }
        return ctor(reinterpret_cast<void *>(data.data() + id * elem_size));
    }
    void deallocate(const std::function<void(void *)> &dtor, Entity id, bool call_dtor = true) {
        if (call_dtor)
            dtor(reinterpret_cast<void *>(data.data() + id * elem_size));
        usage_status.erase(id);
    }
    std::vector<char> data;
    std::unordered_set<int> usage_status;
    int size;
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

static uint64_t arche_type_id = 0;
static std::unordered_map<std::set<uint32_t>, uint32_t, SetHash<uint32_t>> arche_type_to_id;

class ArcheTypeBase {
public:
    ArcheTypeBase() : signature(0) {}
    template <typename Tuple> ArcheTypeBase(Tuple &&type_list) : signature(0) {
        forEachTuple(std::forward<Tuple>(type_list), [&](auto val) {
            using T = std::decay_t<decltype(val)>;
            // std::cout<<typeid(T).name()<<std::endl;
            TypeID hash = getTypeID<T>();
            ctors[hash] = [&](void *addr) { return new (addr) T; };
            dtors[hash] = [&](void *addr) { reinterpret_cast<T *>(addr)->~T(); };
            chunk[hash].setElementSize(sizeof(T));
            // chunk[hash].template allocate<T>();
            comp_ids.insert(hash);
        });
        signature = getArcheID();
    }
    void addEntity(Entity id, bool call_ctor = true) {
        if (entities.find(id) == entities.end()) {
            entities.insert(id);
            if (call_ctor) {
                uint64_t mask = 0x00000000ffffffff;
                for (auto it = ctors.begin(); it != ctors.end(); ++it) {
                    TypeID hash = it->first;
                    chunk[hash].allocate(it->second, id & mask);
                }
            }
        }
    }
    void removeEntity(Entity id, bool call_dtor = true) {
        if (entities.find(id) != entities.end()) {
            entities.erase(id);
            uint64_t mask = 0x00000000ffffffff;
            for (auto it = dtors.begin(); it != dtors.end(); ++it) {
                TypeID hash = it->first;
                chunk[hash].deallocate(it->second, id & mask, call_dtor);
            }
        }
    }
    template <typename T> bool hasComponent() { return (comp_ids.find(getTypeID<T>()) != comp_ids.end()); }
    template <typename T> T &getComponent(Entity id) {
        uint64_t mask = 0x00000000ffffffff;
        return chunk[getTypeID<T>()].template get<T>(id & mask);
    }
    template <typename T> void addComponent(Entity id) {}
    template <typename T> void removeComponent(Entity id) {}
    template <typename Tuple, typename Func> void forEach(Tuple &&type_list, Func &&func) {
        forEachImpl(std::forward<Tuple>(type_list), std::forward<Func>(func),
                    std::make_index_sequence<std::tuple_size_v<std::decay_t<Tuple>>>());
    }
    template <typename Tuple, typename Func, size_t... Size>
    void forEachImpl(Tuple &&type_list, Func &&func, std::index_sequence<Size...>) {
        func(std::get<Size>(type_list)...);
    }
    inline int getArcheID() {
        if (arche_type_to_id.find(comp_ids) == arche_type_to_id.end())
            arche_type_to_id[comp_ids] = arche_type_id++;
        return arche_type_to_id[comp_ids];
    }
    virtual ~ArcheTypeBase() {}
    TypeID signature;
    std::unordered_set<Entity> entities;
    std::set<TypeID> comp_ids;
    std::unordered_map<TypeID, std::function<void *(void *)>> ctors;
    std::unordered_map<TypeID, std::function<void(void *)>> dtors;
    std::unordered_map<TypeID, Chunk> chunk;
};

template <typename... Args> class ArcheType : public ArcheTypeBase {
public:
    ArcheType() : ArcheTypeBase(std::tuple<Args...>{Args{}...}) {}
};

} // namespace ECS
} // namespace Vernon