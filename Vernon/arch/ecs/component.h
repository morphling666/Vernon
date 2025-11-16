#pragma once

#include <cstdint>
#include <functional>
#include <iostream>
#include <string>
#include <type_traits>
#include <typeindex>
#include <unordered_map>
#include <unordered_set>
namespace vernon {
namespace ecs {

inline uint32_t current_comp_id;
inline std::unordered_map<std::type_index, uint32_t> component_type_id;

using ComponentID = uint32_t;
using ArcheTypeID = uint32_t;
using EntityID = uint64_t;

template <typename T> inline ComponentID getComponentID() {
    if (component_type_id.find(std::type_index(typeid(T))) == component_type_id.end())
        component_type_id[std::type_index(typeid(T))] = current_comp_id++;
    return component_type_id[std::type_index(typeid(T))];
}

ArcheTypeID allocateArcheID(const std::unordered_set<ComponentID> &comp_set);

// struct Chunk {
//     Chunk() : elem_size(0) {
//         buffer_size = 1 << 22;
//         data = (char *)std::malloc(buffer_size);
//     }
//     inline void setElementSize(size_t size) { elem_size = size; }
//     inline void enlargeTo(int offset, std::function<void(void *, void *)> &copy_ctor) {
//         if (offset >= buffer_size / elem_size) {
//             void *new_data = std::malloc(buffer_size * 2);
//             if (!new_data)
//                 std::runtime_error("can not reallocate memory");
//             // reallocate and copy object to new memory
//             for (int i = 0; i < offset; ++i) {
//                 copy_ctor((char *)new_data + i * elem_size, data + i * elem_size);
//             }
//             std::free(data);
//             data = (char *)new_data;
//             buffer_size = buffer_size * 2;
//         }
//     }
//     inline void *getAddress(int offset) { return data + elem_size * offset; }
//     template <typename T> T &get(int offset) { return *reinterpret_cast<T *>(data + offset * elem_size); }
//     void *allocate(std::function<void *(void *)> &ctor, std::function<void(void *, void *)> &copy_ctor, int offset) {
//         enlargeTo(offset, copy_ctor);
//         void *addr = ctor(reinterpret_cast<void *>(data + offset * elem_size));
//         return addr;
//     }
//     void deallocate(std::function<void(void *)> &dtor, int offset) {
//         dtor(reinterpret_cast<void *>(data + offset * elem_size));
//     }
//     ~Chunk() { std::free(data); }
//     char *data;
//     size_t buffer_size;
//     int elem_size;
// };

// template <typename Tuple, typename Func, size_t... Size>
// constexpr void forEachTupleImpl(Tuple &&t, Func &&f, std::index_sequence<Size...>) {
//     (f(std::get<Size>(std::forward<Tuple>(t))), ...);
// }

// template <typename Tuple, typename Func> constexpr void forEachTuple(Tuple &&t, Func &&f) {
//     forEachTupleImpl(std::forward<Tuple>(t), std::forward<Func>(f),
//                      std::make_index_sequence<std::tuple_size_v<std::decay_t<Tuple>>>());
// }

template <typename T> struct SetHash {
    size_t operator()(const std::unordered_set<T> &s) const {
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

inline ArcheTypeID arche_type_id;
inline std::unordered_map<std::unordered_set<ComponentID>, ArcheTypeID, SetHash<uint32_t>> arche_type_to_id;

class ArcheTypeBase {
public:
    ArcheTypeBase() {}
    template <typename T> bool hasComponent() const {
        ComponentID hash = getComponentID<T>();
        return component_set.count(hash);
    }
    // template<typename...Args>
    // void addEntity(EntityID id, Args&&...args) {
    //     entity_set.insert(id);
    //     (newComponent<Args>(id, std::forward<Args>(args)), ...);
    // }
    void addEntity(EntityID id,
                   std::unordered_map<EntityID, std::unordered_map<ComponentID, int>> &component_refcount) {
        entity_set.insert(id);
        for (auto &ct : ctors) {
            // first some component not init, use default construct
            if (!component_addr[id].count(ct.first)) {
                std::cout << "hash=" << ct.first << ",id=" << id << std::endl;
                component_addr[id].insert({ct.first, ct.second(nullptr)});
                // component_refcounter[id][ct.first] = 1;
                std::cout << "end" << std::endl;
            }
            if (!component_refcount[id].count(ct.first)) {
                component_refcount[id][ct.first] = 1;
            } else {
                component_refcount[id][ct.first] += 1;
            }
        }
        std::cout << "add entity end" << std::endl;
    }
    template <typename T, typename... Args> void initComponent(EntityID id, Args &&...args) {
        ComponentID hash = getComponentID<T>();
        std::cout << "hash=" << hash << ",id=" << id << std::endl;
        component_addr[id].insert({hash, new T(std::forward<Args>(args)...)});
        std::cout << "end" << std::endl;
        // component_refcounter[id][hash] = 1;
    }
    // template<typename T>
    // void newComponent(EntityID id, T&& args) {
    //     ComponentID hash = getComponentID<T>();
    //     std::cout<<"hash="<<hash<<",id="<<id<<std::endl;
    //     component_addr[id].insert({hash, new T(std::forward<T>(args))});
    //     std::cout<<"end"<<std::endl;
    //     component_refcounter[hash] = 1;
    // }
    template <typename T, typename... Args> void setComponent(EntityID id, Args &&...args) {
        ComponentID hash = getComponentID<T>();
        *reinterpret_cast<T *>(component_addr[id][hash]) = T(std::forward<Args>(args)...);
    }
    template <typename T> T &getComponent(EntityID id) const {
        ComponentID hash = getComponentID<T>();
        return *reinterpret_cast<T *>(component_addr.at(id).at(hash));
    }
    void removeEntity(EntityID id) {
        entity_set.erase(id);
        component_addr.erase(id);
    }
    void decreaseReference(EntityID id,
                           std::unordered_map<EntityID, std::unordered_map<ComponentID, int>> &component_refcount) {
        for (auto &comp : component_addr[id]) {
            component_refcount[id][comp.first] -= 1;
            if (!component_refcount[id][comp.first]) {
                dtors[comp.first](component_addr[id][comp.first]);
            }
        }
    }
    void increaseReference(EntityID id,
                           std::unordered_map<EntityID, std::unordered_map<ComponentID, int>> &component_refcount) {
        for (auto &comp : component_addr[id]) {
            component_refcount[id][comp.first] += 1;
        }
    }
    void clear(EntityID id, std::unordered_map<EntityID, std::unordered_map<ComponentID, int>> &component_refcount) {
        for (auto &comp : component_addr[id]) {
            if (component_refcount[id][comp.first] > 0) {
                dtors[comp.first](component_addr[id][comp.first]);
            }
        }
    }
    void clearComponent(EntityID id, ComponentID comp_id,
                        std::unordered_map<EntityID, std::unordered_map<ComponentID, int>> &component_refcount) {
        if (component_refcount[id][comp_id] > 0) {
            component_refcount[id][comp_id] = 0;
            dtors[comp_id](component_addr[id][comp_id]);
        }
    }
    virtual ~ArcheTypeBase() {}
    ArcheTypeID arche_id;
    std::unordered_set<EntityID> entity_set;
    std::unordered_map<EntityID, std::unordered_map<ComponentID, void *>> component_addr;
    std::unordered_set<ComponentID> component_set;
    std::unordered_map<ComponentID, std::function<void *(void *)>> ctors;
    std::unordered_map<ComponentID, std::function<void(void *)>> dtors;
    // std::unordered_map<ComponentID, int> component_refcounter;
    // std::unordered_map<EntityID, std::unordered_map<ComponentID, int>> component_refcounter;
};

template <typename... Args> class ArcheType : public ArcheTypeBase {
public:
    ArcheType() : ArcheTypeBase() {
        (setupComponent<Args>(), ...);
        arche_id = allocateArcheID(component_set);
    }
    template <typename T> void setupComponent() {
        // expand archetype
        // using T = std::decay_t<CompType>;
        std::cout << "T name=" << typeid(T).name() << std::endl;
        ComponentID hash = getComponentID<T>();
        // component_addr[hash] = new T(std::forward<T>(args));
        ctors[hash] = [](void *src) -> void * { return (!src) ? new T : new T(*reinterpret_cast<T *>(src)); };
        dtors[hash] = [](void *addr) {
            std::cout << "dtor=" << getComponentID<T>() << std::endl;
            delete reinterpret_cast<T *>(addr);
        };
        // chunk[hash].setElementSize(sizeof(T));
        component_set.insert(hash);
    }
    static ArcheTypeID archeTypeID() {
        std::unordered_set<ComponentID> comp_set;
        (collectComponent<Args>(comp_set), ...);
        return allocateArcheID(comp_set);
    }
    template <typename T> static void collectComponent(std::unordered_set<ComponentID> &comp_set) {
        // using T = std::decay_t<CompType>;
        comp_set.insert(getComponentID<T>());
    }
};

} // namespace ecs
} // namespace vernon