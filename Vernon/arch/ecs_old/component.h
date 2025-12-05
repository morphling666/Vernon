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

extern uint32_t current_comp_id;
extern std::unordered_map<std::type_index, uint32_t> component_type_id;

using ComponentID = uint32_t;
using ArcheTypeID = uint32_t;
using Entity = uint64_t;

class Component {
public:
    Component() {}
    virtual ~Component() { std::cout << "component dtor" << std::endl; }
};

template <typename T> inline ComponentID getComponentID() {
    if (component_type_id.find(std::type_index(typeid(T))) == component_type_id.end())
        component_type_id[std::type_index(typeid(T))] = current_comp_id++;
    return component_type_id[std::type_index(typeid(T))];
}

ArcheTypeID allocateArcheID(const std::unordered_set<ComponentID> &comp_set);

struct Chunk {
    Chunk() : elem_size(0) {
        buffer_size = 1 << 22;
        data = (char *)std::malloc(buffer_size);
    }
    inline void setElementSize(size_t size) { elem_size = size; }
    inline void enlargeTo(int offset, std::function<void(void *, void *)> &copy_ctor) {
        if (offset >= buffer_size / elem_size) {
            void *new_data = std::malloc(buffer_size * 2);
            if (!new_data)
                std::runtime_error("can not reallocate memory");
            // reallocate and copy object to new memory
            for (int i = 0; i < offset; ++i) {
                copy_ctor((char *)new_data + i * elem_size, data + i * elem_size);
            }
            std::free(data);
            data = (char *)new_data;
            buffer_size = buffer_size * 2;
        }
    }
    inline void *getAddress(int offset) { return data + elem_size * offset; }
    template <typename T> T &get(int offset) { return *reinterpret_cast<T *>(data + offset * elem_size); }
    void *allocate(std::function<void *(void *)> &ctor, std::function<void(void *, void *)> &copy_ctor, int offset) {
        enlargeTo(offset, copy_ctor);
        void *addr = ctor(reinterpret_cast<void *>(data + offset * elem_size));
        return addr;
    }
    void deallocate(std::function<void(void *)> &dtor, int offset) {
        dtor(reinterpret_cast<void *>(data + offset * elem_size));
    }
    ~Chunk() { std::free(data); }
    char *data;
    size_t buffer_size;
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

extern ArcheTypeID arche_type_id;
extern std::unordered_map<std::unordered_set<ComponentID>, ArcheTypeID, SetHash<uint32_t>> arche_type_to_id;

class ArcheTypeBase {
public:
    ArcheTypeBase() : max_offset(0) {}
    inline void constructComponent(ComponentID comp_id, int offset) {
        void *addr = chunk[comp_id].allocate(ctors[comp_id], copy_ctors[comp_id], offset);
    }
    inline void constructEntity(int offset) {
        for (auto it = ctors.begin(); it != ctors.end(); ++it) {
            constructComponent(it->first, offset);
        }
    }
    inline void deconstructComponent(ComponentID comp_id, int offset) {
        chunk[comp_id].deallocate(dtors[comp_id], offset);
    }
    inline void deconstructEntity(int offset) {
        for (auto it = dtors.begin(); it != dtors.end(); ++it) {
            deconstructComponent(it->first, offset);
        }
    }
    void addEntity(Entity entity, bool call_ctor = true);
    void removeEntity(Entity entity, bool call_dtor = true);
    template <typename T> bool hasComponent() {
        return (component_set.find(getComponentID<T>()) != component_set.end());
    }
    template <typename T> T &getComponent(Entity entity) {
        return chunk[getComponentID<T>()].template get<T>(chunk_offset[entity]);
    }
    inline int allocateChunkOffset() {
        if (!free_slots.size()) {
            return max_offset++;
        }
        int offset = free_slots.back();
        free_slots.pop_back();
        return offset;
    }
    inline int getChunkOffset(Entity entity) { return chunk_offset[entity]; }
    template <typename Tuple, typename Func> void forEach(Tuple &&type_list, Func &&func) {
        forEachImpl(std::forward<Tuple>(type_list), std::forward<Func>(func),
                    std::make_index_sequence<std::tuple_size_v<std::decay_t<Tuple>>>());
    }
    template <typename Tuple, typename Func, size_t... Size>
    void forEachImpl(Tuple &&type_list, Func &&func, std::index_sequence<Size...>) {
        func(std::get<Size>(type_list)...);
    }
    virtual ~ArcheTypeBase() {
        for (auto &entity : entity_set) {
            for (auto &comp_id : component_set) {
                chunk[comp_id].deallocate(dtors[comp_id], chunk_offset[entity]);
            }
        }
    }
    ArcheTypeID arche_id;
    std::unordered_set<Entity> entity_set;
    std::unordered_set<ComponentID> component_set;
    std::unordered_map<ComponentID, std::function<void *(void *)>> ctors;
    std::unordered_map<ComponentID, std::function<void(void *, void *)>> copy_ctors;
    std::unordered_map<ComponentID, std::function<void(void *)>> dtors;
    std::unordered_map<ComponentID, Chunk> chunk;
    // entity compoents offset in chunk
    std::unordered_map<Entity, int> chunk_offset;
    // used offset in chunk
    std::vector<int> free_slots;
    int max_offset;
};

template <typename... Args> class ArcheType : public ArcheTypeBase {
public:
    ArcheType() : ArcheTypeBase() {
        (initComponent<Args>(), ...);
        arche_id = allocateArcheID(component_set);
    }
    template <typename CompType> void initComponent() {
        using T = std::decay_t<CompType>;
        ComponentID hash = getComponentID<T>();
        ctors[hash] = [](void *addr) { return new (addr) T(); };
        copy_ctors[hash] = [](void *dst, void *src) { new (dst) T(*reinterpret_cast<T *>(src)); };
        dtors[hash] = [](void *addr) { reinterpret_cast<T *>(addr)->~T(); };
        chunk[hash].setElementSize(sizeof(T));
        component_set.insert(hash);
    }
    static ArcheTypeID archeTypeID() {
        std::unordered_set<ComponentID> comp_set;
        (collectComponent<Args>(comp_set), ...);
        return allocateArcheID(comp_set);
    }
    template <typename CompType> static void collectComponent(std::unordered_set<ComponentID> &comp_set) {
        using T = std::decay_t<CompType>;
        comp_set.insert(getComponentID<T>());
    }
};

} // namespace ecs
} // namespace vernon