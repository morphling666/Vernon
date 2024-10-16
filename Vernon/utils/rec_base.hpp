#ifndef VERNON_REC_BASE_H
#define VERNON_REC_BASE_H

#include "common.hpp"

#include <vector>
#include <unordered_map>
#include <typeindex>
#include <type_traits>
#include <iostream>

namespace Vernon {
namespace Utils {

// Helper template to check if T is one of Ts
template<typename T, typename... Ts>
struct is_one_of;

// Base case: If Ts is empty, T is not one of them
template<typename T>
struct is_one_of<T> : std::false_type {};

// Recursive case: Check the first type, then check the rest
template<typename T, typename U, typename... Ts>
struct is_one_of<T, U, Ts...> : std::conditional_t<
    std::is_same<T, U>::value,  // If T is same as U
    std::true_type,             // Yes, it's one of them
    is_one_of<T, Ts...>        // Check the rest of Ts
> {};

// Helper function to simplify usage
template<typename T, typename... Ts>
constexpr bool is_one_of_v = is_one_of<T, Ts...>::value;


/// \brief only zero or one type(in Ts) should in typeset
template<typename...Ts>
class TypeSet {
public:
    template<typename T, typename...Args>
    T &emplace(Args&&... args) {
        static_assert(is_one_of_v<T, Ts...>, "type should in set");
        auto it = type_to_offset.find(std::type_index(typeid(T)));
        if (it != type_to_offset.end()) {
            values[it->second] = T(std::forward<Args>(args)...);
            return std::get<T>(values[it->second]);
        }
        type_to_offset[std::type_index(typeid(T))] = values.size();
        values.emplace_back(std::in_place_type<T>, std::forward<Args>(args)...);
        types.emplace_back(std::type_index(typeid(T)));
        return std::get<T>(values.back());
    }
    template<typename T>
    void erase() {
        static_assert(is_one_of_v<T, Ts...>, "type should in set");
        auto it = type_to_offset.find(std::type_index(typeid(T)));
        if (it != type_to_offset.end()) {
            size_t offset = it->second;
            if (offset != values.size() - 1) {
                type_to_offset[types.back()] = offset;
                std::swap(values[offset], values.back());
                std::swap(types[offset], types.back());
            }
            type_to_offset.erase(std::type_index(typeid(T)));
            values.pop_back();
            types.pop_back();
        }
    }
    template<typename T>
    T *get() {
        static_assert(is_one_of_v<T, Ts...>, "type should in set");
        auto it = type_to_offset.find(std::type_index(typeid(T)));
        if (it != type_to_offset.end()) {
            return &(std::get<T>(values[it->second]));
        }
        return nullptr;
    }
    template<typename T>
    const T *get() const {
        static_assert(is_one_of_v<T, Ts...>, "type should in set");
                auto it = type_to_offset.find(std::type_index(typeid(T)));
        if (it != type_to_offset.end()) {
            return &(std::get<T>(values.at(it->second)));
        }
        return nullptr;
    }
protected:
    std::vector<std::variant<Ts...>> values;
    std::vector<std::type_index> types;
    std::unordered_map<std::type_index, size_t> type_to_offset;
};


/// \brief zero or more type(in Ts) in container, data in container is unodered
template<typename...Ts>
class TypeContainer {
public:
    using ItemId = int;
    using const_value_iter_t = typename std::vector<std::variant<Ts...>>::const_iterator;
    using const_id_iter_t = typename std::vector<ItemId>::const_iterator;
    using value_iter_t = typename std::vector<std::variant<Ts...>>::iterator;
    using id_iter_t = typename std::vector<ItemId>::iterator;

    template<bool TIsConst = false>
    class iterator_base {
        using value_iter = std::conditional_t<TIsConst,
                                                const_value_iter_t,
                                                value_iter_t>;
        using id_iter = std::conditional_t<TIsConst,
                                            const_id_iter_t,
                                            id_iter_t>;
        using value_type = std::conditional_t<TIsConst,
                                            const std::variant<Ts...>,
                                            std::variant<Ts...>>;
        using iterator_category = std::random_access_iterator_tag;
        using difference_type = std::ptrdiff_t;
        using pointer = value_type*;
        using reference = value_type&;
    public:
        iterator_base(id_iter id_iter, value_iter v_iter): _id_iter(id_iter), _v_iter(v_iter) {}
        iterator_base(const iterator_base<false> &it): _id_iter(it.id_iter), _v_iter(it.v_iter) {}
        ItemId id() const { return *_id_iter; }
        reference operator*() const {
            return *_v_iter;
        }
        pointer operator->() const {
            return &(*_v_iter);
        }
        iterator_base& operator++() {
            ++_id_iter;
            ++_v_iter;
            return *this;
        }
        iterator_base operator++(int) {
            iterator_base tmp = *this;
            ++_id_iter;
            ++_v_iter;
            return tmp;
        }
        iterator_base& operator--() {
            --_id_iter;
            --_v_iter;
            return *this;
        }
        iterator_base operator--(int) {
            iterator_base tmp = *this;
            --_id_iter;
            --_v_iter;
            return tmp;
        }
        iterator_base& operator+=(difference_type offset) {
            _id_iter += offset;
            _v_iter += offset;
            return *this;
        }
        iterator_base& operator-=(difference_type offset) {
            _id_iter -= offset;
            _v_iter -= offset;
            return *this;
        }
        iterator_base operator+(difference_type offset) const {
            return iterator_base(_id_iter + offset, _v_iter + offset);
        }
        iterator_base operator-(difference_type offset) const {
            return iterator_base(_id_iter - offset, _v_iter - offset);
        }
        difference_type operator-(const iterator_base& other) const {
            return _id_iter - other._id_iter;
        }
        bool operator!=(const iterator_base& other) const {
            return _id_iter != other._id_iter && _v_iter != other._v_iter;
        }
    private:
        id_iter _id_iter;
        value_iter _v_iter;
    };
    using iterator = iterator_base<false>;
    using const_iterator = iterator_base<true>;

    template<typename T, typename...Args>
    ItemId insert(Args&&... args) {
        static_assert(is_one_of_v<T, Ts...>, "type should in set");
        ItemId id = manager.allocateID();
        values.emplace_back(std::in_place_type<T>, std::forward<Args>(args)...);
        ids.emplace_back(id);
        id_to_offset[id] = values.size() - 1;
        return id;
    }
    void erase(ItemId id) {
        auto it = id_to_offset.find(id);
        if (it != id_to_offset.end()) {
            size_t offset = it->second;
            id_to_offset.erase(it->first);
            if (offset != values.size() - 1) {
                // update ptr to new offset
                id_to_offset[ids.back()] = offset;
                std::swap(values[offset], values.back());
                std::swap(ids[offset], ids.back());
            }
            values.pop_back();
            ids.pop_back();
            manager.deallocateID(id);
        }
    }
    template<typename T>
    T &get(ItemId id) {
        size_t offset = id_to_offset[id];
        return std::get<T>(values[offset]);
    }
    template<typename T>
    const T &get(ItemId id) const {
        size_t offset = id_to_offset.at(id);
        return std::get<T>(values.at(offset));
    }
    void erase(const iterator &iter) {
        erase(iter.id());
    }
    void erase(const const_iterator &iter) {
        erase(iter.id());
    }
    iterator begin() {
        return iterator(ids.begin(), values.begin());
    }
    iterator end() {
        return iterator(ids.end(), values.end());
    }
    const_iterator begin() const {
        return const_iterator(ids.begin(), values.begin());
    }
    const_iterator end() const {
        return const_iterator(ids.end(), values.end());
    }
    const_iterator cbegin() const {
        return const_iterator(ids.begin(), values.begin());
    }
    const_iterator cend() const {
        return const_iterator(ids.end(), values.end());
    }
    size_t size() const {
        return values.size();
    }
    void clear() {
        manager.clear();
        values.clear();
        ids.clear();
        id_to_offset.clear();
    }
protected:
    std::vector<std::variant<Ts...>> values;
    std::vector<ItemId> ids;
    // use id as key of object (cannot use pointer because pointer in std::vector is not stable)
    std::unordered_map<ItemId, size_t> id_to_offset;
    IDManager manager;
};

template<typename DerivedT, typename...LeafT>
class RecBase: std::variant<std::vector<DerivedT>, LeafT...> {
    using rv_t = DerivedT;
    using vector_t = std::vector<rv_t>;
    using variant_t = std::variant<vector_t, LeafT...>;
public:
    using variant_t::variant_t;
    template<typename...T>
    RecBase(T&&... items): variant_t(vector_t{})  {
        vector_t &v = std::get<vector_t>(*this);
        auto append_arg = [&](auto&& arg) {
            v.emplace_back(std::forward<decltype(arg)>(arg));
        };
        (append_arg(std::forward<T>(items)), ...);
    }
    RecBase(const variant_t &v): variant_t(v) {}
    RecBase(variant_t&& v): variant_t(std::move(v)) {}
    rv_t &asDerive() {
        return static_cast<rv_t&>(*this);
    }
    const rv_t &asDerive() const {
        return static_cast<const rv_t&>(*this);
    }
    template<typename...T>
    void append(T&&... v) {
        if (!std::holds_alternative<vector_t>(*this)) {
            this->operator=(vector_t(1, asDerive()));
        }
        (std::get<vector_t>(*this).emplace_back(std::forward<T>(v)), ...);
    }
};

class Object: public RecBase<Object, int, float> {
    using rv_base_t = RecBase<Object, int, float>;
public:
    using rv_base_t::rv_base_t;
};

}
}
#endif