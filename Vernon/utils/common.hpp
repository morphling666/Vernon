#ifndef VERNON_UTILS_COMMON_H
#define VERNON_UTILS_COMMON_H

#include "type_trait.hpp"
#include <Eigen/Eigen>
#include <algorithm>
#include <chrono>
#include <cstddef>
#include <functional>
#include <iomanip>
#include <random>
#include <sstream>
#include <string>
#include <unordered_set>
#include <utility>
#include <vector>

using namespace std::chrono_literals;

namespace vernon {

using Duration = std::chrono::duration<double>;
using TimePoint = std::chrono::time_point<std::chrono::high_resolution_clock>;

/// \brief automatic id allocator with O(1)
class IDManager {
public:
    IDManager() : max_id(0) {}
    int allocateID() {
        if (usable_ids.size()) {
            int id = *usable_ids.begin();
            usable_ids.erase(id);
            return id;
        }
        // try max_id without confict with used id
        int id = max_id++;
        while (used_ids.count(id)) {
            id = max_id++;
        }
        used_ids.insert(id);
        return id;
    }
    void allocateID(int id) {
        used_ids.insert(id);
        usable_ids.erase(id);
    }
    void deallocateID(int id) {
        usable_ids.insert(id);
        used_ids.erase(id);
    }
    const std::unordered_set<int> &usedIds() const { return used_ids; }
    void clear() {
        usable_ids.clear();
        used_ids.clear();
        max_id = 0;
    }

protected:
    // Set of unused IDs
    std::unordered_set<int> usable_ids;
    // Set of used IDs
    std::unordered_set<int> used_ids;
    int max_id;
};

struct EnumClassHash {
    template <typename T> std::size_t operator()(T t) const { return static_cast<std::size_t>(t); }
};

template <typename T> void hashCombine(std::size_t &seed, const T &v) {
    std::hash<T> hasher;
    seed ^= hasher(v) + 0x9e3779b9 + (seed << 6) + (seed >> 2);
}

template <typename IteratableT, bool IsConst = false> class View {
    using const_iterator = typename IteratableT::const_iterator;
    using iterator = std::conditional_t<IsConst, typename IteratableT::const_iterator, typename IteratableT::iterator>;
    using value_type = typename iterator::value_type;
    using size_type = typename IteratableT::size_type;
    using reference = value_type &;
    using pointer = value_type *;
    using const_reference = const value_type &;
    using const_pointer = const value_type *;

    static_assert(is_random_access_iter<iterator>, "Only support random access iterator");

public:
    View(iterator begin, iterator end) : _begin(begin), _end(end) {}
    View(const View<IteratableT, false> &view) : _begin(view._begin), _end(view._end) {}
    IteratableT toValue() const { return IteratableT(_begin, _end); }
    size_type size() const { return _end - _begin; }
    reference operator[](int i) { return *(_begin + i); }
    const_reference operator[](int i) const { return *(_begin + i); }

    iterator begin() { return _begin; }
    iterator end() { return _end; }
    const_iterator begin() const { return _begin; }
    const_iterator end() const { return _end; }
    const_iterator cbegin() const { return _begin; }
    const_iterator cend() const { return _end; }

private:
    iterator _begin;
    iterator _end;
};

template <typename IteratableT> using ConstView = View<IteratableT, true>;

template <typename IteratableT>
std::vector<ConstView<IteratableT>> split(const IteratableT &split_target, const IteratableT &ref_value) {
    using Iterator = decltype(split_target.begin());
    static_assert(is_random_access_iter<Iterator>, "Only support random access iterator");
    std::vector<ConstView<IteratableT>> split_list;
    if (ref_value.empty()) {
        if (!split_target.empty()) {
            split_list.emplace_back(ConstView<IteratableT>(split_target.begin(), split_target.end()));
        }
        return split_list;
    }
    Iterator begin_iter = split_target.begin();
    Iterator new_pos;
    while ((new_pos = std::search(begin_iter, split_target.end(), ref_value.begin(), ref_value.end())) !=
           split_target.end()) {
        if (begin_iter != new_pos) {
            split_list.emplace_back(ConstView<IteratableT>(begin_iter, new_pos));
        }
        begin_iter = new_pos + ref_value.size(); // Move past the last found position
    }

    if (begin_iter != split_target.end()) {
        split_list.emplace_back(ConstView<IteratableT>(begin_iter, split_target.end()));
    }
    return split_list;
}

template <typename T> class Singleton {
public:
    static T &instance() {
        static T obj;
        return obj;
    }
};

inline std::string generateUUIDv4() {
    static thread_local std::mt19937_64 rng{std::random_device{}()};
    std::uniform_int_distribution<uint64_t> dist;

    uint64_t a = dist(rng);
    uint64_t b = dist(rng);

    // RFC 4122 compliance
    a = (a & 0xFFFFFFFFFFFF0FFFULL) | 0x0000000000004000ULL; // Version 4
    b = (b & 0x3FFFFFFFFFFFFFFFULL) | 0x8000000000000000ULL; // Variant 1 (10xx)

    std::stringstream ss;
    ss << std::hex << std::setfill('0') << std::setw(8) << (uint32_t)(a >> 32) << "-" << std::setw(4)
       << (uint16_t)(a >> 16) << "-" << std::setw(4) << (uint16_t)(a) << "-" << std::setw(4) << (uint16_t)(b >> 48)
       << "-" << std::setw(12) << (uint64_t)(b & 0x0000FFFFFFFFFFFFULL);

    return ss.str();
}

} // namespace vernon

namespace std {
template <typename T1, typename T2> struct hash<std::pair<T1, T2>> {
    std::size_t operator()(const std::pair<T1, T2> &val) const noexcept {
        size_t seed = 0;
        vernon::hashCombine<T1>(seed, val.first);
        vernon::hashCombine<T2>(seed, val.second);
        return seed;
    }
};

template <typename T, int Rows, int Cols> struct hash<Eigen::Matrix<T, Rows, Cols>> {
    std::size_t operator()(const Eigen::Matrix<T, Rows, Cols> &val) const noexcept {
        size_t seed = 0;
        for (int i = 0; i < val.rows(); ++i) {
            for (int j = 0; j < val.cols(); ++j) {
                vernon::hashCombine<T>(seed, val(i, j));
            }
        }
        return seed;
    }
};

} // namespace std

#endif