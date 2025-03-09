#ifndef VERNON_UTILS_COMMON_H
#define VERNON_UTILS_COMMON_H

#include <algorithm>
#include <chrono>
#include <functional>
#include <iostream>
#include <optional>
#include <sstream>
#include <unordered_set>
#include <variant>

using namespace std::chrono_literals;

namespace Vernon {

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
    std::vector<ConstView<IteratableT>> split_list;
    Iterator begin_iter = split_target.begin();
    Iterator new_pos;
    while ((new_pos = std::search(begin_iter, split_target.end(), ref_value.begin(), ref_value.end())) !=
           split_target.end()) {
        split_list.emplace_back(ConstView<IteratableT>(begin_iter, new_pos));
        begin_iter = new_pos + ref_value.size(); // Move past the last found position
    }

    if (begin_iter != split_target.end())
        split_list.emplace_back(ConstView<IteratableT>(begin_iter, split_target.end()));
    return split_list;
}

namespace Utils {

inline void format(std::ostream &os, const std::string &fmt) { os << fmt; }

template <typename T, typename... Args> void format(std::ostream &os, const std::string &fmt, T &&arg, Args &&...args) {
    auto pos = fmt.find("{}");
    if (pos != std::string::npos) {
        os << fmt.substr(0, pos) << arg;
        return format(os, fmt.substr(pos + 2), std::forward<Args>(args)...);
    }
    os << fmt;
}

template <typename... Args> void format(std::ostream &os, const std::string &fmt, Args &&...args) {
    format(os, fmt, std::forward<Args>(args)...);
}

template <typename... Args> std::string format(const std::string &fmt, Args &&...args) {
    std::ostringstream ss;
    format(ss, fmt, std::forward<Args>(args)...);
    return ss.str();
}

template <typename... Args> void print(const std::string &fmt, Args &&...args) {
    format(std::cout, fmt, std::forward<Args>(args)...);
}

template <typename... Args> void println(const std::string &fmt, Args &&...args) {
    format(std::cout, fmt + '\n', std::forward<Args>(args)...);
}

template <typename... Args>
void panic(const std::string &msg, const char *file, int line, const char *func, Args &&...args) {
    format(std::cerr, "[Vernon] Panic at {}:{}({})\n", file, line, func);
    format(std::cerr, msg, std::forward<Args>(args)...);
    std::abort();
}

template <typename... Args> void panic(const std::string &msg, Args &&...args) {
    format(std::cerr, "[Vernon] Panic: " + msg, std::forward<Args>(args)...);
    std::abort();
}

} // namespace Utils

#define VERNON_PANIC(message, ...) Vernon::Utils::panic(message, __FILE__, __LINE__, __func__, ##__VA_ARGS__);

#define VERNON_EXPECT(cond, message, ...)                                                                              \
    do {                                                                                                               \
        if (!(cond)) {                                                                                                 \
            std::cerr << "Check failed: " << #cond << "\n";                                                            \
            Vernon::Utils::panic(message, __FILE__, __LINE__, __func__, ##__VA_ARGS__);                                \
        }                                                                                                              \
    } while (0)

/// \brief rust-like Ok
template <typename T> class Ok {
public:
    Ok(T &&val) : _val(std::forward<T>(val)) {}
    T &value() { return _val; }
    const T &value() const { return _val; }

private:
    T _val;
};

/// \brief rust-like Err
template <typename E> class Err {
public:
    Err(E &&err) : _err(std::forward<E>(err)) {}
    E &error() { return _err; }
    const E &error() const { return _err; }

private:
    E _err;
};

/// \brief rust-style option
template <typename T> class Option : public std::optional<T> {
public:
    using std::optional<T>::optional;
    /// \brief Maps an Option<T> to Option<U> by applying a function to a contained value or returns None.
    template <typename U> Option<U> map(std::function<U(T)> f) const {
        if (std::optional<T>::has_value()) {
            return f(std::optional<T>::value());
        }
        return std::nullopt;
    }
    /// \brief Returns None if the option is None, otherwise calls f with the wrapped value and returns the result.
    template <typename U> Option<U> and_then(std::function<U(T)> f) const { return map(std::move(f)); }
    /// \brief Returns the option if it contains a value, otherwise calls f and returns the result.
    Option<T> or_else(std::function<Option<T>()> f) const {
        if (!std::optional<T>::has_value()) {
            return f();
        }
        return std::optional<T>::value();
    }
    T unwrap() const {
        VERNON_EXPECT(std::optional<T>::has_value(), "Option is None");
        return std::optional<T>::value();
    }
    template <typename... Args> T expect(const std::string &err_msg, Args &&...args) const {
        VERNON_EXPECT(std::optional<T>::has_value(), err_msg, std::forward<Args>(args)...);
        return std::optional<T>::value();
    }
};

/// \brief rust-like result, value in T and error in E, subsititute exception in code
template <typename T, typename E> class Result {
public:
    Result(Ok<T> val) : result(std::move(val)) {}
    Result(Err<E> err) : result(std::move(err)) {}
    bool is_ok() const { return std::holds_alternative<Ok<T>>(result); }
    bool is_err() const { return std::holds_alternative<Err<E>>(result); }
    /// \brief callback for Ok
    template <typename U> Result<U, E> and_then(std::function<U(T)> f) const {
        if (is_ok()) {
            Ok(f(std::get<Ok<T>>(result).value()));
        }
        return std::get<Err<T>>(result);
    }
    template <typename U> Result<U, E> or_else(std::function<U(E)> f) const {
        if (is_err()) {
            Ok(f(std::get<Err<E>>(result).error()));
        }
        return std::get<Err<T>>(result);
    }
    template <typename... Args> T expect(const std::string &err_msg, Args &&...args) const {
        VERNON_EXPECT(is_ok(), err_msg, std::forward<Args>(args)...);
        return std::get<Ok<T>>(result).value();
    }
    T &unwrap() {
        VERNON_EXPECT(is_ok(), "Result is Error");
        return std::get<Ok<T>>(result).value();
    }
    const T &unwrap() const {
        VERNON_EXPECT(is_ok(), "Result is Error");
        return std::get<Ok<T>>(result).value();
    }

protected:
    std::variant<Ok<T>, Err<E>> result;
};

} // namespace Vernon

#endif