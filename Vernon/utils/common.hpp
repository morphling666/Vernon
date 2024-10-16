#ifndef VERNON_UTILS_COMMON_H
#define VERNON_UTILS_COMMON_H

#include <unordered_set>
#include <variant>

namespace Vernon {

/// \brief automatic id allocator with O(1)
class IDManager {
public:
    IDManager() : max_id(0) {}
    size_t allocateID() {
        if (usable_ids.size()) {
            int id = *usable_ids.begin();
            usable_ids.erase(id);
            return id;
        }
        return max_id++;
    }
    void deallocateID(size_t id) { usable_ids.insert(id); }
    void clear() {
        usable_ids.clear();
        max_id = 0;
    }

protected:
    std::unordered_set<size_t> usable_ids;
    size_t max_id;
};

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

template <typename T> using Option = std::optional<T>;

/// \brief rust-like result, value in T and error in E, subsititute exception in code
template <typename T, typename E> class Result {
public:
    Result(Ok<T> val) : result(std::move(val)) {}
    Result(Err<E> err) : result(std::move(err)) {}
    bool ok() const { return std::holds_alternative<Ok<T>>(result); }
    bool err() const { return std::holds_alternative<Err<E>>(result); }
    /// \brief callback for Ok
    template <typename F> void andThen(F &&f) {
        if (ok()) {
            std::forward<F>(f)(std::get<Ok<T>>(result).value());
        }
    }
    template <typename F> void andThen(F &&f) const {
        if (ok()) {
            std::forward<F>(f)(std::get<Ok<T>>(result).value());
        }
    }
    /// \brief callback for Err
    template <typename F> void orElse(F &&f) {
        if (err()) {
            std::forward<F>(f)(std::get<Err<E>>(result).error());
        }
    }
    template <typename F> void orElse(F &&f) const {
        if (err()) {
            std::forward<F>(f)(std::get<Err<E>>(result).error());
        }
    }
    T &unwarp() { return std::get<Ok<T>>(result).value(); }
    T &unwarp() const { return std::get<Ok<T>>(result).value(); }

protected:
    std::variant<Ok<T>, Err<E>> result;
};

} // namespace Vernon

#endif