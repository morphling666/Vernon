#ifndef VERNON_COPY_ON_WRITE_H
#define VERNON_COPY_ON_WRITE_H

#include "macro.h"
#include "type_trait.hpp"

#include <functional>
#include <optional>
#include <variant>

namespace vernon {
namespace utils {

namespace {

/// \brief class for copy on write code use, protect by anomious namespace, user should not direct use
template <typename DataT> class CopyOnWriteBase {
public:
    CopyOnWriteBase() : counter(nullptr), _data(nullptr) {}
    DELETE_ALL(CopyOnWriteBase)
    operator DataT *() const { return _data; }
    std::optional<size_t> id() const {
        if (valid()) {
            // return static_cast<size_t>(_data);
            return reinterpret_cast<size_t>(_data);
        }
        return std::nullopt;
    }
    bool valid() const { return _data; }
    std::optional<size_t> refCounter() const {
        if (counter)
            return *counter;
        return std::nullopt;
    }
    ~CopyOnWriteBase() { decreaseRef(); }

protected:
    void increaseRef() {
        if (counter) {
            ++(*counter);
        }
    }
    void decreaseRef() {
        if (counter) {
            --(*counter);
            if (*counter == 0) {
                delete _data;
                delete counter;
            }
        }
    }
    size_t *counter;
    DataT *_data;
};

} // namespace

template <typename T> class CopyOnWrite : public CopyOnWriteBase<T> {
    template <typename DeriveT> friend class CopyOnWrite;
    using CowBase = CopyOnWriteBase<T>;

public:
    // default constructors
    CopyOnWrite() : CowBase() {}
    CopyOnWrite(const CopyOnWrite &cow) noexcept : CowBase() { *this = cow; }
    CopyOnWrite(CopyOnWrite &&cow) noexcept : CowBase() { *this = std::move(cow); }
    CopyOnWrite &operator=(const CopyOnWrite &cow) noexcept {
        if (cow._data == CowBase::_data)
            return *this;
        CowBase::decreaseRef();
        CowBase::counter = cow.counter;
        CowBase::_data = cow._data;
        copy_ctor = cow.copy_ctor;
        // std::cout << "default copy assign" << std::endl;
        CowBase::increaseRef();
        return *this;
    }
    CopyOnWrite &operator=(CopyOnWrite &&cow) noexcept {
        if (cow._data == CowBase::_data)
            return *this;
        CowBase::decreaseRef();
        CowBase::counter = cow.counter;
        CowBase::_data = cow._data;
        copy_ctor = std::move(cow.copy_ctor);
        // std::cout << "default move assign" << std::endl;
        cow.counter = nullptr;
        cow._data = nullptr;
        return *this;
    }
    // constructors with other types
    template <typename DeriveT> CopyOnWrite(DeriveT *data) : CowBase() {
        static_assert(std::is_base_of_v<T, DeriveT>, "type should be derive or same type");
        CowBase::decreaseRef();
        if (data) {
            copy_ctor = [](void *ptr) -> void * { return new DeriveT(*(reinterpret_cast<DeriveT *>(ptr))); };
            CowBase::_data = data;
            CowBase::counter = new size_t(1);
        } else {
            CowBase::_data = nullptr;
            CowBase::counter = nullptr;
        }
    }
    template <typename DeriveT> CopyOnWrite(const CopyOnWrite<DeriveT> &cow) noexcept : CowBase() { *this = cow; }
    template <typename DeriveT> CopyOnWrite(CopyOnWrite<DeriveT> &&cow) noexcept : CowBase() { *this = std::move(cow); }
    template <typename DeriveT> CopyOnWrite &operator=(const CopyOnWrite<DeriveT> &cow) noexcept {
        static_assert(std::is_base_of_v<T, DeriveT>, "type should be derive or same type");
        if (cow._data == CowBase::_data)
            return *this;
        CowBase::decreaseRef();
        CowBase::counter = cow.counter;
        CowBase::_data = cow._data;
        copy_ctor = cow.copy_ctor;
        // std::cout << "copy assign" << std::endl;
        CowBase::increaseRef();
        return *this;
    }
    template <typename DeriveT> CopyOnWrite &operator=(CopyOnWrite<DeriveT> &&cow) noexcept {
        static_assert(std::is_base_of_v<T, DeriveT>, "type should be derive or same type");
        if (cow._data == CowBase::_data)
            return *this;
        CowBase::decreaseRef();
        CowBase::counter = cow.counter;
        CowBase::_data = cow._data;
        copy_ctor = std::move(cow.copy_ctor);
        // std::cout << "move assign" << std::endl;
        cow.counter = nullptr;
        cow._data = nullptr;
        return *this;
    }
    /// \brief dynamic cast from T to DeriveT
    template <typename DeriveT> CopyOnWrite<DeriveT> dynamicCast() const {
        CopyOnWrite<DeriveT> cow;
        if (DeriveT *cast_data = dynamic_cast<DeriveT *>(CowBase::_data)) {
            // could be dynamic cast
            cow._data = cast_data;
            cow.copy_ctor = copy_ctor;
            cow.counter = CowBase::counter;
            cow.increaseRef();
        }
        return cow;
    }
    const T *read() const { return CowBase::_data; }
    T *write() {
        copyOnWrite();
        return CowBase::_data;
    }
    T *sharedWrite() { return CowBase::_data; }

private:
    void copyOnWrite() {
        if (CowBase::counter) {
            T *new_data = reinterpret_cast<T *>(copy_ctor(CowBase::_data));
            // release old data ref counter
            CowBase::decreaseRef();
            CowBase::_data = new_data;
            CowBase::counter = new size_t(1);
        }
    }
    std::function<void *(void *)> copy_ctor;
};

template <typename T, typename... Args> CopyOnWrite<T> makeCopyOnWrite(Args &&...args) {
    return CopyOnWrite<T>(new T(std::forward<Args>(args)...));
}

template <typename... Ts> class CopyOnWriteVariant : public CopyOnWriteBase<std::variant<Ts...>> {
    using CowBase = CopyOnWriteBase<std::variant<Ts...>>;

public:
    CopyOnWriteVariant() : CowBase() {}
    template <typename Tp, typename... Args> CopyOnWriteVariant(std::in_place_type_t<Tp>, Args &&...args) : CowBase() {
        CowBase::counter = new size_t(1);
        CowBase::_data = new std::variant<Ts...>(std::in_place_type<Tp>, std::forward<Args>(args)...);
    }
    CopyOnWriteVariant(const CopyOnWriteVariant &cow) noexcept : CowBase() { *this = cow; }
    CopyOnWriteVariant(CopyOnWriteVariant &&cow) noexcept : CowBase() { *this = std::move(cow); }
    CopyOnWriteVariant &operator=(const CopyOnWriteVariant &cow) noexcept {
        if (cow._data == CowBase::_data)
            return *this;
        CowBase::decreaseRef();
        CowBase::counter = cow.counter;
        CowBase::_data = cow._data;
        CowBase::increaseRef();
        return *this;
    }
    CopyOnWriteVariant &operator=(CopyOnWriteVariant &&cow) noexcept {
        if (cow._data == CowBase::_data)
            return *this;
        CowBase::decreaseRef();
        CowBase::counter = cow.counter;
        CowBase::_data = cow._data;

        cow.counter = nullptr;
        cow._data = nullptr;
        return *this;
    }
    template <typename T> const T *read() const {
        static_assert(is_any_same_v<T, Ts...>, "type should be in variant types");
        if (CowBase::_data && std::holds_alternative<T>(*CowBase::_data)) {
            return &std::get<T>(*CowBase::_data);
        }
        return nullptr;
    }
    template <typename T> T *write() {
        static_assert(is_any_same_v<T, Ts...>, "type should be in variant types");
        if (CowBase::_data && std::holds_alternative<T>(*CowBase::_data)) {
            copyOnWrite();
            return &std::get<T>(*CowBase::_data);
        }
        return nullptr;
    }
    template <typename T> T *sharedWrite() {
        static_assert(is_any_same_v<T, Ts...>, "type should be in variant types");
        if (CowBase::_data && std::holds_alternative<T>(*CowBase::_data)) {
            return &std::get<T>(*CowBase::_data);
        }
        return nullptr;
    }

private:
    void copyOnWrite() {
        if (CowBase::counter) {
            std::variant<Ts...> *new_data = new std::variant<Ts...>(*CowBase::_data);
            // release old data ref counter
            CowBase::decreaseRef();
            CowBase::_data = new_data;
            CowBase::counter = new size_t(1);
        }
    }
};

} // namespace utils
} // namespace vernon

#endif