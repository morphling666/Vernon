#ifndef VERNON_API_API_RUNTIME_H
#define VERNON_API_API_RUNTIME_H

#include "api/generated/vernon_api.h"
#include "utils/format.hpp"
#include "utils/result.hpp"
#include "utils/types.h"
#include "world/entity.h"

#include <Eigen/Core>

#include <exception>
#include <functional>
#include <memory>
#include <mutex>
#include <string>
#include <string_view>
#include <type_traits>
#include <utility>
#include <vector>

namespace vernon::world {
class World;
} // namespace vernon::world

namespace vernon::api {

/// Why a C call failed: its status and the message `last_error` reads.
struct Failure {
    VernonEngineStatus status;
    std::string message;
};

using Outcome = Result<Unit, Failure>;

/// A component as a system declares it: the type name schedules order systems by, and whether a derivation derives it.
struct BoundComponent {
    std::string type;
    bool derived{false};
};

inline Ok<Unit> ok() { return Ok(unit); }
Err<Failure> nullArgument(std::string_view param);
Err<Failure> invalidArgument(std::string_view param, std::string_view why);
Err<Failure> failed(std::string message);
/// The failure of reading component `type` the entity lacks, or of reading it from a dead entity.
Err<Failure> missing(const world::World &world, world::Entity entity, std::string_view type);

/// The message of the calling thread's last failure.
const std::string &lastError();
void setLastError(std::string message);

/// Runs a thunk's body: a failure, or any exception escaping it, becomes its status and the thread's last error.
template <typename Body> VernonEngineStatus call(Body &&body) noexcept {
    try {
        Outcome outcome = std::forward<Body>(body)();
        if (outcome) {
            return VERNON_ENGINE_STATUS_OK;
        }
        Failure failure = std::move(outcome).unwrap_err();
        // Kept so that reading the last error into a short buffer and retrying reads the same message.
        if (failure.status != VERNON_ENGINE_STATUS_BUFFER_TOO_SMALL) {
            setLastError(std::move(failure.message));
        }
        return failure.status;
    } catch (const std::exception &error) {
        setLastError(error.what());
    } catch (...) {
        setLastError("an unknown exception escaped the engine");
    }
    return VERNON_ENGINE_STATUS_INTERNAL;
}

/// Writes `value` to a caller buffer of `capacity` bytes, storing its size; a short buffer stores the size and fails.
Outcome writeStr(std::string_view value, char *buffer, u64 capacity, u64 *size);

/// The conversion of a key or element whose C and C++ types are one type.
struct Same {
    template <typename T> T operator()(const T &value) const { return value; }
};

namespace detail {

template <typename T> struct IsResult : std::false_type {};
template <typename T, typename E> struct IsResult<Result<T, E>> : std::true_type {};

/// `convert(item)`, whether the conversion returns the value or a `Result` of it.
template <typename Value, typename Convert, typename Item>
Result<Value, std::string> convertItem(Convert &convert, const Item &item) {
    auto converted = convert(item);
    if constexpr (IsResult<decltype(converted)>::value) {
        if (!converted) {
            return Err(std::move(converted).unwrap_err());
        }
        return Ok(Value(std::move(converted).unwrap()));
    } else {
        return Ok(Value(std::move(converted)));
    }
}

} // namespace detail

/// The container of a C span's elements, each converted by `convert`; an error names the element.
template <typename Container, typename Span, typename Convert>
Result<Container, std::string> fromCList(const Span &span, Convert convert) {
    if (span.data == nullptr && span.size != 0) {
        return Err(utils::format("null data of {} elements", span.size));
    }
    Container values;
    values.reserve(span.size);
    for (u64 index = 0; index < span.size; ++index) {
        auto value = detail::convertItem<typename Container::value_type>(convert, span.data[index]);
        if (!value) {
            return Err(utils::format("element {}: {}", index, value.unwrap_err()));
        }
        values.push_back(std::move(value).unwrap());
    }
    return Ok(std::move(values));
}

/// The map of a C span's entries, each value converted by `convert`; a repeated key is an error.
template <typename Map, typename Span, typename Convert>
Result<Map, std::string> fromCMap(const Span &span, Convert convert) {
    if (span.data == nullptr && span.size != 0) {
        return Err(utils::format("null data of {} entries", span.size));
    }
    Map entries;
    for (u64 index = 0; index < span.size; ++index) {
        const auto &entry = span.data[index];
        auto value = detail::convertItem<typename Map::mapped_type>(convert, entry.value);
        if (!value) {
            return Err(utils::format("entry {}: {}", index, value.unwrap_err()));
        }
        if (!entries.emplace(entry.key, std::move(value).unwrap()).second) {
            return Err(utils::format("entry {} repeats key {}", index, entry.key));
        }
    }
    return Ok(std::move(entries));
}

/// Writes `values`, each converted by `convert`, to a caller buffer of `capacity` elements, storing their number; a
/// short buffer stores the number and fails.
template <typename Container, typename Item, typename Convert>
Outcome writeList(const Container &values, Item *buffer, u64 capacity, u64 *size, Convert convert) {
    *size = values.size();
    if (capacity < values.size()) {
        return Err(Failure{VERNON_ENGINE_STATUS_BUFFER_TOO_SMALL, {}});
    }
    if (!values.empty() && buffer == nullptr) {
        return nullArgument("buffer");
    }
    u64 index = 0;
    for (const auto &value : values) {
        buffer[index++] = convert(value);
    }
    return ok();
}

/// Writes the entries of `entries` in key order, each value converted by `convert`, like `writeList`.
template <typename Map, typename Entry, typename Convert>
Outcome writeMap(const Map &entries, Entry *buffer, u64 capacity, u64 *size, Convert convert) {
    *size = entries.size();
    if (capacity < entries.size()) {
        return Err(Failure{VERNON_ENGINE_STATUS_BUFFER_TOO_SMALL, {}});
    }
    if (!entries.empty() && buffer == nullptr) {
        return nullArgument("buffer");
    }
    u64 index = 0;
    for (const auto &entry : entries) {
        buffer[index++] = Entry{entry.first, convert(entry.second)};
    }
    return ok();
}

/// The objects behind owned handles of one type. A handle's bits are its slot's generation above its slot index, so a
/// stale handle names no object, and no handle is zero. An object may record the handle of a parent it is destroyed
/// with.
template <typename Object> class HandleTable {
public:
    explicit HandleTable(std::string name) : name_(std::move(name)) {}

    u64 insert(std::unique_ptr<Object> object, u64 parent) {
        const std::lock_guard<std::mutex> lock(mutex_);
        u32 index = static_cast<u32>(slots_.size());
        if (free_.empty()) {
            slots_.emplace_back();
        } else {
            index = free_.back();
            free_.pop_back();
        }
        Slot &slot = slots_[index];
        slot.object = std::move(object);
        slot.parent = parent;
        return bits(index, slot.generation);
    }

    Result<std::reference_wrapper<Object>, Failure> find(u64 handle, std::string_view param) const {
        const std::lock_guard<std::mutex> lock(mutex_);
        const Slot *slot = live(handle);
        if (slot == nullptr) {
            return Err(Failure{VERNON_ENGINE_STATUS_INVALID_HANDLE,
                               utils::format("{}: {} {} is not alive", param, name_, describe(handle))});
        }
        return Ok(std::ref(*slot->object));
    }

    /// Destroys the object; false when the handle names none.
    bool erase(u64 handle) {
        // Destroyed after the lock is released: a destructor may call back into the API.
        std::unique_ptr<Object> object;
        const std::lock_guard<std::mutex> lock(mutex_);
        if (live(handle) == nullptr) {
            return false;
        }
        object = release(handle & index_mask);
        return true;
    }

    /// Destroys every object whose parent is `parent`.
    void eraseChildren(u64 parent) {
        eraseIf([parent](const Slot &slot) { return slot.parent == parent; });
    }

    /// Destroys every object.
    void clear() {
        eraseIf([](const Slot &) { return true; });
    }

    usize size() const {
        const std::lock_guard<std::mutex> lock(mutex_);
        return slots_.size() - free_.size();
    }

    /// Checks that the free list names each empty slot once and no other, and that no generation is zero.
    Result<Unit, std::string> validate() const {
        const std::lock_guard<std::mutex> lock(mutex_);
        std::vector<bool> free(slots_.size(), false);
        for (const u32 index : free_) {
            if (index >= slots_.size()) {
                return Err(utils::format("{} free slot {} is past the {} slots", name_, index, slots_.size()));
            }
            if (free[index]) {
                return Err(utils::format("{} slot {} is free twice", name_, index));
            }
            free[index] = true;
        }
        for (usize index = 0; index < slots_.size(); ++index) {
            const Slot &slot = slots_[index];
            if (slot.generation == 0) {
                return Err(utils::format("{} slot {} has generation 0", name_, index));
            }
            if (free[index] == (slot.object != nullptr)) {
                return Err(utils::format("{} slot {} is {} but {}", name_, index, free[index] ? "free" : "in use",
                                         slot.object != nullptr ? "holds an object" : "holds none"));
            }
        }
        return Ok(unit);
    }

private:
    static constexpr u64 index_mask = 0xFFFFFFFFULL;

    struct Slot {
        std::unique_ptr<Object> object;
        // Never 0, so that no handle is zero; bumped when the slot is freed.
        u32 generation{1};
        u64 parent{0};
    };

    static u64 bits(u32 index, u32 generation) { return (static_cast<u64>(generation) << 32) | index; }

    static std::string describe(u64 handle) { return utils::format("{}v{}", handle & index_mask, handle >> 32); }

    const Slot *live(u64 handle) const {
        const u64 index = handle & index_mask;
        if (index >= slots_.size()) {
            return nullptr;
        }
        const Slot &slot = slots_[index];
        if (slot.object == nullptr || slot.generation != (handle >> 32)) {
            return nullptr;
        }
        return &slot;
    }

    std::unique_ptr<Object> release(u64 index) {
        Slot &slot = slots_[index];
        std::unique_ptr<Object> object = std::move(slot.object);
        slot.parent = 0;
        if (++slot.generation == 0) {
            slot.generation = 1;
        }
        free_.push_back(static_cast<u32>(index));
        return object;
    }

    template <typename Predicate> void eraseIf(Predicate &&predicate) {
        // Destroyed after the lock is released: a destructor may call back into the API.
        std::vector<std::unique_ptr<Object>> objects;
        const std::lock_guard<std::mutex> lock(mutex_);
        for (usize index = 0; index < slots_.size(); ++index) {
            if (slots_[index].object != nullptr && predicate(slots_[index])) {
                objects.push_back(release(index));
            }
        }
    }

    std::string name_;
    mutable std::mutex mutex_;
    std::vector<Slot> slots_;
    std::vector<u32> free_;
};

Result<std::string_view, std::string> fromC(VernonEngineStr value);
inline VernonEngineStr toC(std::string_view value) { return VernonEngineStr{value.data(), value.size()}; }

Eigen::Vector3f fromC(const VernonEngineVec3f &value);
Eigen::Vector3d fromC(const VernonEngineVec3d &value);
Eigen::Matrix3d fromC(const VernonEngineMat3d &value);
VernonEngineVec3f toC(const Eigen::Vector3f &value);
VernonEngineVec3d toC(const Eigen::Vector3d &value);
VernonEngineMat3d toC(const Eigen::Matrix3d &value);

/// Zero, and any bits of generation 0, name no entity.
world::Entity fromC(VernonEngineEntity value);
/// No entity is zero.
VernonEngineEntity toC(world::Entity value);

} // namespace vernon::api

#endif
