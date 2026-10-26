#ifndef VERNON_API_PYTHON_SUPPORT_H
#define VERNON_API_PYTHON_SUPPORT_H

#include "api/generated/vernon_api.h"
#include "utils/types.h"

#include <nanobind/nanobind.h>

#include <array>
#include <memory>
#include <stdexcept>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

namespace vernon::api::python {

using Vec3 = std::array<f64, 3>;
/// Rows.
using Mat3 = std::array<Vec3, 3>;

/// A failed call, raised in Python as `VernonError` with the call's last error.
class Error : public std::runtime_error {
public:
    using std::runtime_error::runtime_error;
};

/// An owned handle destroyed with its Python object.
template <typename Handle, VernonEngineStatus (*Destroy)(Handle)> class Owned {
public:
    explicit Owned(Handle handle) : handle_(handle) {}
    Owned(const Owned &) = delete;
    Owned &operator=(const Owned &) = delete;
    Owned(Owned &&other) noexcept : handle_(std::exchange(other.handle_, Handle{0})) {}
    Owned &operator=(Owned &&other) noexcept {
        if (this != &other) {
            reset();
            handle_ = std::exchange(other.handle_, Handle{0});
        }
        return *this;
    }
    ~Owned() { reset(); }

    Handle handle() const { return handle_; }

private:
    void reset() {
        // A handle the graphics shutdown already destroyed fails here, which is nothing to report.
        if (handle_.bits != 0) {
            static_cast<void>(Destroy(handle_));
            handle_ = Handle{0};
        }
    }

    Handle handle_;
};

/// Throws `Error` with the last error unless `status` is OK.
void check(VernonEngineStatus status);

inline VernonEngineStr toC(std::string_view value) { return VernonEngineStr{value.data(), value.size()}; }

/// The string result of `call(buffer, capacity, size)`, retried once with the size it stored.
template <typename Call> std::string readStr(Call &&call) {
    std::string value;
    u64 size = 0;
    VernonEngineStatus status = call(value.data(), value.size(), &size);
    if (status == VERNON_ENGINE_STATUS_BUFFER_TOO_SMALL) {
        value.resize(size);
        status = call(value.data(), value.size(), &size);
    }
    check(status);
    value.resize(size);
    return value;
}

/// The list result of `call(buffer, capacity, size)`, asked for its size first.
template <typename Item, typename Call> std::vector<Item> readList(Call &&call) {
    u64 size = 0;
    VernonEngineStatus status = call(nullptr, 0, &size);
    // Not a vector, which has no contiguous storage for `bool`.
    std::unique_ptr<Item[]> buffer;
    if (status == VERNON_ENGINE_STATUS_BUFFER_TOO_SMALL) {
        buffer = std::make_unique<Item[]>(size);
        status = call(buffer.get(), size, &size);
    }
    check(status);
    return std::vector<Item>(buffer.get(), buffer.get() + size);
}

/// The C items of `values`, each converted by `convert`, contiguous for a span.
template <typename Item, typename Values, typename Convert>
std::unique_ptr<Item[]> toItems(const Values &values, Convert convert) {
    auto items = std::make_unique<Item[]>(values.size());
    usize index = 0;
    for (const auto &value : values) {
        items[index++] = convert(value);
    }
    return items;
}

VernonEngineVec3d toVec3d(const Vec3 &value);
VernonEngineVec3f toVec3f(const Vec3 &value);
VernonEngineMat3d toMat3d(const Mat3 &value);
Vec3 toPython(const VernonEngineVec3d &value);
Vec3 toPython(const VernonEngineVec3f &value);
Mat3 toPython(const VernonEngineMat3d &value);

/// Registers `VernonError`.
void bindSupport(nanobind::module_ &module);

} // namespace vernon::api::python

#endif
