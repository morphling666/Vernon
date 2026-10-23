#include "api/api_runtime.h"

#include "world/world.h"

#include <cstring>

namespace vernon::api {
namespace {

std::string &threadLastError() {
    thread_local std::string message;
    return message;
}

} // namespace

Err<Failure> nullArgument(std::string_view param) {
    return Err(Failure{VERNON_ENGINE_STATUS_INVALID_ARGUMENT, utils::format("{} is null", param)});
}

Err<Failure> invalidArgument(std::string_view param, std::string_view why) {
    return Err(Failure{VERNON_ENGINE_STATUS_INVALID_ARGUMENT, utils::format("{}: {}", param, why)});
}

Err<Failure> failed(std::string message) { return Err(Failure{VERNON_ENGINE_STATUS_FAILED, std::move(message)}); }

Err<Failure> missing(const world::World &world, world::Entity entity, std::string_view type) {
    if (!world.alive(entity)) {
        return failed(utils::format("{} is not alive", world::describe(entity)));
    }
    return failed(utils::format("{} has no {}", world::describe(entity), type));
}

const std::string &lastError() { return threadLastError(); }

void setLastError(std::string message) { threadLastError() = std::move(message); }

Outcome writeStr(std::string_view value, char *buffer, u64 capacity, u64 *size) {
    *size = value.size();
    if (capacity < value.size()) {
        return Err(Failure{VERNON_ENGINE_STATUS_BUFFER_TOO_SMALL, {}});
    }
    if (!value.empty()) {
        if (buffer == nullptr) {
            return nullArgument("buffer");
        }
        std::memcpy(buffer, value.data(), value.size());
    }
    return ok();
}

Result<std::string_view, std::string> fromC(VernonEngineStr value) {
    if (value.data == nullptr && value.size != 0) {
        return Err(utils::format("null data of {} bytes", value.size));
    }
    if (value.size == 0) {
        return Ok(std::string_view{});
    }
    return Ok(std::string_view(value.data, value.size));
}

Eigen::Vector3f fromC(const VernonEngineVec3f &value) { return {value.x, value.y, value.z}; }

Eigen::Vector3d fromC(const VernonEngineVec3d &value) { return {value.x, value.y, value.z}; }

Eigen::Matrix3d fromC(const VernonEngineMat3d &value) {
    return Eigen::Map<const Eigen::Matrix<f64, 3, 3, Eigen::RowMajor>>(value.m);
}

VernonEngineVec3f toC(const Eigen::Vector3f &value) { return {value.x(), value.y(), value.z()}; }

VernonEngineVec3d toC(const Eigen::Vector3d &value) { return {value.x(), value.y(), value.z()}; }

VernonEngineMat3d toC(const Eigen::Matrix3d &value) {
    VernonEngineMat3d result{};
    Eigen::Map<Eigen::Matrix<f64, 3, 3, Eigen::RowMajor>>(result.m) = value;
    return result;
}

world::Entity fromC(VernonEngineEntity value) {
    const world::Entity entity{static_cast<u32>(value.bits & 0xFFFFFFFFULL), static_cast<u32>(value.bits >> 32)};
    return entity.valid() ? entity : world::Entity{};
}

VernonEngineEntity toC(world::Entity value) {
    if (!value.valid()) {
        return VernonEngineEntity{0};
    }
    return VernonEngineEntity{(static_cast<u64>(value.generation) << 32) | value.index};
}

} // namespace vernon::api
