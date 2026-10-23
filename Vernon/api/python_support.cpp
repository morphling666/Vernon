#include "api/python_support.h"

namespace vernon::api::python {

void check(VernonEngineStatus status) {
    if (status == VERNON_ENGINE_STATUS_OK) {
        return;
    }
    // Reading the last error into a short buffer keeps it, so the retry reads the same message.
    std::string message;
    u64 size = 0;
    if (vernon_engine_v0_last_error(message.data(), 0, &size) == VERNON_ENGINE_STATUS_BUFFER_TOO_SMALL) {
        message.resize(size);
        static_cast<void>(vernon_engine_v0_last_error(message.data(), message.size(), &size));
    }
    throw Error(message);
}

VernonEngineVec3d toVec3d(const Vec3 &value) { return {value[0], value[1], value[2]}; }

VernonEngineVec3f toVec3f(const Vec3 &value) {
    return {static_cast<f32>(value[0]), static_cast<f32>(value[1]), static_cast<f32>(value[2])};
}

VernonEngineMat3d toMat3d(const Mat3 &value) {
    VernonEngineMat3d result{};
    for (usize row = 0; row < 3; ++row) {
        for (usize column = 0; column < 3; ++column) {
            result.m[row * 3 + column] = value[row][column];
        }
    }
    return result;
}

Vec3 toPython(const VernonEngineVec3d &value) { return {value.x, value.y, value.z}; }

Vec3 toPython(const VernonEngineVec3f &value) { return {value.x, value.y, value.z}; }

Mat3 toPython(const VernonEngineMat3d &value) {
    Mat3 result{};
    for (usize row = 0; row < 3; ++row) {
        for (usize column = 0; column < 3; ++column) {
            result[row][column] = value.m[row * 3 + column];
        }
    }
    return result;
}

void bindSupport(nanobind::module_ &module) { nanobind::exception<Error>(module, "VernonError"); }

} // namespace vernon::api::python
