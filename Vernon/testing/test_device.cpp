#include "testing/test_device.h"

#include "backends/backend.h"
#include "backends/runtime.h"

#include <array>
#include <string_view>

namespace vernon::test {
namespace {

struct DeviceRow {
    std::string_view name;
    backend::DevicePreference preference;
};

/// The rows of VERNON_TEST_DEVICES in cmake/VernonTestDevices.cmake.
const std::array<DeviceRow, 5> &deviceRows() {
    static const std::array<DeviceRow, 5> rows{{
        {"opengl", {backend::DeviceBackend::OpenGL, none}},
        {"opengl33", {backend::DeviceBackend::OpenGL, backend::ApiVersion{3, 3}}},
        {"vulkan", {backend::DeviceBackend::Vulkan, none}},
        {"directx", {backend::DeviceBackend::DirectX, none}},
        {"metal", {backend::DeviceBackend::Metal, none}},
    }};
    return rows;
}

} // namespace

Result<Unit, std::string> selectTestDevice(int &argc, char **argv) {
    constexpr std::string_view flag = "--vernon-device=";
    for (int index = 1; index < argc; ++index) {
        const std::string_view argument = argv[index];
        if (argument.substr(0, flag.size()) != flag) {
            continue;
        }
        const std::string_view name = argument.substr(flag.size());
        for (int rest = index; rest + 1 < argc; ++rest) {
            argv[rest] = argv[rest + 1];
        }
        --argc;
        for (const DeviceRow &row : deviceRows()) {
            if (row.name == name) {
                backend::setDevicePreference(row.preference);
                return Ok(unit);
            }
        }
        return Err("unknown test device: " + std::string(name));
    }
    return Ok(unit);
}

VernonRuntimeCapabilities testDeviceCapabilities() {
    return vernonRuntimeGetContextCapabilities(&backend::Runtime::programRuntime());
}

} // namespace vernon::test
