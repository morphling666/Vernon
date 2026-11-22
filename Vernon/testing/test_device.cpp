#include "testing/test_device.h"

#include "backends/backend.h"
#include "backends/runtime.h"

#include <string_view>

namespace vernon::test {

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
        backend::DevicePreference preference = backend::devicePreference();
        if (auto selected = backend::selectDevice(preference, name); !selected) {
            return Err("test device " + selected.unwrap_err());
        }
        backend::setDevicePreference(preference);
        return Ok(unit);
    }
    return Ok(unit);
}

VernonRuntimeCapabilities testDeviceCapabilities() {
    return vernonRuntimeGetContextCapabilities(&backend::Runtime::programRuntime());
}

} // namespace vernon::test
