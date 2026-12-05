#ifndef VERNON_TESTS_TEST_DEVICE_H
#define VERNON_TESTS_TEST_DEVICE_H

#include "backends/backend.h"
#include "utils/result.hpp"
#include "utils/types.h"

#include <VernonRuntime.h>
#include <gtest/gtest.h>

#include <string>

namespace vernon::test {

/// Takes `--vernon-device=<row>` out of the arguments and sets the device preference of that row of
/// cmake/VernonTestDevices.cmake; without one the process keeps the default preference.
Result<Unit, std::string> selectTestDevice(int &argc, char **argv);

/// What VernonRuntime reports of the device the Runtime created.
VernonRuntimeCapabilities testDeviceCapabilities();

/// Changes the device preference for the devices created during its lifetime, then restores it. A fixture holds it in
/// a base listed before the one that creates the window, which creates the device.
class ScopedDevicePreference {
public:
    template <typename Edit> explicit ScopedDevicePreference(Edit edit) : saved_(backend::devicePreference()) {
        backend::DevicePreference changed = saved_;
        edit(changed);
        backend::setDevicePreference(changed);
    }
    ~ScopedDevicePreference() { backend::setDevicePreference(saved_); }
    ScopedDevicePreference(const ScopedDevicePreference &) = delete;
    ScopedDevicePreference &operator=(const ScopedDevicePreference &) = delete;

private:
    backend::DevicePreference saved_;
};

} // namespace vernon::test

/// Skips the running test unless the created device reports `capability`, a flag of VernonRuntimeCapabilities such as
/// `supports_compute`. Test devices differ by what they can run, which gtest cases carry no metadata to filter on.
#define VERNON_REQUIRE_DEVICE(capability)                                                                              \
    if (vernon::test::testDeviceCapabilities().capability == 0)                                                        \
    GTEST_SKIP() << "the test device lacks " #capability

#endif
