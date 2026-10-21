#ifndef VERNON_TESTS_TEST_DEVICE_H
#define VERNON_TESTS_TEST_DEVICE_H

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

} // namespace vernon::test

/// Skips the running test unless the created device reports `capability`, a flag of VernonRuntimeCapabilities such as
/// `supports_compute`. Test devices differ by what they can run, which gtest cases carry no metadata to filter on.
#define VERNON_REQUIRE_DEVICE(capability)                                                                              \
    if (vernon::test::testDeviceCapabilities().capability == 0)                                                        \
    GTEST_SKIP() << "the test device lacks " #capability

#endif
