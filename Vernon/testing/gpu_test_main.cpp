#include "testing/test_device.h"

#include <gtest/gtest.h>

#include <cstdio>

int main(int argc, char **argv) {
    // Before any test creates the device, which takes the preference the row sets.
    auto selected = vernon::test::selectTestDevice(argc, argv);
    if (!selected) {
        std::fprintf(stderr, "%s\n", selected.unwrap_err().c_str());
        return 2;
    }
    testing::InitGoogleTest(&argc, argv);
    return RUN_ALL_TESTS();
}
