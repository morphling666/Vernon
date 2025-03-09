#ifndef VERNON_TESTS_COMMON_H
#define VERNON_TESTS_COMMON_H

#include "arch/ui_system/application.h"
#include <gtest/gtest.h>

namespace Vernon {

class AppTestEnvironment : public testing::Test {
protected:
    // You can remove any or all of the following functions if their bodies would
    // be empty.
    AppTestEnvironment(int width = 1024, int height = 1024) : test_app("TestApp", width, height) {}
    Application test_app;
};

} // namespace Vernon

#endif