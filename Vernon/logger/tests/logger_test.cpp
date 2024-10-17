#include "logger/logger.h"
#include <gtest/gtest.h>

using namespace std;
using namespace Vernon;

TEST(LoggerTest, LevelAndFormat) {
    std::string str("ssss");
    int a = 10;
    VLogging.getLogger("test_logger").VError("test error str={}", str);
    VLogging.getLogger("test_logger").setLevel(VERNON_DEBUG);
    VLogging.getLogger("test_logger").VInfo("test info");
    VLogging.getLogger("test_logger").setFormat(LOGGING_TIME | LOGGING_FILE | LOGGING_FUNCTION | LOGGING_MESSAGE);
    VLogging.getLogger("test_logger").VDebug("test debug str={}", str);
    VLogging.getLogger("test_logger").setFormat(LOGGING_FUNCTION | LOGGING_MESSAGE);
    VLogging.getLogger("test_logger").VWarning("test warning str={}, a={}", str, a);
    VLogging.getLogger("test_logger").VFatal("test fatal str={}, a={}", str, a);
    // test split string number not match var number
    VLogging.getLogger("test_logger").VError("test error str={}, a", str);
    VLogging.getLogger("test_logger").VError("test error str={}, a={}", str);
    VLogging.getLogger("test_logger").VError("test error str={}, a", str, a, str, a);
}
