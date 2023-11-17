#include "logger/logger.h"
using namespace std;
using namespace Vernon;

int main() {
    std::string str("ssss");
    int a = 10;
    VernonLogging.getLogger("test_logger").VError("test error str={}", str);
    VernonLogging.getLogger("test_logger").setLevel(DEBUG);
    VernonLogging.getLogger("test_logger").VInfo("test info");
    VernonLogging.getLogger("test_logger").setFormat(LOGGING_TIME | LOGGING_FUNCTION | LOGGING_MESSAGE);
    VernonLogging.getLogger("test_logger").VDebug("test debug str={}", str);
    VernonLogging.getLogger("test_logger").setFormat(LOGGING_FUNCTION | LOGGING_MESSAGE);
    VernonLogging.getLogger("test_logger").VWarning("test warning str={}, a={}", str, a);
    VernonLogging.getLogger("test_logger").VFatal("test fatal str={}, a={}", str, a);
    // test split string number not match var number
    VernonLogging.getLogger("test_logger").VError("test error str={}, a", str);
    VernonLogging.getLogger("test_logger").VError("test error str={}, a={}", str);
    VernonLogging.getLogger("test_logger").VError("test error str={}, a", str, a, str, a);
    return 0;
}
