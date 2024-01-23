#ifndef VERNON_TEST_H
#define VERNON_TEST_H

#include "logger/logger.h"
#include <eigen3/Eigen/Eigen>
#include <unordered_map>
#include <unordered_set>
#include <vector>

namespace Vernon {

class VernonTest {
public:
    VernonTest();
    static void checkVector();
};

#define VERNON_CHECK(expression)                                                                                       \
    if (!(expression))                                                                                                 \
        VLogging.getLogger("Check").VError("expression false");

#define VERNON_ASSERT(expression, message)                                                                             \
    if (!(expression))                                                                                                 \
        VLogging.getLogger("Check").VError("message");

} // namespace Vernon

#endif
