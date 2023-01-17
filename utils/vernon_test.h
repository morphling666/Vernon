#ifndef VERNON_TEST_H
#define VERNON_TEST_H

#include "logger/logger.h"
#include <eigen3/Eigen/Eigen>
#include <glm/glm.hpp>
#include <glm/gtc/matrix_transform.hpp>
#include <glm/gtc/type_ptr.hpp>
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
        VERNON_LOG(ERROR) << "expression false" << std::endl;

#define VERNON_ASSERT(expression, message)                                                                             \
    if (!(expression))                                                                                                 \
        VERNON_LOG(ERROR) << message << std::endl;

} // namespace Vernon

#endif
