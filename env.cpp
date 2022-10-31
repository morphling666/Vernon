#include "env.h"

namespace Vernon {

std::string vernon_base_dir = "/Users/yuanxinyu/Vernon/";

void getVernonBaseAddressFromExecutionPath(const std::string &path) {
    // vernon_base_dir = path + "/";
    vernon_base_dir = "/Users/yuanxinyu/Vernon/";
}

}
