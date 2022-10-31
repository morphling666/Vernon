#ifndef ENV_H
#define ENV_H

#include <string>

namespace Vernon {

void getVernonBaseAddressFromExecutionPath(const std::string &path);

extern std::string vernon_base_dir;

}

#endif
