#pragma once
#ifndef VERNON_SDF_LOADER_H
#define VERNON_SDF_LOADER_H

#include "tinyxml2.h"
#include <string>

namespace vernon {
namespace robotics {

class Robot;

class SDFLoader {
    SDFLoader(const std::string &filename);
    void operator>>(Robot &obj);
    void operator<<(Robot &obj);
};

} // namespace robotics
} // namespace vernon

#endif
