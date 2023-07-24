#pragma once
#ifndef SDF_LOADER_H
#define SDF_LOADER_H

#include "tinyxml2.h"
#include <string>

namespace Vernon {
namespace Robotics {

class Robot;

class SDFLoader {
    SDFLoader(const std::string &filename);
    void operator>>(Robot &obj);
    void operator<<(Robot &obj);
};

} // namespace Robotics
} // namespace Vernon

#endif
