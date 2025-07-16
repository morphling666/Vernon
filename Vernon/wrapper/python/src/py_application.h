#ifndef VERNON_PYTHON_APPLICATION_H
#define VERNON_PYTHON_APPLICATION_H

#include "arch/ui_system/application.h"
#include "env.h"

namespace vernon {

class PyApplication {
public:
    PyApplication(std::string name, int width, int height);

private:
    Application app_;
};

} // namespace vernon

#endif