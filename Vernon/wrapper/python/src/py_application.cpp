#include "py_application.h"

namespace vernon {

PyApplication::PyApplication(std::string name, int width, int height) : app_(std::move(name), width, height) {}

} // namespace vernon