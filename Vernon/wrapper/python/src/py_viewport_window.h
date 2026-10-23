#ifndef VERNON_PYTHON_VIEWPORT_WINDOW_H
#define VERNON_PYTHON_VIEWPORT_WINDOW_H

#include "api/generated/vernon_api_python.h"
#include "py_ui_element.h"

#include <string>

namespace vernon {

/// A window docked into the GUI's dock space showing a viewport's display, which it resizes to fit, with the GUI's
/// frame rate. It shows nothing once the viewport is destroyed.
class PyViewportWindow : public PyUIElement {
public:
    PyViewportWindow(std::string name, PyGUI *py_gui, const api::python::Viewport &viewport);
};

} // namespace vernon

#endif
