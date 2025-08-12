#ifndef VERNON_PYTHON_UI_ELEMENT_H
#define VERNON_PYTHON_UI_ELEMENT_H

#include "py_gui.h"

namespace vernon {

class PyUIElement {
public:
    void setMouseEventHandler(py::function callback);
    void setKeyboardEventHandler(py::function callback);
    void setWheelEventHandler(py::function callback);
    UIElementHandle handle() const;

protected:
    UIElement *element_{nullptr};
};

class PyText : public PyUIElement {
public:
    PyText(std::string content, PyGUI *py_gui);
    void setContent(std::string content);
};

class PyButton : public PyUIElement {
public:
    PyButton(std::string name, PyGUI *py_gui);
};

class PyWidget : public PyUIElement {
public:
    PyWidget(std::string name, PyGUI *py_gui);
};

class PyWindow : public PyUIElement {
public:
    PyWindow(std::string name, PyGUI *py_gui);
};

} // namespace vernon

#endif