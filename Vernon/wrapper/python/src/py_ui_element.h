#ifndef VERNON_PYTHON_UI_ELEMENT_H
#define VERNON_PYTHON_UI_ELEMENT_H

#include "py_gui.h"

namespace vernon {

class PyText {
public:
    PyText(UIElementHandle handle, PyGUI *py_gui);
    void setContent(std::string content);

private:
    Text *text_{nullptr};
};

class PyWidget {
public:
    PyWidget(UIElementHandle handle, PyGUI *py_gui);

private:
    Widget *widget_{nullptr};
};

class PyWindow {
public:
    PyWindow(UIElementHandle handle, PyGUI *py_gui);

private:
    Window *window_{nullptr};
};

} // namespace vernon

#endif