#ifndef VERNON_PYTHON_UI_ELEMENT_H
#define VERNON_PYTHON_UI_ELEMENT_H

#include "py_gui.h"

namespace vernon {

class PyText {
public:
    PyText(std::string content, PyGUI *py_gui);
    void setContent(std::string content);
    UIElementHandle handle() const;

private:
    Text *text_{nullptr};
};

class PyButton {
public:
    PyButton(std::string name, PyGUI *py_gui);
    UIElementHandle handle() const;

private:
    Button *button_{nullptr};
};

class PyWidget {
public:
    PyWidget(std::string name, PyGUI *py_gui);
    UIElementHandle handle() const;

private:
    Widget *widget_{nullptr};
};

class PyWindow {
public:
    PyWindow(std::string name, PyGUI *py_gui);
    UIElementHandle handle() const;

private:
    Window *window_{nullptr};
};

} // namespace vernon

#endif