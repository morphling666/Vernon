#ifndef VERNON_PYTHON_UI_ELEMENT_H
#define VERNON_PYTHON_UI_ELEMENT_H

#include "py_gui.h"

namespace vernon {

class PyUIElement {
public:
    void setMouseEventHandler(nanobind::callable callback);
    void setKeyboardEventHandler(nanobind::callable callback);
    void setWheelEventHandler(nanobind::callable callback);
    void addImage(const std::string &path, const Eigen::Ref<const Eigen::VectorXd> &pmin,
                  const Eigen::Ref<const Eigen::VectorXd> &pmax);
    void addColor(const Eigen::Ref<const Eigen::VectorXd> &color);
    void clearVisual();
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