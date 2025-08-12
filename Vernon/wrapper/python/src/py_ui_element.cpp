#include "py_ui_element.h"

namespace vernon {

void PyUIElement::setMouseEventHandler(py::function callback) {
    element_->addEventHandler<MouseEvent>(
        [callback = std::move(callback)](const MouseEvent &event) { callback(event); });
}

void PyUIElement::setKeyboardEventHandler(py::function callback) {
    element_->addEventHandler<KeyboardEvent>(
        [callback = std::move(callback)](const KeyboardEvent &event) { callback(event); });
}

void PyUIElement::setWheelEventHandler(py::function callback) {
    element_->addEventHandler<WheelEvent>(
        [callback = std::move(callback)](const WheelEvent &event) { callback(event); });
}

UIElementHandle PyUIElement::handle() const { return element_->handle(); }

PyText::PyText(std::string content, PyGUI *py_gui) {
    GUI &gui = py_gui->getGUI();
    element_ = gui.buildElement<Text>(std::move(content));
}

void PyText::setContent(std::string content) { static_cast<Text *>(element_)->setContent(std::move(content)); }

PyButton::PyButton(std::string name, PyGUI *py_gui) {
    GUI &gui = py_gui->getGUI();
    element_ = gui.buildElement<Button>(std::move(name));
}

PyWidget::PyWidget(std::string name, PyGUI *py_gui) {
    GUI &gui = py_gui->getGUI();
    element_ = gui.buildElement<Widget>(std::move(name));
}

PyWindow::PyWindow(std::string name, PyGUI *py_gui) {
    GUI &gui = py_gui->getGUI();
    element_ = gui.buildElement<Window>(std::move(name));
}

} // namespace vernon