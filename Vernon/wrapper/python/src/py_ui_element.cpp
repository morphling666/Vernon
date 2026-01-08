#include "py_ui_element.h"
#include "arch/ui_system/style_sheet.h"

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

void PyUIElement::addImage(const std::string &path, const Eigen::Ref<const Eigen::VectorXd> &pmin,
                           const Eigen::Ref<const Eigen::VectorXd> &pmax) {
    VisualEffect &visual = element_->visual();
    Rectangle rect(pmin.cast<f32>(), pmax.cast<f32>());
    visual.addImage(Uri{path}, rect);
}

void PyUIElement::addColor(const Eigen::Ref<const Eigen::VectorXd> &color) {
    VisualEffect &visual = element_->visual();
    Color4 color4(0, 0, 0, 255);
    for (i32 i = 0; i < color.size(); ++i) {
        color4(i) = static_cast<int>(color(i) * 255);
    }
    visual.addColor(color4);
}

void PyUIElement::clearVisual() {
    VisualEffect &visual = element_->visual();
    visual.clear();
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
    auto *win = gui.buildElement<Window>(std::move(name));
    win->hideTabBar();
    element_ = win;
}

} // namespace vernon