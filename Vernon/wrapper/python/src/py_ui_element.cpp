#include "py_ui_element.h"

namespace vernon {

PyText::PyText(std::string content, PyGUI *py_gui) {
    GUI &gui = py_gui->getGUI();
    text_ = gui.buildElement<Text>(std::move(content));
}

void PyText::setContent(std::string content) { text_->setContent(std::move(content)); }

UIElementHandle PyText::handle() const { return text_->handle(); }

PyButton::PyButton(std::string name, PyGUI *py_gui) {
    GUI &gui = py_gui->getGUI();
    button_ = gui.buildElement<Button>(std::move(name));
}

UIElementHandle PyButton::handle() const { return button_->handle(); }

PyWidget::PyWidget(std::string name, PyGUI *py_gui) {
    GUI &gui = py_gui->getGUI();
    widget_ = gui.buildElement<Widget>(std::move(name));
}

UIElementHandle PyWidget::handle() const { return widget_->handle(); }

PyWindow::PyWindow(std::string name, PyGUI *py_gui) {
    GUI &gui = py_gui->getGUI();
    window_ = gui.buildElement<Window>(std::move(name));
}

UIElementHandle PyWindow::handle() const { return window_->handle(); }

} // namespace vernon