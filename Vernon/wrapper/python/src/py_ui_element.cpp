#include "py_ui_element.h"

namespace vernon {

PyText::PyText(UIElementHandle handle, PyGUI *py_gui) {
    GUI &gui = py_gui->getGUI();
    text_ = dynamic_cast<Text *>(gui.getElement(handle));
}

void PyText::setContent(std::string content) { text_->setContent(std::move(content)); }

PyWidget::PyWidget(UIElementHandle handle, PyGUI *py_gui) {
    GUI &gui = py_gui->getGUI();
    widget_ = dynamic_cast<Widget *>(gui.getElement(handle));
}

PyWindow::PyWindow(UIElementHandle handle, PyGUI *py_gui) {
    GUI &gui = py_gui->getGUI();
    window_ = dynamic_cast<Window *>(gui.getElement(handle));
}

} // namespace vernon