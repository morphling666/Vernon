#include "widget.h"
#include "application.h"
#include "imgui.h"

namespace Vernon {

Widget::Widget(const std::string &name) : UIElement(), _name(name) {}

void Widget::begin() { ImGui::BeginChild(_name.c_str(), ImVec2(0, 0), 1); }

void Widget::end() { ImGui::EndChild(); }

UIElementHandle Widget::buildChildElement(const std::shared_ptr<UIElement> &element) {
    return top_application->buildElement(element, _handle);
}

} // namespace Vernon