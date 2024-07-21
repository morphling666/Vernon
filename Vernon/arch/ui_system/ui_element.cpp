#include "application.h"
#include "imgui.h"
#include "logger/logger.h"

namespace Vernon {

void MouseDragEvent::sendPayload(const std::string &name, void *data, size_t size) const {
    ImGui::SetDragDropPayload(name.c_str(), data, size);
}

void *MouseDropEvent::recievePayload(const std::string &name) const {
    if (const ImGuiPayload *payload = ImGui::AcceptDragDropPayload(name.c_str())) {
        return payload->Data;
    }
    return nullptr;
}

UIElement::UIElement() : top_application(nullptr), _handle(-1), _size(0, 0), global_pos(0, 0), local_pos(0, 0) {
    addEventHandler<PaintEvent>([this](const PaintEvent &event) { style_sheet.visual.paint(Painter(event.element)); });
}

int UIElement::width() const { return (int)_size.x(); }

int UIElement::height() const { return (int)_size.y(); }

void UIElement::pushStyleSheet() {
    UIElement *pelem = top_application->parent(_handle);
    local_pos.x() = ImGui::GetCursorPos().x;
    local_pos.y() = ImGui::GetCursorPos().y;
    switch (style_sheet.size_policy) {
    case SizePolicy::Relative:
        // position and size should be 0~1 which represents percentage of parent window
        if (style_sheet.position.has_value()) {
            local_pos = style_sheet.position.value().cwiseProduct(pelem->size());
            global_pos = pelem->globalPosition() + local_pos;
        }
        if (style_sheet.size.has_value()) {
            _size = style_sheet.size.value().cwiseProduct(pelem->size());
        }
        break;
    case SizePolicy::Fixed:
        // position and size should be true width and height
        if (style_sheet.position.has_value()) {
            local_pos = style_sheet.position.value();
            global_pos = pelem->globalPosition() + local_pos;
        }
        if (style_sheet.size.has_value()) {
            _size = style_sheet.size.value();
        }
        break;
    case SizePolicy::Expand:
        local_pos.setZero();
        global_pos = pelem->globalPosition();
        _size = pelem->size();
    default:
        break;
    }
}

void UIElement::updateElementPos() {
    global_pos.x() = ImGui::GetItemRectMin().x;
    global_pos.y() = ImGui::GetItemRectMin().y;
    if (top_application) {
        if (UIElement *pelem = top_application->parent(_handle)) {
            local_pos = global_pos - pelem->globalPosition();
            return;
        }
    }
    local_pos = global_pos;
}

void UIElement::updateElementSize() {
    Eigen::Vector2f old_size = _size;
    _size.x() = ImGui::GetItemRectSize().x;
    _size.y() = ImGui::GetItemRectSize().y;
    if ((old_size - _size).norm() > 1e-2) {
        emit<ResizeEvent>(ResizeEvent{old_size, _size});
    }
}

void UIElement::addMouseEventHandler(std::function<void(const MouseEvent &)> handler) {
    addEventHandler<MouseEvent>(handler);
}

void UIElement::addKeyboardEventHandler(std::function<void(const KeyboardEvent &)> handler) {
    addEventHandler<KeyboardEvent>(handler);
}

void UIElement::addWheelEventHandler(std::function<void(const WheelEvent &)> handler) {
    addEventHandler<WheelEvent>(handler);
}

void UIElement::close() {
    if (top_application) {
        top_application->push_closed_element(_handle);
    }
    style_sheet.visual.clear();
}

UIElement::~UIElement() { Utils::println("element dtor: {}", _handle); }

UIElementLibraray::UIElementLibraray() {
    registerUIElement<Window>("Window");
    registerUIElement<Button>("Button");
}

} // namespace Vernon