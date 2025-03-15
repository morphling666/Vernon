#include "widget.h"
#include "application.h"
#include "imgui.h"
#include "imgui_internal.h"
#include "logger/logger.h"

namespace vernon {

Widget::Widget(const std::string &name) : UIElement(), _name(name) {}

void Widget::begin() { ImGui::BeginChild(_name.c_str(), ImVec2(0, 0), 1); }

void Widget::update() {
    updateElementPos();
    updateElementSize();
    ImGuiIO &io = ImGui::GetIO();
    // event-driven handler
    if (ImGui::IsWindowFocused()) {
        // modifiers set
        uint32_t modifiers = NoModifier;
        modifiers |= io.KeyCtrl ? ControlModifier : NoModifier;
        modifiers |= io.KeyShift ? ShiftModifier : NoModifier;
        modifiers |= io.KeyAlt ? AltModifier : NoModifier;
        modifiers |= io.KeySuper ? SuperModifier : NoModifier;
        // keyboard press release
        for (int i = ImGuiKey_Tab; i < ImGuiKey_GamepadStart; i++) {
            if (io.KeysDown[i] && io.KeysData[i].DownDuration >= 0.0f) {
                emit<KeyboardEvent>(
                    KeyboardEvent(static_cast<KeyboardModifier>(modifiers), static_cast<Key>(i), KeyPress));
                // utils::println("modifier={}, key {} is pressed", modifiers, i);
            } else if (!io.KeysDown[i] && io.KeysData[i].DownDurationPrev > 0.0f) {
                // utils::println("modifier={}, key {} is release", modifiers, i);
                emit<KeyboardEvent>(
                    KeyboardEvent(static_cast<KeyboardModifier>(modifiers), static_cast<Key>(i), KeyRelease));
            }
        }
        // mouse event
        Eigen::Vector2f global_mouse_pos(io.MousePos.x, io.MousePos.y);
        Eigen::Vector2f local_mouse_pos = global_mouse_pos - global_pos;
        Eigen::Vector2f mouse_delta(io.MouseDelta.x, io.MouseDelta.y);
        bool has_mouse_event = false;
        // left mouse
        if (io.MouseDown[0]) {
            if (io.MouseDownDuration[0] > 0.0f) {
                if (mouse_delta.norm() > 1e-6) {
                    // utils::println("modifier={}, left mouse is move", modifiers);
                    has_mouse_event = true;
                    emit<MouseEvent>(
                        MouseEvent(static_cast<KeyboardModifier>(modifiers), LeftButton, MouseMove, local_mouse_pos));
                }
            } else {
                // utils::println("modifier={}, left mouse is press", modifiers);
                has_mouse_event = true;
                emit<MouseEvent>(
                    MouseEvent(static_cast<KeyboardModifier>(modifiers), LeftButton, MousePress, local_mouse_pos));
            }
        }
        if (io.MouseReleased[0]) {
            // utils::println("modifier={}, left mouse is release", modifiers);
            has_mouse_event = true;
            emit<MouseEvent>(
                MouseEvent(static_cast<KeyboardModifier>(modifiers), LeftButton, MouseRelease, local_mouse_pos));
        }
        // right mouse
        if (io.MouseDown[1]) {
            if (io.MouseDownDuration[1] > 0.0f) {
                if (mouse_delta.norm() > 1e-6) {
                    // utils::println("modifier={}, right mouse is move", modifiers);
                    has_mouse_event = true;
                    emit<MouseEvent>(
                        MouseEvent(static_cast<KeyboardModifier>(modifiers), RightButton, MouseMove, local_mouse_pos));
                }
            } else {
                // utils::println("modifier={}, right mouse is press", modifiers);
                has_mouse_event = true;
                emit<MouseEvent>(
                    MouseEvent(static_cast<KeyboardModifier>(modifiers), RightButton, MousePress, local_mouse_pos));
            }
        }
        if (io.MouseReleased[1]) {
            // utils::println("modifier={}, right mouse is release", modifiers);
            has_mouse_event = true;
            emit<MouseEvent>(
                MouseEvent(static_cast<KeyboardModifier>(modifiers), RightButton, MouseRelease, local_mouse_pos));
        }
        // mouse hover
        if (ImGui::IsWindowHovered() && !has_mouse_event) {
            // utils::println("modifier={}, mouse is hover", modifiers);
            emit<MouseEvent>(
                MouseEvent(static_cast<KeyboardModifier>(modifiers), NoButton, MouseMove, local_mouse_pos));
        }
        // wheel event
        float horizental = io.MouseWheelH;
        float vertical = io.MouseWheel;
        if (horizental != 0.0 || vertical != 0.0) {
            emit<WheelEvent>(WheelEvent(Eigen::Vector2f(horizental, vertical)));
        }
    }
    if (ImGui::BeginDragDropTargetCustom(
            ImRect(global_pos.x(), global_pos.y(), global_pos.x() + _size.x(), global_pos.y() + _size.y()),
            ImGui::GetID(_name.c_str()))) {
        emit<MouseDropEvent>(MouseDropEvent{});
        ImGui::EndDragDropTarget();
    }
    emit<PaintEvent>(PaintEvent{this});
}

void Widget::end() { ImGui::EndChild(); }

UIElementHandle Widget::buildChildElement(const std::shared_ptr<UIElement> &element) {
    return top_application->buildElement(element, _handle);
}

void Widget::closeChildren() {
    if (top_application) {
        for (auto &child : top_application->chilren(_handle))
            top_application->push_closed_element(child->handle());
    }
    style_sheet.visual.clear();
}

} // namespace vernon