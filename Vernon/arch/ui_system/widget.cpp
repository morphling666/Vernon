#include "widget.h"
#include "application.h"
#include "imgui.h"
#include "imgui_internal.h"
#include "logger/logger.h"

namespace vernon {

Widget::Widget(std::string name) : UIElement(), name_(std::move(name)) {}

void Widget::begin() {
    ImGui::BeginChild(name_.c_str(), ImVec2(0, 0), 1);
    ImGui::Text("%s", name_.c_str());
}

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
        for (int key = ImGuiKey_NamedKey_BEGIN; key < ImGuiKey_NamedKey_END; ++key) {
            ImGuiKeyData *key_data = ImGui::GetKeyData((ImGuiKey)key);
            if (!key_data)
                continue;

            if (key_data->Down && key_data->DownDuration >= 0.0f) {
                emit<KeyboardEvent>(
                    KeyboardEvent{static_cast<KeyboardModifier>(modifiers), static_cast<Key>(key), KeyPress});
            } else if (!key_data->Down && key_data->DownDurationPrev > 0.0f) {
                emit<KeyboardEvent>(
                    KeyboardEvent{static_cast<KeyboardModifier>(modifiers), static_cast<Key>(key), KeyRelease});
            }
        }
        // mouse event
        Eigen::Vector2f global_mouse_pos(io.MousePos.x, io.MousePos.y);
        Eigen::Vector2f local_mouse_pos = global_mouse_pos - global_pos_;
        Eigen::Vector2f mouse_delta(io.MouseDelta.x, io.MouseDelta.y);
        bool has_mouse_event = false;
        // left mouse
        if (io.MouseDown[0]) {
            if (io.MouseDownDuration[0] > 0.0f) {
                if (mouse_delta.norm() > 1e-6) {
                    // utils::println("modifier={}, left mouse is move", modifiers);
                    has_mouse_event = true;
                    emit<MouseEvent>(
                        MouseEvent{static_cast<KeyboardModifier>(modifiers), LeftButton, MouseMove, local_mouse_pos});
                }
            } else {
                // utils::println("modifier={}, left mouse is press", modifiers);
                has_mouse_event = true;
                emit<MouseEvent>(
                    MouseEvent{static_cast<KeyboardModifier>(modifiers), LeftButton, MousePress, local_mouse_pos});
            }
        }
        if (io.MouseReleased[0]) {
            // utils::println("modifier={}, left mouse is release", modifiers);
            has_mouse_event = true;
            emit<MouseEvent>(
                MouseEvent{static_cast<KeyboardModifier>(modifiers), LeftButton, MouseRelease, local_mouse_pos});
        }
        // right mouse
        if (io.MouseDown[1]) {
            if (io.MouseDownDuration[1] > 0.0f) {
                if (mouse_delta.norm() > 1e-6) {
                    // utils::println("modifier={}, right mouse is move", modifiers);
                    has_mouse_event = true;
                    emit<MouseEvent>(
                        MouseEvent{static_cast<KeyboardModifier>(modifiers), RightButton, MouseMove, local_mouse_pos});
                }
            } else {
                // utils::println("modifier={}, right mouse is press", modifiers);
                has_mouse_event = true;
                emit<MouseEvent>(
                    MouseEvent{static_cast<KeyboardModifier>(modifiers), RightButton, MousePress, local_mouse_pos});
            }
        }
        if (io.MouseReleased[1]) {
            // utils::println("modifier={}, right mouse is release", modifiers);
            has_mouse_event = true;
            emit<MouseEvent>(
                MouseEvent{static_cast<KeyboardModifier>(modifiers), RightButton, MouseRelease, local_mouse_pos});
        }
        // mouse hover
        if (ImGui::IsWindowHovered() && !has_mouse_event) {
            // utils::println("modifier={}, mouse is hover", modifiers);
            emit<MouseEvent>(
                MouseEvent{static_cast<KeyboardModifier>(modifiers), NoButton, MouseMove, local_mouse_pos});
        }
        // wheel event
        float horizental = io.MouseWheelH;
        float vertical = io.MouseWheel;
        if (horizental != 0.0 || vertical != 0.0) {
            emit<WheelEvent>(WheelEvent{Eigen::Vector2f(horizental, vertical)});
        }
    }
    if (ImGui::BeginDragDropTargetCustom(
            ImRect(global_pos_.x(), global_pos_.y(), global_pos_.x() + size_.x(), global_pos_.y() + size_.y()),
            ImGui::GetID(name_.c_str()))) {
        emit<MouseDropEvent>(MouseDropEvent{});
        ImGui::EndDragDropTarget();
    }
    emit<PaintEvent>(PaintEvent{this});
}

void Widget::end() { ImGui::EndChild(); }

void Widget::addChild(UIElement *elem) {
    if (gui_) {
        gui_->buildDependency(elem->handle(), handle_);
    }
}

void Widget::closeChildren() {
    if (gui_) {
        for (auto &child : gui_->chilren(handle_))
            gui_->pushClosedElement(child->handle());
    }
    style_sheet_.visual.clear();
}

CollapsingHeader::CollapsingHeader(std::string name) : name_(std::move(name)) {}

void CollapsingHeader::addChild(UIElement *elem) {
    if (gui_) {
        gui_->buildDependency(elem->handle(), handle_);
    }
}

void CollapsingHeader::begin() { is_open_ = ImGui::CollapsingHeader(name_.c_str()); }

void CollapsingHeader::update() {
    updateElementPos();
    updateElementSize();
}

} // namespace vernon