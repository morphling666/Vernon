#include "cursor.h"
#include "imgui.h"
#include "logger/logger.h"

namespace vernon {

MouseCursor::MouseCursor(float width, float height) : UIElement() { resize(width, height); }

void MouseCursor::resize(float width, float height) {
    size_.x() = width;
    size_.y() = height;
}

void MouseCursor::loadImage(const std::string &img_path) {
    _texture.createTexture(img_path);
    utils::println("cursor texture id={}", _texture.textureId());
}

void MouseCursor::begin() {
    if (_texture.valid()) {
        ImGui::SetMouseCursor(ImGuiMouseCursor_None);
        ImVec2 pos = ImGui::GetMousePos();
        ImGui::GetForegroundDrawList()->AddImage(_texture.textureId(),
                                                 ImVec2(pos.x - size_.x() / 2, pos.y - size_.y() / 2),
                                                 ImVec2(pos.x + size_.x() / 2, pos.y + size_.y() / 2));
    }
}

MouseCursor::~MouseCursor() {}

} // namespace vernon