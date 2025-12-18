#include "cursor.h"
#include "imgui.h"
#include "logger/logger.h"

namespace vernon {

MouseCursor::MouseCursor(float width, float height) { resize(width, height); }

void MouseCursor::resize(float width, float height) {
    size_.x() = width;
    size_.y() = height;
}

void MouseCursor::loadImage(const std::string &img_path) {
    texture_.createTexture(img_path);
    utils::println("cursor texture id={}", texture_.textureId());
}

bool MouseCursor::begin() {
    if (texture_.valid()) {
        ImGui::SetMouseCursor(ImGuiMouseCursor_None);
        ImVec2 pos = ImGui::GetMousePos();
        ImGui::GetForegroundDrawList()->AddImage(texture_.textureId(),
                                                 ImVec2(pos.x - size_.x() / 2, pos.y - size_.y() / 2),
                                                 ImVec2(pos.x + size_.x() / 2, pos.y + size_.y() / 2));
    }
    return true;
}

MouseCursor::~MouseCursor() {}

} // namespace vernon