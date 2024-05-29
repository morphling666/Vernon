#include "cursor.h"
#include "imgui.h"
#include "logger/logger.h"

namespace Vernon {

MouseCursor::MouseCursor(float width, float height) : UIElement() { resize(width, height); }

void MouseCursor::resize(float width, float height) {
    _size.x() = width;
    _size.y() = height;
}

void MouseCursor::loadImage(const std::string &img_path) {
    _texture.createTexture(img_path, GL_RGBA, GL_UNSIGNED_BYTE);
    Utils::println("cursor texture id={}", _texture.textureId());
}

void MouseCursor::begin() {
    if (_texture.valid()) {
        ImGui::SetMouseCursor(ImGuiMouseCursor_None);
        ImVec2 pos = ImGui::GetMousePos();
        ImGui::GetForegroundDrawList()->AddImage(reinterpret_cast<ImTextureID>(_texture.textureId()),
                                                 ImVec2(pos.x - _size.x() / 2, pos.y - _size.y() / 2),
                                                 ImVec2(pos.x + _size.x() / 2, pos.y + _size.y() / 2));
    }
}

MouseCursor::~MouseCursor() {}

} // namespace Vernon