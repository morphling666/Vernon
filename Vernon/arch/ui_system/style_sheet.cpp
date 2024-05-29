#include "imgui.h"
#include "imgui_internal.h"
#include "logger/logger.h"
#include "ui_element.h"

namespace Vernon {

template <typename T> ImVec2 EigenVector2ToImVec2(const Eigen::Vector2<T> &v) { return ImVec2(v.x(), v.y()); }

template <typename T> Eigen::Vector2<T> ImVec2ToEigenVector2(const ImVec2 &v) { return Eigen::Vector2<T>(v.x, v.y); }

ImU32 Color4ToImU32(const Color4 &color) { return IM_COL32(color.x(), color.y(), color.z(), color.w()); }

int VisualEffect::addImage(const Image &image, const Rectangle &rect, int z_index) {
    Render::Texture2D texture;
    if (std::holds_alternative<Render::Texture2D>(image)) {
        assert(std::get<Render::Texture2D>(image).valid());
        texture = std::get<Render::Texture2D>(image);
    } else if (std::holds_alternative<Uri>(image)) {
        assert(!texture.valid());
        texture.createTexture(std::get<Uri>(image).path, GL_RGBA, GL_UNSIGNED_BYTE);
    } else {
        Utils::println("unkonw image");
        return -1;
    }
    return addVisualEffectLayer(texture, rect, z_index);
}

int VisualEffect::addText(const PlainText &text, const Rectangle &rect, int z_index) {
    return addVisualEffectLayer(text, rect, z_index);
}

int VisualEffect::addVisualCallback(VisualEffectCallback callback, int z_index) {
    return addVisualEffectLayer(callback, Rectangle(), z_index);
}

void VisualEffect::paint(const Painter &painter) {
    for (auto &depth : layer_depth) {
        int index = depth.layer_id;
        if (enabled_layer[index]) {
            if (std::holds_alternative<Color4>(layers[index].visual)) {
                painter.fillRectColor(layers[index].region, std::get<Color4>(layers[index].visual));
            } else if (std::holds_alternative<MultiColor>(layers[index].visual)) {
                painter.fillRectMultiColor(layers[index].region, std::get<MultiColor>(layers[index].visual));
            } else if (std::holds_alternative<Render::Texture2D>(layers[index].visual)) {
                painter.fillRectImage(layers[index].region, std::get<Render::Texture2D>(layers[index].visual));
            } else if (std::holds_alternative<PlainText>(layers[index].visual)) {
                painter.fillRectText(layers[index].region, std::get<PlainText>(layers[index].visual).content);
            } else if (std::holds_alternative<VisualEffectCallback>(layers[index].visual)) {
                std::get<VisualEffectCallback>(layers[index].visual)(painter);
            }
        }
    }
}

void VisualEffect::mask(int layer_id) { enabled_layer[layer_id] = false; }

void VisualEffect::unmask(int layer_id) { enabled_layer[layer_id] = false; }

void VisualEffect::clear() {
    layers.clear();
    layer_depth.clear();
}

Painter::Painter() : _element(nullptr) {}

Painter::Painter(UIElement *elem) : _element(elem) {}

Rectangle Painter::calcGlobalRectSize(const Rectangle &rect) const {
    if (!_element)
        return rect;
    const Eigen::Vector2f &global_pos = _element->globalPosition();
    const Eigen::Vector2f &size = _element->size();
    Rectangle ui_rect(global_pos, global_pos + size, rect.rounding);
    Eigen::Vector2f rel_size = rect.aabb.maxVertex() - rect.aabb.minVertex();
    switch (_element->styleSheet().size_policy) {
    case SizePolicy::Relative: {
        Eigen::Vector2f min_vertex = global_pos + rect.aabb.minVertex().cwiseProduct(size);
        Eigen::Vector2f max_vertex = min_vertex + rel_size.cwiseProduct(size);
        ui_rect.aabb.buildBox(min_vertex, max_vertex);
        break;
    }
    case SizePolicy::Fixed: {
        Eigen::Vector2f min_vertex = global_pos + rect.aabb.minVertex();
        Eigen::Vector2f max_vertex = min_vertex + rel_size;
        ui_rect.aabb.buildBox(min_vertex, max_vertex);
        break;
    }
    case SizePolicy::Expand: {
        Eigen::Vector2f min_vertex = global_pos;
        Eigen::Vector2f max_vertex = min_vertex + size;
        ui_rect.aabb.buildBox(min_vertex, max_vertex);
        break;
    }
    default:
        break;
    }
    return ui_rect;
}

void Painter::fillRectColor(const Rectangle &rect, const Color4 &color) const {
    Rectangle global_rect = calcGlobalRectSize(rect);
    ImGui::GetWindowDrawList()->AddRectFilled(
        EigenVector2ToImVec2(global_rect.aabb.minVertex()), EigenVector2ToImVec2(global_rect.aabb.maxVertex()),
        IM_COL32(color.x(), color.y(), color.z(), color.w()), global_rect.rounding);
}

void Painter::fillRectMultiColor(const Rectangle &rect, const MultiColor &multicolor) const {
    Rectangle global_rect = calcGlobalRectSize(rect);
    ImGui::GetWindowDrawList()->AddRectFilledMultiColor(
        EigenVector2ToImVec2(global_rect.aabb.minVertex()), EigenVector2ToImVec2(global_rect.aabb.maxVertex()),
        Color4ToImU32(multicolor.up_left), Color4ToImU32(multicolor.up_right), Color4ToImU32(multicolor.bot_right),
        Color4ToImU32(multicolor.bot_left));
}

void Painter::fillRectImage(const Rectangle &rect, const Render::Texture2D &image) const {
    assert(image.valid());
    Rectangle global_rect = calcGlobalRectSize(rect);
    ImGui::GetWindowDrawList()->AddImage(reinterpret_cast<ImTextureID>(image.textureId()),
                                         EigenVector2ToImVec2(global_rect.aabb.minVertex()),
                                         EigenVector2ToImVec2(global_rect.aabb.maxVertex()));
    // ImGui::GetWindowDrawList()->AddImageRounded(reinterpret_cast<ImTextureID>(image.textureId()),
    //             EigenVector2ToImVec2(global_rect.aabb.minVertex()),
    //             EigenVector2ToImVec2(global_rect.aabb.maxVertex()), ImVec2(0, 0), ImVec2(1, 1), IM_COL32(0, 0, 0, 0),
    //             global_rect.rounding);
}

void Painter::fillRectTexture(const Rectangle &rect, GLuint texture_id) const {
    Rectangle global_rect = calcGlobalRectSize(rect);
    ImGui::GetWindowDrawList()->AddImage(reinterpret_cast<ImTextureID>(texture_id),
                                         EigenVector2ToImVec2(global_rect.aabb.minVertex()),
                                         EigenVector2ToImVec2(global_rect.aabb.maxVertex()));
}

void Painter::fillRectText(const Rectangle &rect, const std::string &text) const {
    Rectangle global_rect = calcGlobalRectSize(rect);
    ImVec2 size = ImGui::CalcTextSize(text.c_str(), nullptr, true);
    ImGui::RenderTextClipped(EigenVector2ToImVec2(global_rect.aabb.minVertex()),
                             EigenVector2ToImVec2(global_rect.aabb.maxVertex()), text.c_str(), nullptr, &size);
}

} // namespace Vernon