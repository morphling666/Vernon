#ifndef BUTTON_H
#define BUTTON_H

#include "ui_element.h"

namespace Vernon {

class Button : public UIElement {
public:
    Button(const std::string &label);
    void pushStyleSheet() override;
    void popStyleSheet() override;
    void applyDefaultEventHandler() override;
    void begin() override;
    // relavant position and size of current button size
    void addColor(const Color &color, const Eigen::Vector2f &min_pos = Eigen::Vector2f::Zero(),
                  const Eigen::Vector2f &size_hint = Eigen::Vector2f(1, 1), int z_index = -1);
    void addImage(const std::string &img, const Eigen::Vector2f &min_pos = Eigen::Vector2f::Zero(),
                  const Eigen::Vector2f &size_hint = Eigen::Vector2f(1, 1), int z_index = -1);
    void addTexture(const Render::Texture2D &texture, const Eigen::Vector2f &min_pos = Eigen::Vector2f::Zero(),
                    const Eigen::Vector2f &size_hint = Eigen::Vector2f(1, 1), int z_index = -1);
    void addText(const std::string &text, const Eigen::Vector2f &min_pos = Eigen::Vector2f::Zero(),
                 const Eigen::Vector2f &size_hint = Eigen::Vector2f(1, 1), int z_index = -1);

protected:
    Rectangle calcImageLayerRectangle(const Rectangle &rel_rect);
    std::string _label;
    ImageLayer image_layer;
    std::unordered_map<int, Rectangle> layer_rect;
};

} // namespace Vernon

#endif