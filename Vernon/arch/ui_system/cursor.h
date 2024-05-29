#ifndef CURSOR_H
#define CURSOR_H

#include "render/texture.h"
#include "ui_element.h"

namespace Vernon {

class MouseCursor : public UIElement {
public:
    MouseCursor(float width, float height);
    void loadImage(const std::string &img_path);
    void resize(float width, float height);
    void begin() override;
    ~MouseCursor();

protected:
    Render::Texture2D _texture;
};

} // namespace Vernon

#endif