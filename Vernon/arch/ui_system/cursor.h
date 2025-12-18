#ifndef CURSOR_H
#define CURSOR_H

#include "render/texture.h"
#include "ui_element.h"

namespace vernon {

class MouseCursor : public UIElement {
public:
    MouseCursor(float width, float height);
    void loadImage(const std::string &img_path);
    void resize(float width, float height);
    bool begin() override;
    ~MouseCursor();

private:
    render::Texture2D texture_;
};

} // namespace vernon

#endif