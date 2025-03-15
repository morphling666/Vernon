#ifndef LAYOUT_H
#define LAYOUT_H

#include "ui_element.h"

namespace vernon {

class Layout : public UIElement {
public:
    Layout() : UIElement() {}

protected:
    std::vector<UIElementHandle> children;
};

class VerticalLayout : public Layout {
public:
    VerticalLayout();
    int &widthLevel() { return width_level; }
    void addElement(UIElementHandle handle, int width_index, int width_length);

protected:
    int width_level;
};

class HorizentalLayout : public Layout {
public:
    HorizentalLayout();
    int &heightLevel() { return height_level; }
    void addElement(UIElementHandle handle, int height_index, int height_length);

protected:
    int height_level;
};

class GridLayout : public Layout {
public:
    GridLayout();
    int &widthLevel() { return width_level; }
    int &heightLevel() { return height_level; }
    void addElement(UIElementHandle handle, int width_index, int height_index, int width_length, int height_length);

protected:
    int width_level;
    int height_level;
};

} // namespace vernon

#endif