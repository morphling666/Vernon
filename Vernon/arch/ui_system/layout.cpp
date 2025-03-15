#include "layout.h"

namespace vernon {

VerticalLayout::VerticalLayout() : Layout(), width_level(1) {}

void VerticalLayout::addElement(UIElementHandle handle, int width_index, int width_length) {
    assert(width_index >= 0 && width_index < width_level);
    children.emplace_back(handle);
}

HorizentalLayout::HorizentalLayout() : Layout(), height_level(1) {}

void HorizentalLayout::addElement(UIElementHandle handle, int height_index, int height_length) {
    assert(height_index >= 0 && height_index < height_level);
    children.emplace_back(handle);
}

GridLayout::GridLayout() : Layout(), width_level(1), height_level(1) {}

void GridLayout::addElement(UIElementHandle handle, int width_index, int height_index, int width_length,
                            int height_length) {
    assert(width_index >= 0 && width_index < width_level);
    assert(height_index >= 0 && height_index < height_level);
    children.emplace_back(handle);
}

} // namespace vernon