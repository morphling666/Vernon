#include "ui_element.h"

namespace Vernon {

UIElement::UIElement() : top_application(nullptr), _handle(-1),
    size_policy(SizePolicy::Relative), size(0, 0), global_pos(0, 0), local_pos(0, 0) {}

int UIElement::width() const { return (int)size.x(); }

int UIElement::height() const { return (int)size.y(); }

} // namespace Vernon