#ifndef TEXT_H
#define TEXT_H

#include "ui_element.h"

namespace vernon {

class Text : public UIElement {
public:
    Text(const std::string &content);
    void setContent(const std::string &content) { _content = content; }
    std::string content() const { return _content; }
    void pushStyleSheet() override;
    void begin() override;

protected:
    std::string _content;
};

} // namespace vernon

#endif