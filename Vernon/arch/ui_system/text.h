#ifndef TEXT_H
#define TEXT_H

#include "ui_element.h"

namespace vernon {

class Text : public UIElement {
public:
    Text(const std::string &content);
    void setContent(std::string content) { _content = std::move(content); }
    const std::string &content() const { return _content; }
    void pushStyleSheet() override;
    void begin() override;

protected:
    std::string _content;
};

class InputText : public UIElement {
public:
    InputText(std::string label = "");
    void pushStyleSheet() override;
    void begin() override;

private:
    std::string label_;
};

} // namespace vernon

#endif