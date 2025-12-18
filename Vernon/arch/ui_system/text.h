#ifndef TEXT_H
#define TEXT_H

#include "ui_element.h"

namespace vernon {

class Text : public UIElement {
public:
    Text(std::string content);
    void setContent(std::string content) { content_ = std::move(content); }
    const std::string &content() const { return content_; }
    void pushStyleSheet() override;
    bool begin() override;

private:
    std::string content_;
};

class InputText : public UIElement {
public:
    InputText(std::string label = "");
    void pushStyleSheet() override;
    bool begin() override;

private:
    std::string label_;
};

} // namespace vernon

#endif