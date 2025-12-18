#ifndef TREE_VIEW_H
#define TREE_VIEW_H

#include "ui_element.h"

namespace vernon {

class TreeNode : public UIElement {
public:
    TreeNode(std::string name, bool open = true);

    const std::string &name() const { return name_; }
    bool begin() override;
    void end() override;

private:
    std::string name_;
    bool is_open_;
};

} // namespace vernon

#endif