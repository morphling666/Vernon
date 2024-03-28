#ifndef TREE_VIEW_H
#define TREE_VIEW_H

#include "ui_element.h"

namespace Vernon {

class TreeNode : public UIElement {
public:
    TreeNode(const std::string &name);
    void setNodeName(const std::string &name) { _name = name; }
    void setDefaultOpen(bool open) { is_open = open; }
    void begin() override;
    void end() override;
    std::function<void()> on_click;

protected:
    std::string _name;
    bool is_open;
};

class TreeView : public UIElement {
public:
    TreeView(const std::string &name) : UIElement(), _name(name) {}
    void begin() override;
    UIElementHandle addTreeNode(UIElementHandle parent_handle, const std::string &name, bool open = true);
    std::shared_ptr<TreeNode> getTreeNode(UIElementHandle handle);
    std::function<void()> update_tree;

protected:
    std::string _name;
};

} // namespace Vernon

#endif