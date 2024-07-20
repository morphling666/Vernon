#ifndef TREE_VIEW_H
#define TREE_VIEW_H

#include "ui_element.h"

namespace Vernon {

class TreeNode : public UIElement {
public:
    TreeNode(const std::string &name, bool open = true);
    template <typename... Args> std::shared_ptr<TreeNode> addNode(Args &&...args) {
        nodes.emplace_back(std::make_shared<TreeNode>(std::forward<Args>(args)...));
        return nodes.back();
    }
    std::string &name() { return _name; }
    void toggle() { is_open = ~is_open; }
    void begin() override;
    void clear();

protected:
    std::string _name;
    bool is_open;
    std::vector<std::shared_ptr<TreeNode>> nodes;
    ;
};

class TreeView : public UIElement {
public:
    TreeView(const std::string &name);
    std::shared_ptr<TreeNode> root() const { return root_node; }
    void begin() override;
    void clear();

protected:
    std::string _name;
    std::shared_ptr<TreeNode> root_node;
};

} // namespace Vernon

#endif