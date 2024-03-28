#include "tree_view.h"
#include "application.h"

#include "imgui.h"

namespace Vernon {

TreeNode::TreeNode(const std::string &name) : UIElement(), _name(name), is_open(false) {}

void tree_node_draw(const char *label) {
    ImVec2 pmin = ImGui::GetItemRectMin();
    ImVec2 psize = ImGui::GetItemRectSize();
    ImGui::SameLine();
    ImVec2 cursorPos = ImGui::GetCursorScreenPos();
    // ImGui::TextUnformatted(label);
    // ImGui::SetCursorScreenPos(cursorPos);
    ImGui::GetWindowDrawList()->AddImage((void *)1, ImVec2(cursorPos.x, cursorPos.y),
                                         ImVec2(cursorPos.x + psize.y, cursorPos.y + psize.y));
    ImGui::SameLine();
    ImGui::SetCursorScreenPos(ImVec2(cursorPos.x + psize.y * 1.2, cursorPos.y));
    ImGui::TextUnformatted("aa");
}
void TreeNode::begin() {
    UIElement *element = top_application->parent(_handle);
    if (dynamic_cast<TreeNode *>(element)) {
        TreeNode *node = dynamic_cast<TreeNode *>(element);
        if (node->is_open) {
            ImGui::SetNextItemOpen(is_open);
            is_open = ImGui::TreeNode(_name.c_str());
            // if (ImGui::BeginDragDropSource()) {
            //     ImGui::SetDragDropPayload("NODE", &node->handle(), sizeof(int));
            //     ImGui::EndDragDropSource();
            // }
            tree_node_draw(_name.c_str());
            if (ImGui::IsItemClicked() && on_click) {
                on_click();
            }
        } else {
            is_open = false;
        }
    } else {
        ImGui::SetNextItemOpen(is_open);
        _name = "##" + _name;
        is_open = ImGui::TreeNode(_name.c_str());
        if (ImGui::BeginDragDropSource()) {
            ImGui::SetDragDropPayload("NODE", &_handle, sizeof(int));
            ImGui::Text("node=%d", _handle);
            ImGui::EndDragDropSource();
        }
        tree_node_draw(_name.c_str());
        if (ImGui::IsItemClicked() && on_click) {
            on_click();
        }
    }
}

void TreeNode::end() {
    UIElement *element = top_application->parent(_handle);
    if (dynamic_cast<TreeNode *>(element)) {
        TreeNode *node = dynamic_cast<TreeNode *>(element);
        if (node->is_open) {
            if (is_open)
                ImGui::TreePop();
        }
    } else {
        if (is_open)
            ImGui::TreePop();
    }
}

void TreeView::begin() {
    if (update_tree)
        update_tree();
}

UIElementHandle TreeView::addTreeNode(UIElementHandle parent_handle, const std::string &name, bool open) {
    UIElementHandle hd = top_application->buildElement(std::make_shared<TreeNode>(name), parent_handle);
    top_application->getElement<TreeNode>(hd)->setDefaultOpen(open);
    return hd; // _app->buildWindow<TreeNode>(parent_handle, name);
}

std::shared_ptr<TreeNode> TreeView::getTreeNode(UIElementHandle handle) {
    return top_application->getElement<TreeNode>(handle);
}

} // namespace Vernon