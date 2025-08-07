#include "tree_view.h"
#include "application.h"

#include "imgui.h"

namespace vernon {

TreeNode::TreeNode(const std::string &name, bool open) : UIElement(), _name(name), is_open(open) {}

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
    ImGui::SetNextItemOpen(is_open);
    is_open = ImGui::TreeNode(_name.c_str());
    if (ImGui::BeginDragDropSource()) {
        ImGui::SetDragDropPayload("NODE", &handle_, sizeof(int));
        ImGui::Text("node=%d", handle_);
        ImGui::EndDragDropSource();
    }
    if (is_open) {
        if (ImGui::IsItemClicked()) {
            emit<MouseEvent>(MouseEvent(NoModifier, LeftButton, MousePress,
                                        Eigen::Vector2f(ImGui::GetMousePos().x, ImGui::GetMousePos().y)));
        }
        if (ImGui::IsItemHovered()) {
            emit<MouseEvent>(MouseEvent(NoModifier, NoButton, MouseMove,
                                        Eigen::Vector2f(ImGui::GetMousePos().x, ImGui::GetMousePos().y)));
        }
        for (auto &node : nodes) {
            node->begin();
        }
        ImGui::TreePop();
    }
}

void TreeNode::clear() { nodes.clear(); }

TreeView::TreeView(const std::string &name) : UIElement(), _name(name), root_node(std::make_shared<TreeNode>(_name)) {}

void TreeView::begin() { root_node->begin(); }

void TreeView::clear() { root_node->clear(); }

} // namespace vernon