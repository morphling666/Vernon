#include "tree_view.h"
#include "application.h"

#include "imgui.h"

namespace vernon {

TreeNode::TreeNode(std::string name, Flags flags) : name_(std::move(name)), flags_(flags) {
    if (!name_.size()) {
        name_ = "##";
    }
}

bool TreeNode::begin() {
    bool is_open = ImGui::TreeNodeEx(name_.c_str(), flags_);
    if (ImGui::BeginDragDropSource()) {
        ImGui::SetDragDropPayload("NODE", &handle_, sizeof(int));
        ImGui::Text("node=%d", handle_);
        ImGui::EndDragDropSource();
    }
    if (is_open) {
        if (ImGui::IsItemClicked()) {
            publish<MouseEvent>(MouseEvent{NoModifier, LeftButton, MousePress,
                                           Eigen::Vector2f(ImGui::GetMousePos().x, ImGui::GetMousePos().y)});
        }
        if (ImGui::IsItemHovered()) {
            publish<MouseEvent>(MouseEvent{NoModifier, NoButton, MouseMove,
                                           Eigen::Vector2f(ImGui::GetMousePos().x, ImGui::GetMousePos().y)});
        }
    }
    return is_open;
}

void TreeNode::end() { ImGui::TreePop(); }

} // namespace vernon