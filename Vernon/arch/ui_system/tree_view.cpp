#include "tree_view.h"
#include "application.h"

#include "imgui.h"

namespace vernon {

TreeNode::TreeNode(std::string name, bool open) : name_(std::move(name)), is_open_(open) {}

bool TreeNode::begin() {
    // ImGuiTreeNodeFlags flags =
    //     ImGuiTreeNodeFlags_DefaultOpen | ImGuiTreeNodeFlags_Framed | ImGuiTreeNodeFlags_SpanAvailWidth;
    ImGuiTreeNodeFlags flags = ImGuiTreeNodeFlags_DefaultOpen;
    is_open_ = ImGui::TreeNodeEx(name_.c_str(), flags);
    if (ImGui::BeginDragDropSource()) {
        ImGui::SetDragDropPayload("NODE", &handle_, sizeof(int));
        ImGui::Text("node=%d", handle_);
        ImGui::EndDragDropSource();
    }
    if (is_open_) {
        if (ImGui::IsItemClicked()) {
            emit<MouseEvent>(MouseEvent{NoModifier, LeftButton, MousePress,
                                        Eigen::Vector2f(ImGui::GetMousePos().x, ImGui::GetMousePos().y)});
        }
        if (ImGui::IsItemHovered()) {
            emit<MouseEvent>(MouseEvent{NoModifier, NoButton, MouseMove,
                                        Eigen::Vector2f(ImGui::GetMousePos().x, ImGui::GetMousePos().y)});
        }
    }
    return is_open_;
}

void TreeNode::end() { ImGui::TreePop(); }

} // namespace vernon