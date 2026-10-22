#include "number.h"
#include "imgui.h"

namespace vernon {

template <int DIM>
NumberElement<DIM>::NumberElement(std::string label, Eigen::Vector<float, DIM> value)
    : UIElement(), label_(std::move(label)), value_(std::move(value)) {}

template <int DIM> const std::string &NumberElement<DIM>::label() const { return label_; }

template <int DIM> void NumberElement<DIM>::setLabel(std::string label) { label_ = std::move(label); }

template <int DIM> const Eigen::Vector<float, DIM> &NumberElement<DIM>::value() const { return value_; }

template <int DIM> void NumberElement<DIM>::setValue(Eigen::Vector<float, DIM> value) { value_ = std::move(value); }

template <int DIM> void NumberElement<DIM>::pushStyleSheet() {
    UIElement::pushStyleSheet();
    ImGui::SetCursorPos(ImVec2(local_pos_.x(), local_pos_.y()));
}

template <int DIM> void NumberElement<DIM>::publishEvents(bool is_update) {
    // emit events
    if (ImGui::IsItemActivated()) {
        // begin
    }

    if (is_update && edit_handler) {
        edit_handler(value_);
    }

    if (ImGui::IsItemDeactivatedAfterEdit()) {
        // commit for undo
    }
}

template <int DIM>
InputFloat<DIM>::InputFloat(std::string label, Eigen::Vector<float, DIM> value)
    : NumberElement<DIM>(std::move(label), std::move(value)) {}

template <int DIM> bool InputFloat<DIM>::begin() {
    bool is_update = false;
    if constexpr (DIM == 1) {
        is_update = ImGui::InputFloat(BaseTy::label_.c_str(), BaseTy::value_.data());
    } else if constexpr (DIM == 2) {
        is_update = ImGui::InputFloat2(BaseTy::label_.c_str(), BaseTy::value_.data());
    } else if constexpr (DIM == 3) {
        is_update = ImGui::InputFloat3(BaseTy::label_.c_str(), BaseTy::value_.data());
    } else if constexpr (DIM == 4) {
        is_update = ImGui::InputFloat4(BaseTy::label_.c_str(), BaseTy::value_.data());
    }
    // emit events
    BaseTy::publishEvents(is_update);
    return true;
}

template <int DIM>
DragFloat<DIM>::DragFloat(std::string label, Eigen::Vector<float, DIM> value)
    : NumberElement<DIM>(std::move(label), std::move(value)) {}

template <int DIM> bool DragFloat<DIM>::begin() {
    bool is_update = false;
    if constexpr (DIM == 1) {
        is_update = ImGui::DragFloat(BaseTy::label_.c_str(), BaseTy::value_.data());
    } else if constexpr (DIM == 2) {
        is_update = ImGui::DragFloat2(BaseTy::label_.c_str(), BaseTy::value_.data());
    } else if constexpr (DIM == 3) {
        is_update = ImGui::DragFloat3(BaseTy::label_.c_str(), BaseTy::value_.data());
    } else if constexpr (DIM == 4) {
        is_update = ImGui::DragFloat4(BaseTy::label_.c_str(), BaseTy::value_.data());
    }
    BaseTy::publishEvents(is_update);
    return true;
}

template <int DIM>
ColorEdit<DIM>::ColorEdit(std::string label, Eigen::Vector<float, DIM> value)
    : NumberElement<DIM>(std::move(label), std::move(value)) {}

template <int DIM> bool ColorEdit<DIM>::begin() {
    bool is_update = false;
    if constexpr (DIM == 2) {
        Eigen::Vector3f ext_color(0, 0, 0);
        ext_color.segment<2>(0) = BaseTy::value_;
        is_update = ImGui::ColorEdit3(BaseTy::label_.c_str(), ext_color.data());
    } else if constexpr (DIM == 3) {
        is_update = ImGui::ColorEdit3(BaseTy::label_.c_str(), BaseTy::value_.data());
    } else if constexpr (DIM == 4) {
        is_update = ImGui::ColorEdit4(BaseTy::label_.c_str(), BaseTy::value_.data());
    }
    BaseTy::publishEvents(is_update);
    return true;
}

template <int DIM>
ColorPicker<DIM>::ColorPicker(std::string label, Eigen::Vector<float, DIM> value)
    : NumberElement<DIM>(std::move(label), std::move(value)) {}

template <int DIM> bool ColorPicker<DIM>::begin() {
    bool is_update = false;
    if constexpr (DIM == 2) {
        Eigen::Vector3f ext_color(0, 0, 0);
        ext_color.segment<2>(0) = BaseTy::value_;
        is_update = ImGui::ColorPicker3(BaseTy::label_.c_str(), ext_color.data());
    } else if constexpr (DIM == 3) {
        is_update = ImGui::ColorPicker3(BaseTy::label_.c_str(), BaseTy::value_.data());
    } else if constexpr (DIM == 4) {
        is_update = ImGui::ColorPicker4(BaseTy::label_.c_str(), BaseTy::value_.data());
    }
    BaseTy::publishEvents(is_update);
    return true;
}

} // namespace vernon

template class vernon::NumberElement<1>;
template class vernon::NumberElement<2>;
template class vernon::NumberElement<3>;
template class vernon::NumberElement<4>;

template class vernon::InputFloat<1>;
template class vernon::InputFloat<2>;
template class vernon::InputFloat<3>;
template class vernon::InputFloat<4>;

template class vernon::DragFloat<1>;
template class vernon::DragFloat<2>;
template class vernon::DragFloat<3>;
template class vernon::DragFloat<4>;

template class vernon::ColorEdit<2>;
template class vernon::ColorEdit<3>;
template class vernon::ColorEdit<4>;

template class vernon::ColorPicker<2>;
template class vernon::ColorPicker<3>;
template class vernon::ColorPicker<4>;