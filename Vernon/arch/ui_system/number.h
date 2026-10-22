#ifndef VERNON_UI_NUMBER_H
#define VERNON_UI_NUMBER_H

#include "ui_element.h"

namespace vernon {

template <int DIM> class NumberElement : public UIElement {
    static_assert(DIM >= 1 && DIM <= 4, "DIM should be in 1 to 4");

public:
    const std::string &label() const;
    void setLabel(std::string label);

    const Eigen::Vector<float, DIM> &value() const;
    void setValue(Eigen::Vector<float, DIM> value);

    void pushStyleSheet() override;

    /// Called with the value whenever the user edits it.
    std::function<void(const Eigen::Vector<float, DIM> &)> edit_handler;

protected:
    NumberElement(std::string label, Eigen::Vector<float, DIM> value = Eigen::Vector<float, DIM>::Zero());

    void publishEvents(bool is_update);

    std::string label_;
    Eigen::Vector<float, DIM> value_;
};

template <int DIM> class InputFloat : public NumberElement<DIM> {
    static_assert(DIM >= 1 && DIM <= 4, "DIM should be in 1 to 4");
    using BaseTy = NumberElement<DIM>;

public:
    InputFloat(std::string label, Eigen::Vector<float, DIM> value = Eigen::Vector<float, DIM>::Zero());
    bool begin() override;
};

template <int DIM> class DragFloat : public NumberElement<DIM> {
    static_assert(DIM >= 1 && DIM <= 4, "DIM should be in 1 to 4");
    using BaseTy = NumberElement<DIM>;

public:
    DragFloat(std::string label, Eigen::Vector<float, DIM> value = Eigen::Vector<float, DIM>::Zero());

    bool begin() override;
};

template <int DIM> class ColorEdit : public NumberElement<DIM> {
    static_assert(DIM >= 2 && DIM <= 4, "DIM should be in 2 to 4");
    using BaseTy = NumberElement<DIM>;

public:
    ColorEdit(std::string label, Eigen::Vector<float, DIM> value = Eigen::Vector<float, DIM>::Zero());

    bool begin() override;
};

template <int DIM> class ColorPicker : public NumberElement<DIM> {
    static_assert(DIM >= 2 && DIM <= 4, "DIM should be in 2 to 4");
    using BaseTy = NumberElement<DIM>;

public:
    ColorPicker(std::string label, Eigen::Vector<float, DIM> value = Eigen::Vector<float, DIM>::Zero());

    bool begin() override;
};

using InputFloat1 = InputFloat<1>;
using InputFloat2 = InputFloat<2>;
using InputFloat3 = InputFloat<3>;
using InputFloat4 = InputFloat<4>;

using DragFloat1 = DragFloat<1>;
using DragFloat2 = DragFloat<2>;
using DragFloat3 = DragFloat<3>;
using DragFloat4 = DragFloat<4>;

using ColorEdit2 = ColorEdit<2>;
using ColorEdit3 = ColorEdit<3>;
using ColorEdit4 = ColorEdit<4>;

using ColorPicker2 = ColorPicker<2>;
using ColorPicker3 = ColorPicker<3>;
using ColorPicker4 = ColorPicker<4>;

} // namespace vernon

extern template class vernon::NumberElement<1>;
extern template class vernon::NumberElement<2>;
extern template class vernon::NumberElement<3>;
extern template class vernon::NumberElement<4>;

extern template class vernon::InputFloat<1>;
extern template class vernon::InputFloat<2>;
extern template class vernon::InputFloat<3>;
extern template class vernon::InputFloat<4>;

extern template class vernon::DragFloat<1>;
extern template class vernon::DragFloat<2>;
extern template class vernon::DragFloat<3>;
extern template class vernon::DragFloat<4>;

extern template class vernon::ColorEdit<2>;
extern template class vernon::ColorEdit<3>;
extern template class vernon::ColorEdit<4>;

extern template class vernon::ColorPicker<2>;
extern template class vernon::ColorPicker<3>;
extern template class vernon::ColorPicker<4>;

#endif