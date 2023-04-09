#ifndef WIDGET_CREATOR
#define WIDGET_CREATOR

#include "reflection/reflection.h"
#include <QSpinBox>
#include <QWidget>

template <typename RefleableType>
void createWidget(QWidget *widget, RefleableType &&obj, std::vector<QWidget *> &boxes) {
    using RT = std::decay_t<RefleableType>;
    Vernon::reflection::TypeInfo<RT>::forEachMember(obj, [&](auto &field) {
        using Fld = std::decay_t<decltype(field)>;
        if constexpr (Fld::is_member_func) {
            std::cout << "1 field name=" << field.name << ",value=" << (obj.*(field.value))() << std::endl;
            QSpinBox *box = new QSpinBox(widget);
            box->setValue(0);
            boxes.emplace_back(box);
            //            field.property_list.forEach([&](auto property) {
            //                std::cout<<"field name="<<property.name<<",value="<<property.value<<std::endl;
            //                if (property.name == "") {
            //                    QSpinBox *box = new QSpinBox(widget);
            //                } else if (property.name == "s") {
            //                    QDoubleSpinBox *box = new QDoubleSpinBox(widget);
            //                } else if (property.name == "k") {
            //                    QWidget *sub_widget = new QWidget(widget);
            //                }
            //            });
        } else if constexpr (Fld::is_member_var) {
            using T = std::decay_t<decltype(std::forward<RefleableType>(obj).*(field.value))>;
            if constexpr (std::is_enum_v<T> || std::is_arithmetic_v<T>) {
                std::cout << "0 field name=" << field.name << ",val=" << std::forward<RefleableType>(obj).*(field.value)
                          << std::endl;
                QSpinBox *box = new QSpinBox(widget);
                box->setValue(std::forward<RefleableType>(obj).*(field.value));
                boxes.emplace_back(box);
                //                field.property_list.forEach([&](auto property) {
                //                    std::cout<<"field name="<<property.name<<",value="<<property.value<<std::endl;
                //                    if (property.name == "") {
                //                        QSpinBox *box = new QSpinBox(widget);
                //                    } else if (property.name == "s") {
                //                        QDoubleSpinBox *box = new QDoubleSpinBox(widget);
                //                    } else if (property.name == "k") {
                //                        QWidget *sub_widget = new QWidget(widget);
                //                    }
                //                });
            } else {
                std::cout << "2 field name=" << field.name << std::endl;
                createWidget(widget, std::forward<RefleableType>(obj).*(field.value), boxes);
            }
        }
    });
}

#endif
