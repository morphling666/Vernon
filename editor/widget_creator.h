#ifndef WIDGET_CREATOR
#define WIDGET_CREATOR

#include "reflection/reflection.h"
#include <QComboBox>
#include <QGridLayout>
#include <QLabel>
#include <QLineEdit>
#include <QSpinBox>
#include <QWidget>
#include <any>
#include <stack>

template <typename RefleableType>
void createWidget(QWidget *widget, QGridLayout *layout, int &row, int &col, RefleableType &&obj) {
    using RT = std::decay_t<RefleableType>;
    Vernon::reflection::TypeInfo<RT>::forEachMember([&](auto &field) {
        using Fld = std::decay_t<decltype(field)>;
        if constexpr (Fld::is_member_func) {
            // std::cout << "1 field name=" << field.name << ",value=" << (obj.*(field.value))() << std::endl;
            using T = std::decay_t<decltype((std::forward<RefleableType>(obj).*(field.value))())>;
            col += 1;
            row -= 1;
            if constexpr (std::is_arithmetic_v<T>) {
                QDoubleSpinBox *box = new QDoubleSpinBox(widget);
                box->setValue((obj.*(field.value))());
                box->setSizePolicy(QSizePolicy::Expanding, QSizePolicy::Expanding);
                layout->addWidget(box, row, col, 1, 1);
            } else {
                QLineEdit *text = new QLineEdit(widget);
                text->setText(QString((obj.*(field.value))()));
                text->setSizePolicy(QSizePolicy::Expanding, QSizePolicy::Expanding);
                layout->addWidget(text, row, col, 1, 3);
            }
        } else if constexpr (Fld::is_member_var) {
            using T = std::decay_t<decltype(std::forward<RefleableType>(obj).*(field.value))>;
            if constexpr (std::is_enum_v<T> || std::is_arithmetic_v<T>) {
                std::cout << "0 field name=" << field.name << ",val=" << std::forward<RefleableType>(obj).*(field.value)
                          << std::endl;
                QComboBox *box = new QComboBox(widget);
                QStringList mode;
                mode << "A"
                     << "B";
                box->addItems(mode);
                box->setSizePolicy(QSizePolicy::Expanding, QSizePolicy::Expanding);
                layout->addWidget(box, row, col, 1, 3);
            } else {
                std::cout << "2 field name=" << field.name << std::endl;
                QLabel *label = new QLabel(widget);
                label->setText(QString(field.name.data()));
                label->setSizePolicy(QSizePolicy::Expanding, QSizePolicy::Expanding);
                layout->addWidget(label, row, col);
                row++;
                createWidget(widget, layout, row, col, std::forward<RefleableType>(obj).*(field.value));
                col = 0;
            }
        }
        row += 1;
        /* if constexpr (Fld::is_member_func) {
            using T = std::decay_t<decltype((std::forward<RefleableType>(obj).*(field.value))())>;
            field.property_list.forEach([&](auto property) {
                if (property.name == "DVALUE") {
                    QDoubleSpinBox *box = new QDoubleSpinBox(widget);
                    box->setValue((obj.*(field.value))());
                    box->setSizePolicy(QSizePolicy::Expanding, QSizePolicy::Expanding);
                    layout->addWidget(box, row, col, 1, 1);
                } else if (property.name == "IDENTIFIER") {
                    QLineEdit *text = new QLineEdit(widget);
                    text->setText(QString((obj.*(field.value))()));
                    text->setSizePolicy(QSizePolicy::Expanding, QSizePolicy::Expanding);
                    layout->addWidget(text, row, col, 1, 3);
                }
            });
        } else if constexpr (Fld::is_member_var) {
            using T = std::decay_t<decltype(std::forward<RefleableType>(obj).*(field.value))>;
            if constexpr (std::is_enum_v<T> || std::is_arithmetic_v<T>) {
                field.property_list.forEach([&](auto property) {
                    if (property.name == "SELECTION OPTION") {
                        QComboBox *box = new QComboBox(widget);
                        QStringList mode;
                        mode << "A" << "B";
                        box->addItems(mode);
                        box->setSizePolicy(QSizePolicy::Expanding, QSizePolicy::Expanding);
                        layout->addWidget(box, row, col, 1, 3);
                    }
                });
            } else {
                std::cout << "2 field name=" << field.name << std::endl;
                QLabel *label = new QLabel(widget);
                label->setText(QString(field.name.data()));
                label->setSizePolicy(QSizePolicy::Expanding, QSizePolicy::Expanding);
                layout->addWidget(label, row, col);
                createWidget(widget, layout, row, col, std::forward<RefleableType>(obj).*(field.value));
            }
        }*/
    });
}

#endif
