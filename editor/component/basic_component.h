#ifndef BASIC_COMPONENT_H
#define BASIC_COMPONENT_H

#include "reflection/reflection.h"
#include <QCheckBox>
#include <QComboBox>
#include <QDoubleSpinBox>
#include <QGridLayout>
#include <QGroupBox>
#include <QLabel>
#include <QLineEdit>
#include <QPushButton>
#include <QSlider>
#include <QSpinBox>
#include <QStringList>
#include <QToolButton>
#include <QWidget>
#include <eigen3/Eigen/Eigen>
#include <functional>
#include <iostream>
#include <vector>

namespace Vernon {

enum VernonWidgetType {
    Vernon_Widget,
    Vernon_SpinBox,
    Vernon_DoubleSpinBox,
    Vernon_LineEdit,
    Vernon_ComboBox,
    Vernon_CheckBox,
    Vernon_HorizontalSlider,
    Vernon_VerticalSlider
};

class VernonWidget : public QWidget {
public:
    VernonWidget(QWidget *parent = nullptr);
    std::function<void(VernonWidget *, QMouseEvent *)> mouse_press_handler;
    std::function<void(VernonWidget *, QMouseEvent *)> mouse_release_handler;
    std::function<void(VernonWidget *, QMouseEvent *)> mouse_move_handler;
    std::function<void(VernonWidget *, QKeyEvent *)> key_press_handler;
    std::function<void(VernonWidget *, QKeyEvent *)> key_release_handler;
    std::function<void(VernonWidget *, QWheelEvent *)> wheel_handler;
    std::function<void(VernonWidget *, QPaintEvent *)> paint_handler;

protected:
    void mousePressEvent(QMouseEvent *event) override;
    void mouseReleaseEvent(QMouseEvent *event) override;
    void mouseMoveEvent(QMouseEvent *event) override;
    void wheelEvent(QWheelEvent *event) override;
    void keyPressEvent(QKeyEvent *event) override;
    void keyReleaseEvent(QKeyEvent *event) override;
    void paintEvent(QPaintEvent *event) override;
};

class VernonSpinBox : public QSpinBox {
public:
    VernonSpinBox(QWidget *parent = nullptr);
    std::function<void(VernonSpinBox *, QMouseEvent *)> mouse_press_handler;
    std::function<void(VernonSpinBox *, QMouseEvent *)> mouse_release_handler;
    std::function<void(VernonSpinBox *, QMouseEvent *)> mouse_move_handler;
    std::function<void(VernonSpinBox *, QKeyEvent *)> key_press_handler;
    std::function<void(VernonSpinBox *, QKeyEvent *)> key_release_handler;
    std::function<void(VernonSpinBox *, QWheelEvent *)> wheel_handler;
    std::function<void(VernonSpinBox *, QPaintEvent *)> paint_handler;

protected:
    void mousePressEvent(QMouseEvent *event) override;
    void mouseReleaseEvent(QMouseEvent *event) override;
    void mouseMoveEvent(QMouseEvent *event) override;
    void wheelEvent(QWheelEvent *event) override;
    void keyPressEvent(QKeyEvent *event) override;
    void keyReleaseEvent(QKeyEvent *event) override;
    void paintEvent(QPaintEvent *event) override;
};

class VernonDoubleSpinBox : public QDoubleSpinBox {
public:
    VernonDoubleSpinBox(QWidget *parent = nullptr);
    std::function<void(VernonDoubleSpinBox *, QMouseEvent *)> mouse_press_handler;
    std::function<void(VernonDoubleSpinBox *, QMouseEvent *)> mouse_release_handler;
    std::function<void(VernonDoubleSpinBox *, QMouseEvent *)> mouse_move_handler;
    std::function<void(VernonDoubleSpinBox *, QKeyEvent *)> key_press_handler;
    std::function<void(VernonDoubleSpinBox *, QKeyEvent *)> key_release_handler;
    std::function<void(VernonDoubleSpinBox *, QWheelEvent *)> wheel_handler;
    std::function<void(VernonDoubleSpinBox *, QPaintEvent *)> paint_handler;

protected:
    void mousePressEvent(QMouseEvent *event) override;
    void mouseReleaseEvent(QMouseEvent *event) override;
    void mouseMoveEvent(QMouseEvent *event) override;
    void wheelEvent(QWheelEvent *event) override;
    void keyPressEvent(QKeyEvent *event) override;
    void keyReleaseEvent(QKeyEvent *event) override;
    void paintEvent(QPaintEvent *event) override;
};

class VernonLineEdit : public QLineEdit {
public:
    VernonLineEdit(QWidget *parent = nullptr);
    std::function<void(VernonLineEdit *, QMouseEvent *)> mouse_press_handler;
    std::function<void(VernonLineEdit *, QMouseEvent *)> mouse_release_handler;
    std::function<void(VernonLineEdit *, QMouseEvent *)> mouse_move_handler;
    std::function<void(VernonLineEdit *, QKeyEvent *)> key_press_handler;
    std::function<void(VernonLineEdit *, QKeyEvent *)> key_release_handler;
    std::function<void(VernonLineEdit *, QWheelEvent *)> wheel_handler;
    std::function<void(VernonLineEdit *, QPaintEvent *)> paint_handler;

protected:
    void mousePressEvent(QMouseEvent *event) override;
    void mouseReleaseEvent(QMouseEvent *event) override;
    void mouseMoveEvent(QMouseEvent *event) override;
    void wheelEvent(QWheelEvent *event) override;
    void keyPressEvent(QKeyEvent *event) override;
    void keyReleaseEvent(QKeyEvent *event) override;
    void paintEvent(QPaintEvent *event) override;
};

class VernonComboBox : public QComboBox {
public:
    VernonComboBox(QWidget *parent = nullptr);
    std::function<void(VernonComboBox *, QMouseEvent *)> mouse_press_handler;
    std::function<void(VernonComboBox *, QMouseEvent *)> mouse_release_handler;
    std::function<void(VernonComboBox *, QMouseEvent *)> mouse_move_handler;
    std::function<void(VernonComboBox *, QKeyEvent *)> key_press_handler;
    std::function<void(VernonComboBox *, QKeyEvent *)> key_release_handler;
    std::function<void(VernonComboBox *, QWheelEvent *)> wheel_handler;
    std::function<void(VernonComboBox *, QPaintEvent *)> paint_handler;

protected:
    void mousePressEvent(QMouseEvent *event) override;
    void mouseReleaseEvent(QMouseEvent *event) override;
    void mouseMoveEvent(QMouseEvent *event) override;
    void wheelEvent(QWheelEvent *event) override;
    void keyPressEvent(QKeyEvent *event) override;
    void keyReleaseEvent(QKeyEvent *event) override;
    void paintEvent(QPaintEvent *event) override;
};

class VernonCheckBox : public QCheckBox {
public:
    VernonCheckBox(QWidget *parent = nullptr);
    std::function<void(VernonCheckBox *, QMouseEvent *)> mouse_press_handler;
    std::function<void(VernonCheckBox *, QMouseEvent *)> mouse_release_handler;
    std::function<void(VernonCheckBox *, QMouseEvent *)> mouse_move_handler;
    std::function<void(VernonCheckBox *, QKeyEvent *)> key_press_handler;
    std::function<void(VernonCheckBox *, QKeyEvent *)> key_release_handler;
    std::function<void(VernonCheckBox *, QWheelEvent *)> wheel_handler;
    std::function<void(VernonCheckBox *, QPaintEvent *)> paint_handler;

protected:
    void mousePressEvent(QMouseEvent *event) override;
    void mouseReleaseEvent(QMouseEvent *event) override;
    void mouseMoveEvent(QMouseEvent *event) override;
    void wheelEvent(QWheelEvent *event) override;
    void keyPressEvent(QKeyEvent *event) override;
    void keyReleaseEvent(QKeyEvent *event) override;
    void paintEvent(QPaintEvent *event) override;
};

class VernonSlider : public QSlider {
public:
    VernonSlider(QWidget *parent = nullptr);
    std::function<void(VernonSlider *, QMouseEvent *)> mouse_press_handler;
    std::function<void(VernonSlider *, QMouseEvent *)> mouse_release_handler;
    std::function<void(VernonSlider *, QMouseEvent *)> mouse_move_handler;
    std::function<void(VernonSlider *, QKeyEvent *)> key_press_handler;
    std::function<void(VernonSlider *, QKeyEvent *)> key_release_handler;
    std::function<void(VernonSlider *, QWheelEvent *)> wheel_handler;
    std::function<void(VernonSlider *, QPaintEvent *)> paint_handler;
    std::function<void(int)> value_changed_handler;
public slots:
    void valueChangedHandler();

protected:
    void mousePressEvent(QMouseEvent *event) override;
    void mouseReleaseEvent(QMouseEvent *event) override;
    void mouseMoveEvent(QMouseEvent *event) override;
    void wheelEvent(QWheelEvent *event) override;
    void keyPressEvent(QKeyEvent *event) override;
    void keyReleaseEvent(QKeyEvent *event) override;
    void paintEvent(QPaintEvent *event) override;
};

class VernonLocker : public QLabel {
public:
    VernonLocker(QWidget *parent = nullptr);
    VernonLocker(const std::string &label, QWidget *parent = nullptr);
    void addItem(QWidget *widget);

protected:
    void mousePressEvent(QMouseEvent *event) override;
    void paintEvent(QPaintEvent *event) override;
    std::vector<QWidget *> items;
    bool expand;
};

inline QLabel *createLabel(QWidget *parent, std::string_view &&name) {
    QLabel *label = new QLabel(parent);
    label->setText(QString(std::forward<std::string_view>(name).data()));
    label->setAlignment(Qt::AlignRight | Qt::AlignVCenter);
    label->setSizePolicy(QSizePolicy::Expanding, QSizePolicy::Expanding);
    return label;
}

template <typename ObjType>
void createWidgets(QWidget *parent, std::string_view &&vname, ObjType &&obj,
                   std::vector<std::pair<VernonWidgetType, QWidget *>> &widgets) {
    using T = std::decay_t<ObjType>;
    if (reflection::TypeInfo<T>::hasProperty(std::forward<std::string_view>(vname), "Text")) {
        int max_len = 0;
        reflection::TypeInfo<T>::getProperty(std::forward<std::string_view>(vname), "Text", max_len);
        VernonLineEdit *edit = new VernonLineEdit(parent);
        edit->setSizePolicy(QSizePolicy::Expanding, QSizePolicy::Expanding);
        widgets.emplace_back(std::pair<VernonWidgetType, QWidget *>{Vernon_LineEdit, edit});
    }
    if (reflection::TypeInfo<T>::hasProperty(std::forward<std::string_view>(vname), "Selection Option")) {
        reflection::ElemList<const char *> list{""};
        reflection::TypeInfo<T>::getProperty(std::forward<std::string_view>(vname), "Selection Option", list);
        VernonComboBox *box = new VernonComboBox(parent);
        std::cout << "list size=" << list.size << std::endl;
        box->setSizePolicy(QSizePolicy::Expanding, QSizePolicy::Expanding);
        widgets.emplace_back(std::pair<VernonWidgetType, QWidget *>{Vernon_ComboBox, box});
    }
    if (reflection::TypeInfo<T>::hasProperty(std::forward<std::string_view>(vname), "Check Box")) {
        bool status = false;
        reflection::TypeInfo<T>::getProperty(std::forward<std::string_view>(vname), "Check Box", status);
        std::cout << "status=" << status << std::endl;
        VernonCheckBox *box = new VernonCheckBox(parent);
        box->setChecked(status);
        box->setSizePolicy(QSizePolicy::Expanding, QSizePolicy::Expanding);
        widgets.emplace_back(std::pair<VernonWidgetType, QWidget *>{Vernon_CheckBox, box});
    }
    if (reflection::TypeInfo<T>::hasProperty(std::forward<std::string_view>(vname), "Horizontal Slider")) {
        Range value_range;
        reflection::TypeInfo<T>::getProperty(std::forward<std::string_view>(vname), "Horizontal Slider", value_range);
        std::cout << "slider=" << value_range.left << ", " << value_range.right << std::endl;
        VernonSlider *box = new VernonSlider(parent);
        box->setOrientation(Qt::Horizontal);
        box->setRange(value_range.left, value_range.right);
        box->setSizePolicy(QSizePolicy::Expanding, QSizePolicy::Expanding);
        widgets.emplace_back(std::pair<VernonWidgetType, QWidget *>{Vernon_HorizontalSlider, box});
    }
    if (reflection::TypeInfo<T>::hasProperty(std::forward<std::string_view>(vname), "Vectorf")) {
        int len = 0;
        reflection::TypeInfo<T>::getProperty(std::forward<std::string_view>(vname), "Vectorf", len);
        std::cout << "vec len=" << len << std::endl;
        for (int i = 0; i < len; ++i) {
            VernonDoubleSpinBox *box = new VernonDoubleSpinBox(parent);
            box->setSizePolicy(QSizePolicy::Expanding, QSizePolicy::Expanding);
            widgets.emplace_back(std::pair<VernonWidgetType, QWidget *>{Vernon_DoubleSpinBox, box});
        }
    }
}

} // namespace Vernon
#endif
