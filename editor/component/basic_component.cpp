#include "basic_component.h"
#include <QPainter>

namespace Vernon {

VernonWidget::VernonWidget(QWidget *parent) : QWidget(parent) {
    mouse_press_handler = [&](VernonWidget *widget, QMouseEvent *event) {};
    mouse_release_handler = [&](VernonWidget *widget, QMouseEvent *event) {};
    mouse_move_handler = [&](VernonWidget *widget, QMouseEvent *event) {};
    key_press_handler = [&](VernonWidget *widget, QKeyEvent *event) {};
    key_release_handler = [&](VernonWidget *widget, QKeyEvent *event) {};
    wheel_handler = [&](VernonWidget *widget, QWheelEvent *event) {};
    paint_handler = [&](VernonWidget *widget, QPaintEvent *event) {};
}

void VernonWidget::mousePressEvent(QMouseEvent *event) {
    QWidget::mousePressEvent(event);
    mouse_press_handler(this, event);
}

void VernonWidget::mouseReleaseEvent(QMouseEvent *event) {
    QWidget::mouseReleaseEvent(event);
    mouse_release_handler(this, event);
}

void VernonWidget::mouseMoveEvent(QMouseEvent *event) {
    QWidget::mouseMoveEvent(event);
    mouse_move_handler(this, event);
}

void VernonWidget::wheelEvent(QWheelEvent *event) {
    QWidget::wheelEvent(event);
    wheel_handler(this, event);
}

void VernonWidget::keyPressEvent(QKeyEvent *event) {
    QWidget::keyPressEvent(event);
    key_press_handler(this, event);
}

void VernonWidget::keyReleaseEvent(QKeyEvent *event) {
    QWidget::keyReleaseEvent(event);
    key_release_handler(this, event);
}

void VernonWidget::paintEvent(QPaintEvent *event) {
    QWidget::paintEvent(event);
    paint_handler(this, event);
}

VernonSpinBox::VernonSpinBox(QWidget *parent) : QSpinBox(parent) {
    mouse_press_handler = [&](VernonSpinBox *widget, QMouseEvent *event) {};
    mouse_release_handler = [&](VernonSpinBox *widget, QMouseEvent *event) {};
    mouse_move_handler = [&](VernonSpinBox *widget, QMouseEvent *event) {};
    key_press_handler = [&](VernonSpinBox *widget, QKeyEvent *event) {};
    key_release_handler = [&](VernonSpinBox *widget, QKeyEvent *event) {};
    wheel_handler = [&](VernonSpinBox *widget, QWheelEvent *event) {};
    paint_handler = [&](VernonSpinBox *widget, QPaintEvent *event) {};
}

void VernonSpinBox::mousePressEvent(QMouseEvent *event) {
    QSpinBox::mousePressEvent(event);
    mouse_press_handler(this, event);
}

void VernonSpinBox::mouseReleaseEvent(QMouseEvent *event) {
    QSpinBox::mouseReleaseEvent(event);
    mouse_release_handler(this, event);
}

void VernonSpinBox::mouseMoveEvent(QMouseEvent *event) {
    QSpinBox::mouseMoveEvent(event);
    mouse_move_handler(this, event);
}

void VernonSpinBox::wheelEvent(QWheelEvent *event) {
    QSpinBox::wheelEvent(event);
    wheel_handler(this, event);
}

void VernonSpinBox::keyPressEvent(QKeyEvent *event) {
    QSpinBox::keyPressEvent(event);
    key_press_handler(this, event);
}

void VernonSpinBox::keyReleaseEvent(QKeyEvent *event) {
    QSpinBox::keyReleaseEvent(event);
    key_release_handler(this, event);
}

void VernonSpinBox::paintEvent(QPaintEvent *event) {
    QSpinBox::paintEvent(event);
    paint_handler(this, event);
}

VernonDoubleSpinBox::VernonDoubleSpinBox(QWidget *parent) : QDoubleSpinBox(parent) {
    mouse_press_handler = [&](VernonDoubleSpinBox *widget, QMouseEvent *event) {};
    mouse_release_handler = [&](VernonDoubleSpinBox *widget, QMouseEvent *event) {};
    mouse_move_handler = [&](VernonDoubleSpinBox *widget, QMouseEvent *event) {};
    key_press_handler = [&](VernonDoubleSpinBox *widget, QKeyEvent *event) {};
    key_release_handler = [&](VernonDoubleSpinBox *widget, QKeyEvent *event) {};
    wheel_handler = [&](VernonDoubleSpinBox *widget, QWheelEvent *event) {};
    paint_handler = [&](VernonDoubleSpinBox *widget, QPaintEvent *event) {};
}

void VernonDoubleSpinBox::mousePressEvent(QMouseEvent *event) {
    QDoubleSpinBox::mousePressEvent(event);
    mouse_press_handler(this, event);
}

void VernonDoubleSpinBox::mouseReleaseEvent(QMouseEvent *event) {
    QDoubleSpinBox::mouseReleaseEvent(event);
    mouse_release_handler(this, event);
}

void VernonDoubleSpinBox::mouseMoveEvent(QMouseEvent *event) {
    QDoubleSpinBox::mouseMoveEvent(event);
    mouse_move_handler(this, event);
}

void VernonDoubleSpinBox::wheelEvent(QWheelEvent *event) {
    QDoubleSpinBox::wheelEvent(event);
    wheel_handler(this, event);
}

void VernonDoubleSpinBox::keyPressEvent(QKeyEvent *event) {
    QDoubleSpinBox::keyPressEvent(event);
    key_press_handler(this, event);
}

void VernonDoubleSpinBox::keyReleaseEvent(QKeyEvent *event) {
    QDoubleSpinBox::keyReleaseEvent(event);
    key_release_handler(this, event);
}

void VernonDoubleSpinBox::paintEvent(QPaintEvent *event) {
    QDoubleSpinBox::paintEvent(event);
    paint_handler(this, event);
}

VernonLineEdit::VernonLineEdit(QWidget *parent) : QLineEdit(parent) {
    mouse_press_handler = [&](VernonLineEdit *widget, QMouseEvent *event) {};
    mouse_release_handler = [&](VernonLineEdit *widget, QMouseEvent *event) {};
    mouse_move_handler = [&](VernonLineEdit *widget, QMouseEvent *event) {};
    key_press_handler = [&](VernonLineEdit *widget, QKeyEvent *event) {};
    key_release_handler = [&](VernonLineEdit *widget, QKeyEvent *event) {};
    wheel_handler = [&](VernonLineEdit *widget, QWheelEvent *event) {};
    paint_handler = [&](VernonLineEdit *widget, QPaintEvent *event) {};
}

void VernonLineEdit::mousePressEvent(QMouseEvent *event) {
    QLineEdit::mousePressEvent(event);
    mouse_press_handler(this, event);
}

void VernonLineEdit::mouseReleaseEvent(QMouseEvent *event) {
    QLineEdit::mouseReleaseEvent(event);
    mouse_release_handler(this, event);
}

void VernonLineEdit::mouseMoveEvent(QMouseEvent *event) {
    QLineEdit::mouseMoveEvent(event);
    mouse_move_handler(this, event);
}

void VernonLineEdit::wheelEvent(QWheelEvent *event) {
    QWidget::wheelEvent(event);
    wheel_handler(this, event);
}

void VernonLineEdit::keyPressEvent(QKeyEvent *event) {
    QLineEdit::keyPressEvent(event);
    key_press_handler(this, event);
}

void VernonLineEdit::keyReleaseEvent(QKeyEvent *event) {
    QLineEdit::keyReleaseEvent(event);
    key_release_handler(this, event);
}

void VernonLineEdit::paintEvent(QPaintEvent *event) {
    QLineEdit::paintEvent(event);
    paint_handler(this, event);
}

VernonComboBox::VernonComboBox(QWidget *parent) : QComboBox(parent) {
    mouse_press_handler = [&](VernonComboBox *widget, QMouseEvent *event) {};
    mouse_release_handler = [&](VernonComboBox *widget, QMouseEvent *event) {};
    mouse_move_handler = [&](VernonComboBox *widget, QMouseEvent *event) {};
    key_press_handler = [&](VernonComboBox *widget, QKeyEvent *event) {};
    key_release_handler = [&](VernonComboBox *widget, QKeyEvent *event) {};
    wheel_handler = [&](VernonComboBox *widget, QWheelEvent *event) {};
    paint_handler = [&](VernonComboBox *widget, QPaintEvent *event) {};
}

void VernonComboBox::mousePressEvent(QMouseEvent *event) {
    QComboBox::mousePressEvent(event);
    mouse_press_handler(this, event);
}

void VernonComboBox::mouseReleaseEvent(QMouseEvent *event) {
    QComboBox::mouseReleaseEvent(event);
    mouse_release_handler(this, event);
}

void VernonComboBox::mouseMoveEvent(QMouseEvent *event) {
    QComboBox::mouseMoveEvent(event);
    mouse_move_handler(this, event);
}

void VernonComboBox::wheelEvent(QWheelEvent *event) {
    QComboBox::wheelEvent(event);
    wheel_handler(this, event);
}

void VernonComboBox::keyPressEvent(QKeyEvent *event) {
    QComboBox::keyPressEvent(event);
    key_press_handler(this, event);
}

void VernonComboBox::keyReleaseEvent(QKeyEvent *event) {
    QComboBox::keyReleaseEvent(event);
    key_release_handler(this, event);
}

void VernonComboBox::paintEvent(QPaintEvent *event) {
    QComboBox::paintEvent(event);
    paint_handler(this, event);
}

VernonCheckBox::VernonCheckBox(QWidget *parent) : QCheckBox(parent) {
    mouse_press_handler = [&](VernonCheckBox *widget, QMouseEvent *event) {};
    mouse_release_handler = [&](VernonCheckBox *widget, QMouseEvent *event) {};
    mouse_move_handler = [&](VernonCheckBox *widget, QMouseEvent *event) {};
    key_press_handler = [&](VernonCheckBox *widget, QKeyEvent *event) {};
    key_release_handler = [&](VernonCheckBox *widget, QKeyEvent *event) {};
    wheel_handler = [&](VernonCheckBox *widget, QWheelEvent *event) {};
    paint_handler = [&](VernonCheckBox *widget, QPaintEvent *event) {};
}

void VernonCheckBox::mousePressEvent(QMouseEvent *event) {
    QCheckBox::mousePressEvent(event);
    mouse_press_handler(this, event);
}

void VernonCheckBox::mouseReleaseEvent(QMouseEvent *event) {
    QCheckBox::mouseReleaseEvent(event);
    mouse_release_handler(this, event);
}

void VernonCheckBox::mouseMoveEvent(QMouseEvent *event) {
    QCheckBox::mouseMoveEvent(event);
    mouse_move_handler(this, event);
}

void VernonCheckBox::wheelEvent(QWheelEvent *event) {
    QCheckBox::wheelEvent(event);
    wheel_handler(this, event);
}

void VernonCheckBox::keyPressEvent(QKeyEvent *event) {
    QCheckBox::keyPressEvent(event);
    key_press_handler(this, event);
}

void VernonCheckBox::keyReleaseEvent(QKeyEvent *event) {
    QCheckBox::keyReleaseEvent(event);
    key_release_handler(this, event);
}

void VernonCheckBox::paintEvent(QPaintEvent *event) {
    QCheckBox::paintEvent(event);
    paint_handler(this, event);
}

VernonSlider::VernonSlider(QWidget *parent) : QSlider(parent) {
    mouse_press_handler = [&](VernonSlider *widget, QMouseEvent *event) {};
    mouse_release_handler = [&](VernonSlider *widget, QMouseEvent *event) {};
    mouse_move_handler = [&](VernonSlider *widget, QMouseEvent *event) {};
    key_press_handler = [&](VernonSlider *widget, QKeyEvent *event) {};
    key_release_handler = [&](VernonSlider *widget, QKeyEvent *event) {};
    wheel_handler = [&](VernonSlider *widget, QWheelEvent *event) {};
    paint_handler = [&](VernonSlider *widget, QPaintEvent *event) {};
    value_changed_handler = [&](int val) {};
    connect(this, &VernonSlider::valueChanged, this, &VernonSlider::valueChangedHandler);
}

void VernonSlider::valueChangedHandler() { value_changed_handler(value()); }

void VernonSlider::mousePressEvent(QMouseEvent *event) {
    QSlider::mousePressEvent(event);
    mouse_press_handler(this, event);
}

void VernonSlider::mouseReleaseEvent(QMouseEvent *event) {
    QSlider::mouseReleaseEvent(event);
    mouse_release_handler(this, event);
}

void VernonSlider::mouseMoveEvent(QMouseEvent *event) {
    QSlider::mouseMoveEvent(event);
    mouse_move_handler(this, event);
}

void VernonSlider::wheelEvent(QWheelEvent *event) {
    QSlider::wheelEvent(event);
    wheel_handler(this, event);
}

void VernonSlider::keyPressEvent(QKeyEvent *event) {
    QSlider::keyPressEvent(event);
    key_press_handler(this, event);
}

void VernonSlider::keyReleaseEvent(QKeyEvent *event) {
    QSlider::keyReleaseEvent(event);
    key_release_handler(this, event);
}

void VernonSlider::paintEvent(QPaintEvent *event) {
    QSlider::paintEvent(event);
    paint_handler(this, event);
}

VernonLocker::VernonLocker(QWidget *parent) : QLabel(parent), expand(true) {}

VernonLocker::VernonLocker(const std::string &label, QWidget *parent) : QLabel(parent), expand(true) {
    setText(QString(label.c_str()));
}

void VernonLocker::addItem(QWidget *widget) { items.emplace_back(widget); }

void VernonLocker::mousePressEvent(QMouseEvent *event) {
    if (expand) {
        for (auto &item : items) {
            item->setVisible(false);
        }
    } else {
        for (auto &item : items) {
            item->setVisible(true);
        }
    }
    expand = !expand;
    repaint();
}

void VernonLocker::paintEvent(QPaintEvent *event) {
    QLabel::paintEvent(event);
    int w = width();
    int h = height();
    std::cout << "locker paint h=" << h << ",w=" << w << std::endl;
    QPainter painter(this);
    int w_margin = std::max(1, static_cast<int>(w * 0.02));
    int h_margin = std::max(1, static_cast<int>(h * 0.1));
    QBrush brush(QColor(255, 217, 187));
    painter.setBrush(brush);
    QRect display_rec(0, 0, w, h);
    painter.drawRect(display_rec);
    QBrush triangle_brush(QColor(0, 0, 0));
    painter.setBrush(triangle_brush);
    QPoint vertex[3];
    if (!expand) {
        vertex[0] = QPoint(w - w_margin, h - 3 * h_margin);
        vertex[1] = QPoint(w - 2 * w_margin, 3 * h_margin);
        vertex[2] = QPoint(w - 3 * w_margin, h - 3 * h_margin);
    } else {
        vertex[0] = QPoint(w - w_margin, 3 * h_margin);
        vertex[1] = QPoint(w - 2 * w_margin, h - 3 * h_margin);
        vertex[2] = QPoint(w - 3 * w_margin, 3 * h_margin);
    }
    painter.drawPolygon(vertex, 3);
    painter.setPen(QColor(0, 0, 0));
    QRect text_rec(w_margin, h_margin, w - 2 * w_margin, h - 2 * h_margin);
    painter.drawText(text_rec, text());
}

} // namespace Vernon
