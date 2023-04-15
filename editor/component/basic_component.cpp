#include "basic_component.h"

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

} // namespace Vernon
