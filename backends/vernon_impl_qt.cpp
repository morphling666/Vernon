#include "vernon_impl_qt.h"

void VernonWidget::mousePressEvent(QMouseEvent *event) {
    mouse_press_handler(event);
}
void VernonWidget::mouseReleaseEvent(QMouseEvent *event) {
    mouse_release_handler(event);
}

void VernonWidget::mouseMoveEvent(QMouseEvent *event) {
    mouse_move_handler(event);
}

void VernonWidget::wheelEvent(QWheelEvent *event) {
    wheel_handler(event);
}
void VernonWidget::keyPressEvent(QKeyEvent *event) {
    key_press_handler(event);
}

void VernonWidget::keyReleaseEvent(QKeyEvent *event) {
    key_release_handler(event);
}

void VernonWidget::paintEvent(QPaintEvent *event) {
    paint_handler(event);
}