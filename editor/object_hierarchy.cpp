#include "object_hierarchy.h"
#include <QMouseEvent>
#include <iostream>

PrimitiveHierarchy::PrimitiveHierarchy(QWidget *parent, QMainWindow *w) : QTreeWidget(parent) {
    is_drag = false;
    top_level = w;
    selected_item = NULL;
}

void PrimitiveHierarchy::mousePressEvent(QMouseEvent *event) {
    QTreeWidget::mousePressEvent(event);
    if (event->button() == Qt::LeftButton) {
        is_drag = true;
        selected_item = itemAt(event->pos());
        std::cout << "press" << std::endl;
    }
}

void PrimitiveHierarchy::mouseReleaseEvent(QMouseEvent *event) { QTreeWidget::mouseReleaseEvent(event); }

void PrimitiveHierarchy::mouseMoveEvent(QMouseEvent *event) {
    QTreeWidget::mouseMoveEvent(event);
    if (is_drag) {
        // std::cout<<"move"<<std::endl;
    }
}
