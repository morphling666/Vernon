#include "material_editor.h"
#include <QMouseEvent>
#include <iostream>

NodesPanel::NodesPanel(QWidget *parent, QMainWindow *w) : QTreeWidget(parent) {
    is_drag = false;
    top_level = w;
    selected_item = NULL;
}

void NodesPanel::mousePressEvent(QMouseEvent *event) {
    QTreeWidget::mousePressEvent(event);
    if (event->button() == Qt::LeftButton) {
        is_drag = true;
        selected_item = itemAt(event->pos());
        std::cout << "press" << std::endl;
    }
}

void NodesPanel::mouseReleaseEvent(QMouseEvent *event) {
    QTreeWidget::mouseReleaseEvent(event);
    if (event->button() == Qt::LeftButton) {
        is_drag = false;
        MaterialEditor *main_window = dynamic_cast<MaterialEditor *>(top_level);
        std::cout << "main_window=" << main_window << std::endl;
        main_window->moveNodeToEditPanel(selected_item->text(0), event->globalPos());
        selected_item = NULL;
        std::cout << "release" << std::endl;
    }
}
void NodesPanel::mouseMoveEvent(QMouseEvent *event) {
    QTreeWidget::mouseMoveEvent(event);
    if (is_drag) {
        // std::cout<<"move"<<std::endl;
    }
}
