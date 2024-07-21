#ifndef OBJECT_HIERARCHY
#define OBJECT_HIERARCHY

#include <QMainWindow>
#include <QTreeWidget>

class PrimitiveHierarchy : public QTreeWidget {
public:
    explicit PrimitiveHierarchy(QWidget *parent = nullptr, QMainWindow *w = nullptr);
    void mousePressEvent(QMouseEvent *event) override;
    void mouseReleaseEvent(QMouseEvent *event) override;
    void mouseMoveEvent(QMouseEvent *event) override;

protected:
    bool is_drag;
    QTreeWidgetItem *selected_item;
    QMainWindow *top_level;
};

#endif
