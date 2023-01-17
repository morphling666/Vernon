#ifndef NODES_PANEL
#define NODES_PANEL

#include <QMainWindow>
#include <QTreeWidget>

class NodesPanel : public QTreeWidget {
public:
    explicit NodesPanel(QWidget *parent = nullptr, QMainWindow *w = nullptr);
    void mousePressEvent(QMouseEvent *event) override;
    void mouseReleaseEvent(QMouseEvent *event) override;
    void mouseMoveEvent(QMouseEvent *event) override;

protected:
    bool is_drag;
    QTreeWidgetItem *selected_item;
    QMainWindow *top_level;
};

#endif
