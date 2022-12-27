#ifndef EDITORWIDGET_H
#define EDITORWIDGET_H

#include <QWidget>
#include <QMenu>
#include <unordered_map>
#include <unordered_set>
#include <QGroupBox>
#include <QGridLayout>
#include <QRadioButton>

#include "render/material/material_node.h"
#include "utils/graph.h"

class Connector: public QWidget {
public:
    explicit Connector(const QString &tile, QWidget *parent = nullptr, bool hide = false, bool reverse = false);
    void mousePressEvent(QMouseEvent *event) override;
    void mouseReleaseEvent(QMouseEvent *event) override;
    void mouseMoveEvent(QMouseEvent *event) override;
    bool seachHitPos(const QPoint &pos, Connector *&ret);
    QPoint mapToEditorWidget();
    ~Connector();
    std::string name;
protected:
    void paintEvent(QPaintEvent *event) override;
    bool is_hit;
    bool is_connected;
    bool hide_name;
    bool reverse_display;
    //QString name;
    QPoint connector_pos;
    QPoint mouse_move_point;
};

class MaterialNodeWidget: public QGroupBox {
public:
    explicit MaterialNodeWidget(const QString &tile, Vernon::MaterialNode *node, QWidget *parent = nullptr);
    void mousePressEvent(QMouseEvent *event) override;
    void mouseReleaseEvent(QMouseEvent *event) override;
    void mouseMoveEvent(QMouseEvent *event) override;
    ~MaterialNodeWidget();
    std::string name;
    Vernon::MaterialNode *material_node;
    std::unordered_map<std::string, Connector *> input_connectors;
    std::unordered_map<std::string, Connector *> output_connectors;
    QPoint topleft_point;
protected:
    bool is_draged;
    QPoint mouse_start_point;
};

class EditorWidget: public QWidget
{
public:
    explicit EditorWidget(QWidget *parent = nullptr);
    void mousePressEvent(QMouseEvent *event) override;
    void mouseReleaseEvent(QMouseEvent *event) override;
    void mouseMoveEvent(QMouseEvent *event) override;
    void wheelEvent(QWheelEvent *event) override;
    void keyPressEvent(QKeyEvent *event) override;
    void keyReleaseEvent(QKeyEvent *event) override;
    void createNode(const QString &name, const QPoint &rel_pos);
    bool searchConnectorHitPos(const QPoint &pos, Connector *&ret);
    void updateConnection(Connector *src, Connector *dst);
    std::string compile();
    ~EditorWidget();

    QMenu menu;
    bool is_connecting;
    QPoint mouse_start_point;
    QPoint mouse_move_point;
protected:
    int allocateNodeID();
    void paintEvent(QPaintEvent *event) override;
    QPointF press_pos;
    std::unordered_map<std::string, int> name_to_index;
    std::unordered_map<int, MaterialNodeWidget *> nodes;
    std::unordered_set<int> nodes_index;
    Vernon::Graph material_graph;
    bool is_moving;
    QPoint scale_factor;
//    QPoint mouse_start_point;
//    QPoint mouse_move_point;
//    std::list<std::pair<QPoint, QPoint>> lines;
};

#endif // EDITORWIDGET_H
