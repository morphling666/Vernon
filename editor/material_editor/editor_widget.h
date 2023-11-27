#ifndef EDITORWIDGET_H
#define EDITORWIDGET_H

#include <QGridLayout>
#include <QGroupBox>
#include <QMenu>
#include <QRadioButton>
#include <QWidget>
#include <unordered_map>
#include <unordered_set>

#include "material_node.h"
#include "utils/graph.h"

class Connector;

enum DisplayType { DISPLAY_PICTURE, DISPLAY_COLOR };
struct DisplayRegion : public QWidget {
    DisplayRegion(DisplayType type_, Connector *owner_, QWidget *parent_ = nullptr) : QWidget(parent_) {
        owner = owner_;
        type = type_;
        load_result = false;
    }
    void setPosition(int x, int y) { setGeometry(x, y, region_width, region_height); }
    void setSize(int rwidth, int rheight) {
        region_width = rwidth;
        region_height = rheight;
    }
    void mouseDoubleClickEvent(QMouseEvent *event) override;
    void paintEvent(QPaintEvent *event) override;
    DisplayType type;
    QPixmap img_path;
    bool load_result;
    int region_width;
    int region_height;
    Connector *owner;
};

class Connector : public QWidget {
public:
    explicit Connector(const QString &tile, bool expand = false, QWidget *parent = nullptr, bool hide = false,
                       bool reverse = false);
    void registerConnectorResponseHandle(const std::string &property_name, std::any &value);
    void setPosition(int x, int y);
    void setSize(int cwidth, int cheight);
    void setHide(bool hide) { hide_name = hide; }
    void setReverse(bool reverse) { reverse_display = reverse; }

    void mousePressEvent(QMouseEvent *event) override;
    void mouseReleaseEvent(QMouseEvent *event) override;
    void mouseMoveEvent(QMouseEvent *event) override;
    void mouseDoubleClickEvent(QMouseEvent *event) override;
    bool seachHitPos(const QPoint &pos, Connector *&ret);
    QPoint mapToEditorWidget();
    ~Connector();
    std::string name;
    std::unordered_map<std::string, std::any> properties;
    std::unordered_map<std::string, std::any> property_values;
    int connector_width;
    int connector_height;

    std::unique_ptr<DisplayRegion> display_region;

protected:
    void paintEvent(QPaintEvent *event) override;
    bool is_hit;
    bool is_connected;
    bool hide_name;
    bool reverse_display;
    bool is_expand;
    std::unordered_map<std::string, std::function<void(QMouseEvent *)>> double_click_handle;
    // QString name;
    QPoint connector_pos;
    QPoint mouse_move_point;

    QPixmap hit_pic;
    QPixmap non_hit_pic;
};

class MaterialNodeWidget : public QGroupBox {
public:
    explicit MaterialNodeWidget(const QString &tile, Vernon::MaterialNode *node, QWidget *parent = nullptr);
    void initConnectorResponseHandle();
    void paintConnector();
    void addInputConnector(const std::string &cname, bool expand);
    void addOutputConnector(const std::string &cname, bool expand);

    void mousePressEvent(QMouseEvent *event) override;
    void mouseReleaseEvent(QMouseEvent *event) override;
    void mouseMoveEvent(QMouseEvent *event) override;
    void paintEvent(QPaintEvent *event) override;
    ~MaterialNodeWidget();
    std::string name;
    Vernon::MaterialNode *material_node;
    std::unordered_map<std::string, Connector *> input_connectors;
    std::unordered_map<std::string, Connector *> output_connectors;

    QPoint topleft_point;
    int height_dim;
    int width_dim;
    int input_width = 0;
    int output_width = 0;

protected:
    bool can_be_expand;
    QRect expander_region;
    bool is_expand;
    bool is_draged;
    QPoint mouse_start_point;
};

class EditorWidget : public QWidget {
public:
    explicit EditorWidget(QWidget *parent = nullptr);
    void mousePressEvent(QMouseEvent *event) override;
    void mouseReleaseEvent(QMouseEvent *event) override;
    void mouseMoveEvent(QMouseEvent *event) override;
    void wheelEvent(QWheelEvent *event) override;
    void keyPressEvent(QKeyEvent *event) override;
    void keyReleaseEvent(QKeyEvent *event) override;
    void createNode(const QString &name, const QPoint &rel_pos);
    void deleteNode(const QString &name);
    bool searchConnectorHitPos(const QPoint &pos, Connector *&ret);
    void updateConnection(Connector *src, Connector *dst);
    std::shared_ptr<Vernon::Render::Material> compile(const std::string &mat_name);
    ~EditorWidget();

    QMenu menu;
    bool is_connecting;
    QPoint mouse_start_point;
    QPoint mouse_move_point;
    std::pair<float, float> grid_size;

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
