#include "editor_widget.h"
#include <QPainter>
#include <QPen>
#include <QBrush>
#include <QMouseEvent>
#include <QWheelEvent>
#include <QPixmap>
#include <iostream>
#include "render/material/material.h"
using namespace Vernon;

Connector::Connector(const QString &tile, QWidget *parent, bool hide, bool reverse)
    : QWidget(parent), hide_name(hide), reverse_display(reverse) {
    is_hit = false;
    is_connected = false;
    name = tile.toStdString();
    connector_pos = QPoint(height() * 0.5, height() * 0.5);
    if (reverse)
        connector_pos = QPoint(width() - height() * 0.5, height() * 0.5);
}

QPoint Connector::mapToEditorWidget() {
    MaterialNodeWidget *node_widget = dynamic_cast<MaterialNodeWidget *>(parent());
    return node_widget->mapToParent(mapToParent(connector_pos));
}

void Connector::mousePressEvent(QMouseEvent *event) {
    if (event->button() == Qt::LeftButton) {
        QPoint top_left = geometry().topLeft();
        int w = geometry().width();
        int h = geometry().height();
        QPoint cursor_pos = event->pos();
        //QPoint dist = cursor_pos - top_left;
        QPoint dist = cursor_pos;
        std::cout<<"name: "<<name<<" is pressed" << std::endl;
        if (dist.x() >= 0 && dist.x() <= w && dist.y() >= 0 && dist.y() <= h) {
            std::cout<<"hit"<<std::endl;
            is_hit = true;
            MaterialNodeWidget *node_widget = dynamic_cast<MaterialNodeWidget *>(parent());
            EditorWidget *widget = dynamic_cast<EditorWidget *>(node_widget->parent());
            widget->is_connecting = true;
            widget->mouse_start_point = node_widget->mapToParent(mapToParent(connector_pos));
            std::cout << "press point x="<<widget->mouse_start_point.x()<<",y="<<widget->mouse_start_point.y()<<std::endl;
        }
    }
    update();
}

void Connector::mouseReleaseEvent(QMouseEvent *event) {
    if (event->button() == Qt::LeftButton) {
        is_hit = false;
        std::cout<<"name: "<<name<<" is released" << std::endl;
        MaterialNodeWidget *node_widget = dynamic_cast<MaterialNodeWidget *>(parent());
        EditorWidget *widget = dynamic_cast<EditorWidget *>(node_widget->parent());
        Connector *ret_connector = NULL;
        is_connected = widget->searchConnectorHitPos(node_widget->mapToParent(mapToParent(event->pos())), ret_connector);
        if (is_connected) {
            widget->updateConnection(this, ret_connector);
            widget->is_connecting = false;
        }
        widget->update();
    }
}

void Connector::mouseMoveEvent(QMouseEvent *event) {
    //std::cout<<"name: "<<name.toStdString()<<" is moving" << std::endl;
    if (is_hit) {
        MaterialNodeWidget *node_widget = dynamic_cast<MaterialNodeWidget *>(parent());
        EditorWidget *widget = dynamic_cast<EditorWidget *>(node_widget->parent());
        widget->mouse_move_point = node_widget->mapToParent(mapToParent(event->pos()));
        widget->update();
    }
}

void Connector::paintEvent(QPaintEvent *event) {
    QPainter painter(this);

    painter.setPen(QColor(255, 255, 255));
    QPixmap hit_pic("./theme/dark/rc/radio_unchecked.png");
    QPixmap non_hit_pic("./theme/dark/rc/radio_checked_disabled.png");
    QRect pic_rec(0, 0, height() * 0.9, height() * 0.9);
    QRect text_rec(height() * 1.1, 0, width() - height() * 1.1, height() * 0.9);
    if (reverse_display) {
        pic_rec = QRect(width() - height(), 0, height() * 0.9, height() * 0.9);
        text_rec = QRect(0, 0, width() - height() * 1.1, height() * 0.9);
    }
    if (!hide_name) {
        painter.drawText(text_rec, QString(name.c_str()));
    }
    if (is_hit || is_connected)
        painter.drawPixmap(pic_rec, non_hit_pic);
    else
        painter.drawPixmap(pic_rec, hit_pic);
}

bool Connector::seachHitPos(const QPoint &pos, Connector *&ret) {
    MaterialNodeWidget *node_widget = dynamic_cast<MaterialNodeWidget *>(parent());
    QPoint local_pos = mapFromParent(node_widget->mapFromParent(pos));
    int w = geometry().width();
    int h = geometry().height();
    if (local_pos.x() >= 0 && local_pos.x() <= w && local_pos.y() >= 0 && local_pos.y() <= h) {
        ret = this;
        std::cout<<"find connection"<<std::endl;
        return true;
    } else
        return false;
}

Connector::~Connector() {

}

MaterialNodeWidget::MaterialNodeWidget(const QString &tile, MaterialNode *node, QWidget *parent)
    : QGroupBox(tile, parent), name(tile.toStdString()) {
    is_draged = false;
    material_node = node;
}

void MaterialNodeWidget::mousePressEvent(QMouseEvent *event) {
    if (event->button() == Qt::LeftButton) {
        is_draged = true;
        topleft_point = this->geometry().topLeft();
        mouse_start_point = event->globalPos();
    }
}

void MaterialNodeWidget::mouseReleaseEvent(QMouseEvent *event) {
    if (event->button() == Qt::LeftButton)
        is_draged = false;
    EditorWidget *widget = dynamic_cast<EditorWidget *>(parent());
    widget->update();
}

void MaterialNodeWidget::mouseMoveEvent(QMouseEvent *event) {
    if (is_draged) {
        QPoint dist = event->globalPos() - mouse_start_point;
        this->move(topleft_point + dist);
    }
    EditorWidget *widget = dynamic_cast<EditorWidget *>(parent());
    widget->update();
}

MaterialNodeWidget::~MaterialNodeWidget() {

}

EditorWidget::EditorWidget(QWidget *parent) {
    is_connecting = false;
}

void EditorWidget::paintEvent(QPaintEvent *event) {
    if (is_connecting) {
        QPoint pos = mouse_move_point;
        QPainter painter(this);
        QPen pen(QBrush(QColor(128, 128, 128)), 5);
        painter.setPen(pen);
        painter.drawLine(mouse_start_point.x(), mouse_start_point.y(), pos.x(), pos.y());
    }
    QPainter painter(this);
    QPen pen(QBrush(QColor(128, 128, 128)), 5);
    painter.setPen(pen);
    for (auto &node: nodes) {
        int id = node.first;
        for (auto &connection: node.second->material_node->outputs_connection) {
            std::cout << "start draw" <<std::endl;
            QPoint src = node.second->output_connectors[connection.first]->mapToEditorWidget();
            for (auto &target_node: connection.second) {
                int dst_id = target_node.first;
                for (auto &target_connector: target_node.second) {
                    QPoint dst = nodes[dst_id]->input_connectors[target_connector]->mapToEditorWidget();
                    painter.drawLine(src, dst);
                }
            }
        }
    }
    int width_size = 100;
    int height_size = 100;
    for (int i = 0; i <= height_size; ++i) {
        if (i % 10 == 0) {
            painter.setPen(QColor(8, 8, 8));
        } else {
            painter.setPen(QColor(64, 64, 64));
        }
        QLine line(0.0, i * float(height()) / 100, width(), i * float(height()) / 100);
        painter.drawLine(line);
    }
    for (int i = 0; i <= width_size; ++i) {
        if (i % 10 == 0) {
            painter.setPen(QColor(8, 8, 8));
        } else {
            painter.setPen(QColor(64, 64, 64));
        }
        QLine line(i * float(width()) / 100, 0.0, i * float(width()) / 100, height());
        painter.drawLine(line);
    }
}

int EditorWidget::allocateNodeID() {
    int size = nodes_index.size();
    for (int i = 0; i < size; ++i) {
        if (nodes_index.find(i) == nodes_index.end())
            return i;
    }
    return size;
}

void EditorWidget::mousePressEvent(QMouseEvent *event) {
    if (event->button() == Qt::LeftButton) {
        press_pos = event->position();
        //mouse_start_point = event->pos();
        if (event->modifiers() == Qt::ShiftModifier) {

        } else if (event->modifiers() == Qt::NoModifier) {

        }
    } else if (event->button() == Qt::RightButton) {
        QAction* selectedItem = menu.exec(event->globalPos());
        if (selectedItem)
        {
            // something was chosen, do stuff
            int box_id = allocateNodeID();
            std::string box_name = selectedItem->text().toStdString() + "_" + std::to_string(box_id);
            std::cout<<"box name="<<box_name<<",id="<<box_id<<std::endl;
            name_to_index[box_name] = box_id;
            nodes_index.insert(box_id);
            QGridLayout *box_layout = new QGridLayout;
            MaterialNode *node = ClassFactory::instance().makeObject<MaterialNode>(selectedItem->text().toStdString());
            MaterialNodeWidget *box = new MaterialNodeWidget(box_name.c_str(), node, this);
            nodes[box_id] = box;
            if (selectedItem->text().toStdString() == "MaterialNode") {
                Material mat;
                reflection::TypeInfo<Material>::forEachVar(mat, [&node](auto field, auto&& var) {
                    static_assert(std::is_lvalue_reference_v<decltype(var)>);
                    std::cout << "field name = " << field.name << std::endl;
                    std::string name(field.name.data());
                    node->insertInput(name, var);
                });
            }
            std::cout<<"choose="<<node->node_inputs.size()<<std::endl;
            int i = 0;
            for (auto &t : node->node_inputs) {
                if (t.second.type() == typeid (float)) {
                    std::cout<<"float"<<std::endl;
                }
                else if (t.second.type() == typeid (Eigen::Vector3f)) {
                    std::cout<<"vec3"<<std::endl;
                } else if (t.second.type() == typeid (Eigen::Vector4f)) {
                    std::cout<<"vec4"<<std::endl;
                } else if (t.second.type() == typeid (IllumModel)) {
                    std::cout<<"illum"<<std::endl;
                } else if (t.second.type() == typeid (std::string)) {
                    std::cout<<"string"<<std::endl;
                }
                Connector *button = new Connector(QString(t.first.data()), box);
                box_layout->addWidget(button, i, 0);
                box->input_connectors[t.first] = button;
                ++i;
            }
            i = 0;
            for (auto &t : node->node_outputs) {
                if (t.second.type() == typeid (float)) {
                    std::cout<<"float"<<std::endl;
                }
                else if (t.second.type() == typeid (Eigen::Vector3f)) {
                    std::cout<<"vec3"<<std::endl;
                } else if (t.second.type() == typeid (Eigen::Vector4f)) {
                    std::cout<<"vec4"<<std::endl;
                } else if (t.second.type() == typeid (IllumModel)) {
                    std::cout<<"illum"<<std::endl;
                } else if (t.second.type() == typeid (std::string)) {
                    std::cout<<"string"<<std::endl;
                }
                //QRadioButton *button = new QRadioButton(QString(t.first.data()));
                Connector *button = new Connector(QString(t.first.data()), box, true, true);
                box_layout->addWidget(button, i, 1);
                box->output_connectors[t.first] = button;
                ++i;
            }
            box->setLayout(box_layout);
            int width_per_port = 200;
            int height_per_port = 50;
            int box_width = width_per_port;
            int height_port = std::max(node->node_inputs.size(), node->node_outputs.size());
            if (height_port == 1) {
                height_per_port = 60;
            } else if (height_port == 2) {
                height_per_port = 45;
            } else if (height_port >= 3) {
                height_per_port = 30;
            }
            int box_height = height_port * height_per_port;
            //box->setFixedSize(box_width, box_height);
            QPoint rel_pos(event->position().x(), event->position().y());
            box->setGeometry(rel_pos.x(), rel_pos.y(), box_width, box_height);
            box->setSizePolicy(QSizePolicy::Fixed, QSizePolicy::Fixed);
            box->show();
        }
    }
}

void EditorWidget::mouseReleaseEvent(QMouseEvent *event) {
    if (event->button() == Qt::LeftButton) {
        std::cout<<"editor release"<<std::endl;
        //lines.emplace_back(std::make_pair(mouse_start_point, mouse_move_point));
    }
}

void EditorWidget::mouseMoveEvent(QMouseEvent *event) {
    if (is_connecting) {
        // mouse_move_point = event->pos();
    }
    update();
}

void EditorWidget::wheelEvent(QWheelEvent *event) {

}

void EditorWidget::keyPressEvent(QKeyEvent *event) {

}

void EditorWidget::keyReleaseEvent(QKeyEvent *event) {

}

bool EditorWidget::searchConnectorHitPos(const QPoint &pos, Connector *&ret) {
    for (auto &node: nodes) {
        for (auto &c: node.second->input_connectors) {
            if (c.second->seachHitPos(pos, ret))
                return true;
        }
    }
    return false;
}

void EditorWidget::updateConnection(Connector *src, Connector *dst) {
    std::cout<<"update connection src="<<src<<",dst="<<dst<<std::endl;
    MaterialNodeWidget *src_node_widget = dynamic_cast<MaterialNodeWidget *>(src->parent());
    MaterialNodeWidget *dst_node_widget = dynamic_cast<MaterialNodeWidget *>(dst->parent());
    std::cout<<"src name="<<src_node_widget->name<<std::endl;
    std::cout<<"dst name="<<dst_node_widget->name<<std::endl;
    int src_id = name_to_index[src_node_widget->name];
    int dst_id = name_to_index[dst_node_widget->name];
    std::cout<<"src id="<<src_id<<",dst id="<<dst_id<<std::endl;
    EdgeNode edge(src_id, dst_id);
    material_graph.addEdge(edge);
    std::cout<<"after add edge"<<std::endl;
    src_node_widget->material_node->outputs_connection[src->name][dst_id].insert(dst->name);
    dst_node_widget->material_node->inputs_connection[dst->name][src_id].insert(src->name);
    std::cout<<"update connection end"<<std::endl;
}

std::string EditorWidget::compile() {
    return "";
}

EditorWidget::~EditorWidget() {

}
