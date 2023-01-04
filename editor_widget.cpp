#include <QPainter>
#include <QPen>
#include <QBrush>
#include <QMouseEvent>
#include <QWheelEvent>
#include <QPixmap>
#include <QColorDialog>
#include <iostream>

#include "material_editor.h"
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
        bool connected = widget->searchConnectorHitPos(node_widget->mapToParent(mapToParent(event->pos())), ret_connector);
        if (connected) {
            widget->updateConnection(this, ret_connector);
        }
        is_connected |= connected;
        widget->is_connecting = false;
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
        MaterialEditor *main_window = dynamic_cast<MaterialEditor *>(parent()->parent()->parent());
        std::cout<<"main_window="<<main_window<<std::endl;
        main_window->propertyPanelDisplay(this);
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

EditorWidget::EditorWidget(QWidget *parent): scale_factor(0, 0) {
    is_connecting = false;
    is_moving = false;
}

void EditorWidget::paintEvent(QPaintEvent *event) {
    for (auto &node: nodes) {
        node.second->resize(node.second->width() + scale_factor.x(), node.second->height() + scale_factor.y());
    }
    scale_factor = QPoint(0, 0);
    if (is_moving) {
        QPoint pos = mouse_move_point;
        QPoint dist = pos - mouse_start_point;
        for (auto &node: nodes) {
            node.second->move(node.second->topleft_point - dist);
        }
    }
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

void EditorWidget::createNode(const QString &name, const QPoint &rel_pos) {
    int box_id = allocateNodeID();
    std::string box_name = name.toStdString() + std::to_string(box_id);
    std::cout<<"box name="<<box_name<<",id="<<box_id<<std::endl;
    name_to_index[box_name] = box_id;
    nodes_index.insert(box_id);
    QGridLayout *box_layout = new QGridLayout;
    MaterialNode *node = MaterialNodeFactory::instance().makeObject<MaterialNode>(name.toStdString());
    if (!node) {
        std::cout << "Node " << name.toStdString() << "is not existed." << std::endl;
        return;
    }
    node->nodeInit(name.toStdString(), box_id);
    MaterialNodeWidget *box = new MaterialNodeWidget(box_name.c_str(), node, this);
    nodes[box_id] = box;
    if (name == "BlinnPhongMaterial") {
        BlinnPhongMaterial mat;
        reflection::TypeInfo<BlinnPhongMaterial>::forEachVar(mat, [&node](auto field, auto&& var) {
            static_assert(std::is_lvalue_reference_v<decltype(var)>);
            std::cout << "field name = " << field.name << std::endl;
            std::string name(field.name.data());
            node->insertInput(name, var);
        });
    } else if (name == "PBRMaterial") {
        PBRMaterial mat;
        reflection::TypeInfo<PBRMaterial>::forEachVar(mat, [&node](auto field, auto&& var) {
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

    box->setGeometry(rel_pos.x(), rel_pos.y(), box_width, box_height);
    box->setSizePolicy(QSizePolicy::Fixed, QSizePolicy::Fixed);
    box->show();
}

void EditorWidget::mousePressEvent(QMouseEvent *event) {
    if (event->button() == Qt::LeftButton) {
        press_pos = event->position();
        mouse_start_point = event->globalPos();
        is_moving = true;
        for (auto &node: nodes) {
            node.second->topleft_point = node.second->geometry().topLeft();
        }
        /* make color picker
        QColorDialog *color_dialog = new QColorDialog(this);
        QPoint rel_pos(event->position().x(), event->position().y());
        color_dialog->setGeometry(rel_pos.x(), rel_pos.y(), 400, 400);
        color_dialog->setSizePolicy(QSizePolicy::Fixed, QSizePolicy::Fixed);
        color_dialog->show();*/
        if (event->modifiers() == Qt::ShiftModifier) {

        } else if (event->modifiers() == Qt::NoModifier) {

        }
    } else if (event->button() == Qt::RightButton) {
        QAction* selectedItem = menu.exec(event->globalPos());
        if (selectedItem)
        {
            // something was chosen, do stuff
            createNode(selectedItem->text(), event->pos());
        }
    }
}

void EditorWidget::mouseReleaseEvent(QMouseEvent *event) {
    if (event->button() == Qt::LeftButton) {
        std::cout<<"editor release"<<std::endl;
        is_moving = false;
    }
}

void EditorWidget::mouseMoveEvent(QMouseEvent *event) {
    if (is_moving) {
        mouse_move_point = event->globalPos();
    }
    update();
}

void EditorWidget::wheelEvent(QWheelEvent *event) {
    QPoint delta = event->angleDelta();
    //scale_factor = QPoint(delta.y(), delta.y());
    update();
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
    if (src_id == dst_id) {
        std::cout<<"will not self-connected"<<std::endl;
        return;
    }
    std::cout<<"src id="<<src_id<<",dst id="<<dst_id<<std::endl;
    EdgeNode edge(src_id, dst_id);
    material_graph.addEdge(edge);
    std::cout<<"after add edge"<<std::endl;
    src_node_widget->material_node->outputs_connection[src->name][dst_id].insert(dst->name);
    dst_node_widget->material_node->inputs_connection[dst->name][src_id].insert(src->name);
    std::cout<<"update connection end"<<std::endl;
}

std::string typeConvert(const std::type_info &type) {
    if (typeid (int) == type) {
        return "int";
    } else if (typeid (float) == type) {
        return "float";
    } else if (typeid (Eigen::Vector2f) == type) {
        return "vec2";
    } else if (typeid (Eigen::Vector3f) == type) {
        return "vec3";
    } else if (typeid (Eigen::Vector4f) == type) {
        return "vec4";
    } else if (typeid (Eigen::Matrix<float, 4, 4>) == type) {
        return "mat4";
    } else {
        std::cout << "not supported type" << std::endl;
    }
    return "";
}

std::string EditorWidget::compile() {
    std::list<int> topo = material_graph.topologicalSort();
    std::string frag_shader;
    std::cout<<"topological sort: ";
    for (auto &node_id: topo) {
        std::cout<<node_id<<" ";
        frag_shader += nodes[node_id]->material_node->codeGenerate();
        frag_shader += "\n";
    }
    std::cout<<std::endl;
    frag_shader += "vec3 material_func() {\n";
    for (auto &node_id: topo) {
        std::vector<std::string> input_vector;
        for (auto &input_connect: nodes[node_id]->material_node->inputs_connection) {
            std::string input_name = nodes[node_id]->name + "_input_" + input_connect.first;
            input_vector.emplace_back(input_name);
            for (auto &out_node: input_connect.second) {
                int out_node_id = out_node.first;
                std::string output_name = nodes[out_node_id]->name + "_output_";
                assert(out_node.second.size() == 1);
                for (auto &port_name: out_node.second) {
                    output_name += port_name;
                    if (nodes[out_node_id]->material_node->node_outputs[port_name].type() !=
                            nodes[node_id]->material_node->node_inputs[input_connect.first].type()) {
                        std::cout << "compile failed, "<< nodes[node_id]->name <<" input type not consistent with connection" << std::endl;
                        std::cout<< "input type: " << typeConvert(nodes[node_id]->material_node->node_inputs[input_connect.first].type());
                        std::cout<< "output type: " << typeConvert(nodes[out_node_id]->material_node->node_outputs[port_name].type()) << std::endl;
                        return "";
                    }
                }
                std::string expr = typeConvert(nodes[node_id]->material_node->node_inputs[input_connect.first].type()) + " " +
                        input_name + " = " + output_name + ";\n";
                frag_shader += "\t" + expr;
            }
        }
        frag_shader += "\t";
        for (auto &output_connect: nodes[node_id]->material_node->outputs_connection) {
            std::string output_name = nodes[node_id]->name + "_output_" + output_connect.first;
            std::string type_str = typeConvert(nodes[node_id]->material_node->node_outputs[output_connect.first].type());
            frag_shader += type_str + " " + output_name + " = ";
        }
        frag_shader += nodes[node_id]->material_node->codeCaller();
    }
    frag_shader += "}\n";
    std::cout<<frag_shader<<std::endl;
    return frag_shader;
}

EditorWidget::~EditorWidget() {

}
