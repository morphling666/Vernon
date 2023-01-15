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

void DisplayRegion::mouseDoubleClickEvent(QMouseEvent *event) {
    owner->mouseDoubleClickEvent(event);
    update();
}

void DisplayRegion::paintEvent(QPaintEvent *event) {
    QPainter painter(this);
    EditorWidget *main_widget = dynamic_cast<EditorWidget *>(owner->parent()->parent());
    float grid_h = main_widget->grid_size.first;
    float grid_w = main_widget->grid_size.second;
    for (auto &p: owner->properties) {
        if (p.first == "Color Panel") {
            QBrush brush(std::any_cast<QColor>(owner->property_values[p.first]));
            painter.setBrush(brush);
            QRect display_rec(0, 0, grid_w * 20, grid_h * 20);
            painter.drawRect(display_rec);
        } else if (p.first == "Img Panel") {
            QPixmap img_path(QString(std::any_cast<std::string>(owner->property_values[p.first]).c_str()));
            //std::cout<<"img width="<<img_path.width()<<std::endl;
            QRect display_rec(0, 0, grid_w * 20, grid_h * 20);
            painter.drawPixmap(display_rec, img_path);
        }
    }
}

Connector::Connector(const QString &tile, bool expand, QWidget *parent, bool hide, bool reverse)
    : QWidget(parent), hide_name(hide), reverse_display(reverse), is_expand(expand) {
    is_hit = false;
    is_connected = false;
    name = tile.toStdString();
    connector_pos = QPoint(2 * 5, 2 * 5);
    if (reverse)
        connector_pos = QPoint(width() - 2 * 5, 2 * 5);
}

QPoint Connector::mapToEditorWidget() {
    MaterialNodeWidget *node_widget = dynamic_cast<MaterialNodeWidget *>(parent());
    return node_widget->mapToParent(mapToParent(connector_pos));
}

void Connector::registerConnectorResponseHandle(const std::string &pname, std::any &value) {
    properties[pname] = value;
    if (pname == "Color Panel") {
        property_values[pname] = QColor(0, 0, 0);
        double_click_handle[pname] = [&](QMouseEvent *event) {
            QColor color = QColorDialog::getColor(Qt::white, this, "Color Selector", QColorDialog::DontUseNativeDialog);
            MaterialNodeWidget *node_widget = dynamic_cast<MaterialNodeWidget *>(parent());
            property_values[pname] = color;
            std::cout<<"r="<<color.red()<<",g="<<color.green()<<",b="<<color.blue()<<std::endl;
            std::cout<<"port name="<<name<<std::endl;
            std::cout<<"material node ptr="<<node_widget->material_node<<std::endl;
            node_widget->material_node->setValue<Eigen::Vector3f>(name,
                                                 Eigen::Vector3f(color.red() / 255.0, color.green() / 255.0, color.blue() / 255.0));
        };
    } else if (pname == "Img Panel") {
        property_values[pname] = std::string("./models/cave/siEoZ_2K_Albedo.jpg");
        double_click_handle[pname] = [&](QMouseEvent *event) {
            MaterialNodeWidget *node_widget = dynamic_cast<MaterialNodeWidget *>(parent());
            QString imgFilename = QFileDialog::getOpenFileName(
                        NULL, "Open Img File", ".", QString(std::any_cast<const char *>(value)));
            string filename = imgFilename.toStdString();
            property_values[pname] = filename;
            node_widget->material_node->setValue(name, filename);
        };
    }
}

void Connector::setSize(int cwidth, int cheight) {
    connector_width = cwidth;
    connector_height = cheight;
}

void Connector::setPosition(int x, int y) {
    setGeometry(x, y, connector_width, connector_height);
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

void Connector::mouseDoubleClickEvent(QMouseEvent *event) {
    if (event->button() == Qt::LeftButton) {
        for (auto &func: double_click_handle)
            func.second(event);
    }
    update();
}

void Connector::paintEvent(QPaintEvent *event) {
    if (reverse_display)
        connector_pos = QPoint(width() - 2 * 5, 2 * 5);
    QPainter painter(this);

    painter.setPen(QColor(255, 255, 255));
    QPixmap hit_pic("./theme/dark/rc/radio_unchecked.png");
    QPixmap non_hit_pic("./theme/dark/rc/radio_checked_disabled.png");
    EditorWidget *main_widget = dynamic_cast<EditorWidget *>(parent()->parent());
    float grid_h = main_widget->grid_size.first;
    float grid_w = main_widget->grid_size.second;

    QRect text_len = QFontMetrics(font()).boundingRect(QString(name.c_str()));

    QRect pic_rec(0, 0, grid_w * 4, grid_h * 4);
    //QRect text_rec(grid_w * 5, 0, grid_w * 15, grid_h * 4);
    QRect text_rec(grid_w * 5, 0, text_len.width(), grid_h * 4);
    if (reverse_display) {
        pic_rec = QRect(width() - grid_w * 4, 0, grid_w * 4, grid_h * 4);
        text_rec = QRect(width() - grid_w * 5 - text_len.width(), 0, text_len.width(), grid_h * 4);
    }
    if (!hide_name) {
        painter.drawText(text_rec, QString(name.c_str()));
    }
    if (is_hit || is_connected)
        painter.drawPixmap(pic_rec, non_hit_pic);
    else
        painter.drawPixmap(pic_rec, hit_pic);
//    for (auto &p: properties) {
//        if (p.first == "Color Panel") {
//            QBrush brush(std::any_cast<QColor>(property_values[p.first]));
//            painter.setBrush(brush);
//            QRect display_rec(0, grid_h * 5, grid_w * 20, grid_h * 20);
//            if (reverse_display) {
//                display_rec = QRect(0, 0, grid_w * 20, grid_h * 20);
//            }
//            painter.drawRect(display_rec);
//        } else if (p.first == "Img Panel") {
//            QPixmap img_path(QString(std::any_cast<std::string>(property_values[p.first]).c_str()));
//            //std::cout<<"img width="<<img_path.width()<<std::endl;
//            QRect display_rec(0, grid_h * 5, grid_w * 20, grid_h * 20);
//            if (reverse_display) {
//                display_rec = QRect(0, 0, grid_w * 20, grid_h * 20);
//            }
//            painter.drawPixmap(display_rec, img_path);
//        }
//    }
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
    is_expand = false;
    can_be_expand = node->expandable;
    material_node = node;
    height_dim = 40;
    width_dim = 10;
}

void MaterialNodeWidget::initConnectorResponseHandle() {
    for (auto &port: material_node->node_property) {
        for (auto &property: port.second) {
            if (input_connectors.find(port.first) != input_connectors.end()) {
                input_connectors[port.first]->registerConnectorResponseHandle(property.first, property.second);
            } else if (output_connectors.find(port.first) != output_connectors.end()) {
                output_connectors[port.first]->registerConnectorResponseHandle(property.first, property.second);
            }
        }
    }
}

void MaterialNodeWidget::mousePressEvent(QMouseEvent *event) {
    if (event->button() == Qt::LeftButton) {
        is_draged = true;
        topleft_point = this->geometry().topLeft();
        mouse_start_point = event->globalPos();
        expander_region = QRect(width() - 40, 0, 30, 30);
        QPoint local_pos = event->pos();
        if (local_pos.x() >= expander_region.topLeft().x() && local_pos.x() <= expander_region.topRight().x() &&
                local_pos.y() >= expander_region.topLeft().y() && local_pos.y() <= expander_region.bottomLeft().y()) {
            is_expand = !is_expand;
            std::cout << "click expand" << std::endl;
            paintConnector();
        }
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

void MaterialNodeWidget::addInputConnector(const std::string &cname, bool expand) {
    Connector *button = new Connector(QString(cname.data()));
    // button->setParent(this);
    EditorWidget *main_widget = dynamic_cast<EditorWidget *>(parent());
    float grid_h = main_widget->grid_size.first;
    float grid_w = main_widget->grid_size.second;
    QRect text_rect = QFontMetrics(button->font()).boundingRect(QString(cname.c_str()));
    std::cout << "input width="<<text_rect.width()<<",input height="<<text_rect.height()<<std::endl;
    int connector_width = (10 + (text_rect.width() + grid_w - 1) / grid_w) * grid_w;
    int connector_height = (1 + (text_rect.height() + grid_h - 1) / grid_h) * grid_h;
    int connector_interval = grid_h;
    input_width = connector_width > input_width? connector_width: input_width;
    if (material_node->node_property.find(cname) != material_node->node_property.end()) {
        for (auto &property: material_node->node_property[cname]) {
            if (property.first == "Color Panel") {
                int region_width = 20 * grid_w;
                int region_height = 20 * grid_h;
                std::unique_ptr<DisplayRegion> region =
                        std::make_unique<DisplayRegion>(DISPLAY_COLOR, button);
                region->setSize(region_width, region_height);
                button->display_region = std::move(region);
                input_width = region_width > input_width? region_width: input_width;
            } else if (property.first == "Img Panel") {
                int region_width = 20 * grid_w;
                int region_height = 20 * grid_h;
                std::unique_ptr<DisplayRegion> region =
                        std::make_unique<DisplayRegion>(DISPLAY_PICTURE, button);
                region->setSize(region_width, region_height);
                button->display_region = std::move(region);
                input_width = region_width > input_width? region_width: input_width;
            }
        }
    }
    button->setSize(connector_width, connector_height);
    //button->setGeometry(width_dim, height_dim, connector_width, connector_height);
    //height_dim += connector_height + connector_interval;
    input_connectors[cname] = button;
}

void MaterialNodeWidget::paintEvent(QPaintEvent *event) {
    QGroupBox::paintEvent(event);
    QPainter painter(this);

    QBrush brush(QColor(255, 217, 187));
    painter.setBrush(brush);
    QRect display_rec(0, 0, width(), 30);
    painter.drawRect(display_rec);
    if (can_be_expand) {
        QBrush triangle_brush(QColor(0, 0, 0));
        painter.setBrush(triangle_brush);
        QPoint vertex[3];
        if (!is_expand) {
            vertex[0] = QPoint(width() - 10, 20);
            vertex[1] = QPoint(width() - 20, 10);
            vertex[2] = QPoint(width() - 30, 20);
        } else {
            vertex[0] = QPoint(width() - 10, 10);
            vertex[1] = QPoint(width() - 20, 20);
            vertex[2] = QPoint(width() - 30, 10);
        }
        painter.drawPolygon(vertex, 3);
    }
    painter.setPen(QColor(0, 0, 0));
    QRect text_rec(10, 5, width(), 30);
    painter.drawText(text_rec, QString(material_node->node_name.c_str()));
}

void MaterialNodeWidget::addOutputConnector(const std::string &cname, bool expand) {
    Connector *button = new Connector(QString(cname.data()), expand, NULL, true, true);
    EditorWidget *main_widget = dynamic_cast<EditorWidget *>(parent());
    float grid_h = main_widget->grid_size.first;
    float grid_w = main_widget->grid_size.second;
    QRect text_rect = QFontMetrics(button->font()).boundingRect(QString(cname.c_str()));
    int connector_width = (5 + (text_rect.width() + grid_w - 1) / grid_w) * grid_w;
    int connector_height = (1 + (text_rect.height() + grid_h - 1) / grid_h) * grid_h;
    int connector_interval = grid_h;

    if (material_node->node_property.find(cname) != material_node->node_property.end()) {
        for (auto &property: material_node->node_property[cname]) {
            if (property.first == "Color Panel") {
                std::unique_ptr<DisplayRegion> region =
                        std::make_unique<DisplayRegion>(DISPLAY_COLOR, button);
                region->setSize(20 * grid_w, 20 * grid_h);
                button->display_region = std::move(region);
            } else if (property.first == "Img Panel") {
                std::unique_ptr<DisplayRegion> region =
                        std::make_unique<DisplayRegion>(DISPLAY_PICTURE, button);
                region->setSize(20 * grid_w, 20 * grid_h);
                button->display_region = std::move(region);
            }
        }
    }
    output_width = connector_width > output_width? connector_width: output_width;
    button->setSize(connector_width, connector_height);
    std::cout << "width="<<connector_width<<",height="<<connector_height<<std::endl;
    output_connectors[cname] = button;
}

void MaterialNodeWidget::paintConnector() {
    EditorWidget *main_widget = dynamic_cast<EditorWidget *>(parent());
    float grid_h = main_widget->grid_size.first;
    float grid_w = main_widget->grid_size.second;
    int connector_interval = grid_h;
    int input_num = 0;
    int output_num = 0;
    int display_region_num = 0;
    int input_y = 40;
    int input_x = 10;
    QRect text_len = QFontMetrics(font()).boundingRect(QString(name.c_str()));
    // insert input port
    for (auto &name: material_node->inputs_sequence) {
        input_connectors[name]->setParent(this);
        ++input_num;
        input_connectors[name]->connector_width = input_width;
        input_connectors[name]->setPosition(input_x, input_y);
        input_y += input_connectors[name]->connector_height + connector_interval;
        for (auto &subname: material_node->node_inputs_expand[name]) {
            std::cout<<"input subpoart="<<subname.first<<std::endl;
            if (!is_expand) {
                //input_connectors[subname.first]->setParent(NULL);
                input_connectors[subname.first]->setParent(this);
                input_connectors[subname.first]->hide();
            } else {
                input_connectors[subname.first]->setParent(this);
                input_connectors[subname.first]->setHide(false);
                ++input_num;
                input_connectors[subname.first]->connector_width = input_width;
                input_connectors[subname.first]->setPosition(input_x, input_y);
                input_y += input_connectors[subname.first]->connector_height + connector_interval;
                input_connectors[subname.first]->show();
            }
        }
    }
    // insert input display region
    std::cout << "insert input display" << std::endl;
    for (auto &name: material_node->inputs_sequence) {
        if (input_connectors[name]->display_region) {
            input_connectors[name]->display_region->setParent(this);
            input_connectors[name]->display_region->setPosition(input_x, input_y);
            input_connectors[name]->display_region->region_width = input_width;
            input_y += input_connectors[name]->display_region->region_height + connector_interval;
            for (auto &subname: material_node->node_inputs_expand[name]) {
                if (input_connectors[subname.first]->display_region) {
                    if (!is_expand) {
                        input_connectors[subname.first]->display_region->setParent(this);
                        input_connectors[subname.first]->display_region->hide();
                    } else {
                        input_connectors[subname.first]->display_region->setParent(this);
                        input_connectors[subname.first]->display_region->region_width = input_width;
                        input_connectors[subname.first]->setPosition(input_x, input_y);
                        input_y += input_connectors[subname.first]->display_region->region_height + connector_interval;
                        input_connectors[subname.first]->display_region->show();
                    }
                }
            }
        }
    }
    // insert output display region
    std::cout << "insert output display" << std::endl;
    for (auto &name: material_node->outputs_sequence) {
        if (output_connectors[name]->display_region) {
            output_connectors[name]->display_region->setParent(this);
            output_connectors[name]->display_region->setPosition(input_x, input_y);
            output_connectors[name]->display_region->region_width = input_width;
            input_y += output_connectors[name]->display_region->region_height + connector_interval;
            for (auto &subname: material_node->node_outputs_expand[name]) {
                if (output_connectors[subname.first]->display_region) {
                    if (!is_expand) {
                        output_connectors[subname.first]->display_region->setParent(this);
                        output_connectors[subname.first]->display_region->hide();
                    } else {
                        output_connectors[subname.first]->display_region->setParent(this);
                        output_connectors[subname.first]->display_region->region_width = input_width;
                        output_connectors[subname.first]->setPosition(input_x, input_y);
                        input_y += output_connectors[subname.first]->display_region->region_height + connector_interval;
                        output_connectors[subname.first]->display_region->show();
                    }
                }
            }
        }
    }
    if (input_num) {
        input_x += (input_width > text_len.width()? input_width: text_len.width()) + 2 * grid_w;
    } else {
        input_x += text_len.width() + 2 * grid_w;
    }
    height_dim = input_y;
    input_y = 40;
    // insert output port
    for (auto &name: material_node->outputs_sequence) {
        output_connectors[name]->setParent(this);
        ++output_num;
        output_connectors[name]->connector_width = output_width;
        output_connectors[name]->setPosition(input_x, input_y);
        input_y += output_connectors[name]->connector_height + connector_interval;
        for (auto &subname: material_node->node_outputs_expand[name]) {
            //std::cout<<"output subpoart="<<subname.first<<std::endl;
            if (!is_expand) {
                // output_connectors[subname.first]->setParent(NULL);
                output_connectors[subname.first]->setParent(this);
                output_connectors[subname.first]->hide();
            } else {
                std::cout<<"output subpoart="<<subname.first<<std::endl;
                output_connectors[subname.first]->setParent(this);
                output_connectors[subname.first]->setHide(false);
                ++output_num;
                output_connectors[subname.first]->connector_width = output_width;
                output_connectors[subname.first]->setPosition(input_x, input_y);
                input_y += output_connectors[subname.first]->connector_height + connector_interval;
                output_connectors[subname.first]->show();
            }
        }
    }
    if (output_num) {
        input_x += output_width + 2 * grid_w;
    }
    height_dim = (height_dim < input_y? input_y: height_dim) + 2 * grid_h;
    width_dim = input_x;
    resize(width_dim, height_dim);
    //std::cout << "width=" << width_dim << ", height=" << height_dim << std::endl;
}

MaterialNodeWidget::~MaterialNodeWidget() {
    if (material_node)
        delete material_node;
    for (auto &input: input_connectors)
        delete input.second;
    for (auto &output: output_connectors)
        delete output.second;
}

EditorWidget::EditorWidget(QWidget *parent): scale_factor(0, 0) {
    is_connecting = false;
    is_moving = false;
    grid_size.first = 5.0;
    grid_size.second = 5.0;
    std::cout << "h" << grid_size.first << ",w=" << grid_size.second << std::endl;
}

void EditorWidget::paintEvent(QPaintEvent *event) {
    for (auto &node: nodes) {
        node.second->resize(node.second->width() + grid_size.first * scale_factor.x(),
                            node.second->height() + grid_size.second * scale_factor.y());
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
    int width_size = width() / grid_size.second;
    int height_size = height() / grid_size.first;
    for (int i = 0; i <= height_size; ++i) {
        if (i % 10 == 0) {
            painter.setPen(QColor(8, 8, 8));
        } else {
            painter.setPen(QColor(64, 64, 64));
        }
        QLine line(0.0, i * grid_size.first, width(), i * grid_size.first);
        painter.drawLine(line);
    }
    for (int i = 0; i <= width_size; ++i) {
        if (i % 10 == 0) {
            painter.setPen(QColor(8, 8, 8));
        } else {
            painter.setPen(QColor(64, 64, 64));
        }
        QLine line(i * grid_size.second, 0.0, i * grid_size.second, height());
        painter.drawLine(line);
    }
}

int EditorWidget::allocateNodeID() {
    return firstMissingNonNegative(nodes_index);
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
    std::cout<<"choose="<<node->node_inputs.size()<<std::endl;
    int connector_interval = grid_size.first;
    for (auto &name : node->inputs_sequence) {
        box->addInputConnector(name, false);
        for (auto &expand_name: node->node_inputs_expand[name]) {
            box->addInputConnector(expand_name.first, true);
        }
    }
    for (auto &name : node->outputs_sequence) {
        box->addOutputConnector(name, false);
        for (auto &expand_name: node->node_outputs_expand[name]) {
            box->addOutputConnector(expand_name.first, true);
        }
    }
    box->paintConnector();
    box->setGeometry(rel_pos.x(), rel_pos.y(), box->width_dim, box->height_dim);
    box->setSizePolicy(QSizePolicy::Fixed, QSizePolicy::Fixed);

    box->initConnectorResponseHandle();

    box->show();

    material_graph.addVertex(box_id);
}

void EditorWidget::deleteNode(const QString &name) {
    int node_id = name_to_index[name.toStdString()];
    nodes_index.erase(node_id);
    material_graph.deleteVertex(node_id);
}

void EditorWidget::mousePressEvent(QMouseEvent *event) {
    if (event->button() == Qt::LeftButton) {
        press_pos = event->position();
        mouse_start_point = event->globalPos();
        is_moving = true;
        for (auto &node: nodes) {
            node.second->topleft_point = node.second->geometry().topLeft();
        }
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
        std::cout << "not supported type" << type.name() << std::endl;
    }
    return "";
}

void EditorWidget::compile(const std::string &mat_name) {
    for (auto &node: nodes) {
        node.second->material_node->codeClear();
    }
    std::list<int> topo = material_graph.topologicalSort();
    std::string frag_shader;
    std::shared_ptr<Material> material = make_shared<Material>();
    material->material_name = mat_name;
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
        std::vector<std::pair<std::string, std::any>> connection_vector;
        for (auto &input_connect: nodes[node_id]->material_node->inputs_connection) {
            std::string input_name = nodes[node_id]->name + "_input_" + input_connect.first;
            input_vector.emplace_back(input_name);
            for (auto &out_node: input_connect.second) {
                int out_node_id = out_node.first;
                std::string output_name = nodes[out_node_id]->name + "_output_";
                assert(out_node.second.size() == 1);
                for (auto &port_name: out_node.second) {
                    output_name += port_name;
                    connection_vector.emplace_back(std::pair<std::string, std::any>(
                                                       input_connect.first, nodes[out_node_id]->material_node->node_outputs[port_name]));
                }
            }
        }
        if (!nodes[node_id]->material_node->connectionCheck(connection_vector)) {
            std::cout << "compile failed, "<< nodes[node_id]->name <<" input type not consistent with connection" << std::endl;
//            std::cout<< "input type: " << typeConvert(nodes[node_id]->material_node->node_inputs[input_connect.first].type());
//            std::cout<< "output type: " << typeConvert(nodes[out_node_id]->material_node->node_outputs[port_name].type()) << std::endl;
            return;
        }
        nodes[node_id]->material_node->dumpUniformParameters(material->uniform_attrs);
    }
    uint32_t i = 0;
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
        if (i == topo.size() - 1) {
            frag_shader += "return ";
        }
        frag_shader += nodes[node_id]->material_node->codeCaller();
        ++i;
    }
    frag_shader += "}\n";
    //std::cout<<frag_shader<<std::endl;
    material->setShader(frag_shader);
    MaterialFactory::registerMaterial(mat_name, material);
}

EditorWidget::~EditorWidget() {
    for (auto &node: nodes) {
        delete node.second;
    }
}
