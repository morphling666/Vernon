#include "widget_creator.h"

namespace vernon {
// void createWidget(QWidget *widget, QGridLayout *layout, int &row, VernonLocker *locker = nullptr) override;
void createWidget(geometry::Primitive &primitive, QWidget *widget, QGridLayout *layout, int &row,
                  VernonLocker *locker) {
    VernonLocker *identifier = new VernonLocker("Identifier", widget);
    identifier->setSizePolicy(QSizePolicy::Expanding, QSizePolicy::Expanding);
    layout->addWidget(identifier, row, 0, 1, 4);
    ++row;
    if (TypeInfo<geometry::Primitive>::isMember("name")) {
        std::vector<std::pair<VernonWidgetType, QWidget *>> widgets;
        createWidgets(widget, "name", primitive, widgets);
        QLabel *label = createLabel(widget, "Name");
        identifier->addItem(label);
        layout->addWidget(label, row, 0, 1, 1);
        int i = 1;
        for (auto &w : widgets) {
            if (w.first == Vernon_LineEdit) {
                static_cast<VernonLineEdit *>(w.second)->setText(QString(primitive.name().data()));
                layout->addWidget(w.second, row, i, 1, 3);
            }
            identifier->addItem(w.second);
            ++i;
        }
    }
    ++row;
    VernonLocker *trans = new VernonLocker("Transform", widget);
    identifier->setSizePolicy(QSizePolicy::Expanding, QSizePolicy::Expanding);
    layout->addWidget(trans, row, 0, 1, 4);
    ++row;
    if (TypeInfo<geometry::Primitive>::isMember("coord_mode")) {
        std::vector<std::pair<VernonWidgetType, QWidget *>> widgets;
        createWidgets(widget, "coord_mode", primitive, widgets);
        QLabel *label = createLabel(widget, "Coordinate");
        trans->addItem(label);
        layout->addWidget(label, row, 0, 1, 1);
        int i = 1;
        for (auto &w : widgets) {
            if (w.first == Vernon_ComboBox) {
                QStringList mode;
                mode << "World Coord"
                     << "Parent Coord"
                     << "Local Coord";
                static_cast<VernonComboBox *>(w.second)->addItems(mode);
                layout->addWidget(w.second, row, i, 1, 3);
            }
            trans->addItem(w.second);
            ++i;
        }
    }
    ++row;
    //    if (TypeInfo<Primitive>::isMember("transform")) {
    //        transform.createWidget(widget, layout, row, trans);
    //    }
}

void createWidget(geometry::Object &object, QWidget *widget, QGridLayout *layout, int &row, VernonLocker *locker) {
    createWidget(dynamic_cast<geometry::Primitive &>(object), widget, layout, row, locker);
    if (TypeInfo<geometry::Object>::isMember("colidable")) {
        std::vector<std::pair<VernonWidgetType, QWidget *>> widgets;
        createWidgets(widget, "colidable", object, widgets);
        QLabel *label = createLabel(widget, "Colidable");
        layout->addWidget(label, row, 0, 1, 1);
        int i = 1;
        for (auto &w : widgets) {
            if (w.first == Vernon_CheckBox) {
                static_cast<VernonCheckBox *>(w.second)->setChecked(object.colidable());
                layout->addWidget(w.second, row, i, 1, 3);
            }
            ++i;
        }
        ++row;
    }
    if (TypeInfo<geometry::Object>::isMember("freeze")) {
        std::vector<std::pair<VernonWidgetType, QWidget *>> widgets;
        createWidgets(widget, "freeze", object, widgets);
        QLabel *label = createLabel(widget, "Freeze");
        layout->addWidget(label, row, 0, 1, 1);
        int i = 1;
        for (auto &w : widgets) {
            if (w.first == Vernon_CheckBox) {
                static_cast<VernonCheckBox *>(w.second)->setChecked(object.freeze());
                layout->addWidget(w.second, row, i, 1, 3);
            }
            ++i;
        }
        ++row;
    }
    if (TypeInfo<geometry::Object>::isMember("transparency")) {
        std::vector<std::pair<VernonWidgetType, QWidget *>> widgets;
        createWidgets(widget, "transparency", object, widgets);
        QLabel *label = createLabel(widget, "Transparency");
        layout->addWidget(label, row, 0, 1, 1);
        // int i = 1;
        // for (auto &w : widgets) {
        //     if (w.first == Vernon_HorizontalSlider) {
        //         static_cast<VernonSlider *>(w.second)->value_changed_handler = [&](int val) {
        //             object.transparency() = static_cast<float>(val) / 255.0f;
        //         };
        //         static_cast<VernonSlider *>(w.second)->setValue(object.transparency() * 255);
        //         layout->addWidget(w.second, row, i, 1, 2);
        //     }
        //     ++i;
        // }
        // ++row;
    }
}

void createWidget(geometry::HalfEdgeVertex &vertex, QWidget *widget, QGridLayout *layout, int &row,
                  VernonLocker *locker) {
    createWidget(dynamic_cast<geometry::Primitive &>(vertex), widget, layout, row, locker);
    if (TypeInfo<geometry::HalfEdgeVertex>::isMember("position")) {
        std::vector<std::pair<VernonWidgetType, QWidget *>> widgets;
        QLabel *label = createLabel(widget, "Position");
        layout->addWidget(label, row, 0, 1, 1);
        createWidgets(widget, "position", vertex, widgets);
        int i = 1;
        for (auto &w : widgets) {
            if (w.first == Vernon_DoubleSpinBox) {
                static_cast<VernonDoubleSpinBox *>(w.second)->setValue(vertex.position(i - 1));
                layout->addWidget(w.second, row, i, 1, 1);
            }
            ++i;
        }
    }
    ++row;
}

void createWidget(geometry::MeshEdge &edge, QWidget *widget, QGridLayout *layout, int &row, VernonLocker *locker) {
    createWidget(dynamic_cast<geometry::Primitive &>(edge), widget, layout, row, locker);
    QLabel *label = createLabel(widget, "Boundry: " + std::to_string(edge.isBoundary()));
    layout->addWidget(label, row, 0, 1, 1);
    ++row;
}

void createWidget(geometry::HalfEdgeFace &face, QWidget *widget, QGridLayout *layout, int &row, VernonLocker *locker) {
    createWidget(dynamic_cast<geometry::Primitive &>(face), widget, layout, row, locker);
    if (TypeInfo<geometry::HalfEdgeFace>::isMember("normal")) {
        std::vector<std::pair<VernonWidgetType, QWidget *>> widgets;
        QLabel *label = createLabel(widget, "Normal");
        layout->addWidget(label, row, 0, 1, 1);
        createWidgets(widget, "normal", face, widgets);
        int i = 1;
        for (auto &w : widgets) {
            if (w.first == Vernon_DoubleSpinBox) {
                static_cast<VernonDoubleSpinBox *>(w.second)->setValue(face.normal(i - 1));
                layout->addWidget(w.second, row, i, 1, 1);
            }
            ++i;
        }
    }
    ++row;
}

void createWidget(geometry::PolygonMesh &mesh, QWidget *widget, QGridLayout *layout, int &row, VernonLocker *locker) {
    createWidget(dynamic_cast<geometry::Object &>(mesh), widget, layout, row, locker);
    QLabel *vertex_label = createLabel(widget, "Vertex Number: " + std::to_string(mesh.getVertices().size()));
    layout->addWidget(vertex_label, row, 0, 1, 2);
    ++row;
    QLabel *edge_label = createLabel(widget, "Edge Number: " + std::to_string(mesh.getUndirectedEdges().size()));
    layout->addWidget(edge_label, row, 0, 1, 2);
    ++row;
    QLabel *face_label = createLabel(widget, "Face Number: " + std::to_string(mesh.getFaces().size()));
    layout->addWidget(face_label, row, 0, 1, 2);
    ++row;
    //    int genus = 1 - (vertex_map.size() + face_map.size() - unique_edge_map.size()) / 2;
    //    QLabel *genus_label = createLabel(widget, "Genus Number: " + std::to_string(genus));
    //    layout->addWidget(genus_label, row, 0, 1, 2);
    //    ++row;
}

} // namespace vernon
