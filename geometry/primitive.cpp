#include "primitive.h"

namespace Vernon {

void Primitive::primitiveTranslate(const Eigen::Vector3f &offset) { transform.translate(offset); }

void Primitive::primitiveScale(const Eigen::Vector3f &sc) { transform.scale(sc); }

void Primitive::primitiveRotate(float angle, const Eigen::Vector3f &axis) { transform.rotate(angle, axis); }

void Primitive::primitiveTransform(const Eigen::Matrix4f &trans) {
    // Eigen::Vector3f translate_vec(trans(0, 3), trans(1, 3), trans(2, 3));
    // Eigen::Vector3f scale_vec;
    // Eigen::Matrix4f rotation = Eigen::Matrix4f::Identity();
    // for (int i = 0; i < 3; ++i) {
    //     for (int j = 0; j < 3; ++j) {
    //         rotation(i, j) = trans(i, j);
    //     }
    // }
    // for (int i = 0; i < 3; ++i) {
    //     scale_vec(i) = std::sqrt(rotation(0, i) * rotation(0, i) + rotation(1, i) * rotation(1, i) +
    //                              rotation(2, i) * rotation(2, i));
    // }
    // for (int i = 0; i < 3; ++i) {
    //     for (int j = 0; j < 3; ++j) {
    //         rotation(i, j) = rotation(i, j) / scale_vec(j);
    //     }
    // }
    // transform.scale(scale_vec);
    // transform.rotate(rotation);
    // transform.translate(translate_vec);
    transform.transform(trans);
}

void Primitive::setParent(Primitive *parent_) {
    if (parent == parent_)
        return;
    if (parent) {
        parent->removeChild(this);
    }
    if (parent_) {
        transform.setParent(&parent_->transform);
        parent_->addChild(this);
    } else {
        transform.setParent(nullptr);
    }
    parent = parent_;
}

void Primitive::createWidget(QWidget *widget, QGridLayout *layout, int &row, VernonLocker *locker) {
    VernonLocker *identifier = new VernonLocker("Identifier", widget);
    identifier->setSizePolicy(QSizePolicy::Expanding, QSizePolicy::Expanding);
    layout->addWidget(identifier, row, 0, 1, 4);
    ++row;
    if (reflection::TypeInfo<Primitive>::isMember("name")) {
        std::vector<std::pair<VernonWidgetType, QWidget *>> widgets;
        createWidgets(widget, "name", *this, widgets);
        QLabel *label = createLabel(widget, "Name");
        identifier->addItem(label);
        layout->addWidget(label, row, 0, 1, 1);
        int i = 1;
        for (auto &w : widgets) {
            if (w.first == Vernon_LineEdit) {
                static_cast<VernonLineEdit *>(w.second)->setText(QString(name.data()));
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
    if (reflection::TypeInfo<Primitive>::isMember("coord_mode")) {
        std::vector<std::pair<VernonWidgetType, QWidget *>> widgets;
        createWidgets(widget, "coord_mode", *this, widgets);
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
    if (reflection::TypeInfo<Primitive>::isMember("transform")) {
        transform.createWidget(widget, layout, row, trans);
    }
}

Primitive::~Primitive() {
    for (auto it = children.begin(); it != children.end();) {
        (it++)->second->setParent(parent);
    }
    if (parent) {
        parent->removeChild(this);
    }
}

} // namespace Vernon
