#include "Scene.h"

namespace Vernon {

Object::Object(Primitive *parent_) : Primitive(parent_), colidable(false), freeze(false), transparency(0.0) {}

Object::Object(const Object &obj) {
    name = obj.name;
    trait = obj.trait;
    viewers = obj.viewers;
    aabb = obj.aabb;
    centroid = obj.centroid;
    transform = obj.transform;
    colidable = obj.colidable;
    freeze = obj.freeze;
    transparency = obj.transparency;
    parent = obj.parent;
}

Object &Object::operator=(const Object &obj) {
    name = obj.name;
    trait = obj.trait;
    viewers = obj.viewers;
    aabb = obj.aabb;
    centroid = obj.centroid;
    transform = obj.transform;
    colidable = obj.colidable;
    freeze = obj.freeze;
    parent = obj.parent;
    transparency = obj.transparency;
    return *this;
}

void Object::renderVertex() {}

void Object::renderEdge() {}

void Object::renderFace() {}

void Object::renderNormal() {}

void Object::renderGeodesic() {}

void Object::renderSilhouette() {}

void Object::render(int renderMode) {
    if (renderMode & ENABLE_FACE)
        renderFace();
    if (renderMode & ENABLE_EDGE) {
        renderEdge();
        // renderNormal();
    }
    if (renderMode & ENABLE_NORMAL)
        renderNormal();
    if (renderMode & ENABLE_VERTEX)
        renderVertex();
    if (renderMode & ENABLE_GEODESIC)
        renderGeodesic();
}

void Object::generateUV() {}

void Object::smooth(int level, bool is_global) {}

void Object::subdivision(SubdivisionType type, int level) {}

void Object::generateLOD(int level) {}

void Object::createWidget(QWidget *widget, QGridLayout *layout, int &row, VernonLocker *locker) {
    Primitive::createWidget(widget, layout, row, locker);
    if (reflection::TypeInfo<Object>::isMember("colidable")) {
        std::vector<std::pair<VernonWidgetType, QWidget *>> widgets;
        createWidgets(widget, "colidable", *this, widgets);
        QLabel *label = createLabel(widget, "Colidable");
        layout->addWidget(label, row, 0, 1, 1);
        int i = 1;
        for (auto &w : widgets) {
            if (w.first == Vernon_CheckBox) {
                static_cast<VernonCheckBox *>(w.second)->setChecked(colidable);
                layout->addWidget(w.second, row, i, 1, 3);
            }
            ++i;
        }
        ++row;
    }
    if (reflection::TypeInfo<Object>::isMember("freeze")) {
        std::vector<std::pair<VernonWidgetType, QWidget *>> widgets;
        createWidgets(widget, "freeze", *this, widgets);
        QLabel *label = createLabel(widget, "Freeze");
        layout->addWidget(label, row, 0, 1, 1);
        int i = 1;
        for (auto &w : widgets) {
            if (w.first == Vernon_CheckBox) {
                static_cast<VernonCheckBox *>(w.second)->setChecked(freeze);
                layout->addWidget(w.second, row, i, 1, 3);
            }
            ++i;
        }
        ++row;
    }
    if (reflection::TypeInfo<Object>::isMember("transparency")) {
        std::vector<std::pair<VernonWidgetType, QWidget *>> widgets;
        createWidgets(widget, "transparency", *this, widgets);
        QLabel *label = createLabel(widget, "Transparency");
        layout->addWidget(label, row, 0, 1, 1);
        int i = 1;
        for (auto &w : widgets) {
            if (w.first == Vernon_HorizontalSlider) {
                static_cast<VernonSlider *>(w.second)->value_changed_handler = [&](int val) {
                    transparency = static_cast<float>(val) / 255.0f;
                };
                static_cast<VernonSlider *>(w.second)->setValue(transparency * 255);
                layout->addWidget(w.second, row, i, 1, 2);
            }
            ++i;
        }
        ++row;
    }
}

void Object::addToScene(Scene *scene) { viewers = scene; }

} // namespace Vernon
