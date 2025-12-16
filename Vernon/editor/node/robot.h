#ifndef VERNON_EDITOR_ROBOT_NODE_H
#define VERNON_EDITOR_ROBOT_NODE_H

#include "editor/module_lib.h"

namespace vernon {

class TransformInspector : public InspectorTrait {
public:
    using InspectorTrait::InspectorTrait;

protected:
    void fillVec3(void *obj, GUI &gui, UIElement *elem, const Field &field) override;
};

class PrimitiveInspector : public TransformInspector {
public:
    using TransformInspector::TransformInspector;

protected:
    void fillText(void *obj, GUI &gui, UIElement *elem, const Field &field) override;
};

class ObjectInspector : public PrimitiveInspector {
public:
    using PrimitiveInspector::PrimitiveInspector;

protected:
    void fillList(void *obj, GUI &gui, UIElement *elem, const Field &field) override;
};

class MaterialInspector : public InspectorTrait {
public:
    using InspectorTrait::InspectorTrait;

protected:
    void fillFloat(void *obj, GUI &gui, UIElement *elem, const Field &field) override;
    void fillColor2(void *obj, GUI &gui, UIElement *elem, const Field &field) override;
    void fillColor3(void *obj, GUI &gui, UIElement *elem, const Field &field) override;
    void fillColor4(void *obj, GUI &gui, UIElement *elem, const Field &field) override;
};

class MeshInspector : public PrimitiveInspector {
public:
    using PrimitiveInspector::PrimitiveInspector;

protected:
    void fillDict(void *obj, GUI &gui, UIElement *elem, const Field &field) override;
};

class LinkInspector : public ObjectInspector {
public:
    using ObjectInspector::ObjectInspector;

    void postEditChangeProperty(const PropertyChangedEvent &event) override;

protected:
    void fillFloat(void *obj, GUI &gui, UIElement *elem, const Field &field) override;
};

class JointInspector : public ObjectInspector {
public:
    using ObjectInspector::ObjectInspector;

    void postEditChangeProperty(const PropertyChangedEvent &event) override;
};

class ContinousJointInspector : public JointInspector {
public:
    using JointInspector::JointInspector;

protected:
    void fillVec3(void *obj, GUI &gui, UIElement *elem, const Field &field) override;
};

class RevoluteJointInspector : public ContinousJointInspector {
public:
    using ContinousJointInspector::ContinousJointInspector;

protected:
    void fillFloat(void *obj, GUI &gui, UIElement *elem, const Field &field) override;
};

} // namespace vernon

#endif