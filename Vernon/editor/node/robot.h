#ifndef VERNON_EDITOR_ROBOT_NODE_H
#define VERNON_EDITOR_ROBOT_NODE_H

#include "editor/module_lib.h"

namespace vernon {

class TransformAdaptor : public InspectorAdaptor {
public:
    using InspectorAdaptor::InspectorAdaptor;

protected:
    void fillVec3(void *obj, GUI &gui, UIElement *elem, const Field &field) override;
};

class PrimitiveAdaptor : public TransformAdaptor {
public:
    using TransformAdaptor::TransformAdaptor;

protected:
    void fillText(void *obj, GUI &gui, UIElement *elem, const Field &field) override;
};

class ObjectAdaptor : public PrimitiveAdaptor {
public:
    using PrimitiveAdaptor::PrimitiveAdaptor;

protected:
    void fillList(void *obj, GUI &gui, UIElement *elem, const Field &field) override;
};

class MaterialAdaptor : public InspectorAdaptor {
public:
    using InspectorAdaptor::InspectorAdaptor;

protected:
    void fillFloat(void *obj, GUI &gui, UIElement *elem, const Field &field) override;
    void fillColor2(void *obj, GUI &gui, UIElement *elem, const Field &field) override;
    void fillColor3(void *obj, GUI &gui, UIElement *elem, const Field &field) override;
    void fillColor4(void *obj, GUI &gui, UIElement *elem, const Field &field) override;
};

class MeshAdaptor : public PrimitiveAdaptor {
public:
    using PrimitiveAdaptor::PrimitiveAdaptor;

protected:
    void fillDict(void *obj, GUI &gui, UIElement *elem, const Field &field) override;
};

class LinkAdaptor : public ObjectAdaptor {
public:
    using ObjectAdaptor::ObjectAdaptor;

    void postEditChangeProperty(const PropertyChangedEvent &event) override;

protected:
    void fillFloat(void *obj, GUI &gui, UIElement *elem, const Field &field) override;
};

class JointAdaptor : public ObjectAdaptor {
public:
    using ObjectAdaptor::ObjectAdaptor;

    void postEditChangeProperty(const PropertyChangedEvent &event) override;
};

class ContinousJointAdaptor : public JointAdaptor {
public:
    using JointAdaptor::JointAdaptor;

protected:
    void fillVec3(void *obj, GUI &gui, UIElement *elem, const Field &field) override;
};

class RevoluteJointAdaptor : public ContinousJointAdaptor {
public:
    using ContinousJointAdaptor::ContinousJointAdaptor;

protected:
    void fillFloat(void *obj, GUI &gui, UIElement *elem, const Field &field) override;
};

} // namespace vernon

#endif