#include "robot.h"
#include "arch/ui_system/gui.h"
#include "arch/ui_system/number.h"
#include "arch/ui_system/text.h"
#include "arch/ui_system/tree_view.h"
#include "editor/module_lib.h"
#include "physics_engine/kinematics/joint.h"
#include "physics_engine/kinematics/link.h"
#include "robotics/robot.h"
#include "scene/component/mesh_component.h"
#include "scene/component/primitive.h"
#include "scene/object.h"
#include "utils/format.hpp"

using namespace vernon::physics;

namespace vernon {

void TransformAdaptor::fillVec3(void *obj, GUI &gui, UIElement *elem, const Field &field) {
    auto *transform = static_cast<utils::Transform3f *>(obj);
    if (field.name == "translate") {
        auto *input = static_cast<InputFloat3 *>(elem);
        input->setValue(transform->relativeOrigin());
    }
    if (field.name == "rotate") {
        auto *input = static_cast<InputFloat3 *>(elem);
        input->setValue(transform->relativeAxis().eulerAngles(2, 1, 0));
    }
    if (field.name == "scale") {
        auto *input = static_cast<InputFloat3 *>(elem);
        input->setValue(transform->frame().localScale());
    }
}

void PrimitiveAdaptor::fillText(void *obj, GUI &gui, UIElement *elem, const Field &field) {
    auto *primitive = static_cast<Primitive3f *>(obj);
    if (field.name == "name") {
        auto *text = static_cast<Text *>(elem);
        text->setContent(utils::format("name: {}", primitive->name()));
    }
}

void MeshAdaptor::fillDict(void *obj, GUI &gui, UIElement *elem, const Field &field) {
    if (field.name != "materials") {
        return;
    }
    const auto *mesh = dynamic_cast<const MeshComponent *>(static_cast<Primitive3f *>(obj));
    if (mesh == nullptr) {
        return;
    }
    const auto row = mesh->mesh().row();
    // Material instances are immutable, so they show as text rather than as editable modules.
    for (const auto &[slot, material] : mesh->materials()) {
        const std::vector<std::string> *names =
            row ? &geometry::materialSlotNames(row.unwrap().get().value.mesh->attributes()) : nullptr;
        const std::string slot_name = names != nullptr && slot < names->size() && !(*names)[slot].empty()
                                          ? (*names)[slot]
                                          : utils::format("slot {}", slot);
        auto *node = gui.buildElement<TreeNode>(slot_name, TreeNode::DefaultOpen | TreeNode::Framed);
        elem->addChild(node);
        if (material == nullptr) {
            continue;
        }
        auto *id = gui.buildElement<Text>("material");
        id->setContent(utils::format("material: {}", material->material().id().string()));
        node->addChild(id);
        auto *parameters = gui.buildElement<Text>("parameters");
        parameters->setContent(material->parameters().dump(2));
        node->addChild(parameters);
    }
}

void ObjectAdaptor::fillList(void *obj, GUI &gui, UIElement *elem, const Field &field) {
    auto *object = static_cast<Object *>(obj);
    if (field.name == "geometry") {
        Inspector insp;
        object->geometries().visitOf<MeshComponent>([this, &insp, &gui, elem](auto &&comp) {
            // create mesh component
            auto *node = gui.buildElement<TreeNode>(comp->name(), TreeNode::DefaultOpen | TreeNode::Framed);
            elem->addChild(node);
            insp.createUIElement(comp, gui, node);
        });
    }
}

void LinkAdaptor::fillFloat(void *obj, GUI &gui, UIElement *elem, const Field &field) {
    auto *link = static_cast<kinematics::Link *>(obj);
    if (field.name == "mass") {
        auto *input = static_cast<InputFloat1 *>(elem);
        input->setValue(Eigen::Vector<float, 1>(link->mass()));
    }
}

void LinkAdaptor::postEditChangeProperty(const PropertyChangedEvent &event) {
    auto *link = static_cast<kinematics::Link *>(event.obj);
    if (event.field.name == "name") {
        auto *text = static_cast<Text *>(event.ui_elem);
        auto new_val = std::any_cast<std::string>(event.new_val);
        link->name() = new_val;
        text->setContent(new_val);
    }
}

void JointAdaptor::postEditChangeProperty(const PropertyChangedEvent &event) {
    auto *joint = static_cast<kinematics::Joint *>(event.obj);
    if (event.field.name == "name") {
        auto *text = static_cast<Text *>(event.ui_elem);
        text->setContent(utils::format("name: {}", joint->name()));
    }
}

void ContinousJointAdaptor::fillVec3(void *obj, GUI &gui, UIElement *elem, const Field &field) {
    JointAdaptor::fillVec3(obj, gui, elem, field);
    auto *joint = static_cast<kinematics::ContinousJoint *>(obj);
    if (field.name == "axis") {
        auto *input = static_cast<InputFloat3 *>(elem);
        input->setValue(joint->axis());
    }
}

void RevoluteJointAdaptor::fillFloat(void *obj, GUI &gui, UIElement *elem, const Field &field) {
    JointAdaptor::fillFloat(obj, gui, elem, field);
    auto *joint = static_cast<kinematics::RevoluteJoint *>(obj);
    if (field.name == "lower_limit") {
        auto *input = static_cast<InputFloat1 *>(elem);
        input->setValue(Eigen::Vector<float, 1>(joint->limit().lower));
    } else if (field.name == "upper_limit") {
        auto *input = static_cast<InputFloat1 *>(elem);
        input->setValue(Eigen::Vector<float, 1>(joint->limit().upper));
    }
}

} // namespace vernon