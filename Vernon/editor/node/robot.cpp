#include "robot.h"
#include "arch/ui_system/number.h"
#include "arch/ui_system/text.h"
#include "arch/ui_system/widget.h"
#include "editor/module_lib.h"
#include "physics_engine/kinematics/joint.h"
#include "physics_engine/kinematics/link.h"
#include "render/material/material.h"
#include "robotics/robot.h"
#include "scene/component/mesh_component.h"
#include "scene/component/primitive.h"
#include "scene/object.h"

using namespace vernon::physics;

namespace vernon {

void TransformInspector::fillVec3(void *obj, GUI &gui, UIElement *elem, const Field &field) {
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

void PrimitiveInspector::fillText(void *obj, GUI &gui, UIElement *elem, const Field &field) {
    auto *primitive = static_cast<Primitive3f *>(obj);
    if (field.name == "name") {
        auto *text = static_cast<Text *>(elem);
        text->setContent(utils::format("name: {}", primitive->name()));
    }
}

void MaterialInspector::fillFloat(void *obj, GUI &gui, UIElement *elem, const Field &field) {
    auto *material = static_cast<render::Material *>(obj);
    if (auto *bl = dynamic_cast<render::BlinnPhongMaterial *>(material)) {
        if (field.name == "ni") {
            auto *input = static_cast<InputFloat1 *>(elem);
            input->setValue(Eigen::Vector<float, 1>(bl->Ni));
        } else if (field.name == "shininess") {
            auto *input = static_cast<InputFloat1 *>(elem);
            input->setValue(Eigen::Vector<float, 1>(bl->shininess));
        }
    }
}

void MaterialInspector::fillColor2(void *obj, GUI &gui, UIElement *elem, const Field &field) {
    auto *material = static_cast<render::Material *>(obj);
    if (auto *pbr = dynamic_cast<render::PBRMaterial *>(material)) {
        if (field.name == "roughness_metalic") {
            auto *input = static_cast<ColorEdit2 *>(elem);
            input->setValue(Eigen::Vector2f(pbr->roughness, pbr->metallic));
        }
    }
}

void MaterialInspector::fillColor3(void *obj, GUI &gui, UIElement *elem, const Field &field) {}

void MaterialInspector::fillColor4(void *obj, GUI &gui, UIElement *elem, const Field &field) {
    auto *material = static_cast<render::Material *>(obj);
    // std::cout << "material tyoe id=" << typeid(*material).name() << std::endl;
    if (auto *bl = dynamic_cast<render::BlinnPhongMaterial *>(material)) {
        if (field.name == "diffusion") {
            auto *input = static_cast<ColorEdit4 *>(elem);
            Eigen::Vector4f diffuse(1, 1, 1, 1);
            diffuse.segment<3>(0) = bl->diffuse_color;
            input->setValue(std::move(diffuse));
        } else if (field.name == "specular") {
            auto *input = static_cast<ColorEdit4 *>(elem);
            Eigen::Vector4f specular(1, 1, 1, 1);
            specular.segment<3>(0) = bl->specular_color;
            input->setValue(std::move(specular));
        }
    } else if (auto *pbr = dynamic_cast<render::PBRMaterial *>(material)) {
        if (field.name == "albedo") {
            auto *input = static_cast<ColorEdit4 *>(elem);
            input->setValue(Eigen::Vector4f::Zero());
        } else if (field.name == "specular") {
            auto *input = static_cast<ColorEdit4 *>(elem);
            input->setValue(Eigen::Vector4f::Zero());
        }
    }
}

void MeshInspector::fillDict(void *obj, GUI &gui, UIElement *elem, const Field &field) {
    auto *prim = static_cast<Primitive3f *>(obj);
    // std::cout << "mesh tyoe id=" << typeid(*prim).name() << std::endl;
    if (field.name == "materials") {
        if (auto *mesh = dynamic_cast<NonDeformableMeshComponent *>(prim)) {
            for (const auto &mat : mesh->materials()) {
                auto *material = const_cast<render::Material *>(mat.second.read());
                if (auto *bl = dynamic_cast<render::BlinnPhongMaterial *>(material)) {
                    MaterialInspector insp("BlinnPhongMaterial");
                    insp.createUIElement(material, gui, elem);
                } else if (auto *pbr = dynamic_cast<render::PBRMaterial *>(material)) {
                    MaterialInspector insp("PBRMaterial");
                    insp.createUIElement(material, gui, elem);
                }
            }
        } else if (auto *mesh = dynamic_cast<DeformableMeshComponent *>(prim)) {
            for (const auto &mat : mesh->materials()) {
                auto *material = const_cast<render::Material *>(mat.second.read());
                if (auto *bl = dynamic_cast<render::BlinnPhongMaterial *>(material)) {
                    MaterialInspector insp("BlinnPhongMaterial");
                    insp.createUIElement(material, gui, elem);
                } else if (auto *pbr = dynamic_cast<render::PBRMaterial *>(material)) {
                    MaterialInspector insp("PBRMaterial");
                    insp.createUIElement(material, gui, elem);
                }
            }
        } else if (auto *mesh = dynamic_cast<EditableMeshComponent *>(prim)) {
            for (const auto &mat : mesh->materials()) {
                auto *material = const_cast<render::Material *>(mat.second.read());
                if (auto *bl = dynamic_cast<render::BlinnPhongMaterial *>(material)) {
                    MaterialInspector insp("BlinnPhongMaterial");
                    insp.createUIElement(material, gui, elem);
                } else if (auto *pbr = dynamic_cast<render::PBRMaterial *>(material)) {
                    MaterialInspector insp("PBRMaterial");
                    insp.createUIElement(material, gui, elem);
                }
            }
        }
    }
}

void ObjectInspector::fillList(void *obj, GUI &gui, UIElement *elem, const Field &field) {
    auto *object = static_cast<Object *>(obj);
    if (field.name == "geometry") {
        MeshInspector insp("Mesh");
        object->geometries().visit([this, &insp, &gui, elem](auto &&comp) {
            // create mesh component
            insp.createUIElement(comp, gui, elem);
        });
    }
}

void LinkInspector::fillFloat(void *obj, GUI &gui, UIElement *elem, const Field &field) {
    auto *link = static_cast<kinematics::Link *>(obj);
    if (field.name == "mass") {
        auto *input = static_cast<InputFloat1 *>(elem);
        input->setValue(Eigen::Vector<float, 1>(link->mass()));
    }
}

void LinkInspector::postEditChangeProperty(const PropertyChangedEvent &event) {
    auto *link = static_cast<kinematics::Link *>(event.obj);
    if (event.field.name == "name") {
        auto *text = static_cast<Text *>(event.ui_elem);
        auto new_val = std::any_cast<std::string>(event.new_val);
        link->name() = new_val;
        text->setContent(new_val);
    }
}

void JointInspector::postEditChangeProperty(const PropertyChangedEvent &event) {
    auto *joint = static_cast<kinematics::Joint *>(event.obj);
    if (event.field.name == "name") {
        auto *text = static_cast<Text *>(event.ui_elem);
        text->setContent(utils::format("name: {}", joint->name()));
    }
}

void ContinousJointInspector::fillVec3(void *obj, GUI &gui, UIElement *elem, const Field &field) {
    JointInspector::fillVec3(obj, gui, elem, field);
    auto *joint = static_cast<kinematics::ContinousJoint *>(obj);
    if (field.name == "axis") {
        auto *input = static_cast<InputFloat3 *>(elem);
        input->setValue(joint->axis());
    }
}

void RevoluteJointInspector::fillFloat(void *obj, GUI &gui, UIElement *elem, const Field &field) {
    JointInspector::fillFloat(obj, gui, elem, field);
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