#include "module_lib.h"
#include "arch/ui_system/gui.h"
#include "arch/ui_system/number.h"
#include "arch/ui_system/tree_view.h"
#include "arch/ui_system/ui_element.h"
#include "arch/ui_system/widget.h"
#include "editor/node/robot.h"
#include "env.h"
#include "physics_engine/kinematics/joint.h"
#include "physics_engine/kinematics/link.h"
#include "render/material/material.h"
#include "robotics/robot.h"
#include "scene/component/box_collider.hpp"
#include "scene/component/mesh_component.h"
#include <memory>
#include <unordered_map>

using namespace tinyxml2;
namespace vernon {

const std::unordered_map<std::string, FieldUIType> ui_type_map = {
    {"text", FieldUIType::Text},     {"float", FieldUIType::Float},   {"vec2", FieldUIType::Vec2},
    {"vec3", FieldUIType::Vec3},     {"vec4", FieldUIType::Vec4},     {"mat2", FieldUIType::Mat2},
    {"mat3", FieldUIType::Mat3},     {"mat4", FieldUIType::Mat4},     {"color2", FieldUIType::Color2},
    {"color3", FieldUIType::Color3}, {"color4", FieldUIType::Color4}, {"module", FieldUIType::Module},
    {"list", FieldUIType::List},     {"dict", FieldUIType::Dict},     {"tree", FieldUIType::Tree},
    {"graph", FieldUIType::Graph}};

void ModuleLib::loadBuiltin() {
    addFile({vernon_base_dir + "Vernon/editor/object.xml"});
    addFile({vernon_base_dir + "Vernon/editor/material.xml"});
    // bind
    bindAdaptor<utils::Transform3f, TransformAdaptor>("Transform");
    bindAdaptor<Primitive3f, PrimitiveAdaptor>("Prmitive3f");

    bindAdaptor<NonDeformableMeshComponent, MeshAdaptor>("Mesh");
    bindAdaptor<DeformableMeshComponent, MeshAdaptor>("Mesh");
    bindAdaptor<EditableMeshComponent, MeshAdaptor>("Mesh");

    bindAdaptor<Object, ObjectAdaptor>("Object");
    bindAdaptor<physics::kinematics::Link, LinkAdaptor>("Link");
    bindAdaptor<physics::kinematics::ContinousJoint, ContinousJointAdaptor>("ContinousJoint");
    bindAdaptor<physics::kinematics::RevoluteJoint, RevoluteJointAdaptor>("RevoluteJoint");
    bindAdaptor<physics::kinematics::FloatingJoint, ObjectAdaptor>("Object");

    bindAdaptor<robotics::Robot, ObjectAdaptor>("Object");

    bindAdaptor<render::Material, MaterialAdaptor>("Material");
    bindAdaptor<render::BlinnPhongMaterial, MaterialAdaptor>("BlinnPhongMaterial");
    bindAdaptor<render::PBRMaterial, MaterialAdaptor>("PBRMaterial");

    bindAdaptor<BoxColliderComponent<float, 3>, PrimitiveAdaptor>("Prmitive3f");
    bindAdaptor<SphereColliderComponent<float, 3>, PrimitiveAdaptor>("Prmitive3f");
    bindAdaptor<CapsuleColliderComponent<float, 3>, PrimitiveAdaptor>("Prmitive3f");
}

void ModuleLib::addFiles(const std::vector<std::string> &files) {
    for (const auto &file : files) {
        addFile(file);
    }
}

void ModuleLib::addFile(const std::string &file) { parse(file); }

Module &ModuleLib::getModule(const std::string &name) {
    auto it = modules_.find(name);
    if (it == modules_.end() || !it->second) {
        throw std::runtime_error("Module not found: " + name);
    }
    return *it->second;
}

void ModuleLib::parse(const std::string &file) {
    if (files_.count(file)) {
        // need not to repeat parse file
        return;
    }
    // record parsed files
    files_.insert(file);
    // parse xml
    std::cout << "parsing file=" << file << std::endl;
    tinyxml2::XMLDocument doc_;
    doc_.LoadFile(file.c_str());
    XMLElement *root_elem = doc_.RootElement();
    XMLNode *module_node = root_elem->FirstChild();
    while (module_node) {
        std::string in_type(module_node->Value());
        XMLElement *module_elem = module_node->ToElement();
        std::string mod_name(module_elem->Attribute("name"));
        if (!modules_.count(mod_name)) {
            std::cout << "mod_name=" << mod_name << std::endl;
            modules_[mod_name] = std::make_unique<Module>();
            Module *module = modules_[mod_name].get();
            module->name = mod_name;
            if (const auto *ext = module_elem->Attribute("extends")) {
                std::string ext_str(ext);
                std::vector<ConstView<std::string>> ext_list = split<std::string>(ext_str, ",");
                for (const auto &view : ext_list) {
                    module->extends.emplace_back(view.toValue());
                    std::cout << "has ext=" << module->extends.back() << std::endl;
                }
            }
            parseModule(module_elem, module);
        }
        module_node = module_node->NextSibling();
    }
}

void ModuleLib::traverseAttributes(XMLElement *elem, Field &field) {
    std::cout << "field name=" << field.name << std::endl;
    for (const XMLAttribute *attr = elem->FirstAttribute(); attr != nullptr; attr = attr->Next()) {
        std::string name(attr->Name());
        std::string value(attr->Value());
        if (name == "type") {
            field.ui_type = ui_type_map.at(value);
        } else {
            field.attrs[name] = value;
            if (name == "ref") {
                /// TODO: auto infer path
                parse(vernon_base_dir + "Vernon/editor/" + value);
            }
        }
        // std::cout << "field name=" << field.name << std::endl;
        std::cout << "attr name=" << name << ",value=" << value << std::endl;
    }
}
void ModuleLib::parseModule(XMLElement *pelem, Module *pmod) {
    XMLNode *field_node = pelem->FirstChild();
    while (field_node) {
        std::string field_name(field_node->Value());
        XMLElement *field_elem = field_node->ToElement();
        // std::cout << "field_name=" << field_name << std::endl;
        pmod->fields[field_name].name = field_name;
        traverseAttributes(field_elem, pmod->fields[field_name]);
        // next node
        field_node = field_node->NextSibling();
    }
}

InspectorAdaptor::InspectorAdaptor() {}

UIElement *InspectorAdaptor::createText(void *obj, GUI &gui, const Field &field) {
    auto *text = gui.buildElement<Text>(field.name);
    fillText(obj, gui, text, field);
    return text;
}

UIElement *InspectorAdaptor::createFloat(void *obj, GUI &gui, const Field &field) {
    auto *fval = gui.buildElement<InputFloat1>(field.name);
    fillFloat(obj, gui, fval, field);
    return fval;
}

UIElement *InspectorAdaptor::createVec2(void *obj, GUI &gui, const Field &field) {
    auto *vec2 = gui.buildElement<InputFloat2>(field.name);
    fillVec2(obj, gui, vec2, field);
    return vec2;
}

UIElement *InspectorAdaptor::createVec3(void *obj, GUI &gui, const Field &field) {
    auto *vec3 = gui.buildElement<InputFloat3>(field.name);
    fillVec3(obj, gui, vec3, field);
    return vec3;
}

UIElement *InspectorAdaptor::createVec4(void *obj, GUI &gui, const Field &field) {
    auto *vec4 = gui.buildElement<InputFloat4>(field.name);
    fillVec4(obj, gui, vec4, field);
    return vec4;
}

UIElement *InspectorAdaptor::createColor2(void *obj, GUI &gui, const Field &field) {
    auto *color2 = gui.buildElement<ColorEdit2>(field.name);
    fillColor2(obj, gui, color2, field);
    return color2;
}

UIElement *InspectorAdaptor::createColor3(void *obj, GUI &gui, const Field &field) {
    auto *color3 = gui.buildElement<ColorEdit3>(field.name);
    fillColor3(obj, gui, color3, field);
    return color3;
}

UIElement *InspectorAdaptor::createColor4(void *obj, GUI &gui, const Field &field) {
    auto *color4 = gui.buildElement<ColorEdit4>(field.name);
    fillColor4(obj, gui, color4, field);
    return color4;
}

UIElement *InspectorAdaptor::createList(void *obj, GUI &gui, const Field &field) {
    auto *wd = gui.buildElement<TreeNode>(field.name, TreeNode::DefaultOpen | TreeNode::Framed);
    fillList(obj, gui, wd, field);
    return wd;
}

UIElement *InspectorAdaptor::createDict(void *obj, GUI &gui, const Field &field) {
    auto *wd = gui.buildElement<TreeNode>(field.name, TreeNode::DefaultOpen | TreeNode::Framed);
    fillDict(obj, gui, wd, field);
    return wd;
}

Inspector::Inspector() {}

UIElement *Inspector::createUIElement(void *obj, GUI &gui, InspectorAdaptor *adaptor, const Module &module) {
    ModuleLib &lib = ModuleLib::instance();
    auto *node = gui.buildElement<TreeNode>(module.name, TreeNode::DefaultOpen | TreeNode::Framed);
    createUIElement(obj, gui, adaptor, module, node);
    return node;
}

void Inspector::createUIElement(void *obj, GUI &gui, InspectorAdaptor *adaptor, const Module &module,
                                UIElement *parent) {
    // general create ui function, allow to override
    ModuleLib &lib = ModuleLib::instance();
    for (const auto &mod : module.extends) {
        createUIElement(obj, gui, adaptor, lib.getModule(mod), parent);
    }
    for (const auto &field : module.fields) {
        UIElement *elem = nullptr;
        std::string field_name;
        if (field.second.ui_type == FieldUIType::Text) {
            // create text
            field_name = field.first;
            elem = adaptor->createText(obj, gui, field.second);
        } else if (field.second.ui_type == FieldUIType::Float) {
            // create float
            field_name = field.first;
            elem = adaptor->createFloat(obj, gui, field.second);
        } else if (field.second.ui_type == FieldUIType::Vec2) {
            // create vec2
            field_name = field.first;
            elem = adaptor->createVec2(obj, gui, field.second);
        } else if (field.second.ui_type == FieldUIType::Vec3) {
            // create vec3
            field_name = field.first;
            elem = adaptor->createVec3(obj, gui, field.second);
        } else if (field.second.ui_type == FieldUIType::Vec4) {
            // create vec4
            field_name = field.first;
            elem = adaptor->createVec4(obj, gui, field.second);
        } else if (field.second.ui_type == FieldUIType::Color2) {
            // create color2
            field_name = field.first;
            elem = adaptor->createColor2(obj, gui, field.second);
        } else if (field.second.ui_type == FieldUIType::Color3) {
            // create color3
            field_name = field.first;
            elem = adaptor->createColor3(obj, gui, field.second);
        } else if (field.second.ui_type == FieldUIType::Color4) {
            // create color4
            field_name = field.first;
            elem = adaptor->createColor4(obj, gui, field.second);
        } else if (field.second.ui_type == FieldUIType::List) {
            // create color4
            field_name = field.first;
            elem = adaptor->createList(obj, gui, field.second);
        } else if (field.second.ui_type == FieldUIType::Dict) {
            // create color4
            field_name = field.first;
            elem = adaptor->createDict(obj, gui, field.second);
        } else if (field.second.ui_type == FieldUIType::Module) {
            // create widget
            field_name = field.first;
            auto *node = gui.buildElement<TreeNode>(field_name, TreeNode::DefaultOpen | TreeNode::Framed);
            parent->addChild(node);
            field_elems_[obj][field_name] = node;
            const auto &sub_mod = field.second.attrs.at("name");
            createUIElement(obj, gui, adaptor, lib.getModule(sub_mod), node);
        }

        if (elem != nullptr) {
            parent->addChild(elem);
            field_elems_[obj][field_name] = elem;
        }
    }
}

} // namespace vernon