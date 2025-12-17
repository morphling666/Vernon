#include "module_lib.h"
#include "arch/ui_system/gui.h"
#include "arch/ui_system/number.h"
#include "arch/ui_system/ui_element.h"
#include "arch/ui_system/widget.h"
#include "env.h"

using namespace tinyxml2;
namespace vernon {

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
            field.type = value;
        } else {
            field.attrs[name] = value;
            if (name == "ref") {
                /// TODO: auto infer path
                parse(vernon_base_dir + "editor/" + value);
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

InspectorTrait::InspectorTrait(const std::string &module) {
    bindModule(module);
    addEventHandler<PropertyChangedEvent>([this](const PropertyChangedEvent &event) { postEditChangeProperty(event); });
}

void InspectorTrait::createUIElement(void *obj, GUI &gui, UIElement *parent) {
    field_elems_.clear();
    ModuleLib &lib = ModuleLib::instance();
    if (parent == nullptr) {
        auto *wd = gui.buildElement<Window>(name_);
        createUIElement(obj, gui, lib.getModule(name_), wd);
        return;
    }
    // create widget
    auto *wd = gui.buildElement<CollapsingHeader>(name_);
    parent->addChild(wd);
    createUIElement(obj, gui, lib.getModule(name_), wd);
}

void InspectorTrait::createUIElement(void *obj, GUI &gui, Module &module, UIElement *parent) {
    // general create ui function, allow to override
    ModuleLib &lib = ModuleLib::instance();
    for (const auto &mod : module.extends) {
        createUIElement(obj, gui, lib.getModule(mod), parent);
    }
    for (auto &field : module.fields) {
        UIElement *elem = nullptr;
        std::string field_name;
        if (field.second.type == "text") {
            // create text
            field_name = field.first;
            elem = createText(obj, gui, Field{field.first, field.second.type, field.second.attrs});
        } else if (field.second.type == "float") {
            // create float
            field_name = field.first;
            elem = createFloat(obj, gui, Field{field.first, field.second.type, field.second.attrs});
        } else if (field.second.type == "vec2") {
            // create vec2
            field_name = field.first;
            elem = createVec2(obj, gui, Field{field.first, field.second.type, field.second.attrs});
        } else if (field.second.type == "vec3") {
            // create vec3
            field_name = field.first;
            elem = createVec3(obj, gui, Field{field.first, field.second.type, field.second.attrs});
        } else if (field.second.type == "vec4") {
            // create vec4
            field_name = field.first;
            elem = createVec4(obj, gui, Field{field.first, field.second.type, field.second.attrs});
        } else if (field.second.type == "color2") {
            // create color2
            field_name = field.first;
            elem = createColor2(obj, gui, Field{field.first, field.second.type, field.second.attrs});
        } else if (field.second.type == "color3") {
            // create color3
            field_name = field.first;
            elem = createColor3(obj, gui, Field{field.first, field.second.type, field.second.attrs});
        } else if (field.second.type == "color4") {
            // create color4
            field_name = field.first;
            elem = createColor4(obj, gui, Field{field.first, field.second.type, field.second.attrs});
        } else if (field.second.type == "list") {
            // create color4
            field_name = field.first;
            elem = createList(obj, gui, Field{field.first, field.second.type, field.second.attrs});
        } else if (field.second.type == "dict") {
            // create color4
            field_name = field.first;
            elem = createDict(obj, gui, Field{field.first, field.second.type, field.second.attrs});
        } else if (field.second.type == "module") {
            // create widget
            field_name = field.first;
            auto *wd = gui.buildElement<CollapsingHeader>(field_name);
            parent->addChild(wd);
            field_elems_[field_name] = wd;
            const auto &sub_mod = field.second.attrs["name"];
            createUIElement(obj, gui, lib.getModule(sub_mod), wd);
        }

        if (elem != nullptr) {
            parent->addChild(elem);
            field_elems_[field_name] = elem;
        }
    }
}

UIElement *InspectorTrait::createText(void *obj, GUI &gui, const Field &field) {
    auto *text = gui.buildElement<Text>(field.name);
    fillText(obj, gui, text, field);
    return text;
}

UIElement *InspectorTrait::createFloat(void *obj, GUI &gui, const Field &field) {
    auto *fval = gui.buildElement<InputFloat1>(field.name);
    fillFloat(obj, gui, fval, field);
    return fval;
}

UIElement *InspectorTrait::createVec2(void *obj, GUI &gui, const Field &field) {
    auto *vec2 = gui.buildElement<InputFloat2>(field.name);
    fillVec2(obj, gui, vec2, field);
    return vec2;
}

UIElement *InspectorTrait::createVec3(void *obj, GUI &gui, const Field &field) {
    auto *vec3 = gui.buildElement<InputFloat3>(field.name);
    fillVec3(obj, gui, vec3, field);
    return vec3;
}

UIElement *InspectorTrait::createVec4(void *obj, GUI &gui, const Field &field) {
    auto *vec4 = gui.buildElement<InputFloat4>(field.name);
    fillVec4(obj, gui, vec4, field);
    return vec4;
}

UIElement *InspectorTrait::createColor2(void *obj, GUI &gui, const Field &field) {
    auto *color2 = gui.buildElement<ColorEdit2>(field.name);
    fillColor2(obj, gui, color2, field);
    return color2;
}

UIElement *InspectorTrait::createColor3(void *obj, GUI &gui, const Field &field) {
    auto *color3 = gui.buildElement<ColorEdit3>(field.name);
    fillColor3(obj, gui, color3, field);
    return color3;
}

UIElement *InspectorTrait::createColor4(void *obj, GUI &gui, const Field &field) {
    auto *color4 = gui.buildElement<ColorEdit4>(field.name);
    fillColor4(obj, gui, color4, field);
    return color4;
}

UIElement *InspectorTrait::createList(void *obj, GUI &gui, const Field &field) {
    auto *wd = gui.buildElement<CollapsingHeader>(field.name);
    fillList(obj, gui, wd, field);
    return wd;
}

UIElement *InspectorTrait::createDict(void *obj, GUI &gui, const Field &field) {
    auto *wd = gui.buildElement<CollapsingHeader>(field.name);
    fillDict(obj, gui, wd, field);
    return wd;
}

} // namespace vernon