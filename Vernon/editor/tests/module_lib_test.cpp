#include "arch/ui_system/button.h"
#include "arch/ui_system/device_input.h"
#include "arch/ui_system/ui_element.h"
#include "arch/ui_system/widget.h"
#include "arch/ui_system/window.h"
#include "editor/module_lib.h"
#include "env.h"
#include "physics_engine/kinematics/link.h"
#include "tests/common.h"
#include "utils/format.hpp"
#include <any>
#include <memory>
#include <unordered_map>
#include <utility>
#include <vector>

using namespace vernon;

class EditorModuleTest : public AppTestEnvironment {};

TEST_F(EditorModuleTest, Register) { EditorModuleLibrary lib; }

#include "tinyxml2.h"
using namespace tinyxml2;
using namespace vernon::physics;

struct Field {
    std::string name;
    std::string type;
    std::unordered_map<std::string, std::string> attrs;
};

struct Module {
    // std::string name;
    void print() const {
        for (const auto &ext : extends) {
            std::cout << "extend=" << ext << std::endl;
        }
        for (const auto &field : fields) {
            std::cout << "field attr=" << field.first << std::endl;
            std::cout << "field name=" << field.second.name << std::endl;
            std::cout << "field type=" << field.second.type << std::endl;
        }
    }
    std::vector<std::string> extends;
    std::unordered_map<std::string, Field> fields;
};

struct PropertyChangedEvent {
    void *obj;
    void *ui_elem;
    Field field;
    std::any new_val;
};

class ModuleLib {
public:
    ModuleLib(const std::vector<std::string> files = {}) {
        for (const auto &path : files) {
            parse(path);
        }
    }
    void addFile(const std::string &file) { parse(file); }
    Module &getModule(const std::string &name) { return *modules_[name]; }

private:
    void parse(const std::string &file) {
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
                    std::vector<ConstView<std::string>> ext_list = split<std::string>(ext, ",");
                    for (auto &view : ext_list) {
                        module->extends.emplace_back(view.toValue());
                        std::cout << "has ext=" << module->extends.back() << std::endl;
                    }
                }
                parseModule(module_elem, module);
            }
            module_node = module_node->NextSibling();
        }
    }
    void traverseAttributes(XMLElement *elem, Field &field) {
        for (const XMLAttribute *attr = elem->FirstAttribute(); attr != nullptr; attr = attr->Next()) {
            const char *name = attr->Name();
            const char *value = attr->Value();
            if (std::string(name) == "type") {
                field.type = value;
            } else {
                field.attrs[name] = value;
            }
            printf("attr name = %s, value = %s\n", name, value);
        }
    }
    void parseModule(XMLElement *pelem, Module *pmod) {
        XMLNode *field_node = pelem->FirstChild();
        while (field_node) {
            std::string field_name(field_node->Value());
            XMLElement *field_elem = field_node->ToElement();
            std::cout << "field_name=" << field_name << std::endl;
            traverseAttributes(field_elem, pmod->fields[field_name]);
            if (field_name == "sub_module") {
                pmod->fields[field_name].type = "widget";
                auto iter = pmod->fields[field_name].attrs.find("ref");
                if (iter != pmod->fields[field_name].attrs.end()) {
                    /// TODO: auto infer path
                    parse(vernon_base_dir + "editor/" + iter->second);
                }
            }
            field_node = field_node->NextSibling();
        }
    }
    std::unordered_map<std::string, std::unique_ptr<Module>> modules_;
};

ModuleLib lib;
class InspectorTrait : public utils::EventBundle {
public:
    InspectorTrait(const std::string &module) {
        bindModule(module);
        addEventHandler<PropertyChangedEvent>(
            [this](const PropertyChangedEvent &event) { postEditChangeProperty(event); });
    }
    /// \brief modify property from code-level by call setProperty
    virtual void updateProperty(const PropertyChangedEvent &event) {}
    /// \brief modify from ui-level, and ui use event to notify
    virtual void postEditChangeProperty(const PropertyChangedEvent &event) {}
    template <typename T> void setField(void *obj, const std::string &field, T value) {
        //
        if (field_elems_.count(field)) {

            emit(PropertyChangedEvent{obj, field_elems_[field], Field{field, "text"}, std::move(value)});
        }
    }
    void createUIElement(void *obj, GUI &gui, UIElement *parent = nullptr) {
        if (parent == nullptr) {
            auto *wd = gui.buildElement<Window>(name_);
            createUIElement(obj, gui, lib.getModule(name_), wd);
            return;
        }
        // create widget
        auto *wd = gui.buildElement<Widget>(name_);
        parent->addChild(wd);
        createUIElement(obj, gui, lib.getModule(name_), wd);
    }

protected:
    void bindModule(const std::string &module) { name_ = module; }
    virtual void createUIElement(void *obj, GUI &gui, Module &module, UIElement *parent) {
        // general create ui function, allow to override
        for (const auto &mod : module.extends) {
            createUIElement(obj, gui, lib.getModule(mod), parent);
        }
        for (auto &field : module.fields) {
            if (field.second.type == "text") {
                auto *text = gui.buildElement<Text>(field.first);
                parent->addChild(text);
                field_elems_[field.first] = text;
                updateProperty(PropertyChangedEvent{obj, text, Field{field.first, field.second.type}});
            } else if (field.second.type == "button") {
                auto *btn = gui.buildElement<Button>(field.first);
                parent->addChild(btn);
                field_elems_[field.first] = btn;
                btn->addEventHandler<MouseEvent>(
                    [this](const MouseEvent &event) { std::cout << "btn clicked" << std::endl; });
            } else if (field.second.type == "color_picker") {
                // do nothing now
            }
            if (field.first == "sub_module") {
                std::string &sub_mod = field.second.attrs["name"];
                auto *wd = gui.buildElement<Widget>(sub_mod);
                parent->addChild(wd);
                field_elems_[sub_mod] = wd;
                createUIElement(obj, gui, lib.getModule(sub_mod), wd);
            }
        }
    }
    std::string name_;
    std::unordered_map<std::string, UIElement *> field_elems_;
};

class LinkInspector : public InspectorTrait {
public:
    LinkInspector() : InspectorTrait("Link") {}
    void updateProperty(const PropertyChangedEvent &event) override {
        auto *link = static_cast<kinematics::Link *>(event.obj);
        if (event.field.name == "name") {
            auto *text = static_cast<Text *>(event.ui_elem);
            text->setContent(utils::format("name: {}", link->name()));
        }
    }
    void postEditChangeProperty(const PropertyChangedEvent &event) override {
        auto *link = static_cast<kinematics::Link *>(event.obj);
        if (event.field.name == "name") {
            auto *text = static_cast<Text *>(event.ui_elem);
            auto new_val = std::any_cast<std::string>(event.new_val);
            link->name() = new_val;
            text->setContent(new_val);
        }
    }
};

TEST_F(EditorModuleTest, AutoGen) {
    lib.addFile(vernon_base_dir + "editor/object.xml");
    LinkInspector link_insp;
    GUI *gui = test_app.getGUI();
    auto *wd = gui->buildElement<Window>("test_main");
    kinematics::Link link("base_link");
    link_insp.createUIElement(&link, *gui, wd);
    link_insp.setField<std::string>(&link, "name", "new_link");
    test_app.run();
}