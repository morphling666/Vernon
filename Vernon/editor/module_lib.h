#ifndef VERNON_EDITOR_MODULE_H
#define VERNON_EDITOR_MODULE_H

#include "arch/ui_system/ui_element.h"
#include "tinyxml2.h"
#include "utils/common.hpp"
#include <any>
#include <string>
#include <unordered_map>
#include <unordered_set>
#include <vector>

namespace vernon {

struct Field {
    std::string name;
    std::string type;
    std::unordered_map<std::string, std::string> attrs;
};

struct Module {
    // std::string name;
    std::vector<std::string> extends;
    std::unordered_map<std::string, Field> fields;
};

struct PropertyChangedEvent {
    void *obj;
    void *ui_elem;
    Field field;
    std::any new_val;
};

class ModuleLib : public Singleton<ModuleLib> {
public:
    void addFiles(const std::vector<std::string> &files);
    void addFile(const std::string &file);
    Module &getModule(const std::string &name);

private:
    void parse(const std::string &file);

    void traverseAttributes(tinyxml2::XMLElement *elem, Field &field);

    void parseModule(tinyxml2::XMLElement *pelem, Module *pmod);

    std::unordered_set<std::string> files_;
    std::unordered_map<std::string, std::unique_ptr<Module>> modules_;
};

class InspectorTrait : public utils::EventBundle {
public:
    InspectorTrait(const std::string &module);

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
    void createUIElement(void *obj, GUI &gui, UIElement *parent = nullptr);

protected:
    void bindModule(const std::string &module) { name_ = module; }
    virtual void createUIElement(void *obj, GUI &gui, Module &module, UIElement *parent);

    UIElement *createText(void *obj, GUI &gui, const Field &field);

    UIElement *createFloat(void *obj, GUI &gui, const Field &field);
    UIElement *createVec2(void *obj, GUI &gui, const Field &field);
    UIElement *createVec3(void *obj, GUI &gui, const Field &field);
    UIElement *createVec4(void *obj, GUI &gui, const Field &field);

    UIElement *createColor2(void *obj, GUI &gui, const Field &field);
    UIElement *createColor3(void *obj, GUI &gui, const Field &field);
    UIElement *createColor4(void *obj, GUI &gui, const Field &field);

    UIElement *createList(void *obj, GUI &gui, const Field &field);
    UIElement *createDict(void *obj, GUI &gui, const Field &field);

    virtual void fillText(void *obj, GUI &gui, UIElement *elem, const Field &field) {}

    virtual void fillFloat(void *obj, GUI &gui, UIElement *elem, const Field &field) {}
    virtual void fillVec2(void *obj, GUI &gui, UIElement *elem, const Field &field) {}
    virtual void fillVec3(void *obj, GUI &gui, UIElement *elem, const Field &field) {}
    virtual void fillVec4(void *obj, GUI &gui, UIElement *elem, const Field &field) {}

    virtual void fillColor2(void *obj, GUI &gui, UIElement *elem, const Field &field) {}
    virtual void fillColor3(void *obj, GUI &gui, UIElement *elem, const Field &field) {}
    virtual void fillColor4(void *obj, GUI &gui, UIElement *elem, const Field &field) {}

    virtual void fillList(void *obj, GUI &gui, UIElement *elem, const Field &field) {}
    virtual void fillDict(void *obj, GUI &gui, UIElement *elem, const Field &field) {}

    std::string name_;
    std::unordered_map<std::string, UIElement *> field_elems_;
};

} // namespace vernon

#endif