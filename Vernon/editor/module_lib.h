#ifndef VERNON_EDITOR_MODULE_H
#define VERNON_EDITOR_MODULE_H

#include "arch/ui_system/ui_element.h"
#include "tinyxml2.h"
#include "utils/common.hpp"
#include <any>
#include <functional>
#include <memory>
#include <string>
#include <typeindex>
#include <unordered_map>
#include <unordered_set>
#include <vector>

namespace vernon {

enum class FieldUIType {
    Text,
    Float,
    Vec2,
    Vec3,
    Vec4,
    Mat2,
    Mat3,
    Mat4,
    Color2,
    Color3,
    Color4,
    Module,
    List,
    Dict,
    Tree,
    Graph
};

struct Field {
    std::string name;
    // data type
    FieldUIType ui_type;
    // attrs
    std::unordered_map<std::string, std::string> attrs;
    /// TODO: auto-gen reflection code
    std::function<void(void *, UIElement *)> setter;
    std::function<void(void *, UIElement *)> getter;
};

struct Module {
    std::string name;
    std::vector<std::string> extends;
    std::unordered_map<std::string, Field> fields;
};

struct PropertyChangedEvent {
    void *obj;
    void *ui_elem;
    Field field;
    std::any new_val;
};

class InspectorAdaptor;

class ModuleLib : public Singleton<ModuleLib> {
public:
    void loadBuiltin();
    void addFiles(const std::vector<std::string> &files);
    void addFile(const std::string &file);
    Module &getModule(const std::string &name);
    template <typename T, typename AdaptorTy> void bindAdaptor(const std::string &mod) {
        typeid_map_[std::type_index(typeid(T))] = mod;
        adaptors_[mod] = std::make_unique<AdaptorTy>();
    }
    const std::string &getVType(const std::type_index &index) const { return typeid_map_.at(index); }
    InspectorAdaptor *getAdaptor(const std::type_index &index) {
        const std::string &mod = typeid_map_.at(index);
        return adaptors_[mod].get();
    }

private:
    void parse(const std::string &file);

    void traverseAttributes(tinyxml2::XMLElement *elem, Field &field);

    void parseModule(tinyxml2::XMLElement *pelem, Module *pmod);

    std::unordered_set<std::string> files_;
    std::unordered_map<std::type_index, std::string> typeid_map_;
    std::unordered_map<std::string, std::unique_ptr<InspectorAdaptor>> adaptors_;
    std::unordered_map<std::string, std::unique_ptr<Module>> modules_;
};

class InspectorAdaptor : public utils::EventBundle {
public:
    InspectorAdaptor();

    /// \brief modify property from code-level by call setProperty
    virtual void updateProperty(const PropertyChangedEvent &event) {}
    /// \brief modify from ui-level, and ui use event to notify
    virtual void postEditChangeProperty(const PropertyChangedEvent &event) {}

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

protected:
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
};

class Inspector : public utils::EventBundle {
public:
    Inspector();
    ///\brief set field from code ang let ui update
    template <typename T> void setField(void *obj, UIElement *elem, const Field &field, T value) {
        // emit field
    }
    template <typename T> UIElement *createUIElement(T *obj, GUI &gui) {
        field_elems_.clear();
        ModuleLib &lib = ModuleLib::instance();
        const auto &vtype = lib.getVType(std::type_index(typeid(*obj)));
        InspectorAdaptor *adaptor = lib.getAdaptor(std::type_index(typeid(*obj)));
        return createUIElement(obj, gui, adaptor, lib.getModule(vtype));
    }
    template <typename T> void createUIElement(T *obj, GUI &gui, UIElement *parent) {
        field_elems_.clear();
        ModuleLib &lib = ModuleLib::instance();
        const auto &vtype = lib.getVType(std::type_index(typeid(*obj)));
        InspectorAdaptor *adaptor = lib.getAdaptor(std::type_index(typeid(*obj)));
        createUIElement(obj, gui, adaptor, lib.getModule(vtype), parent);
    }

protected:
    UIElement *createUIElement(void *obj, GUI &gui, InspectorAdaptor *adaptor, const Module &module);

    void createUIElement(void *obj, GUI &gui, InspectorAdaptor *adaptor, const Module &module, UIElement *parent);

    std::unordered_map<void *, std::unordered_map<std::string, UIElement *>> field_elems_;
};

} // namespace vernon

#endif