#ifndef VERNON_EDITOR_MODULE_H
#define VERNON_EDITOR_MODULE_H

#include "arch/ui_system/widget.h"

namespace vernon {

using CreateUIFunction = std::function<UIElement *(void *, UIElement *)>;

class EditorModuleLibrary {
public:
    /// \brief register default modules in vernon
    EditorModuleLibrary();
    template <typename T> void registerModule(std::function<UIElement *(T *, UIElement *)> func) {
        func_map[std::type_index(typeid(T))] = [func = std::move(func)](void *obj, UIElement *parent) {
            return func(reinterpret_cast<T *>(obj), parent);
        };
    }
    template <typename T> UIElement *createUIModule(T *obj, UIElement *parent) const {
        auto it = func_map.find(std::type_index(typeid(*obj)));
        if (it != func_map.end()) {
            return it->second(obj, parent); // 调用注册的创建函数
        }
        return nullptr;
    }

private:
    std::unordered_map<std::type_index, CreateUIFunction> func_map;
};

} // namespace vernon

#endif