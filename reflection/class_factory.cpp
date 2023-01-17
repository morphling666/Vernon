#include "class_factory.h"
#include <iostream>

namespace Vernon {

void MaterialNodeFactory::registerClass(const std::string_view &cls_name, ConstructFunc func) {
    std::cout << "material node register cls=" << cls_name << std::endl;
    construct_map[cls_name] = func;
    std::cout << "after register" << std::endl;
}

std::unordered_map<std::string_view, ConstructFunc> &
MaterialNodeFactory::getCategoryClass(const std::string_view &category_name) {
    return category_construct_map[category_name];
}

void MaterialNodeFactory::registerClassToCategory(const std::string_view &category_name,
                                                  const std::string_view &cls_name, ConstructFunc func) {
    registerClass(cls_name, func);
    category_construct_map[category_name][cls_name] = func;
}

void ClassFactory::registerClass(const std::string_view &cls_name, ConstructFunc func) {
    std::cout << "register cls=" << cls_name << std::endl;
    construct_map[cls_name] = func;
    std::cout << "after register" << std::endl;
}

std::unordered_map<std::string_view, ConstructFunc> &
ClassFactory::getCategoryClass(const std::string_view &category_name) {
    return category_construct_map[category_name];
}

void ClassFactory::registerClassToCategory(const std::string_view &category_name, const std::string_view &cls_name,
                                           ConstructFunc func) {
    registerClass(cls_name, func);
    category_construct_map[category_name][cls_name] = func;
}

} // namespace Vernon
