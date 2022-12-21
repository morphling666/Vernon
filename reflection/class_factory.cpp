#include "class_factory.h"
#include <iostream>

namespace Vernon {

//std::unordered_map<std::string_view, ConstructFunc> ClassFactory::construct_map;

void ClassFactory::registerClass(const std::string_view &cls_name, ConstructFunc func) {
    std::cout << "register cls="<<cls_name<<std::endl;
    construct_map[cls_name] = func;
    std::cout << "after register"<<std::endl;
}

std::unordered_map<std::string_view, ConstructFunc> &ClassFactory::getSubFactoryClass(const std::string_view &factory_name) {
    return subfactory_construct_map[factory_name];
}

void ClassFactory::registerClassToSubFactory(const std::string_view &factory_name,
                                             const std::string_view &cls_name, ConstructFunc func) {
    registerClass(cls_name, func);
    subfactory_construct_map[factory_name][cls_name] = func;
}

}
