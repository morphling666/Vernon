#include "class_factory.h"
#include <iostream>

namespace Vernon {

//std::unordered_map<std::string_view, ConstructFunc> ClassFactory::construct_map;

void ClassFactory::registerClass(const std::string_view &cls_name, ConstructFunc func) {
    std::cout << "register cls="<<cls_name<<std::endl;
    construct_map[cls_name] = func;
    std::cout << "after register"<<std::endl;
}

}
