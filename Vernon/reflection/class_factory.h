#ifndef CLASS_FACTORY_H
#define CLASS_FACTORY_H

#include <iostream>
#include <string>
#include <unordered_map>
namespace vernon {

typedef void *(*ConstructFunc)();

class MaterialNodeFactory {
public:
    static MaterialNodeFactory &instance() {
        static MaterialNodeFactory cls_factory;
        return cls_factory;
    }
    void registerClass(const std::string_view &cls_name, ConstructFunc func);
    void registerClassToCategory(const std::string_view &category_name, const std::string_view &cls_name,
                                 ConstructFunc func);
    template <typename T> T *makeObject(const std::string &cls_name) {
        std::cout << "make instance cls=" << cls_name << std::endl;
        if (construct_map.find(cls_name) == construct_map.end()) {
            printf("not find class\n");
            return NULL;
        }
        return reinterpret_cast<T *>(construct_map[cls_name]());
    }
    std::unordered_map<std::string_view, ConstructFunc> &getCategoryClass(const std::string_view &category_name);
    std::unordered_map<std::string_view, ConstructFunc> construct_map;
    std::unordered_map<std::string_view, std::unordered_map<std::string_view, ConstructFunc>> category_construct_map;
};

class ClassFactory {
public:
    static ClassFactory &instance() {
        static ClassFactory cls_factory;
        return cls_factory;
    }
    void registerClass(const std::string_view &cls_name, ConstructFunc func);
    void registerClassToCategory(const std::string_view &category_name, const std::string_view &cls_name,
                                 ConstructFunc func);
    template <typename T> T *makeObject(const std::string &cls_name) {
        std::cout << "make instance cls=" << cls_name << std::endl;
        if (construct_map.find(cls_name) == construct_map.end()) {
            printf("not find class\n");
            return NULL;
        }
        return reinterpret_cast<T *>(construct_map[cls_name]());
    }
    std::unordered_map<std::string_view, ConstructFunc> &getCategoryClass(const std::string_view &category_name);
    std::unordered_map<std::string_view, ConstructFunc> construct_map;
    std::unordered_map<std::string_view, std::unordered_map<std::string_view, ConstructFunc>> category_construct_map;
};

} // namespace vernon

#endif // CLASS_FACTORY_H
