#ifndef SERIALIZATION_H
#define SERIALIZATION_H

#include "reflection.h"

namespace Vernon {

enum SerializeFormat { SerializeJson };

class Serializer {
public:
    Serializer(const std::string &name, SerializeFormat format_ = SerializeJson) {
        filename = name + ".json";
        format = format_;
    }
    template <typename T> void serialize(T &&obj) {
        using K = std::decay_t<T>;
        std::cout << "class name: " << reflection::TypeInfo<K>::name << std::endl;
        reflection::TypeInfo<K>::forEachVar(std::forward<T>(obj), [](auto field, auto &&var) {
            if constexpr (field.is_member_var) {
                std::cout << "field name: " << field.name << ",value: " << var << std::endl;
            }
        });
    }
    SerializeFormat format;
    std::string filename;
};

class Deserializer {
public:
    Deserializer(const std::string &name, SerializeFormat format_ = SerializeJson) {
        filename = name + ".json";
        format = format_;
    }
    template <typename T> T *deserialize() { return new T(); }
    SerializeFormat format;
    std::string filename;
};

} // namespace Vernon

#endif
