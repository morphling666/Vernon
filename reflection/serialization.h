#ifndef SERIALIZATION_H
#define SERIALIZATION_H

#include "reflection.h"

namespace Vernon {

class Serializer {
public:
	template<typename T>
    static void serialize(T&& obj, std::string_view &&filename) {
        using K = std::decay_t<T>;
        std::cout<<"class name: "<<reflection::TypeInfo<K>::name<<std::endl;
        reflection::TypeInfo<K>::forEachVar(std::forward<T>(obj), [](auto field, auto&& var) {
			if constexpr(field.is_member_var) {
                std::cout<<"field name: "<<field.name<<",value: "<<var<<std::endl;
			}
		});
	}
};

class Deserializer {
public:
    template<typename T>
    static T *deserialize(std::string_view &&filename) {
        return new T(20, 30);
    }
};

}


#endif
