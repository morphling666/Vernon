#include "serialization.h"

namespace Vernon {

BASIC_TYPE_SERIALIZE_AND_DESERIALIZE(char)
BASIC_TYPE_SERIALIZE_AND_DESERIALIZE(unsigned char)
BASIC_TYPE_SERIALIZE_AND_DESERIALIZE(short int)
BASIC_TYPE_SERIALIZE_AND_DESERIALIZE(unsigned short int)
BASIC_TYPE_SERIALIZE_AND_DESERIALIZE(int)
BASIC_TYPE_SERIALIZE_AND_DESERIALIZE(unsigned int)
BASIC_TYPE_SERIALIZE_AND_DESERIALIZE(long int)
BASIC_TYPE_SERIALIZE_AND_DESERIALIZE(unsigned long int)
BASIC_TYPE_SERIALIZE_AND_DESERIALIZE(long long int)
BASIC_TYPE_SERIALIZE_AND_DESERIALIZE(unsigned long long int)
BASIC_TYPE_SERIALIZE_AND_DESERIALIZE(float)
BASIC_TYPE_SERIALIZE_AND_DESERIALIZE(double)

template <> void serialize(BinarySerializer &s, std::string &obj) {
    int size = obj.size();
    std::string ret;
    ret.append((const char *)&size, sizeof(int));
    s.outStream().write(ret.data(), ret.size());
    s.outStream().write(obj.data(), obj.size());
}

template <> void deserialize(BinaryDeserializer &s, std::string &obj) {
    int size = 0;
    memcpy(&size, s.str().data(), sizeof(int));
    s.str() = s.str().substr(sizeof(int));
    obj = s.str().substr(0, size);
    s.str() = s.str().substr(size);
}

} // namespace Vernon
