#include "serialization.h"

namespace vernon {

BASIC_TYPE_SERIALIZE_AND_DESERIALIZE(i8)
BASIC_TYPE_SERIALIZE_AND_DESERIALIZE(u8)
BASIC_TYPE_SERIALIZE_AND_DESERIALIZE(i16)
BASIC_TYPE_SERIALIZE_AND_DESERIALIZE(u16)
BASIC_TYPE_SERIALIZE_AND_DESERIALIZE(i32)
BASIC_TYPE_SERIALIZE_AND_DESERIALIZE(u32)
BASIC_TYPE_SERIALIZE_AND_DESERIALIZE(i64)
BASIC_TYPE_SERIALIZE_AND_DESERIALIZE(u64)
BASIC_TYPE_SERIALIZE_AND_DESERIALIZE(f32)
BASIC_TYPE_SERIALIZE_AND_DESERIALIZE(f64)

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

} // namespace vernon
