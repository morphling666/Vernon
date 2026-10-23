#include "serialization.h"

namespace vernon {

bool hostIsLittleEndian() {
    u16 x = 1;
    return *reinterpret_cast<u8 *>(&x) == 1;
}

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

template <> void serialize(BinarySerializer &s, const std::string &obj) {
    int size = obj.size();
    std::string ret;
    ret.append((const char *)&size, sizeof(int));
    s.outStream().write(ret.data(), ret.size());
    s.outStream().write(obj.data(), obj.size());
}

template <> void deserialize(BinaryDeserializer &s, std::string &obj) {
    int size = 0;
    s.readBytes(reinterpret_cast<char *>(&size), sizeof(int));
    if (!s.expect(size, 1)) {
        obj.clear();
        return;
    }
    obj.assign(size, '\0');
    if (size > 0) {
        s.readBytes(obj.data(), static_cast<std::size_t>(size));
    }
}

void StableSerializer::write(const std::string &filename) {
    std::string bin = serializer_.str();
    BinaryHeader header;
    header.size = bin.size();
    serializer_.reset();
    serializer_ << header.magic;
    serializer_ << header.version;
    serializer_ << header.endian;
    serializer_ << header.size;
    std::string header_bin = serializer_.str();
    auto path = std::filesystem::path(filename);
    std::filesystem::create_directories(path.parent_path());
    std::ofstream file_stream(filename, std::ios::binary);
    file_stream << header_bin << bin;
    // clear
    serializer_.reset();
    // close file
    file_stream.close();
}

void StableSerializer::reset() { serializer_.reset(); }

std::string StableSerializer::data() const { return serializer_.str(); }

StableDeserializer::StableDeserializer(std::string bin_data) : deserializer_(std::move(bin_data)) {}

void StableDeserializer::reset(std::string bin) { deserializer_.reset(std::move(bin)); }

} // namespace vernon
