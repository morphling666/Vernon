#ifndef VERNON_SERIALIZATION_H
#define VERNON_SERIALIZATION_H

#include "utils/types.h"
#include <Eigen/Eigen>
#include <fstream>
#include <iostream>
#include <iterator>
#include <list>
#include <map>
#include <nlohmann/json.hpp>
#include <set>
#include <sstream>
#include <unordered_map>
#include <unordered_set>
#include <utility>
#include <vector>

namespace vernon {

class BinarySerializer;
class BinaryDeserializer;
class JsonSerializer;
class JsonDeserializer;

/// \brief check host machine if little endian
bool hostIsLittleEndian();

template <typename T> T toLittleEndian(T v) {
    if constexpr (sizeof(T) == 1) {
        return v;
    } else {
        if (hostIsLittleEndian()) {
            return v;
        }

        T r;
        auto src = reinterpret_cast<u8 *>(&v);
        auto dst = reinterpret_cast<u8 *>(&r);
        for (u32 i = 0; i < sizeof(T); ++i) {
            dst[i] = src[sizeof(T) - 1 - i];
        }
        return r;
    }
}

template <typename T> T fromLittleEndian(T v, bool swap) {
    if (!swap || sizeof(T) == 1) {
        return v;
    }
    return toLittleEndian(v); // reverse again
}

#define BASIC_TYPE_SERIALIZE(Type)                                                                                     \
    template <> void serialize(BinarySerializer &s, const Type &obj) {                                                 \
        Type le = toLittleEndian(obj);                                                                                 \
        s.outStream().write(reinterpret_cast<const char *>(&le), sizeof(Type));                                        \
    }                                                                                                                  \
    template <> void serialize(nlohmann::json &val, const std::string &name, const Type &obj) {                        \
        Type le = toLittleEndian(obj);                                                                                 \
        val[name] = std::string(reinterpret_cast<char *>(&le), sizeof(Type));                                          \
    }

#define BASIC_TYPE_DESERIALIZE(Type)                                                                                   \
    template <> void deserialize(BinaryDeserializer &s, Type &obj) {                                                   \
        s.readBytes(reinterpret_cast<char *>(&obj), sizeof(Type));                                                     \
        obj = fromLittleEndian(obj, !hostIsLittleEndian());                                                            \
    }                                                                                                                  \
    template <> void deserialize(nlohmann::json &val, const std::string &name, Type &obj) {                            \
        memcpy(&obj, val[name].get<std::string>().data(), sizeof(Type));                                               \
        obj = fromLittleEndian(obj, !hostIsLittleEndian());                                                            \
    }

#define BASIC_TYPE_SERIALIZE_AND_DESERIALIZE(Type)                                                                     \
    BASIC_TYPE_SERIALIZE(Type)                                                                                         \
    BASIC_TYPE_DESERIALIZE(Type)

template <typename SerializableType> void serialize(BinarySerializer &s, const SerializableType &obj) {
    obj.serialize(s);
}

template <typename T1, typename T2> void serialize(BinarySerializer &s, const std::pair<T1, T2> &obj) {
    serialize(s, obj.first);
    serialize(s, obj.second);
}

template <typename SerializableType> void serialize(BinarySerializer &s, const std::vector<SerializableType> &obj) {
    i32 len = obj.size();
    serialize(s, len);
    for (i32 i = 0; i < len; ++i) {
        serialize(s, obj[i]);
    }
}

template <typename SerializableType> void serialize(BinarySerializer &s, const std::list<SerializableType> &obj) {
    i32 len = obj.size();
    serialize(s, len);
    for (auto it = obj.begin(); it != obj.end(); ++it) {
        serialize(s, *it);
    }
}

template <typename SerializableType> void serialize(BinarySerializer &s, const std::set<SerializableType> &obj) {
    std::vector<SerializableType> tmp;
    std::copy(obj.begin(), obj.end(), std::back_inserter(tmp));
    serialize(s, tmp);
}

template <typename SerializableTypeA, typename SerializableTypeB>
void serialize(BinarySerializer &s, const std::map<SerializableTypeA, SerializableTypeB> &obj) {
    std::vector<SerializableTypeA> tmp_key;
    std::vector<SerializableTypeB> tmp_value;

    for (auto it = obj.begin(); it != obj.end(); ++it) {
        tmp_key.push_back(it->first);
        tmp_value.push_back(it->second);
    }

    serialize(s, tmp_key);
    serialize(s, tmp_value);
}

template <typename SerializableTypeA, typename SerializableTypeB>
void serialize(BinarySerializer &s, const std::unordered_map<SerializableTypeA, SerializableTypeB> &obj) {
    std::vector<SerializableTypeA> tmp_key;
    std::vector<SerializableTypeB> tmp_value;

    for (auto it = obj.begin(); it != obj.end(); ++it) {
        tmp_key.push_back(it->first);
        tmp_value.push_back(it->second);
    }

    serialize(s, tmp_key);
    serialize(s, tmp_value);
}

template <typename DataType, i32 Rows, i32 Cols>
void serialize(BinarySerializer &s, const Eigen::Matrix<DataType, Rows, Cols> &obj);

template <typename DataType> void serialize(BinarySerializer &s, const Eigen::Quaternion<DataType> &obj) {
    serialize(s, obj.x());
    serialize(s, obj.y());
    serialize(s, obj.z());
    serialize(s, obj.w());
}

template <> void serialize(BinarySerializer &s, const i8 &obj);
template <> void serialize(BinarySerializer &s, const u8 &obj);
template <> void serialize(BinarySerializer &s, const i16 &obj);
template <> void serialize(BinarySerializer &s, const u16 &obj);
template <> void serialize(BinarySerializer &s, const i32 &obj);
template <> void serialize(BinarySerializer &s, const u32 &obj);
template <> void serialize(BinarySerializer &s, const i64 &obj);
template <> void serialize(BinarySerializer &s, const u64 &obj);
template <> void serialize(BinarySerializer &s, const f32 &obj);
template <> void serialize(BinarySerializer &s, const f64 &obj);

template <> void serialize(BinarySerializer &s, const std::string &obj);

class BinarySerializer {
public:
    BinarySerializer() : os_(std::ios::binary) {}
    template <typename SerializableType> BinarySerializer &operator<<(const SerializableType &obj) {
        serialize(*this, obj);
        return *this;
    }
    template <typename SerializableType> BinarySerializer &operator<<(const SerializableType *obj) {
        serialize(*this, obj);
        return *this;
    }
    template <typename SerializableType> BinarySerializer &operator<<(const std::vector<SerializableType> &obj) {
        i32 len = obj.size();
        serialize(*this, len);

        for (i32 i = 0; i < len; ++i) {
            serialize(*this, obj[i]);
        }
        return *this;
    }
    template <typename SerializableType> BinarySerializer &operator<<(const std::list<SerializableType> &obj) {
        i32 len = obj.size();
        serialize(*this, len);

        for (auto it = obj.begin(); it != obj.end(); ++it) {
            serialize(*this, *it);
        }
        return *this;
    }
    template <typename SerializableType> BinarySerializer &operator<<(const std::set<SerializableType> &obj) {
        std::vector<SerializableType> tmp;
        std::copy(obj.begin(), obj.end(), std::back_inserter(tmp));
        return *this << tmp;
    }
    template <typename SerializableType> BinarySerializer &operator<<(const std::unordered_set<SerializableType> &obj) {
        std::vector<SerializableType> tmp;
        std::copy(obj.begin(), obj.end(), std::back_inserter(tmp));
        return *this << tmp;
    }
    template <typename SerializableTypeA, typename SerializableTypeB>
    BinarySerializer &operator<<(const std::map<SerializableTypeA, SerializableTypeB> &obj) {
        std::vector<SerializableTypeA> tmp_key;
        std::vector<SerializableTypeB> tmp_value;

        for (auto it = obj.begin(); it != obj.end(); ++it) {
            tmp_key.push_back(it->first);
            tmp_value.push_back(it->second);
        }

        *this << tmp_key;
        return *this << tmp_value;
    }
    template <typename SerializableTypeA, typename SerializableTypeB>
    BinarySerializer &operator<<(const std::unordered_map<SerializableTypeA, SerializableTypeB> &obj) {
        std::vector<SerializableTypeA> tmp_key;
        std::vector<SerializableTypeB> tmp_value;

        for (auto it = obj.begin(); it != obj.end(); ++it) {
            tmp_key.push_back(it->first);
            tmp_value.push_back(it->second);
        }

        *this << tmp_key;
        return *this << tmp_value;
    }
    template <typename DataType, i32 Rows, i32 Cols>
    BinarySerializer &operator<<(const Eigen::Matrix<DataType, Rows, Cols> &obj) {
        serialize(*this, obj);
        return *this;
    }
    template <typename DataType> BinarySerializer &operator<<(const Eigen::Quaternion<DataType> &obj) {
        serialize(*this, obj);
        return *this;
    }
    void reset() { os_.str(""); }
    std::ostringstream &outStream() { return os_; }
    std::string str() const { return os_.str(); }

private:
    std::ostringstream os_;
};

template <typename SerializableType> void deserialize(BinaryDeserializer &s, SerializableType &obj) {
    obj.deserialize(s);
}

template <typename SerializableType> void deserialize(BinaryDeserializer &s, SerializableType *ptr) {
    ptr->deserialize(s);
}

template <typename T1, typename T2> void deserialize(BinaryDeserializer &s, std::pair<T1, T2> &obj) {
    // deserialize into first/second of the pair
    deserialize(s, obj.first);
    deserialize(s, obj.second);
}

template <typename SerializableType> void deserialize(BinaryDeserializer &s, std::vector<SerializableType> &obj) {
    i32 len = 0;
    deserialize(s, len);
    for (i32 i = 0; i < len; ++i) {
        SerializableType tmp;
        deserialize(s, tmp);
        obj.emplace_back(tmp);
    }
}

template <typename SerializableType> void deserialize(BinaryDeserializer &s, std::list<SerializableType> &obj) {
    i32 len = 0;
    deserialize(s, len);
    for (i32 i = 0; i < len; ++i) {
        SerializableType tmp;
        deserialize(s, tmp);
        obj.emplace_back(tmp);
    }
}

template <typename SerializableType> void deserialize(BinaryDeserializer &s, std::set<SerializableType> &obj) {
    std::vector<SerializableType> tmp;
    deserialize(s, tmp);
    for (auto &elem : tmp)
        obj.insert(elem);
}

template <typename SerializableTypeA, typename SerializableTypeB>
void deserialize(BinaryDeserializer &s, std::map<SerializableTypeA, SerializableTypeB> &obj) {
    std::vector<SerializableTypeA> tmp_key;
    std::vector<SerializableTypeB> tmp_value;
    deserialize(s, tmp_key);
    deserialize(s, tmp_value);
    i32 size = tmp_key.size();
    for (i32 i = 0; i < size; ++i) {
        obj.insert(std::make_pair(tmp_key[i], tmp_value[i]));
    }
}

template <typename SerializableTypeA, typename SerializableTypeB>
void deserialize(BinaryDeserializer &s, std::unordered_map<SerializableTypeA, SerializableTypeB> &obj) {
    std::vector<SerializableTypeA> tmp_key;
    std::vector<SerializableTypeB> tmp_value;
    deserialize(s, tmp_key);
    deserialize(s, tmp_value);
    i32 size = tmp_key.size();
    for (i32 i = 0; i < size; ++i) {
        obj.insert(std::make_pair(tmp_key[i], tmp_value[i]));
    }
}

template <typename DataType, i32 Rows, i32 Cols>
void deserialize(BinaryDeserializer &s, Eigen::Matrix<DataType, Rows, Cols> &obj);

template <typename DataType> void deserialize(BinaryDeserializer &s, Eigen::Quaternion<DataType> &obj) {
    DataType tmp;
    deserialize(s, tmp);
    obj.x() = tmp;
    deserialize(s, tmp);
    obj.y() = tmp;
    deserialize(s, tmp);
    obj.z() = tmp;
    deserialize(s, tmp);
    obj.w() = tmp;
}

template <> void deserialize(BinaryDeserializer &s, i8 &obj);
template <> void deserialize(BinaryDeserializer &s, u8 &obj);
template <> void deserialize(BinaryDeserializer &s, i16 &obj);
template <> void deserialize(BinaryDeserializer &s, u16 &obj);
template <> void deserialize(BinaryDeserializer &s, i32 &obj);
template <> void deserialize(BinaryDeserializer &s, u32 &obj);
template <> void deserialize(BinaryDeserializer &s, i64 &obj);
template <> void deserialize(BinaryDeserializer &s, u64 &obj);
template <> void deserialize(BinaryDeserializer &s, f32 &obj);
template <> void deserialize(BinaryDeserializer &s, f64 &obj);

template <> void deserialize(BinaryDeserializer &s, std::string &obj);

class BinaryDeserializer {
public:
    BinaryDeserializer(std::string bin) : binary_(std::move(bin)) {}

    /// \brief Read raw bytes from the current cursor and advance it. O(n) in
    /// the bytes read, NOT in the bytes remaining (the previous implementation
    /// used substr() per primitive read, which made deserialization O(N^2) in
    /// the file size — a 2 MB chunk took ~70 s on the first load).
    void readBytes(char *dst, std::size_t n) {
        if (pos_ + n > binary_.size()) {
            std::cerr << "BinaryDeserializer: read past end (pos=" << pos_ << ", n=" << n << ", size=" << binary_.size()
                      << ")" << std::endl;
            return;
        }
        std::memcpy(dst, binary_.data() + pos_, n);
        pos_ += n;
    }

    template <typename SerializableType> void operator>>(SerializableType &obj) { deserialize(*this, obj); }
    template <typename SerializableType> void operator>>(SerializableType *obj) { deserialize(*this, obj); }
    template <typename SerializableType> void operator>>(std::vector<SerializableType> &obj) {
        i32 len = obj.size();
        deserialize(*this, len);

        for (i32 i = 0; i < len; ++i) {
            SerializableType tmp;
            deserialize(*this, tmp);
            obj.emplace_back(tmp);
        }
    }
    template <typename SerializableType> void operator>>(std::list<SerializableType> &obj) {
        i32 len = obj.size();
        deserialize(*this, len);

        for (i32 i = 0; i < len; ++i) {
            SerializableType tmp;
            deserialize(*this, tmp);
            obj.emplace_back(tmp);
        }
    }
    template <typename SerializableType> void operator>>(std::set<SerializableType> &obj) {
        std::vector<SerializableType> tmp;
        *this >> tmp;
        for (auto &elem : tmp)
            obj.insert(elem);
    }
    template <typename SerializableType> void operator>>(std::unordered_set<SerializableType> &obj) {
        std::vector<SerializableType> tmp;
        *this >> tmp;
        for (auto &elem : tmp)
            obj.insert(elem);
    }
    template <typename SerializableTypeA, typename SerializableTypeB>
    void operator>>(std::map<SerializableTypeA, SerializableTypeB> &obj) {
        std::vector<SerializableTypeA> tmp_key;
        std::vector<SerializableTypeB> tmp_value;
        *this >> tmp_key;
        *this >> tmp_value;
        i32 size = tmp_key.size();
        for (i32 i = 0; i < size; ++i) {
            obj.insert(std::make_pair(tmp_key[i], tmp_value[i]));
        }
    }
    template <typename SerializableTypeA, typename SerializableTypeB>
    void operator>>(std::unordered_map<SerializableTypeA, SerializableTypeB> &obj) {
        std::vector<SerializableTypeA> tmp_key;
        std::vector<SerializableTypeB> tmp_value;
        *this >> tmp_key;
        *this >> tmp_value;
        i32 size = tmp_key.size();
        for (i32 i = 0; i < size; ++i) {
            obj.insert(std::make_pair(tmp_key[i], tmp_value[i]));
        }
    }
    template <typename DataType, i32 Rows, i32 Cols> void operator>>(Eigen::Matrix<DataType, Rows, Cols> &obj) {
        deserialize(*this, obj);
    }
    template <typename DataType> void operator>>(Eigen::Quaternion<DataType> &obj) { deserialize(*this, obj); }
    void reset(std::string bin) {
        binary_ = std::move(bin);
        pos_ = 0;
    }
    std::string &str() { return binary_; }
    std::size_t pos() const { return pos_; }
    void setPos(std::size_t p) { pos_ = p; }

private:
    std::string binary_;
    std::size_t pos_{0};
};

template <typename DataType, i32 Rows, i32 Cols>
void serialize(BinarySerializer &s, const Eigen::Matrix<DataType, Rows, Cols> &obj) {
    i32 rows = obj.rows();
    i32 cols = obj.cols();
    serialize(s, rows);
    serialize(s, cols);
    const std::size_t count = static_cast<std::size_t>(rows) * static_cast<std::size_t>(cols);
    if constexpr (std::is_arithmetic_v<DataType>) {
        // On-disk layout is one little-endian element per cell in ROW-MAJOR
        // order (the historical loop used i=row outer, j=col inner). We keep
        // that exact byte layout — so existing files and the iOS client are
        // unaffected — but emit it with a single stream write instead of a
        // virtual ostringstream::write + out-of-line hostIsLittleEndian() per
        // element (~458k calls for a leaf chunk).
        if (count == 0) {
            return;
        }
        // Gather into a contiguous row-major buffer (matching the historical
        // layout) regardless of Eigen's storage order, then emit one write.
        std::vector<DataType> buf(count);
        const bool swap = !hostIsLittleEndian();
        for (i32 i = 0; i < rows; ++i) {
            for (i32 j = 0; j < cols; ++j) {
                const DataType v = obj(i, j);
                buf[(static_cast<std::size_t>(i) * cols) + j] = swap ? toLittleEndian(v) : v;
            }
        }
        s.outStream().write(reinterpret_cast<const char *>(buf.data()),
                            static_cast<std::streamsize>(count * sizeof(DataType)));
    } else {
        for (i32 i = 0; i < rows; ++i) {
            for (i32 j = 0; j < cols; ++j) {
                serialize(s, obj(i, j));
            }
        }
    }
}

template <typename DataType, i32 Rows, i32 Cols>
void deserialize(BinaryDeserializer &s, Eigen::Matrix<DataType, Rows, Cols> &obj) {
    i32 rows = 0;
    i32 cols = 0;
    deserialize(s, rows);
    deserialize(s, cols);
    obj.resize(rows, cols);
    const std::size_t count = static_cast<std::size_t>(rows) * static_cast<std::size_t>(cols);
    if constexpr (std::is_arithmetic_v<DataType>) {
        // Mirror the bulk serialize: one contiguous read, then scatter the
        // row-major little-endian elements back into the matrix.
        if (count == 0) {
            return;
        }
        std::vector<DataType> buf(count);
        s.readBytes(reinterpret_cast<char *>(buf.data()), count * sizeof(DataType));
        const bool swap = !hostIsLittleEndian();
        for (i32 i = 0; i < rows; ++i) {
            for (i32 j = 0; j < cols; ++j) {
                const DataType v = buf[(static_cast<std::size_t>(i) * cols) + j];
                obj(i, j) = swap ? fromLittleEndian(v, true) : v;
            }
        }
    } else {
        for (i32 i = 0; i < rows; ++i) {
            for (i32 j = 0; j < cols; ++j) {
                DataType tmp;
                deserialize(s, tmp);
                obj(i, j) = tmp;
            }
        }
    }
}

/// \brief terrain data header
struct BinaryHeader {
    u32 magic{0x4E435456}; // 'VTCN' (Vernon Terrain Chunk)
    u16 version{1};        // format version
    u16 endian{0};         // 0 = little, 1 = big
    u32 size{0};           // payload size (bytes)
};

/// \brief Support platform binary serialize
class StableSerializer {
public:
    StableSerializer() = default;

    template <typename SerializableType> StableSerializer &operator<<(const SerializableType &obj) {
        serializer_ << obj;
        return *this;
    }
    void write(const std::string &filename);

    template <typename SerializableType> void write(const std::string &filename, const SerializableType &obj) {
        serializer_ << obj;
        write(filename);
    }
    void reset();
    std::string data() const;

private:
    BinarySerializer serializer_;
};

/// \brief Support platform binary serialize
class StableDeserializer {
public:
    StableDeserializer(std::string bin_data = "");
    template <typename SerializableType> void operator>>(SerializableType &obj) {
        // deserialize header
        BinaryHeader header;
        deserializer_ >> header.magic;
        deserializer_ >> header.version;
        deserializer_ >> header.endian;
        deserializer_ >> header.size;
        // deserialize obj
        deserializer_ >> obj;
    }
    template <typename SerializableType> void read(const std::string &filename, SerializableType &obj) {
        std::ifstream file_stream(filename, std::ios::binary);
        BinaryHeader header;
        std::string header_data(sizeof(BinaryHeader), ' ');
        file_stream.read(header_data.data(), sizeof(BinaryHeader));
        // deserize header
        deserializer_.reset(std::move(header_data));
        deserializer_ >> header.magic;
        deserializer_ >> header.version;
        deserializer_ >> header.endian;
        deserializer_ >> header.size;
        // deserialize data
        std::string content(header.size, ' ');
        file_stream.read(content.data(), header.size);
        // deserize
        deserializer_.reset(std::move(content));
        deserializer_ >> obj;
        // close file
        file_stream.close();
    }
    void reset(std::string bin);

private:
    BinaryDeserializer deserializer_;
};

template <typename SerializableType>
void serialize(nlohmann::json &val, const std::string &name, const SerializableType &obj) {
    obj.serialize(val[name]);
}

template <typename SerializableType>
void serialize(nlohmann::json &val, const std::string &name, const std::vector<SerializableType> &obj) {
    i32 len = obj.size();
    serialize(val[name], "size", len);
    for (i32 i = 0; i < len; ++i) {
        std::string data = "data_" + std::to_string(i);
        serialize(val[name], data, obj[i]);
    }
}

template <typename SerializableType>
void serialize(nlohmann::json &val, const std::string &name, const std::list<SerializableType> &obj) {
    i32 len = obj.size();
    serialize(val[name], "size", len);
    i32 i = 0;
    for (auto it = obj.begin(); it != obj.end(); ++it, ++i) {
        std::string data = "data_" + std::to_string(i);
        serialize(val[name], data, *it);
    }
}

template <typename SerializableType>
void serialize(nlohmann::json &val, const std::string &name, const std::set<SerializableType> &obj) {
    std::vector<SerializableType> tmp;
    std::copy(obj.begin(), obj.end(), std::back_inserter(tmp));
    serialize(val, name, tmp);
}

template <typename SerializableTypeA, typename SerializableTypeB>
void serialize(nlohmann::json &val, const std::string &name,
               const std::map<SerializableTypeA, SerializableTypeB> &obj) {
    std::vector<SerializableTypeA> tmp_key;
    std::vector<SerializableTypeB> tmp_value;

    for (auto it = obj.begin(); it != obj.end(); ++it) {
        tmp_key.push_back(it->first);
        tmp_value.push_back(it->second);
    }

    serialize(val, name + "_key", tmp_key);
    serialize(val, name + "_value", tmp_value);
}

template <typename SerializableTypeA, typename SerializableTypeB>
void serialize(nlohmann::json &val, const std::string &name,
               const std::unordered_map<SerializableTypeA, SerializableTypeB> &obj) {
    std::vector<SerializableTypeA> tmp_key;
    std::vector<SerializableTypeB> tmp_value;

    for (auto it = obj.begin(); it != obj.end(); ++it) {
        tmp_key.push_back(it->first);
        tmp_value.push_back(it->second);
    }

    serialize(val, name + "_key", tmp_key);
    serialize(val, name + "_value", tmp_value);
}

template <> void serialize(nlohmann::json &val, const std::string &name, const i8 &obj);
template <> void serialize(nlohmann::json &val, const std::string &name, const u8 &obj);
template <> void serialize(nlohmann::json &val, const std::string &name, const i16 &obj);
template <> void serialize(nlohmann::json &val, const std::string &name, const u16 &obj);
template <> void serialize(nlohmann::json &val, const std::string &name, const i32 &obj);
template <> void serialize(nlohmann::json &val, const std::string &name, const u32 &obj);
template <> void serialize(nlohmann::json &val, const std::string &name, const i64 &obj);
template <> void serialize(nlohmann::json &val, const std::string &name, const u64 &obj);
template <> void serialize(nlohmann::json &val, const std::string &name, const f32 &obj);
template <> void serialize(nlohmann::json &val, const std::string &name, const f64 &obj);

class JsonSerializer {
public:
    JsonSerializer(const std::string &name) : filename_(name + ".json") { reset(); }
    template <typename SerializableType>
    JsonSerializer &transferToJson(const std::string &name, const SerializableType &obj) {
        serialize(root_, name, obj);
        std::ofstream file_stream(filename_, std::ios::out | std::ios::app);
        file_stream << root_.dump(4);
        file_stream.close();
        root_.clear();
        return *this;
    }
    template <typename SerializableType>
    JsonSerializer &transferToJson(const std::string &name, const std::vector<SerializableType> &obj) {
        i32 len = obj.size();
        serialize(root_[name], "size", len);

        for (i32 i = 0; i < len; ++i) {
            std::string data = "data_" + std::to_string(i);
            serialize(root_[name], data, obj[i]);
        }
        std::ofstream file_stream(filename_, std::ios::out | std::ios::app);
        file_stream << root_.dump(4);
        file_stream.close();
        root_.clear();
        return *this;
    }
    template <typename SerializableType>
    JsonSerializer &transferToJson(const std::string &name, const std::list<SerializableType> &obj) {
        i32 len = obj.size();
        serialize(root_[name], "size", len);
        i32 i = 0;
        for (auto it = obj.begin(); it != obj.end(); ++it, ++i) {
            std::string data = "data_" + std::to_string(i);
            serialize(root_[name], data, *it);
        }
        std::ofstream file_stream(filename_, std::ios::out | std::ios::app);
        file_stream << root_.dump(4);
        file_stream.close();
        root_.clear();
        return *this;
    }
    template <typename SerializableType>
    JsonSerializer &transferToJson(const std::string &name, const std::set<SerializableType> &obj) {
        std::vector<SerializableType> tmp;
        std::copy(obj.begin(), obj.end(), std::back_inserter(tmp));
        serialize(root_, name, tmp);
        std::ofstream file_stream(filename_, std::ios::out | std::ios::app);
        file_stream << root_.dump(4);
        file_stream.close();
        root_.clear();
        return *this;
    }
    template <typename SerializableTypeA, typename SerializableTypeB>
    JsonSerializer &transferToJson(const std::string &name, const std::map<SerializableTypeA, SerializableTypeB> &obj) {
        std::vector<SerializableTypeA> tmp_key;
        std::vector<SerializableTypeB> tmp_value;

        for (auto it = obj.begin(); it != obj.end(); ++it) {
            tmp_key.push_back(it->first);
            tmp_value.push_back(it->second);
        }
        serialize(root_, name + "_key", tmp_key);
        serialize(root_, name + "_value", tmp_value);
        std::ofstream file_stream(filename_, std::ios::out | std::ios::app);
        file_stream << root_.dump(4);
        file_stream.close();
        root_.clear();
        return *this;
    }
    template <typename SerializableTypeA, typename SerializableTypeB>
    JsonSerializer &transferToJson(const std::string &name,
                                   const std::unordered_map<SerializableTypeA, SerializableTypeB> &obj) {
        std::vector<SerializableTypeA> tmp_key;
        std::vector<SerializableTypeB> tmp_value;

        for (auto it = obj.begin(); it != obj.end(); ++it) {
            tmp_key.push_back(it->first);
            tmp_value.push_back(it->second);
        }
        serialize(root_, name + "_key", tmp_key);
        serialize(root_, name + "_value", tmp_value);
        std::ofstream file_stream(filename_, std::ios::out | std::ios::app);
        file_stream << root_.dump(4);
        file_stream.close();
        root_.clear();
        return *this;
    }
    void reset() {
        std::ofstream file_stream(filename_, std::ios::out);
        file_stream.close();
    }

private:
    std::string filename_;
    nlohmann::json root_;
};

template <typename SerializableType>
void deserialize(nlohmann::json &val, const std::string &name, SerializableType &obj) {
    obj.deserialize(val[name]);
}

template <typename SerializableType>
void deserialize(nlohmann::json &val, const std::string &name, std::vector<SerializableType> &obj) {
    i32 len = 0;
    deserialize(val[name], "size", len);
    for (i32 i = 0; i < len; ++i) {
        SerializableType tmp;
        std::string data = "data_" + std::to_string(i);
        deserialize(val[name], data, tmp);
        obj.emplace_back(tmp);
    }
}

template <> void deserialize(nlohmann::json &val, const std::string &name, i8 &obj);
template <> void deserialize(nlohmann::json &val, const std::string &name, u8 &obj);
template <> void deserialize(nlohmann::json &val, const std::string &name, i16 &obj);
template <> void deserialize(nlohmann::json &val, const std::string &name, u16 &obj);
template <> void deserialize(nlohmann::json &val, const std::string &name, i32 &obj);
template <> void deserialize(nlohmann::json &val, const std::string &name, u32 &obj);
template <> void deserialize(nlohmann::json &val, const std::string &name, i64 &obj);
template <> void deserialize(nlohmann::json &val, const std::string &name, u64 &obj);
template <> void deserialize(nlohmann::json &val, const std::string &name, f32 &obj);
template <> void deserialize(nlohmann::json &val, const std::string &name, f64 &obj);

class JsonDeserializer {
public:
    JsonDeserializer(const std::string &name) { filename_ = name + ".json"; }
    template <typename SerializableType> void transferToObject(const std::string &name, SerializableType &obj) {
        std::ifstream file_stream(filename_, std::ios::in);
        file_stream >> root_;
        deserialize(root_, name, obj);
        file_stream.close();
    }
    template <typename SerializableType>
    void transferToObject(const std::string &name, std::vector<SerializableType> &obj) {
        std::ifstream file_stream(filename_, std::ios::in);
        file_stream >> root_;
        i32 len = 0;
        deserialize(root_[name], "size", len);
        for (i32 i = 0; i < len; ++i) {
            SerializableType tmp;
            std::string data = "data_" + std::to_string(i);
            deserialize(root_[name], data, tmp);
            obj.emplace_back(tmp);
        }
        file_stream.close();
    }
    template <typename SerializableTypeA, typename SerializableTypeB>
    void transferToObject(const std::string &name, std::map<SerializableTypeA, SerializableTypeB> &obj) {
        std::ifstream file_stream(filename_, std::ios::in);
        file_stream >> root_;

        std::vector<SerializableTypeA> tmp_key;
        std::vector<SerializableTypeB> tmp_value;
        deserialize(root_, name + "_key", tmp_key);
        deserialize(root_, name + "_value", tmp_value);
        i32 size = tmp_key.size();
        for (i32 i = 0; i < size; ++i) {
            obj.insert(std::make_pair(tmp_key[i], tmp_value[i]));
        }
        file_stream.close();
    }
    template <typename SerializableTypeA, typename SerializableTypeB>
    void transferToObject(const std::string &name, std::unordered_map<SerializableTypeA, SerializableTypeB> &obj) {
        std::ifstream file_stream(filename_, std::ios::in);
        file_stream >> root_;

        std::vector<SerializableTypeA> tmp_key;
        std::vector<SerializableTypeB> tmp_value;
        deserialize(root_, name + "_key", tmp_key);
        deserialize(root_, name + "_value", tmp_value);
        i32 size = tmp_key.size();
        for (i32 i = 0; i < size; ++i) {
            obj.insert(std::make_pair(tmp_key[i], tmp_value[i]));
        }
        file_stream.close();
    }

private:
    std::string filename_;
    nlohmann::json root_;
};

} // namespace vernon

#endif
