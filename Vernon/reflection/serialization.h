#ifndef SERIALIZATION_H
#define SERIALIZATION_H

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

inline bool hostIsLittleEndian() {
    u16 x = 1;
    return *reinterpret_cast<u8 *>(&x) == 1;
}

inline u16 hostEndianTag() { return hostIsLittleEndian() ? 0 : 1; }

#define BASIC_TYPE_SERIALIZE(Type)                                                                                     \
    template <> void serialize(BinarySerializer &s, Type &obj) {                                                       \
        std::string ret;                                                                                               \
        ret.append((const char *)&obj, sizeof(Type));                                                                  \
        s.outStream().write(ret.data(), ret.size());                                                                   \
    }                                                                                                                  \
    template <> void serialize(nlohmann::json &val, const std::string &name, Type &obj) {                              \
        std::string ret;                                                                                               \
        ret.append((const char *)&obj, sizeof(int));                                                                   \
        val[name] = ret;                                                                                               \
    }

#define BASIC_TYPE_DESERIALIZE(Type)                                                                                   \
    template <> void deserialize(BinaryDeserializer &s, Type &obj) {                                                   \
        memcpy(&obj, s.str().data(), sizeof(Type));                                                                    \
        s.str() = s.str().substr(sizeof(Type));                                                                        \
    }                                                                                                                  \
    template <> void deserialize(nlohmann::json &val, const std::string &name, Type &obj) {                            \
        memcpy(&obj, val[name].get<std::string>().data(), sizeof(Type));                                               \
    }

#define BASIC_TYPE_SERIALIZE_AND_DESERIALIZE(Type)                                                                     \
    BASIC_TYPE_SERIALIZE(Type)                                                                                         \
    BASIC_TYPE_DESERIALIZE(Type)

template <typename SerializableType> void serialize(BinarySerializer &s, SerializableType &obj) { obj.serialize(s); }

template <typename SerializableType> void serialize(BinarySerializer &s, SerializableType *ptr) { ptr->serialize(s); }

template <typename SerializableType> void serialize(BinarySerializer &s, std::vector<SerializableType> &obj) {
    int len = obj.size();
    serialize(s, len);
    for (int i = 0; i < len; ++i) {
        serialize(s, obj[i]);
    }
}

template <typename SerializableType> void serialize(BinarySerializer &s, std::list<SerializableType> &obj) {
    int len = obj.size();
    serialize(s, len);
    for (auto it = obj.begin(); it != obj.end(); ++it) {
        serialize(s, *it);
    }
}

template <typename SerializableType> void serialize(BinarySerializer &s, std::set<SerializableType> &obj) {
    std::vector<SerializableType> tmp;
    std::copy(obj.begin(), obj.end(), std::back_inserter(tmp));
    serialize(s, tmp);
}

template <typename SerializableTypeA, typename SerializableTypeB>
void serialize(BinarySerializer &s, std::map<SerializableTypeA, SerializableTypeB> &obj) {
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
void serialize(BinarySerializer &s, std::unordered_map<SerializableTypeA, SerializableTypeB> &obj) {
    std::vector<SerializableTypeA> tmp_key;
    std::vector<SerializableTypeB> tmp_value;

    for (auto it = obj.begin(); it != obj.end(); ++it) {
        tmp_key.push_back(it->first);
        tmp_value.push_back(it->second);
    }

    serialize(s, tmp_key);
    serialize(s, tmp_value);
}

template <typename DataType, int Rows, int Cols>
void serialize(BinarySerializer &s, Eigen::Matrix<DataType, Rows, Cols> &obj) {
    int rows = obj.rows();
    int cols = obj.cols();
    serialize(s, rows);
    serialize(s, cols);
    for (int i = 0; i < rows; ++i) {
        for (int j = 0; j < cols; ++j) {
            serialize(s, obj(i, j));
        }
    }
}

template <typename DataType> void serialize(BinarySerializer &s, Eigen::Quaternion<DataType> &obj) {
    serialize(s, obj.x());
    serialize(s, obj.y());
    serialize(s, obj.z());
    serialize(s, obj.w());
}

template <> void serialize(BinarySerializer &s, i8 &obj);
template <> void serialize(BinarySerializer &s, u8 &obj);
template <> void serialize(BinarySerializer &s, i16 &obj);
template <> void serialize(BinarySerializer &s, u16 &obj);
template <> void serialize(BinarySerializer &s, i32 &obj);
template <> void serialize(BinarySerializer &s, u32 &obj);
template <> void serialize(BinarySerializer &s, i64 &obj);
template <> void serialize(BinarySerializer &s, u64 &obj);
template <> void serialize(BinarySerializer &s, f32 &obj);
template <> void serialize(BinarySerializer &s, f64 &obj);

template <> void serialize(BinarySerializer &s, std::string &obj);

class BinarySerializer {
public:
    BinarySerializer() : os(std::ios::binary) {}
    template <typename SerializableType> BinarySerializer &operator<<(SerializableType &obj) {
        serialize(*this, obj);
        return *this;
    }
    template <typename SerializableType> BinarySerializer &operator<<(SerializableType *obj) {
        serialize(*this, obj);
        return *this;
    }
    template <typename SerializableType> BinarySerializer &operator<<(std::vector<SerializableType> &obj) {
        int len = obj.size();
        serialize(*this, len);

        for (int i = 0; i < len; ++i) {
            serialize(*this, obj[i]);
        }
        return *this;
    }
    template <typename SerializableType> BinarySerializer &operator<<(std::list<SerializableType> &obj) {
        int len = obj.size();
        serialize(*this, len);

        for (auto it = obj.begin(); it != obj.end(); ++it) {
            serialize(*this, *it);
        }
        return *this;
    }
    template <typename SerializableType> BinarySerializer &operator<<(std::set<SerializableType> &obj) {
        std::vector<SerializableType> tmp;
        std::copy(obj.begin(), obj.end(), std::back_inserter(tmp));
        return *this << tmp;
    }
    template <typename SerializableType> BinarySerializer &operator<<(std::unordered_set<SerializableType> &obj) {
        std::vector<SerializableType> tmp;
        std::copy(obj.begin(), obj.end(), std::back_inserter(tmp));
        return *this << tmp;
    }
    template <typename SerializableTypeA, typename SerializableTypeB>
    BinarySerializer &operator<<(std::map<SerializableTypeA, SerializableTypeB> &obj) {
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
    BinarySerializer &operator<<(std::unordered_map<SerializableTypeA, SerializableTypeB> &obj) {
        std::vector<SerializableTypeA> tmp_key;
        std::vector<SerializableTypeB> tmp_value;

        for (auto it = obj.begin(); it != obj.end(); ++it) {
            tmp_key.push_back(it->first);
            tmp_value.push_back(it->second);
        }

        *this << tmp_key;
        return *this << tmp_value;
    }
    template <typename DataType, int Rows, int Cols>
    BinarySerializer &operator<<(Eigen::Matrix<DataType, Rows, Cols> &obj) {
        serialize(*this, obj);
        return *this;
    }
    template <typename DataType> BinarySerializer &operator<<(Eigen::Quaternion<DataType> &obj) {
        serialize(*this, obj);
        return *this;
    }
    void reset() { os.str(""); }
    std::ostringstream &outStream() { return os; }
    std::string str() { return os.str(); }

private:
    std::ostringstream os;
};

template <typename SerializableType> void deserialize(BinaryDeserializer &s, SerializableType &obj) {
    obj.deserialize(s);
}

template <typename SerializableType> void deserialize(BinaryDeserializer &s, SerializableType *ptr) {
    ptr->deserialize(s);
}

template <typename SerializableType> void deserialize(BinaryDeserializer &s, std::vector<SerializableType> &obj) {
    int len = 0;
    deserialize(s, len);
    for (int i = 0; i < len; ++i) {
        SerializableType tmp;
        deserialize(s, tmp);
        obj.emplace_back(tmp);
    }
}

template <typename SerializableType> void deserialize(BinaryDeserializer &s, std::list<SerializableType> &obj) {
    int len = 0;
    deserialize(s, len);
    for (int i = 0; i < len; ++i) {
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
    int size = tmp_key.size();
    for (int i = 0; i < size; ++i) {
        obj.insert(std::make_pair(tmp_key[i], tmp_value[i]));
    }
}

template <typename SerializableTypeA, typename SerializableTypeB>
void deserialize(BinaryDeserializer &s, std::unordered_map<SerializableTypeA, SerializableTypeB> &obj) {
    std::vector<SerializableTypeA> tmp_key;
    std::vector<SerializableTypeB> tmp_value;
    deserialize(s, tmp_key);
    deserialize(s, tmp_value);
    int size = tmp_key.size();
    for (int i = 0; i < size; ++i) {
        obj.insert(std::make_pair(tmp_key[i], tmp_value[i]));
    }
}

template <typename DataType, int Rows, int Cols>
void deserialize(BinaryDeserializer &s, Eigen::Matrix<DataType, Rows, Cols> &obj) {
    int rows = 0;
    int cols = 0;
    deserialize(s, rows);
    deserialize(s, cols);
    obj.resize(rows, cols);
    for (int i = 0; i < rows; ++i) {
        for (int j = 0; j < cols; ++j) {
            DataType tmp;
            deserialize(s, tmp);
            obj(i, j) = tmp;
        }
    }
}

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
    BinaryDeserializer(const std::string &str) : binary(str) {}
    template <typename SerializableType> void operator>>(SerializableType &obj) { deserialize(*this, obj); }
    template <typename SerializableType> void operator>>(SerializableType *obj) { deserialize(*this, obj); }
    template <typename SerializableType> void operator>>(std::vector<SerializableType> &obj) {
        int len = obj.size();
        deserialize(*this, len);

        for (int i = 0; i < len; ++i) {
            SerializableType tmp;
            deserialize(*this, tmp);
            obj.emplace_back(tmp);
        }
    }
    template <typename SerializableType> void operator>>(std::list<SerializableType> &obj) {
        int len = obj.size();
        deserialize(*this, len);

        for (int i = 0; i < len; ++i) {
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
        int size = tmp_key.size();
        for (int i = 0; i < size; ++i) {
            obj.insert(std::make_pair(tmp_key[i], tmp_value[i]));
        }
    }
    template <typename SerializableTypeA, typename SerializableTypeB>
    void operator>>(std::unordered_map<SerializableTypeA, SerializableTypeB> &obj) {
        std::vector<SerializableTypeA> tmp_key;
        std::vector<SerializableTypeB> tmp_value;
        *this >> tmp_key;
        *this >> tmp_value;
        int size = tmp_key.size();
        for (int i = 0; i < size; ++i) {
            obj.insert(std::make_pair(tmp_key[i], tmp_value[i]));
        }
    }
    template <typename DataType, int Rows, int Cols> void operator>>(Eigen::Matrix<DataType, Rows, Cols> &obj) {
        deserialize(*this, obj);
    }
    template <typename DataType> void operator>>(Eigen::Quaternion<DataType> &obj) { deserialize(*this, obj); }
    void reset(const std::string &str) { binary = str; }
    std::string &str() { return binary; }

private:
    std::string binary;
};

template <typename SerializableType>
void serialize(nlohmann::json &val, const std::string &name, SerializableType &obj) {
    obj.serialize(val[name]);
}

template <typename SerializableType>
void serialize(nlohmann::json &val, const std::string &name, std::vector<SerializableType> &obj) {
    int len = obj.size();
    serialize(val[name], "size", len);
    for (int i = 0; i < len; ++i) {
        std::string data = "data_" + std::to_string(i);
        serialize(val[name], data, obj[i]);
    }
}

template <typename SerializableType>
void serialize(nlohmann::json &val, const std::string &name, std::list<SerializableType> &obj) {
    int len = obj.size();
    serialize(val[name], "size", len);
    int i = 0;
    for (auto it = obj.begin(); it != obj.end(); ++it, ++i) {
        std::string data = "data_" + std::to_string(i);
        serialize(val[name], data, *it);
    }
}

template <typename SerializableType>
void serialize(nlohmann::json &val, const std::string &name, std::set<SerializableType> &obj) {
    std::vector<SerializableType> tmp;
    std::copy(obj.begin(), obj.end(), std::back_inserter(tmp));
    serialize(val, name, tmp);
}

template <typename SerializableTypeA, typename SerializableTypeB>
void serialize(nlohmann::json &val, const std::string &name, std::map<SerializableTypeA, SerializableTypeB> &obj) {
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
               std::unordered_map<SerializableTypeA, SerializableTypeB> &obj) {
    std::vector<SerializableTypeA> tmp_key;
    std::vector<SerializableTypeB> tmp_value;

    for (auto it = obj.begin(); it != obj.end(); ++it) {
        tmp_key.push_back(it->first);
        tmp_value.push_back(it->second);
    }

    serialize(val, name + "_key", tmp_key);
    serialize(val, name + "_value", tmp_value);
}

template <> void serialize(nlohmann::json &val, const std::string &name, i8 &obj);
template <> void serialize(nlohmann::json &val, const std::string &name, u8 &obj);
template <> void serialize(nlohmann::json &val, const std::string &name, i16 &obj);
template <> void serialize(nlohmann::json &val, const std::string &name, u16 &obj);
template <> void serialize(nlohmann::json &val, const std::string &name, i32 &obj);
template <> void serialize(nlohmann::json &val, const std::string &name, u32 &obj);
template <> void serialize(nlohmann::json &val, const std::string &name, i64 &obj);
template <> void serialize(nlohmann::json &val, const std::string &name, u64 &obj);
template <> void serialize(nlohmann::json &val, const std::string &name, f32 &obj);
template <> void serialize(nlohmann::json &val, const std::string &name, f64 &obj);

class JsonSerializer {
public:
    JsonSerializer(const std::string &name) { filename = name + ".json"; }
    template <typename SerializableType>
    JsonSerializer &transferToJson(const std::string &name, SerializableType &obj) {
        serialize(root, name, obj);
        std::ofstream file_stream(filename, std::ios::out | std::ios::app);
        file_stream << root.dump(4);
        file_stream.close();
        root.clear();
        return *this;
    }
    template <typename SerializableType>
    JsonSerializer &transferToJson(const std::string &name, std::vector<SerializableType> &obj) {
        int len = obj.size();
        serialize(root[name], "size", len);

        for (int i = 0; i < len; ++i) {
            std::string data = "data_" + std::to_string(i);
            serialize(root[name], data, obj[i]);
        }
        std::ofstream file_stream(filename, std::ios::out | std::ios::app);
        file_stream << root.dump(4);
        file_stream.close();
        root.clear();
        return *this;
    }
    template <typename SerializableType>
    JsonSerializer &transferToJson(const std::string &name, std::list<SerializableType> &obj) {
        int len = obj.size();
        serialize(root[name], "size", len);
        int i = 0;
        for (auto it = obj.begin(); it != obj.end(); ++it, ++i) {
            std::string data = "data_" + std::to_string(i);
            serialize(root[name], data, *it);
        }
        std::ofstream file_stream(filename, std::ios::out | std::ios::app);
        file_stream << root.dump(4);
        file_stream.close();
        root.clear();
        return *this;
    }
    template <typename SerializableType>
    JsonSerializer &transferToJson(const std::string &name, std::set<SerializableType> &obj) {
        std::vector<SerializableType> tmp;
        std::copy(obj.begin(), obj.end(), std::back_inserter(tmp));
        serialize(root, name, tmp);
        std::ofstream file_stream(filename, std::ios::out | std::ios::app);
        file_stream << root.dump(4);
        file_stream.close();
        root.clear();
        return *this;
    }
    template <typename SerializableTypeA, typename SerializableTypeB>
    JsonSerializer &transferToJson(const std::string &name, std::map<SerializableTypeA, SerializableTypeB> &obj) {
        std::vector<SerializableTypeA> tmp_key;
        std::vector<SerializableTypeB> tmp_value;

        for (auto it = obj.begin(); it != obj.end(); ++it) {
            tmp_key.push_back(it->first);
            tmp_value.push_back(it->second);
        }
        serialize(root, name + "_key", tmp_key);
        serialize(root, name + "_value", tmp_value);
        std::ofstream file_stream(filename, std::ios::out | std::ios::app);
        file_stream << root.dump(4);
        file_stream.close();
        root.clear();
        return *this;
    }
    template <typename SerializableTypeA, typename SerializableTypeB>
    JsonSerializer &transferToJson(const std::string &name,
                                   std::unordered_map<SerializableTypeA, SerializableTypeB> &obj) {
        std::vector<SerializableTypeA> tmp_key;
        std::vector<SerializableTypeB> tmp_value;

        for (auto it = obj.begin(); it != obj.end(); ++it) {
            tmp_key.push_back(it->first);
            tmp_value.push_back(it->second);
        }
        serialize(root, name + "_key", tmp_key);
        serialize(root, name + "_value", tmp_value);
        std::ofstream file_stream(filename, std::ios::out | std::ios::app);
        file_stream << root.dump(4);
        file_stream.close();
        root.clear();
        return *this;
    }
    void reset() {
        std::ofstream file_stream(filename, std::ios::out);
        file_stream.close();
    }

private:
    std::string filename;
    nlohmann::json root;
};

template <typename SerializableType>
void deserialize(nlohmann::json &val, const std::string &name, SerializableType &obj) {
    obj.deserialize(val[name]);
}

template <typename SerializableType>
void deserialize(nlohmann::json &val, const std::string &name, std::vector<SerializableType> &obj) {
    int len = 0;
    deserialize(val[name], "size", len);
    for (int i = 0; i < len; ++i) {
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
    JsonDeserializer(const std::string &name) { filename = name + ".json"; }
    template <typename SerializableType> void transferToObject(const std::string &name, SerializableType &obj) {
        std::ifstream file_stream(filename, std::ios::in);
        file_stream >> root;
        deserialize(root, name, obj);
        file_stream.close();
    }
    template <typename SerializableType>
    void transferToObject(const std::string &name, std::vector<SerializableType> &obj) {
        std::ifstream file_stream(filename, std::ios::in);
        file_stream >> root;
        int len = 0;
        deserialize(root[name], "size", len);
        for (int i = 0; i < len; ++i) {
            SerializableType tmp;
            std::string data = "data_" + std::to_string(i);
            deserialize(root[name], data, tmp);
            obj.emplace_back(tmp);
        }
        file_stream.close();
    }
    template <typename SerializableTypeA, typename SerializableTypeB>
    void transferToObject(const std::string &name, std::map<SerializableTypeA, SerializableTypeB> &obj) {
        std::ifstream file_stream(filename, std::ios::in);
        file_stream >> root;

        std::vector<SerializableTypeA> tmp_key;
        std::vector<SerializableTypeB> tmp_value;
        deserialize(root, name + "_key", tmp_key);
        deserialize(root, name + "_value", tmp_value);
        int size = tmp_key.size();
        for (int i = 0; i < size; ++i) {
            obj.insert(std::make_pair(tmp_key[i], tmp_value[i]));
        }
        file_stream.close();
    }
    template <typename SerializableTypeA, typename SerializableTypeB>
    void transferToObject(const std::string &name, std::unordered_map<SerializableTypeA, SerializableTypeB> &obj) {
        std::ifstream file_stream(filename, std::ios::in);
        file_stream >> root;

        std::vector<SerializableTypeA> tmp_key;
        std::vector<SerializableTypeB> tmp_value;
        deserialize(root, name + "_key", tmp_key);
        deserialize(root, name + "_value", tmp_value);
        int size = tmp_key.size();
        for (int i = 0; i < size; ++i) {
            obj.insert(std::make_pair(tmp_key[i], tmp_value[i]));
        }
        file_stream.close();
    }

private:
    std::string filename;
    nlohmann::json root;
};

} // namespace vernon

#endif
