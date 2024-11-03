#ifndef VERNON_BASE_H
#define VERNON_BASE_H

#include <eigen3/Eigen/Eigen>
#include <optional>
#include <unordered_map>
#include <vector>

namespace Vernon {
namespace Geometry {

using VertexId = int;
using FaceId = int;

struct EdgePair {
    EdgePair() {}
    EdgePair(VertexId v1, VertexId v2) : u(v1), v(v2) {}
    VertexId u;
    VertexId v;
};

struct UndirectedEdge : public EdgePair {
    UndirectedEdge() {}
    UndirectedEdge(VertexId v1, VertexId v2) : EdgePair(v1, v2) {}
    bool operator==(const UndirectedEdge &ep) const { return (u == ep.u && v == ep.v) || (u == ep.v && v == ep.u); }
    bool operator!=(const UndirectedEdge &ep) const { return !(*this == ep); }
    struct Hash {
        size_t operator()(const UndirectedEdge &ue) const {
            VertexId v = ue.u > ue.v ? ue.v : ue.u;
            VertexId u = ue.u > ue.v ? ue.u : ue.v;
            return static_cast<size_t>(u) << 32 | static_cast<size_t>(v);
        }
    };
};

struct DirectedEdge : public EdgePair {
    DirectedEdge() {}
    DirectedEdge(VertexId v1, VertexId v2) : EdgePair(v1, v2) {}
    bool operator==(const DirectedEdge &ep) const { return (u == ep.u && v == ep.v); }
    bool operator!=(const DirectedEdge &ep) const { return !(*this == ep); }
    struct Hash {
        size_t operator()(const DirectedEdge &de) const {
            return static_cast<size_t>(de.u) << 32 | static_cast<size_t>(de.v);
        }
    };
};

enum class DataType { U8, U16, U32, U64, I8, I16, I32, I64, F32, F64 };
enum VertexAttrTag { Position = 0, Normal, UV0, UV1, UV2, UV3, Curvate, AttrNum };

using LODLevel = int;

struct VertexAttr {
    VertexAttrTag tag;
    DataType data_type;
    size_t elem_num;
};

inline std::array<VertexAttr, AttrNum> attr_elem = {
    VertexAttr{Position, DataType::F32, 3}, VertexAttr{Normal, DataType::F32, 3}, VertexAttr{UV0, DataType::F32, 2},
    VertexAttr{UV1, DataType::F32, 2},      VertexAttr{UV2, DataType::F32, 2},    VertexAttr{UV3, DataType::F32, 3},
    VertexAttr{Curvate, DataType::F32, 1},
};

class Primitive;

/// \brief unified buffer for storing vertex attributions
class LODBuffer {
public:
    LODBuffer() : _attr_data(AttrNum) {}
    void setVertexAttr(Primitive *primitive, VertexId id, VertexAttrTag tag, const Eigen::VectorXf &data) {
        size_t elem_num = attr_elem[tag].elem_num;
        if (attr_offset.count(primitive)) {
            if (attr_offset[primitive].count(id)) {
                // change data in that offset
                size_t offset = attr_offset[primitive][id];
                for (int i = 0; i < elem_num; ++i)
                    _attr_data[tag][offset * elem_num + i] = data(i);
                return;
            }
        }
        size_t offset = _attr_data[tag].size() / elem_num;
        attr_offset[primitive][id] = offset;
        for (auto &elem : data)
            _attr_data[tag].emplace_back(elem);
        _attr_vid.emplace_back(id);
        // make each attr maintain the same offset
        for (int i = 0; i < AttrNum; ++i) {
            _attr_data[i].resize((offset + 1) * attr_elem[i].elem_num);
        }
    }
    bool hasAttr(Primitive *primitive, VertexId id, VertexAttrTag tag) const { return false; }
    void removeVertex(Primitive *primitive, VertexId id) {
        if (attr_offset.count(primitive)) {
            if (attr_offset[primitive].count(id)) {
                size_t offset = attr_offset[primitive][id];
                size_t last_idx = _attr_data[0].size() / attr_elem[0].elem_num;
                if (offset != last_idx - 1) {
                    // if offset is not the last element, swap data then pop
                    VertexId last_vid = _attr_vid.back();
                    attr_offset[primitive][last_vid] = offset;
                    // swap current and last
                    for (int i = 0; i < AttrNum; ++i) {
                        size_t elem_num = attr_elem[i].elem_num;
                        for (int j = 0; j < elem_num; ++j) {
                            std::swap(_attr_data[i][offset * elem_num + j],
                                      _attr_data[i][(last_idx - 1) * elem_num + j]);
                        }
                    }
                    std::swap(_attr_vid[offset], _attr_vid.back());
                }
                attr_offset[primitive].erase(id);
                // pop elem_num data per attr tag
                for (int i = 0; i < AttrNum; ++i) {
                    for (int j = 0; j < attr_elem[i].elem_num; ++j) {
                        _attr_data[i].pop_back();
                    }
                }
                _attr_vid.pop_back();
            }
        }
    }

    std::optional<size_t> vertexOffset(Primitive *primitive, VertexId id) const {
        if (attr_offset.count(primitive)) {
            if (attr_offset.at(primitive).count(id)) {
                return attr_offset.at(primitive).at(id);
            }
        }
        return std::nullopt;
    }
    Eigen::Map<Eigen::Vector3f> position(Primitive *primitive, VertexId id) {
        size_t offset = attr_offset[primitive][id];
        return Eigen::Map<Eigen::Vector3f>(_attr_data[Position].data() + 3 * offset, 3);
    }

private:
    // raw data for render buffer
    std::vector<std::vector<float>> _attr_data;
    std::vector<VertexId> _attr_vid;
    std::unordered_map<Primitive *, std::unordered_map<VertexId, size_t>> attr_offset;
};

class VertexAttrPool {
public:
    static void setVertexAttr(Primitive *primitive, VertexId id, VertexAttrTag tag, const Eigen::VectorXf &data,
                              LODLevel level = 0) {
        if (level >= default_lod_level) {
            resizeLOD(level + 1);
        }
        instance().lod_buffers[level].setVertexAttr(primitive, id, tag, data);
    }
    static bool hasAttr(Primitive *primitive, VertexId id, VertexAttrTag tag, LODLevel level = 0) {
        return instance().lod_buffers[level].hasAttr(primitive, id, tag);
    }
    static void removeVertex(Primitive *primitive, VertexId id, LODLevel level = 0) {
        instance().lod_buffers[level].removeVertex(primitive, id);
    }
    static Eigen::Map<Eigen::Vector3f> position(Primitive *primitive, VertexId id, LODLevel level = 0) {
        return instance().lod_buffers[level].position(primitive, id);
    }
    static std::vector<int> triangleIndex(Primitive *primitive, VertexId a, VertexId b, VertexId c,
                                          LODLevel level = 0) {
        return vertexIndices(primitive, {a, b, c}, level);
    }
    static std::vector<int> edgeIndex(Primitive *primitive, VertexId a, VertexId b, LODLevel level = 0) {
        return vertexIndices(primitive, {a, b}, level);
    }
    static std::vector<int> vertexIndex(Primitive *primitive, VertexId a, LODLevel level = 0) {
        return vertexIndices(primitive, {a}, level);
    }
    static void resizeLOD(int level) { instance().lod_buffers.resize(level); }

private:
    static constexpr int default_lod_level = 3;
    VertexAttrPool() : lod_buffers(default_lod_level) {}
    static VertexAttrPool &instance() {
        static VertexAttrPool pool;
        return pool;
    }
    static std::vector<int> vertexIndices(Primitive *primitive, const std::vector<VertexId> &vids, LODLevel level = 0) {
        std::vector<int> indices;
        for (auto &id : vids) {
            auto offset = instance().lod_buffers[level].vertexOffset(primitive, id);
            if (offset) {
                indices.emplace_back(offset.value());
            }
        }
        return indices;
    }
    std::vector<LODBuffer> lod_buffers;
};

} // namespace Geometry
} // namespace Vernon

#endif