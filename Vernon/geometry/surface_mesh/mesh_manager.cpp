#include "mesh_manager.h"
#include "surface_mesh.h"

namespace vernon {
namespace geometry {

std::string IndexTriangle::triangleKey() const {
    std::string key;
    for (auto val : utils::canonPermutation({a, b, c})) {
        key += std::to_string(val) + "_";
    }
    return key;
}

void VertexAttr::setAttr(const VertexAttrTag &tag, Eigen::VectorXf data) { _attrs[tag] = std::move(data); }

void VertexAttr::removeAttr(const VertexAttrTag &tag) { _attrs.erase(tag); }

bool VertexAttr::hasAttr(const VertexAttrTag &tag) const { return _attrs.count(tag); }

const Eigen::VectorXf &VertexAttr::getAttr(const VertexAttrTag &tag) const { return _attrs.at(tag); }

VertexAttr::Iterator VertexAttr::begin() { return _attrs.begin(); }

VertexAttr::Iterator VertexAttr::end() { return _attrs.end(); }

VertexAttr::ConstIterator VertexAttr::begin() const { return _attrs.begin(); }

VertexAttr::ConstIterator VertexAttr::end() const { return _attrs.end(); }

VertexAttr::ConstIterator VertexAttr::cbegin() const { return _attrs.cbegin(); }

VertexAttr::ConstIterator VertexAttr::cend() const { return _attrs.cend(); }

VertexAttrBuffer::VertexAttrBuffer(int elem_num) : _elem_num(elem_num) {}

void VertexAttrBuffer::append(const Eigen::VectorXf &data) {
    VERNON_EXPECT(data.size() == _elem_num, "Attr data size not equal to elem num");
    for (int i = 0; i < _elem_num; ++i)
        _attr.emplace_back(data(i));
}

Eigen::Map<Eigen::VectorXf> VertexAttrBuffer::operator[](size_t index) {
    return Eigen::Map<Eigen::VectorXf>(_attr.data() + index * _elem_num, _elem_num);
}

Eigen::Map<const Eigen::VectorXf> VertexAttrBuffer::at(size_t index) const {
    return Eigen::Map<const Eigen::VectorXf>(_attr.data() + index * _elem_num, _elem_num);
}

void VertexAttrBuffer::erase(size_t index) {
    if (!size())
        return;
    if (index != size() - 1) {
        size_t last_idx = size() - 1;
        for (int i = 0; i < _elem_num; ++i) {
            std::swap(_attr[index * _elem_num + i], _attr[last_idx * _elem_num + i]);
        }
    }
    _attr.resize(_attr.size() - _elem_num);
}

const std::vector<float> &VertexAttrBuffer::attr() const { return _attr; }

int VertexAttrBuffer::elemNum() const { return _elem_num; }

size_t VertexAttrBuffer::size() const { return _attr.size() / _elem_num; }

void VertexAttrBuffer::clear() { _attr.clear(); }

// SurfaceMeshFaceBuffer implement

void SurfaceMeshFaceBuffer::addVertex(VertexId vid, const Eigen::Vector3f &position, BufferId bid) {
    if (attr_offset[bid].count(vid)) {
        VertexAttrTag tag{VertexAttrTag::Position};
        for (auto &tri_attr : attr_offset[bid][vid]) {
            for (auto &tri_offset : tri_attr.second) {
                triangle_attr_buffer[tag][tri_offset.second] = position;
            }
        }
    }
}

void SurfaceMeshFaceBuffer::removeVertex(VertexId vid, BufferId bid) {
    if (attr_offset[bid].count(vid)) {
        for (auto &tri_attr : attr_offset[bid][vid]) {
            for (auto &tri_offset : tri_attr.second) {
                for (auto &attr : triangle_attr_buffer) {
                    attr.second.erase(tri_offset.second);
                }
            }
        }
    }
}

void SurfaceMeshFaceBuffer::addFace(const IndexFace &face, const std::unordered_map<VertexId, VertexAttr> &attrs,
                                    BufferId bid) {
    FaceId fid = face.fid;
    for (auto &tri : face.triangles) {
        bool new_face = true;
        TriangleKey tri_key = tri.triangleKey();
        std::array<VertexId, 3> vids{tri.a, tri.b, tri.c};
        for (auto &vid : vids) {
            if (attr_offset[bid][vid][fid].count(tri_key)) {
                size_t offset = attr_offset[bid][vid][fid][tri_key];
                for (auto &attr : attrs.at(vid)) {
                    triangle_attr_buffer[attr.first][offset] = attr.second;
                }
                new_face = false;
            } else {
                size_t offset = 0;
                if (triangle_attr_buffer.size()) {
                    offset = triangle_attr_buffer.begin()->second.size();
                }
                attr_offset[bid][vid][fid][tri_key] = offset;
                offset_info[offset] = OffsetTriangleInfo{bid, fid, tri_key, vid};
                for (auto &attr : attrs.at(vid)) {
                    if (!triangle_attr_buffer.count(attr.first)) {
                        triangle_attr_buffer[attr.first] = VertexAttrBuffer(attr.first.elemNum());
                    }
                    triangle_attr_buffer[attr.first].append(attr.second);
                }
            }
        }
        if (new_face) {
            int a_offset = attr_offset[bid][tri.a][fid][tri_key];
            int b_offset = attr_offset[bid][tri.b][fid][tri_key];
            int c_offset = attr_offset[bid][tri.c][fid][tri_key];
            index_buffer.emplace_back(a_offset);
            index_buffer.emplace_back(b_offset);
            index_buffer.emplace_back(c_offset);
        }
    }
}

void SurfaceMeshFaceBuffer::removeFace(const IndexFace &face, BufferId bid) {
    for (auto &tri : face.triangles) {
        TriangleKey tri_key = tri.triangleKey();
        std::array<VertexId, 3> vids{tri.a, tri.b, tri.c};
        for (auto &vid : vids) {
            int offset = attr_offset[bid][vid][face.fid][tri_key];
            int size = triangle_attr_buffer.begin()->second.size();
            auto last_info = offset_info[size - 1];
            for (auto &attr : triangle_attr_buffer) {
                attr.second.erase(offset);
            }
            if (offset != size - 1) {
                // buffer will swap with last element
                offset_info[offset] = last_info;
                attr_offset[bid][last_info.vid][last_info.fid][last_info.tri] = offset;
                std::swap(index_buffer[offset], index_buffer[size - 1]);
            }
            index_buffer.pop_back();
            attr_offset[bid][vid][face.fid].erase(tri_key);
        }
    }
}

VertexAttr SurfaceMeshFaceBuffer::faceVertexAttr(FaceId fid, VertexId vid, BufferId bid) const {
    VertexAttr attr;
    size_t offset = attr_offset.at(bid).at(vid).at(fid).begin()->second;
    for (auto &tri_attr : triangle_attr_buffer) {
        attr.setAttr(tri_attr.first, tri_attr.second.at(offset));
    }
    return attr;
}

Eigen::VectorXf SurfaceMeshFaceBuffer::faceVertexAttr(const VertexAttrTag &tag, FaceId fid, VertexId vid,
                                                      BufferId bid) const {
    size_t offset = attr_offset.at(bid).at(vid).at(fid).begin()->second;
    return triangle_attr_buffer.at(tag).at(offset);
}

void SurfaceMeshFaceBuffer::updateFaceVertexAttr(const VertexAttrTag &tag, FaceId fid, VertexId vid,
                                                 const Eigen::VectorXf &data, BufferId bid) {
    auto buffer_len = size();
    if (!triangle_attr_buffer.count(tag)) {
        triangle_attr_buffer[tag] = VertexAttrBuffer(tag.elemNum());
        for (int i = 0; i < buffer_len; ++i) {
            Eigen::VectorXf dummy_data =
                Eigen::VectorXf::Constant(tag.elemNum(), std::numeric_limits<float>::quiet_NaN());
            triangle_attr_buffer[tag].append(dummy_data);
        }
    }
    // update all triangles in face
    for (auto &tri_offset : attr_offset[bid][vid][fid]) {
        triangle_attr_buffer[tag][tri_offset.second] = data;
    }
}

std::unordered_set<FaceId> SurfaceMeshFaceBuffer::adjacentFaceIndice(VertexId vid, BufferId bid) const {
    std::unordered_set<FaceId> face_indice;
    for (auto &foffset : attr_offset.at(bid).at(vid)) {
        face_indice.insert(foffset.first);
    }
    return face_indice;
}

bool SurfaceMeshFaceBuffer::hasAttr(const VertexAttrTag &tag) const { return triangle_attr_buffer.count(tag); }

size_t SurfaceMeshFaceBuffer::size() const {
    size_t buffer_len = 0;
    int i = 0;
    for (auto &attr_buffer : triangle_attr_buffer) {
        if (i > 0) {
            VERNON_EXPECT(buffer_len == attr_buffer.second.size(), "Each Attr should have same length");
        }
        buffer_len = attr_buffer.second.size();
        ++i;
    }
    return buffer_len;
}

void SurfaceMeshFaceBuffer::clear(BufferId id) {
    /// TODO: clear specific buffer
    attr_offset.clear();
}

void SurfaceMeshFaceBuffer::clear() {
    triangle_attr_buffer.clear();
    attr_offset.clear();
    offset_info.clear();
}

// surface mesh buffer implement
void SurfaceMeshBuffer::addVertex(VertexId vid, const Eigen::Vector3f &position, BufferId bid) {
    if (pos_offset[bid].count(vid)) {
        position_buffer[pos_offset[bid][vid]] = position;
        // if face vertex attr exist, also update position
        face_buffer.addVertex(vid, position, bid);
    } else {
        pos_offset[bid][vid] = position_buffer.size();
        position_buffer.append(position);
    }
}

void SurfaceMeshBuffer::removeVertex(VertexId vid, BufferId bid) {
    /// TODO: (xinyu) need to update offset to attr info
    if (pos_offset[bid].count(vid)) {
        int offset = pos_offset[bid][vid];
        position_buffer.erase(offset);
        pos_offset[bid].erase(vid);
        // if face vertex attr exist, also update position
        face_buffer.removeVertex(vid, bid);
    }
}

void SurfaceMeshBuffer::addFace(const IndexFace &face, const std::unordered_map<VertexId, VertexAttr> &attrs,
                                BufferId bid) {
    face_buffer.addFace(face, attrs, bid);
}

void SurfaceMeshBuffer::removeFace(const IndexFace &face, BufferId bid) { face_buffer.removeFace(face, bid); }

Eigen::Vector3f SurfaceMeshBuffer::vertex(VertexId vid, BufferId bid) const {
    return position_buffer.at(pos_offset.at(bid).at(vid));
}

VertexAttr SurfaceMeshBuffer::faceVertexAttr(FaceId fid, VertexId vid, BufferId bid) const {
    return face_buffer.faceVertexAttr(fid, vid, bid);
}

Eigen::VectorXf SurfaceMeshBuffer::faceVertexAttr(const VertexAttrTag &tag, FaceId fid, VertexId vid,
                                                  BufferId bid) const {
    return face_buffer.faceVertexAttr(tag, fid, vid, bid);
}

void SurfaceMeshBuffer::updateFaceVertexAttr(const VertexAttrTag &tag, FaceId fid, VertexId vid,
                                             const Eigen::VectorXf &data, BufferId bid) {
    face_buffer.updateFaceVertexAttr(tag, fid, vid, data, bid);
}

std::unordered_set<FaceId> SurfaceMeshBuffer::adjacentFaceIndice(VertexId vid, BufferId bid) const {
    return face_buffer.adjacentFaceIndice(vid, bid);
}

bool SurfaceMeshBuffer::hasAttr(const VertexAttrTag &tag) const { return face_buffer.hasAttr(tag); }

void SurfaceMeshBuffer::clear() {
    position_buffer.clear();
    pos_offset.clear();
    face_buffer.clear();
}

// surface mesh manager implement

void SurfaceMeshManager::addMesh(SurfaceMesh *mesh) {
    // add vertex position data
    for (const auto &vid : mesh->vertexIndice()) {
        mesh_data_buffer.addVertex(vid, mesh->vertex(vid));
    }
    // add face data
    for (const auto &face : mesh->faces()) {
        std::unordered_map<VertexId, VertexAttr> attrs;
        for (const auto &vid : face.second.vertexIndice()) {
            attrs[vid] = mesh->faceVertexAttr(face.first, vid);
        }
        mesh_data_buffer.addFace(face.second, attrs);
    }
}

void SurfaceMeshManager::removeMesh(SurfaceMesh *mesh) { clear(mesh); }

void SurfaceMeshManager::addVertex(SurfaceMesh *mesh, VertexId vid, const Eigen::Vector3f &position) {
    mesh_data_buffer.addVertex(vid, position);
}

void SurfaceMeshManager::addFace(SurfaceMesh *mesh, const IndexFace &face,
                                 const std::unordered_map<VertexId, VertexAttr> &attrs, const std::string &group_name) {
    mesh_data_buffer.addFace(face, attrs);
}

void SurfaceMeshManager::removeFace(SurfaceMesh *mesh, const IndexFace &face) { mesh_data_buffer.removeFace(face); }

void SurfaceMeshManager::updateTransform(SurfaceMesh *mesh, const Eigen::Matrix4f &model) {}

void SurfaceMeshManager::substitute(SurfaceMesh *old_mesh, SurfaceMesh *new_mesh) {}

Eigen::Vector3f SurfaceMeshManager::vertex(const SurfaceMesh *mesh, VertexId vid) const {
    return mesh_data_buffer.vertex(vid);
}

VertexAttr SurfaceMeshManager::faceVertexAttr(const SurfaceMesh *mesh, FaceId fid, VertexId vid) const {
    return mesh_data_buffer.faceVertexAttr(fid, vid);
}

Eigen::VectorXf SurfaceMeshManager::faceVertexAttr(const SurfaceMesh *mesh, const VertexAttrTag &tag, FaceId fid,
                                                   VertexId vid) const {
    return mesh_data_buffer.faceVertexAttr(tag, fid, vid);
}

void SurfaceMeshManager::updateFaceVertexAttr(SurfaceMesh *mesh, const VertexAttrTag &tag, FaceId fid, VertexId vid,
                                              const Eigen::VectorXf &data) {
    return mesh_data_buffer.updateFaceVertexAttr(tag, fid, vid, data);
}

std::unordered_set<FaceId> SurfaceMeshManager::adjacentFaceIndice(const SurfaceMesh *mesh, VertexId vid) const {
    return mesh_data_buffer.adjacentFaceIndice(vid);
}

bool SurfaceMeshManager::hasAttr(const SurfaceMesh *mesh, const VertexAttrTag &tag) const {
    return mesh_data_buffer.hasAttr(tag);
}

void SurfaceMeshManager::clear(SurfaceMesh *mesh) { mesh_data_buffer.clear(); }

// surface mesh proxy implement

SurfaceMeshProxy::SurfaceMeshProxy(SurfaceMesh *mesh) : _mesh(mesh) { _managers.insert(&default_manager); }

SurfaceMeshProxy::SurfaceMeshProxy(SurfaceMeshProxy &&proxy) noexcept { *this = std::move(proxy); }

SurfaceMeshProxy &SurfaceMeshProxy::operator=(SurfaceMeshProxy &&proxy) noexcept {
    default_manager = std::move(proxy.default_manager);
    for (auto &manager : _managers) {
        manager->substitute(_mesh, proxy._mesh);
    }
    return *this;
}

void SurfaceMeshProxy::addManager(SurfaceMeshManagerTrait *manager) {
    if (!_managers.count(manager)) {
        manager->addMesh(_mesh);
        _managers.insert(manager);
    }
}

void SurfaceMeshProxy::removeManager(SurfaceMeshManagerTrait *manager) {
    if (manager != &default_manager) {
        _managers.erase(manager);
    }
}

void SurfaceMeshProxy::addVertex(VertexId vid, const Eigen::Vector3f &position) {
    for (auto &manager : _managers) {
        manager->addVertex(_mesh, vid, position);
    }
}

void SurfaceMeshProxy::removeVertex(VertexId vid) {
    for (auto &manager : _managers) {
        // manager->removeVertex(_mesh, vid);
    }
}

void SurfaceMeshProxy::addFace(const IndexFace &face, const std::unordered_map<VertexId, VertexAttr> &attrs,
                               const std::string &group_name) {
    for (auto &manager : _managers) {
        manager->addFace(_mesh, face, attrs, group_name);
    }
}

void SurfaceMeshProxy::removeFace(const IndexFace &face) {
    for (auto &manager : _managers) {
        manager->removeFace(_mesh, face);
    }
}

void SurfaceMeshProxy::updateTransform(const Eigen::Matrix4f &model) {
    for (auto &manager : _managers) {
        manager->updateTransform(_mesh, model);
    }
}

Eigen::Vector3f SurfaceMeshProxy::vertex(VertexId vid) const { return default_manager.vertex(_mesh, vid); }

VertexAttr SurfaceMeshProxy::faceVertexAttr(FaceId fid, VertexId vid) const {
    return default_manager.faceVertexAttr(_mesh, fid, vid);
}

Eigen::VectorXf SurfaceMeshProxy::faceVertexAttr(const VertexAttrTag &tag, FaceId fid, VertexId vid) const {
    return default_manager.faceVertexAttr(_mesh, tag, fid, vid);
}

void SurfaceMeshProxy::updateFaceVertexAttr(const VertexAttrTag &tag, FaceId fid, VertexId vid,
                                            const Eigen::VectorXf &data) {
    for (auto &manager : _managers) {
        manager->updateFaceVertexAttr(_mesh, tag, fid, vid, data);
    }
}

std::unordered_set<FaceId> SurfaceMeshProxy::adjacentFaceIndice(VertexId vid) const {
    return default_manager.adjacentFaceIndice(_mesh, vid);
}

bool SurfaceMeshProxy::hasAttr(const VertexAttrTag &tag) const { return default_manager.hasAttr(_mesh, tag); }

void SurfaceMeshProxy::clear() {
    for (auto &manager : _managers) {
        manager->clear(_mesh);
    }
}

void SurfaceMeshProxy::destroy() {
    std::cout << "mesh dtor:" << _mesh->name() << std::endl;
    for (auto &manager : _managers) {
        manager->removeMesh(_mesh);
    }
}

} // namespace geometry
} // namespace vernon