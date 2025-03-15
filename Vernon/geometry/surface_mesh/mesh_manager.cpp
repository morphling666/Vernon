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

void VertexAttr::setAttr(const VertexAttrTag &tag, Eigen::VectorXf data) { attrs_[tag] = std::move(data); }

void VertexAttr::removeAttr(const VertexAttrTag &tag) { attrs_.erase(tag); }

bool VertexAttr::hasAttr(const VertexAttrTag &tag) const { return attrs_.count(tag); }

const Eigen::VectorXf &VertexAttr::getAttr(const VertexAttrTag &tag) const { return attrs_.at(tag); }

VertexAttr::Iterator VertexAttr::begin() { return attrs_.begin(); }

VertexAttr::Iterator VertexAttr::end() { return attrs_.end(); }

VertexAttr::ConstIterator VertexAttr::begin() const { return attrs_.begin(); }

VertexAttr::ConstIterator VertexAttr::end() const { return attrs_.end(); }

VertexAttr::ConstIterator VertexAttr::cbegin() const { return attrs_.cbegin(); }

VertexAttr::ConstIterator VertexAttr::cend() const { return attrs_.cend(); }

VertexAttrBuffer::VertexAttrBuffer(int elem_num) : elem_num_(elem_num) {}

void VertexAttrBuffer::append(const Eigen::VectorXf &data) {
    VERNON_EXPECT(data.size() == elem_num_, "Attr data size not equal to elem num");
    for (int i = 0; i < elem_num_; ++i)
        attr_.emplace_back(data(i));
}

Eigen::Map<Eigen::VectorXf> VertexAttrBuffer::operator[](size_t index) {
    return Eigen::Map<Eigen::VectorXf>(attr_.data() + index * elem_num_, elem_num_);
}

Eigen::Map<const Eigen::VectorXf> VertexAttrBuffer::at(size_t index) const {
    return Eigen::Map<const Eigen::VectorXf>(attr_.data() + index * elem_num_, elem_num_);
}

void VertexAttrBuffer::erase(size_t index) {
    if (!size())
        return;
    if (index != size() - 1) {
        size_t last_idx = size() - 1;
        for (int i = 0; i < elem_num_; ++i) {
            std::swap(attr_[index * elem_num_ + i], attr_[last_idx * elem_num_ + i]);
        }
    }
    attr_.resize(attr_.size() - elem_num_);
}

void VertexAttrBuffer::swap(size_t a, size_t b) {
    if (a != b) {
        for (int i = 0; i < elem_num_; ++i) {
            std::swap(attr_[a * elem_num_ + i], attr_[b * elem_num_ + i]);
        }
    }
}

void VertexAttrBuffer::pop_back(size_t num) {
    if (num > 0) {
        attr_.resize(attr_.size() - num * elem_num_);
    }
}

const std::vector<float> &VertexAttrBuffer::attr() const { return attr_; }

int VertexAttrBuffer::elemNum() const { return elem_num_; }

size_t VertexAttrBuffer::size() const { return attr_.size() / elem_num_; }

void VertexAttrBuffer::clear() { attr_.clear(); }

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
        // std::array<VertexId, 3> vids{tri.a, tri.b, tri.c};
        int size = triangle_attr_buffer.begin()->second.size();
        const auto &last_a = offset_info[size - 3];
        const auto &last_b = offset_info[size - 2];
        const auto &last_c = offset_info[size - 1];
        int offset_a = attr_offset[bid][tri.a][face.fid][tri_key];
        int offset_b = attr_offset[bid][tri.b][face.fid][tri_key];
        int offset_c = attr_offset[bid][tri.c][face.fid][tri_key];

        for (auto &attr : triangle_attr_buffer) {
            if (offset_a < size - 3) {
                // {0,1,2},{3,4,5}
                assert(offset_a <= size - 6);
                // swap triangle data
                attr.second.swap(offset_a, size - 3);
                attr.second.swap(offset_b, size - 2);
                attr.second.swap(offset_c, size - 1);
            }
            attr.second.pop_back(3);
        }

        offset_info.erase(size - 3);
        offset_info.erase(size - 2);
        offset_info.erase(size - 1);

        if (offset_a < size - 3) {
            offset_info[offset_a] = last_a;
            offset_info[offset_b] = last_b;
            offset_info[offset_c] = last_c;
        }

        attr_offset[bid][tri.a][face.fid].erase(tri_key);
        attr_offset[bid][tri.b][face.fid].erase(tri_key);
        attr_offset[bid][tri.c][face.fid].erase(tri_key);

        index_buffer.pop_back();
        index_buffer.pop_back();
        index_buffer.pop_back();

        // for (auto &vid : vids) {
        //     int offset = attr_offset[bid][vid][face.fid][tri_key];
        //     auto last_info = offset_info[size - 1];
        //     for (auto &attr : triangle_attr_buffer) {
        //         attr.second.erase(offset);
        //     }
        //     if (offset != size - 1) {
        //         // buffer will swap with last element
        //         offset_info[offset] = last_info;
        //         attr_offset[bid][last_info.vid][last_info.fid][last_info.tri] = offset;
        //         std::swap(index_buffer[offset], index_buffer[size - 1]);
        //     }
        //     index_buffer.pop_back();
        //     attr_offset[bid][vid][face.fid].erase(tri_key);
        // }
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

SurfaceMeshProxy::SurfaceMeshProxy(SurfaceMesh *mesh) : mesh_(mesh) { managers_.insert(&default_manager_); }

SurfaceMeshProxy::SurfaceMeshProxy(SurfaceMeshProxy &&proxy) noexcept { *this = std::move(proxy); }

SurfaceMeshProxy &SurfaceMeshProxy::operator=(SurfaceMeshProxy &&proxy) noexcept {
    default_manager_ = std::move(proxy.default_manager_);
    for (auto &manager : managers_) {
        manager->substitute(mesh_, proxy.mesh_);
    }
    return *this;
}

void SurfaceMeshProxy::addManager(SurfaceMeshManagerTrait *manager) {
    if (!managers_.count(manager)) {
        manager->addMesh(mesh_);
        managers_.insert(manager);
    }
}

void SurfaceMeshProxy::removeManager(SurfaceMeshManagerTrait *manager) {
    if (manager != &default_manager_) {
        managers_.erase(manager);
    }
}

void SurfaceMeshProxy::addVertex(VertexId vid, const Eigen::Vector3f &position) {
    for (auto &manager : managers_) {
        manager->addVertex(mesh_, vid, position);
    }
}

void SurfaceMeshProxy::removeVertex(VertexId vid) {
    /// TODO: remove vertex should impl
    for (auto &manager : managers_) {
        // manager->removeVertex(_mesh, vid);
    }
}

void SurfaceMeshProxy::addFace(const IndexFace &face, const std::unordered_map<VertexId, VertexAttr> &attrs,
                               const std::string &group_name) {
    for (auto &manager : managers_) {
        manager->addFace(mesh_, face, attrs, group_name);
    }
}

void SurfaceMeshProxy::removeFace(const IndexFace &face) {
    for (auto &manager : managers_) {
        manager->removeFace(mesh_, face);
    }
}

void SurfaceMeshProxy::updateTransform(const Eigen::Matrix4f &model) {
    for (auto &manager : managers_) {
        manager->updateTransform(mesh_, model);
    }
}

Eigen::Vector3f SurfaceMeshProxy::vertex(VertexId vid) const { return default_manager_.vertex(mesh_, vid); }

VertexAttr SurfaceMeshProxy::faceVertexAttr(FaceId fid, VertexId vid) const {
    return default_manager_.faceVertexAttr(mesh_, fid, vid);
}

Eigen::VectorXf SurfaceMeshProxy::faceVertexAttr(const VertexAttrTag &tag, FaceId fid, VertexId vid) const {
    return default_manager_.faceVertexAttr(mesh_, tag, fid, vid);
}

void SurfaceMeshProxy::updateFaceVertexAttr(const VertexAttrTag &tag, FaceId fid, VertexId vid,
                                            const Eigen::VectorXf &data) {
    for (auto &manager : managers_) {
        manager->updateFaceVertexAttr(mesh_, tag, fid, vid, data);
    }
}

std::unordered_set<FaceId> SurfaceMeshProxy::adjacentFaceIndice(VertexId vid) const {
    return default_manager_.adjacentFaceIndice(mesh_, vid);
}

bool SurfaceMeshProxy::hasAttr(const VertexAttrTag &tag) const { return default_manager_.hasAttr(mesh_, tag); }

void SurfaceMeshProxy::clear() {
    for (auto &manager : managers_) {
        manager->clear(mesh_);
    }
}

void SurfaceMeshProxy::destroy() {
    for (auto &manager : managers_) {
        manager->removeMesh(mesh_);
    }
}

} // namespace geometry
} // namespace vernon